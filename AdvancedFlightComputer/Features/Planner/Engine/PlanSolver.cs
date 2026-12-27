using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using static AdvancedFlightComputer.Planner.Engine.PlanCosts;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>
/// Finds the dates of a plan with patched conics. Coasts about the star go through a grid of dates, a best-first pass from the last event to the first, and a downhill polish. Coasts about a
/// planet to its moons (<see cref="PlanTour"/>) hang on the planet event. It holds no game object, so a worker can run it.
/// </summary>
public static partial class PlanSolver
{
    private const double NoWay = 1e9;
    /// <summary>What a day costs with the aim at the least time, m/s.</summary>
    private const double DayDv = 4.0;

    /// <param name="refine">Also looks for burns on the legs about the star, which takes seconds. Without it new burns are only at events.</param>
    /// <param name="near">A solution of a plan like this one. Its dates and burns are moved to fit this plan, and stand when the search finds nothing cheaper.</param>
    public static PlanSolution Solve(PlanSystem system, MissionPlan plan, CancellationToken stop = default, PlanRefine? refine = null, PlanNear? near = null)
    {
        PlanSolution s = SolveWays(system, plan, stop, refine, near);
        // The search does not know when an orbit passes over a site, so an arrival without a pass moves a little.
        int last = plan.Last;
        if (s.Ok && !s.Holds && s.Legs[^1].Centre == null && s.Stops[last].Land is { Mode: LandingMode.Orbit } && plan.Events[last].Hold == null)
        {
            double t = s.Stops[last].T;
            foreach (double days in new[] { -1.0, 1.0, -3.0, 3.0, -7.0, 7.0, -15.0, 15.0, -30.0, 30.0 })
            {
                if (plan.Events[last].Limits[LimitOn.Time] is { } dates && dates.Off(t + days) > 0.0)
                    continue;
                PlanSolution other = SolveWays(system, plan.With(last, plan.Events[last] with { Hold = t + days }), stop, null, PlanNear.Of(s));
                if (other.Holds)
                    return other.For(plan);
            }
        }
        return s;
    }

    private static PlanSolution SolveWays(PlanSystem system, MissionPlan plan, CancellationToken stop, PlanRefine? refine, PlanNear? near)
    {
        int at = plan.Last - 1;
        if (at < 1 || plan.Events[at].Moon != MoonPath.Best || !PlanEdit.DirectToMoon(system, plan, at))
            return Checked(system, SolveOne(system, plan, stop, refine, near));
        // Both ways to the moon at first, then the search for burns on the cheaper one.
        PlanSolution One(MoonPath path, PlanRefine? how, PlanNear? from) => Checked(system, SolveOne(system, plan.With(at, plan.Events[at] with { Moon = path }), stop, how, from));
        PlanSolution best = Cheaper(One(MoonPath.Orbit, null, near), One(MoonPath.Direct, null, near));
        if (best.Ok && refine != null)
            best = Cheaper(best, One(best.Plan.Events[at].Moon, refine, PlanNear.Of(best)));
        return best.For(plan);
    }

    /// <summary>The better of two solutions of a plan: one that holds its limits, and then the cheaper one.</summary>
    public static PlanSolution Cheaper(PlanSolution a, PlanSolution b)
        => a.Ok != b.Ok ? a.Ok ? a : b : a.Holds != b.Holds ? a.Holds ? a : b : b.Ok && Cost(b) < Cost(a) ? b : a;

    private static PlanSolution Checked(PlanSystem system, PlanSolution s)
    {
        s.Broken = PlanCheck.Breaches(system, s);
        return s;
    }

    private static PlanSolution SolveOne(PlanSystem system, MissionPlan plan, CancellationToken stop, PlanRefine? refine, PlanNear? near)
    {
        IReadOnlyList<PlanEvent> events = plan.Events;
        if (events.Count < 2)
            return PlanSolution.Fail(plan, "NO DESTINATION");
        for (int i = 0; i < events.Count; i++)
            if (!events[i].Modelled)
                return PlanSolution.Fail(plan, $"NOT MODELLED: E{i + 1} WITH THIS MEANS AND END");
        PlanBody BodyOf(int i) => system[events[i].Body];

        // Every block is an event about the star with the events about its moons.
        var blocks = new List<List<int>>();
        for (int i = 0; i < events.Count; i++)
        {
            PlanBody body = BodyOf(i);
            if (blocks.Count > 0)
            {
                List<int> last = blocks[^1];
                PlanBody root = BodyOf(last[0]).Parent ?? BodyOf(last[0]);
                if (body.Parent == root || (body == root && BodyOf(last[^1]).IsMoon))
                {
                    last.Add(i);
                    continue;
                }
            }
            blocks.Add(new List<int> { i });
        }
        // The plan may start at a moon. Every other moon needs the orbit about its planet first.
        for (int k = 0; k < blocks.Count; k++)
        {
            if (BodyOf(blocks[k][0]).IsMoon && (k > 0 || blocks[k].Count < 2))
                return PlanSolution.Fail(plan, "MOON EVENT HAS NO PARENT ORBIT");
        }

        var stops = new PlanStop[events.Count];
        var legs = new PlanLeg[events.Count - 1];

        void Put(List<int> block, TourResult tour)
        {
            for (int k = 0; k < tour.Hops.Count; k++)
            {
                Hop hop = tour.Hops[k];
                int from = block[k], to = block[k + 1];
                legs[to - 1] = hop.Leg;
                PlanStop at = stops[from];
                if (events[from].Then == Outcome.PassOn && k > 0)
                    at.Take(hop.Flyby);
                else
                {
                    hop.Phasing?.CopyTo(at);
                    at.DepartAt = hop.Leg.Depart;
                    if (events[from].Then != Outcome.Start || k > 0)
                        at.DepartDv = hop.LeaveDv;
                    at.ArriveDv ??= at.Dv;
                    at.Dv += hop.LeaveDv;
                }
                var next = new PlanStop { T = hop.Leg.Arrive };
                next.Take(hop.Arrival);
                stops[to] = next;
            }
        }

        double start = plan.Earliest;
        List<StarEvent> chain = blocks.Select(b => StarEvent.Of(system, events[b[0]])).ToList();
        PlanChart? chart = null;
        List<int> first = blocks[0];
        if (first.Count > 1)
        {
            PlanEvent root = events[first[0]];
            PlanBody centre = BodyOf(first[0]).Parent ?? BodyOf(first[0]);
            var state = new TourState(start, Free: true, BodyOf(first[0]).IsMoon ? null : new HeldOrbit(start, V3.Zero, V3.Zero, root.Pe, root.Pe), null);
            TourResult tour = PlanTour.Solve(system, centre, first.Select(i => (i, events[i])).ToList(), state, plan, Math.Min(plan.Window, 40.0), stop);
            if (tour.Failure.Length > 0)
                return PlanSolution.Fail(plan, tour.Failure);
            stops[first[0]] = new PlanStop { T = tour.Hops[0].Leg.Depart };
            Put(first, tour);
            if (blocks.Count > 1)
            {
                PlanEvent z = events[first[^1]];
                start = tour.End.T + z.Stay;
                (double pe, double ap) = OrbitAfter(system, z);
                chain[0] = StarEvent.Of(system, Make(z, pe, ap)) with { Held = HeldAfter(tour) };
            }
        }

        if (blocks.Count > 1)
        {
            for (int k = 1; k < blocks.Count; k++)
            {
                int root = blocks[k][0];
                if (blocks[k].Count > 1 && events[root].Moon != MoonPath.Set && PlanEdit.PicksMoonPath(system, plan, root))
                    chain[k] = chain[k] with { Moon = new MoonCost(system, events[root], events[root + 1], events[root].Moon == MoonPath.Direct && PlanEdit.DirectToMoon(system, plan, root), plan.Aim) };
            }
            for (int k = 1; k < blocks.Count - 1; k++)
            {
                if (blocks[k].Count > 1)
                    chain[k] = chain[k] with { Leaves = OrbitAfter(system, events[blocks[k][^1]]) };
            }
            StarResult star = default!;
            double waited = 0.0;
            var tours = new TourResult?[blocks.Count];
            for (int k = 1; k < blocks.Count; k++)
                chain[k] = chain[k] with { Event = InsideMoons(system, events, blocks[k], chain[k]), Tours = blocks[k].Count > 1 };
            // The stays settle first, because each refinement takes long.
            PlanRefine? now = null;
            for (int it = 0; ; it++)
            {
                star = SolveStar(system, chain, plan, start, now, near, stop);
                if (star.Failure.Length > 0)
                    return PlanSolution.Fail(plan, star.Failure);
                bool again = false;
                // A tour before the planets starts as early as it can. With a longest stay it has to start later.
                if (first.Count > 1 && events[first[^1]].Limits[LimitOn.Stay]?.Most is { } longest && star.Stops[0].T - (start - events[first[^1]].Stay) - longest is var over && over > 0.01
                    && events[first[0]].Limits[LimitOn.Time] == null && plan.Window > over + 1.0)
                    waited = over;
                for (int k = 1; k < blocks.Count; k++)
                {
                    List<int> block = blocks[k];
                    if (block.Count < 2 || chain[k].Moon is { Direct: true })
                        continue;
                    PlanStop at = star.Stops[k];
                    TourEntry? entry = null;
                    if (chain[k].Moon is { } moon)
                    {
                        V3 arriving = star.Legs[k - 1].Arriving!.Value;
                        (double least, double most) = moon.Apoapses();
                        entry = new TourEntry((ap, roll) => moon.Captured(ap, roll, arriving, at.T), least, most, moon.Roll(arriving), moon.Starts(arriving, at.T).ToArray());
                    }
                    HeldOrbit orbit = OrbitOfArrival(system, events[block[0]], star.Legs[k - 1].Arriving!.Value, at.T + (at.BrakeDays ?? 0.0));
                    TourResult tour = PlanTour.Solve(system, BodyOf(block[0]), block.Select(i => (i, events[i])).ToList(), new TourState(orbit.T, false, orbit, null), plan, 0.0, stop, entry, k < blocks.Count - 1 ? star.Legs[k].Leaving : null);
                    if (tour.Failure.Length > 0)
                        return PlanSolution.Fail(plan, tour.Failure);
                    tours[k] = tour;
                    // The dates after it depend on the orbit it ends in.
                    if (k < blocks.Count - 1 && HeldAfter(tour) is { } held)
                    {
                        again |= it < 2 && Math.Abs(PlanLeave.Burn(chain[k].Body, held.ToPeriapsis, held.Normal, chain[k].Body.Radius + held.Pe, chain[k].Body.Radius + held.Ap, star.Legs[k].Leaving!.Value) - (at.DepartDv ?? 0.0)) > 2.0;
                        chain[k] = chain[k] with { Held = held };
                    }
                    double ready = tour.End.T + events[block[^1]].Stay;
                    // A moon reached too late needs an earlier arrival at its planet.
                    double late = tour.Hops.Select((hop, h) => hop.Leg.Arrive - (events[block[h + 1]].Limits[LimitOn.Time]?.Most ?? double.PositiveInfinity)).Max();
                    if (late > 1e-6 && it < 5 && chain[k].Event.Hold == null && at.T - late - 0.5 is var sooner && sooner > start)
                    {
                        again = true;
                        chain[k] = chain[k] with { Event = chain[k].Event with { Limits = chain[k].Event.Limits.With(LimitOn.Time, new Bound(chain[k].Event.Limits[LimitOn.Time]?.Least is { } l ? Math.Min(l, sooner) : null, sooner)) } };
                    }
                    if (k < blocks.Count - 1 && ready > star.Legs[k].Depart + 0.01)
                    {
                        again = true;
                        chain[k] = chain[k] with { Event = chain[k].Event with { Stay = ready - at.T + 3.0 } };
                    }
                }
                if (!again)
                {
                    if (ReferenceEquals(now, refine))
                        break;
                    now = refine;
                    it = -1;
                    continue;
                }
                if (it == 7)
                    return PlanSolution.Fail(plan, "TOUR EXCEEDS STAY");
            }
            if (waited > 0.0 && SolveOne(system, plan with { Earliest = plan.Earliest + waited, Window = plan.Window - waited }, stop, refine, near) is { Ok: true } later)
                return later.For(plan);
            for (int k = 0; k < blocks.Count; k++)
            {
                List<int> block = blocks[k];
                PlanStop at = star.Stops[k].Copy();
                if (k > 0)
                    legs[block[0] - 1] = star.Legs[k - 1];
                if (chain[k].Moon is { Direct: true } past)
                {
                    if (past.Meet(at.T, star.Legs[k - 1].Arriving!.Value) is not { } z)
                        return PlanSolution.Fail(plan, "NO DIRECT ARRIVAL");
                    PlanLeg way = past.LegOf(in z);
                    legs[block[0]] = way;
                    stops[block[0]] = new PlanStop { T = way.Depart, Direct = true };
                    var there = new PlanStop { T = z.T };
                    there.Take(z.Cost);
                    stops[block[1]] = there;
                    continue;
                }
                // The search about the star had an estimate that went as far as the moon.
                if (chain[k].Moon != null)
                {
                    TourResult tour = tours[k]!;
                    if (at.ArriveDv != null)
                        at.ArriveDv = tour.EntryDv;
                    at.Dv = tour.EntryDv;
                    at.Orbit = tour.Start.Orbit;
                }
                if (k == 0 && block.Count > 1)
                {
                    PlanStop end = stops[block[^1]];
                    end.DepartAt = at.T;
                    end.DepartDv = at.Dv;
                    end.ArriveDv = end.Dv;
                    end.Dv += at.Dv;
                }
                else if (block.Count > 1 && k < blocks.Count - 1)
                {
                    double leave = chain[k].Held != null ? DepartCost(chain[k], star.Legs[k].Leaving!.Value) : at.DepartDv ?? 0.0;
                    at.Dv = at.ArriveDv ?? at.Dv;
                    at.DepartDv = at.DepartAt = at.ArriveDv = null;
                    stops[block[0]] = at;
                    Put(block, tours[k]!);
                    PlanStop end = stops[block[^1]];
                    end.DepartAt = star.Legs[k].Depart;
                    end.DepartDv = leave;
                    end.ArriveDv ??= end.Dv;
                    end.Dv += leave;
                }
                else
                {
                    stops[block[0]] = at;
                    if (block.Count > 1)
                        Put(block, tours[k]!);
                }
            }
            if (first.Count < 2)
                chart = star.Chart;
        }

        for (int i = 1; i < stops.Length; i++)
        {
            if (events[i].Then == Outcome.Orbit && !stops[i].Direct && legs[i - 1].Centre == null && stops[i].Orbit == null && PlanLimits.HasPlane(events[i]))
                stops[i].Penalty = Math.Max(stops[i].Penalty, Outside(BodyOf(i), events[i], legs[i - 1].Arriving!.Value));
        }
        Finish(system, events, stops, legs);
        double dv = 0.0, penalty = 0.0;
        for (int i = 0; i < stops.Length; i++)
        {
            dv += stops[i].Dv;
            penalty += stops[i].Penalty;
            stops[i].FromStar = (BodyOf(i).Parent ?? BodyOf(i)).Orbit.At(stops[i].T).R;
        }
        foreach (PlanLeg leg in legs)
        {
            leg.Mu = leg.Centre?.Mu ?? system.Mu;
            dv += leg.Burn?.Dv ?? 0.0;
        }
        return new PlanSolution { Plan = plan, Legs = legs, Stops = stops, Dv = dv, Penalty = penalty, Chart = chart };
    }

    /// <summary>What the solver holds two solutions of a plan against each other by, m/s.</summary>
    public static double Cost(PlanSolution s) => s.Dv + s.Penalty + (s.Plan.Aim == PlanAim.LeastTime ? DayDv * (s.Stops[^1].T - s.Stops[0].T) : 0.0);

    // The dates at the moons as dates at their planet: a moon asked for early needs an early planet. How long the way between them takes shows later.
    private static PlanEvent InsideMoons(PlanSystem system, IReadOnlyList<PlanEvent> events, List<int> block, StarEvent root)
    {
        PlanEvent e = root.Event;
        if (e.Hold != null || block.Count < 2)
            return e;
        bool direct = root.Moon is { Direct: true };
        Bound own = e.Limits[LimitOn.Time] ?? default;
        (double? least, double? most) = (own.Least, own.Most);
        double slack = direct ? system[events[block[1]].Body].Period : 0.0;
        for (int k = 1; k < block.Count; k++)
        {
            if (events[block[k]].Limits[LimitOn.Time] is not { } at)
                continue;
            if (at.Most is { } late && !(most < late + slack))
                most = late + slack;
            if (k == 1 && at.Least is { } early && early - (direct ? slack : e.Stay + 3.0 * system[events[block[1]].Body].Period + 40.0) is var soon && !(least > soon))
                least = soon;
        }
        if (least > most)
            least = most;
        return least == own.Least && most == own.Most ? e : e with { Limits = e.Limits.With(LimitOn.Time, new Bound(least, most)) };
    }

    private static HeldOrbit? HeldAfter(TourResult tour) => tour.End.Orbit is { HasPlane: true } o ? o : null;

    private static PlanEvent Make(PlanEvent from, double pe, double ap)
        => new() { Body = from.Body, Means = Means.Engine, Then = Outcome.Start, Pe = pe, Ap = ap };

    /// <summary>Puts the real pass and the real phasing in the place of the estimates of the search.</summary>
    private static void Finish(PlanSystem system, IReadOnlyList<PlanEvent> events, PlanStop[] stops, PlanLeg[] legs)
    {
        int last = events.Count - 1;
        if (stops[last].Land is { Mode: LandingMode.Orbit } land)
        {
            if (land.FromMoon)
                FinishReturnPass(system, events, stops, legs);
            else
            {
                PlanStop at = stops[last];
                PlanEvent e = events[last];
                SiteOrbit? orbit = SitePasses(system[e.Body], e, at.T, land.Arrival, land.Sun);
                if (orbit == null)
                {
                    at.Land = land with { Ok = false, NoPass = true, Site = null, Shift = 0.0, ShiftDv = 0.0 };
                    at.Dv = land.CaptureDv;
                    at.Penalty = 9000.0;
                }
                else
                {
                    at.Land = WithPass(land, orbit);
                    at.Dv = land.CaptureDv + orbit.Pass.Dv;
                    at.Penalty = LightPenalty(e, orbit.Pass.Violation);
                }
            }
        }
        for (int i = 1; i < events.Count; i++)
        {
            PlanEvent e = events[i];
            PlanStop at = stops[i];
            if (e.Then != Outcome.Craft || at.Meet is not { } meet)
                continue;
            Meeting exact = meet.FromMoon ? RendezvousFromMoon(system, e, at.T, meet) : Rendezvous(system, e, at.T, legs[i - 1].Arriving!.Value, exact: true).Meet;
            double change = exact.Dv - (meet.FromMoon ? meet.Estimate : at.ArriveDv ?? at.Dv);
            at.Dv += change;
            if (at.ArriveDv != null)
                at.ArriveDv += change;
            at.Meet = exact;
        }
    }

    private static Landing WithPass(Landing land, SiteOrbit orbit)
    {
        PassOption p = orbit.Pass;
        return land with
        {
            Orbit = orbit, Site = new SitePass(p.P, p.Lst, p.SunEl, p.Violation), IncDeg = p.IncDeg, DeorbitDv = p.DeorbitDv, BrakeDv = p.BrakeDv, Shift = p.Shift, ShiftDv = p.ShiftDv,
        };
    }

    // Capture to land after a return from a moon: the pass sets the return plane, and the plane is flown from the moon. The departure slips up to a day for a better pass, and up to a month for the first one.
    private static void FinishReturnPass(PlanSystem system, IReadOnlyList<PlanEvent> events, PlanStop[] stops, PlanLeg[] legs)
    {
        int i = events.Count - 1;
        PlanEvent e = events[i], before = events[i - 1];
        PlanStop at = stops[i], from = stops[i - 1];
        PlanLeg leg = legs[i - 1];
        PlanBody b = system[e.Body], moon = system[before.Body];
        double rp = b.Radius + e.Pe;
        bool flyby = before.Then == Outcome.PassOn;
        (double F, double Wait, SiteOrbit Pass, Apse Path, V3 Leaving, FlybyCost Flyby, double LeaveDv, double Depart, double T, V3 U, double Inbound, double Capture, V3 Sun, V3 From, V3 Arrival)? best = null;
        (V3 Arrival, V3 Sun, double Capture)? any = null;
        for (int k = 0; k < (flyby || e.Hold != null ? 1 : 350); k++)
        {
            if (best is { } so && k > 12 && k * 0.08 > so.Wait + 1.0)
                break;
            double depart = leg.Depart + k * 0.08;
            (V3 r, V3 v) = moon.Orbit.At(depart);
            double days = Math.Min(leg.Days, 0.999 * Hohmann(b.Mu, rp, r.Length)), t = depart + days;
            V3 u = b.ToBody(r).Unit(), plane = V3.Cross(r, v).Unit();
            if (Apse.Of(r, plane, rp, days, b.Mu, -1) is not { } c || (e.NoLaterThan is { } limit && t > limit && k > 0))
                continue;
            V3 sun = b.ToBody(-b.Orbit.At(t).R).Unit();
            double inbound = Acos(V3.Dot(u, b.ToBody(c.ToPeriapsis))), capture = 1000.0 * Math.Abs(c.PeSpeed - SpeedAtPe(b, e.Pe, Math.Max(e.Pe, e.Ap)));
            any ??= (u * -c.PeSpeed, sun, capture);
            if (SitePasses(b, e, t, -u, sun, inbound) is not { } pass || Apse.Of(r, b.FromBody(pass.Pass.Normal), rp, days, b.Mu, -1) is not { } path)
                continue;
            V3 leaving = path.Velocity - v;
            FlybyCost turn = flyby ? Flyby(moon, legs[i - 2].Arriving!.Value, leaving, before.MinAlt) : default;
            (double pe, double ap) = OrbitAfter(system, before);
            double leave = flyby ? turn.Dv : BurnFromOrbit(moon, leaving.Length, pe, ap), f = leave + capture + pass.Pass.Cost + 2.0 * k * 0.08;
            if (best == null || f < best.Value.F)
                best = (f, k * 0.08, pass, path, leaving, turn, leave, depart, t, u, inbound, capture, sun, r, u * -c.PeSpeed);
        }
        var land = new Landing { Mode = LandingMode.Orbit, FromMoon = true };
        if (best is not { } z)
        {
            at.Land = land with { Ok = false, NoPass = true, Arrival = any?.Arrival ?? V3.UnitZ, Sun = any?.Sun ?? V3.UnitZ, CaptureDv = any?.Capture ?? 0.0 };
            at.Dv = any?.Capture ?? at.Dv;
            at.Penalty = 9000.0;
            return;
        }
        leg.Depart = z.Depart;
        leg.Arrive = z.T;
        leg.From = z.From;
        leg.Velocity = z.Path.Velocity;
        leg.Leaving = z.Leaving;
        leg.To = z.Path.ToPeriapsis * rp;
        leg.ToPeriapsis = z.Path.ToPeriapsis;
        if (flyby)
            from.Take(z.Flyby);
        else
        {
            from.Dv += z.LeaveDv - (from.DepartDv ?? (before.Then == Outcome.Start ? from.Dv : 0.0));
            if (before.Then != Outcome.Start)
                from.DepartDv = z.LeaveDv;
            from.DepartAt = z.Depart;
            if (before.Then == Outcome.Start)
                from.T = z.Depart;
        }
        double h = z.Path.PeSpeed * rp, p = h * h / b.Mu;
        at.T = z.T;
        at.Dv = z.Capture + z.Pass.Pass.DeorbitDv + z.Pass.Pass.BrakeDv;
        at.Penalty = LightPenalty(e, z.Pass.Pass.Violation);
        at.Land = WithPass(land with { Arrival = z.Arrival, Sun = z.Sun, CaptureDv = z.Capture }, z.Pass) with
        {
            Arc = new BodyArc(z.U, z.Pass.Pass.Normal, p / rp - 1.0, p, z.Inbound, 0.0, z.From.Length),
        };
    }

    #region About the star

    /// <summary>An event about the star, with the orbit it is left from when that is not the one it arrives in.</summary>
    private sealed record StarEvent(PlanEvent Event, PlanBody Body, (double Pe, double Ap) Leaves)
    {
        /// <summary>The way on to a moon, which the cost of the arrival takes in, as an estimate or as flown.</summary>
        public MoonCost? Moon { get; init; }
        public bool Exact { get; init; }
        /// <summary>The craft goes on to moons, so the departure belongs to a later event.</summary>
        public bool Tours { get; init; }

        /// <summary>The orbit after the moons, once a tour found one. The craft leaves the planet from it.</summary>
        public HeldOrbit? Held { get; init; }

        /// <summary>What leaving for the next body costs, and the orbit it is left from where the search picks that.</summary>
        public (HeldOrbit? Orbit, double Dv) Leave(PlanSystem system, double t, V3 arrive, V3 leave)
        {
            if (Held is { HasPlane: true } o)
                return (null, PlanLeave.Burn(Body, o.ToPeriapsis, o.Normal, Body.Radius + o.Pe, Body.Radius + o.Ap, leave));
            if (Tours || Body.Craft)
                return (null, BurnFromOrbit(Body, leave.Length, Leaves.Pe, Leaves.Ap));
            (HeldOrbit orbit, double dv) = PlanLeave.After(system, Event, arrive, leave, t + Brakes);
            return (orbit.HasPlane ? orbit : null, dv);
        }

        /// <summary>Days of drag passes after the arrival, before the stay counts.</summary>
        public double Brakes { get; } = Event.Lowers ? Braking(Body, Event).Days : 0.0;

        public ArrivalCost Arrive(PlanSystem system, double t, V3 arrive, V3 fromStar)
        {
            ArrivalCost cost = ArriveFree(system, t, arrive, fromStar);
            if (Moon != null)
                cost.Penalty += Outside(Body, Event, arrive);
            return cost;
        }

        private ArrivalCost ArriveFree(PlanSystem system, double t, V3 arrive, V3 fromStar)
            => Moon == null ? PlanCosts.Arrive(system, Event, t, arrive, fromStar) : !Exact ? new ArrivalCost { Dv = Moon.Of(arrive) }
                : Moon.Meet(t, arrive) is { } z ? new ArrivalCost { Dv = z.Cost.Dv, Penalty = z.Cost.Penalty } : new ArrivalCost { Penalty = NoWay };

        public static StarEvent Of(PlanSystem system, PlanEvent e) => new(e, system[e.Body], OrbitAfter(system, e));
    }

    private sealed record StarResult(string Failure, List<PlanLeg> Legs, List<PlanStop> Stops, PlanChart? Chart);

    private sealed class Grid
    {
        public required double[] Depart, Arrive;
        public double Least, Most;
        public V3[] From = Array.Empty<V3>(), To = Array.Empty<V3>();
        public double[] Cost = Array.Empty<double>();
        public int[] Next = Array.Empty<int>();
        public V3[] Leaving = Array.Empty<V3>(), Arriving = Array.Empty<V3>();
        public bool[] Flies = Array.Empty<bool>();
    }

    private static (double Least, double Most) FlightDays(PlanSystem system, PlanBody a, PlanBody b)
    {
        if (a == b)
            return (0.35 * a.Period, 1.9 * a.Period);
        double x = a.Orbit.SemiMajor, y = b.Orbit.SemiMajor, h = Hohmann(system.Mu, x, y);
        return (0.3 * h, (Math.Max(x, y) > 4.0 * Au ? 1.25 : 1.7) * h);
    }

    private static double[] Dates(double from, double to, Bound? asked, int most)
    {
        if (asked is { IsSet: true } at)
            return new[] { at.Least!.Value };
        (from, to) = (Math.Max(from, asked?.Least ?? from), Math.Min(to, asked?.Most ?? to));
        if (to <= from)
            return new[] { from };
        int k = (int)Math.Max(2.0, Math.Min(most, Math.Ceiling((to - from) / 3.0) + 1.0));
        var dates = new double[k];
        for (int i = 0; i < k; i++)
            dates[i] = from + (to - from) * i / (k - 1);
        return dates;
    }

    private static StarResult SolveStar(PlanSystem system, List<StarEvent> chain, MissionPlan plan, double start, PlanRefine? refine, PlanNear? near, CancellationToken stop)
    {
        int n = chain.Count - 1;
        double dayDv = plan.Aim == PlanAim.LeastTime ? DayDv : 0.0;
        int most = n < 2 ? 170 : n < 3 ? 130 : 100;
        var grids = new List<Grid>();
        double[] departs = Dates(start, start + plan.Window, chain[0].Event.Limits[LimitOn.Time], most);
        for (int k = 0; k < n; k++)
        {
            (double least, double longest) = FlightDays(system, chain[k].Body, chain[k + 1].Body);
            PlanEvent e = chain[k + 1].Event;
            double[] arrives = Dates(departs[0] + least, departs[^1] + longest, e.Limits[LimitOn.Time], most);
            // Dates asked for at both ends are the flight, however long it is.
            bool flown = departs.Length == 1 && arrives.Length == 1;
            grids.Add(new Grid { Depart = departs, Arrive = arrives, Least = flown ? 5.0 : least * 0.6, Most = flown ? double.PositiveInfinity : longest * 1.25 });
            if (k < n - 1)
                departs = e.Stops ? Dates(arrives[0] + chain[k + 1].Brakes + e.Stay, arrives[^1] + chain[k + 1].Brakes + (e.Limits[LimitOn.Stay]?.Most ?? e.Stay + 700.0), null, most) : arrives;
        }

        for (int k = 0; k < n; k++)
        {
            Grid g = grids[k];
            PlanBody from = chain[k].Body, to = chain[k + 1].Body;
            var p = g.Depart.Select(from.Orbit.At).ToArray();
            var q = g.Arrive.Select(to.Orbit.At).ToArray();
            int rows = p.Length, columns = q.Length, size = rows * columns;
            g.From = p.Select(s => s.R).ToArray();
            g.To = q.Select(s => s.R).ToArray();
            g.Cost = new double[size];
            g.Next = new int[size];
            Array.Fill(g.Cost, NoWay);
            Array.Fill(g.Next, -1);
            g.Leaving = new V3[size];
            g.Arriving = new V3[size];
            g.Flies = new bool[size];
            for (int i = 0; i < rows; i++)
            {
                stop.ThrowIfCancellationRequested();
                for (int j = 0; j < columns; j++)
                {
                    double days = g.Arrive[j] - g.Depart[i];
                    if (days < g.Least || days > g.Most || Lambert(p[i].R, q[j].R, days, system.Mu) is not { } arc)
                        continue;
                    int c = i * columns + j;
                    g.Flies[c] = true;
                    g.Leaving[c] = arc.V1 - p[i].V;
                    g.Arriving[c] = arc.V2 - q[j].V;
                }
            }
        }

        for (int k = n - 1; k >= 0; k--)
        {
            Grid g = grids[k];
            Grid? next = k + 1 < n ? grids[k + 1] : null;
            StarEvent there = chain[k + 1];
            PlanEvent e = there.Event;
            PlanBody b = there.Body;
            int columns = g.Arrive.Length;
            (double Cost, int Column)[]? leave = null;
            if (next != null && e.Stops)
            {
                int m = next.Arrive.Length;
                leave = new (double, int)[next.Depart.Length];
                for (int i = 0; i < leave.Length; i++)
                {
                    leave[i] = (NoWay, -1);
                    for (int l = 0; l < m; l++)
                    {
                        int c = i * m + l;
                        if (!next.Flies[c])
                            continue;
                        double x = next.Cost[c] + BurnFromOrbit(b, next.Leaving[c].Length, there.Leaves.Pe, there.Leaves.Ap);
                        if (x < leave[i].Cost)
                            leave[i] = (x, l);
                    }
                }
            }
            for (int c = 0; c < g.Cost.Length; c++)
            {
                if ((c & 127) == 0)
                    stop.ThrowIfCancellationRequested();
                if (!g.Flies[c])
                    continue;
                int j = c % columns, i = (c - j) / columns, pick = -1;
                V3 arriving = g.Arriving[c];
                double x = NoWay;
                if (next == null)
                {
                    ArrivalCost a = there.Arrive(system, g.Arrive[j], arriving, g.To[j]);
                    x = a.Dv + a.Penalty + dayDv * g.Arrive[j];
                }
                else if (leave != null)
                {
                    ArrivalCost at = there.Arrive(system, g.Arrive[j], arriving, g.To[j]);
                    double a = at.Dv + at.Penalty, stay = there.Brakes + e.Stay, longest = there.Brakes + (e.Limits[LimitOn.Stay]?.Most ?? 1e9) + (next.Depart.Length > 1 ? next.Depart[1] - next.Depart[0] : 0.0);
                    for (int d = 0; d < next.Depart.Length; d++)
                    {
                        if (next.Depart[d] >= g.Arrive[j] + stay - 0.01 && next.Depart[d] <= g.Arrive[j] + longest && leave[d].Cost + a < x)
                        {
                            x = leave[d].Cost + a;
                            pick = d * next.Arrive.Length + leave[d].Column;
                        }
                    }
                }
                else
                {
                    int m = next.Arrive.Length;
                    bool limited = PlanLimits.HasPlane(e) || e.Limits[LimitOn.Pe]?.Most != null;
                    double slow = PlanLimits.Fast(e, arriving.Length), a2 = V3.Dot(arriving, arriving), a = Math.Sqrt(a2), least = b.Radius + e.MinAlt;
                    for (int l = 0; l < m; l++)
                    {
                        int d = j * m + l;
                        if (!next.Flies[d] || next.Cost[d] >= x)
                            continue;
                        V3 leaving = next.Leaving[d];
                        if (!(b.Mu > 0.0))
                        {
                            if (next.Cost[d] + 1000.0 * (leaving - arriving).Length is var z && z < x)
                                (x, pick) = (z, d);
                            continue;
                        }
                        if (limited)
                        {
                            FlybyCost pass = Flyby(b, arriving, leaving, e);
                            if (next.Cost[d] + pass.Dv + pass.Penalty is var w && w < x)
                                (x, pick) = (w, d);
                            continue;
                        }
                        double c2 = V3.Dot(leaving, leaving), cc = Math.Sqrt(c2), s = Math.Sqrt(Math.Max(1e-12, (1.0 - V3.Dot(arriving, leaving) / a / cc) / 2.0)), v = (a2 + c2) / 2.0;
                        double rp = b.Mu / v * (1.0 / s - 1.0), miss = 0.0;
                        if (rp < least)
                        {
                            miss = 2000.0 * Math.Sqrt(v) * Math.Max(0.0, s - 1.0 / (1.0 + least * v / b.Mu));
                            rp = least;
                        }
                        double q = 2.0 * b.Mu / rp, y = next.Cost[d] + slow + miss + 1000.0 * Math.Abs(Math.Sqrt(a2 + q) - Math.Sqrt(c2 + q));
                        if (y < x)
                        {
                            x = y;
                            pick = d;
                        }
                    }
                }
                if (k == 0)
                    x += DepartCost(chain[0], g.Leaving[c]) - dayDv * g.Depart[i];
                g.Cost[c] = x;
                g.Next[c] = pick;
            }
        }

        Grid head = grids[0];
        int width = head.Arrive.Length;
        var best = new List<(double Cost, int Cell, int Row)>();
        for (int i = 0; i < head.Depart.Length; i++)
        {
            int cell = -1;
            double x = NoWay;
            for (int j = 0; j < width; j++)
            {
                if (head.Cost[i * width + j] < x)
                {
                    x = head.Cost[i * width + j];
                    cell = i * width + j;
                }
            }
            if (cell >= 0)
                best.Add((x, cell, i));
        }
        if (best.Count == 0)
            return new StarResult("NO TRANSFER INSIDE DATE LIMITS", new(), new(), null);
        // Dates of the cells of a way through the grids.
        double[] DatesOf(int c)
        {
            var times = new List<double>();
            for (int k = 0; k < n; k++)
            {
                Grid g = grids[k];
                int m = g.Arrive.Length;
                if (k == 0 || chain[k].Event.Stops)
                    times.Add(g.Depart[c / m]);
                times.Add(g.Arrive[c % m]);
                c = g.Next[c];
            }
            return times.ToArray();
        }
        // The grid leaves a stop by speed alone. What the plane and the long axis of the orbit there add shows for a whole way, so the choice is made again among the good ones.
        bool stopover = chain.Skip(1).Take(n - 1).Any(c => c.Event.Stops);
        if (stopover)
        {
            const double Near = 2000.0;
            const int Looks = 4000;
            double floor = best.Min(r => r.Cost);
            int[] cells = Enumerable.Range(0, head.Cost.Length).Where(c => head.Cost[c] < floor + Near).ToArray();
            int step = Math.Max(1, cells.Length / Looks);
            best = best.Select(r => r.Cell).Concat(cells.Where((_, i) => i % step == 0)).Distinct().Select(c => (Cell: c, Real: Evaluate(system, chain, DatesOf(c))))
                .Where(x => x.Real != null).Select(x => (x.Real!.Value.Dv + x.Real.Value.Penalty + dayDv * (x.Real.Value.Stops[^1].T - x.Real.Value.Stops[0].T), x.Cell, x.Cell / width)).ToList();
            stop.ThrowIfCancellationRequested();
            if (best.Count == 0)
                return new StarResult("NO TRANSFER INSIDE DATE LIMITS", new(), new(), null);
        }
        var seeds = new List<(double Cost, int Cell, int Row)>();
        foreach (var row in best.OrderBy(r => r.Cost))
        {
            if (seeds.All(s => Math.Abs(s.Row - row.Row) > 3))
                seeds.Add(row);
            if (seeds.Count >= (stopover ? 12 : 7))
                break;
        }

        var found = new List<(double[] Times, double Cost)>();
        var held = new List<bool>();
        foreach (var seed in seeds)
        {
            stop.ThrowIfCancellationRequested();
            held.Clear();
            for (int k = 0; k < n; k++)
            {
                if (k == 0 || chain[k].Event.Stops)
                    held.Add(k == 0 && chain[0].Event.Hold != null);
                held.Add(chain[k + 1].Event.Hold != null);
            }
            found.Add(Polish(system, chain, plan, start, DatesOf(seed.Cell), held, dayDv));
        }
        found = found.OrderBy(f => f.Cost).ToList();
        var all = new StarPlan(system, chain, plan, start, dayDv, held.ToArray(), grids.Select(g => g.Most).ToArray());
        (double[] Times, PlanSeed?[] Burns, double Cost)? known = Approach(all, near, stop);
        (double[] Times, PlanSeed?[] Burns) answer = refine != null ? Refine(all, found, known, refine, stop)
            : known is { } k0 && k0.Cost < found[0].Cost ? (k0.Times, k0.Burns) : (found[0].Times, new PlanSeed?[n]);
        if (chain[^1].Moon is { Direct: true } straight)
        {
            if (Phase(all, answer, straight.Moon.Period, stop) is not { } met)
                return new StarResult("NO DIRECT ARRIVAL", new(), new(), null);
            answer = met;
        }
        if (Evaluate(system, chain, answer.Times, answer.Burns) is not { } result)
            return new StarResult("NO CONVERGENCE", new(), new(), null);
        var chart = new PlanChart(head.Depart[0], head.Depart[^1], head.Arrive[0], head.Arrive[^1], head.Depart.Length, width, head.Cost.Select(x => (float)x).ToArray());
        return new StarResult("", result.Legs, result.Stops, chart);
    }

    /// <summary>Moves the arrival within a turn of the moon, so that the moon is there, and then every date and burn downhill with the real encounter.</summary>
    private static (double[] Times, PlanSeed?[] Burns)? Phase(StarPlan star, (double[] Times, PlanSeed?[] Burns) near, double period, CancellationToken stop)
    {
        const int Steps = 48, Tries = 5;
        var chain = new List<StarEvent>(star.Chain);
        chain[^1] = chain[^1] with { Exact = true };
        star = star with { Chain = chain };
        var found = new (double[] Times, double Cost)[star.Held[^1] ? 1 : Steps];
        for (int i = 0; i < found.Length; i++)
        {
            var times = (double[])near.Times.Clone();
            times[^1] += found.Length == 1 ? 0.0 : period * ((double)i / Steps - 0.5);
            found[i] = (times, star.Cost(times, near.Burns));
        }
        (double[] Times, PlanSeed?[] Burns, double Cost)? best = null;
        foreach (var (times, _) in found.OrderBy(f => f.Cost).Take(Tries))
        {
            var island = new Island(star, times, chain.Count - 1, near.Burns, 0);
            (double[] x, double cost) = island.Settle(stop);
            if (cost < 1e7 && (best == null || cost < best.Value.Cost))
            {
                (double[] at, PlanSeed?[] burns) = island.Read(x);
                best = (at, burns, cost);
            }
        }
        return best is { } z ? (z.Times, z.Burns) : null;
    }

    private static double DepartCost(StarEvent e, V3 leaving) => e.Held is { } ? e.Leave(null!, 0.0, V3.Zero, leaving).Dv : BurnFromOrbit(e.Body, leaving.Length, e.Event.Pe, e.Event.Ap);

    // Each date moved inside what the events ask, so that a search over the dates can't leave it.
    private static double[] Inside(List<StarEvent> chain, double[] times)
    {
        var t = (double[])times.Clone();
        int q = 0;
        if (chain[0].Event.Limits[LimitOn.Time] is { } first)
            t[0] = first.Clamp(t[0]);
        for (int k = 0; k < chain.Count - 1; k++)
        {
            if (k > 0 && chain[k].Event.Stops)
            {
                double ready = t[q] + chain[k].Brakes;
                t[q + 1] = new Bound(ready + chain[k].Event.Stay, chain[k].Event.Limits[LimitOn.Stay]?.Most is { } most ? ready + most : null).Clamp(t[q + 1]);
                q++;
            }
            q++;
            if (chain[k + 1].Event.Limits[LimitOn.Time] is { } dates)
                t[q] = dates.Clamp(t[q]);
        }
        return t;
    }

    private static (List<PlanLeg> Legs, List<PlanStop> Stops, double Dv, double Penalty)? Evaluate(PlanSystem system, List<StarEvent> chain, double[] times, PlanSeed?[]? burns = null)
    {
        int n = chain.Count - 1, q = 0;
        times = Inside(chain, times);
        var legs = new List<PlanLeg>(n);
        double depart = times[q++];
        for (int k = 0; k < n; k++)
        {
            if (k > 0 && chain[k].Event.Stops)
                depart = times[q++];
            double arrive = times[q++];
            if (!(arrive > depart + 5.0))
                return null;
            (V3 r1, V3 v1) = chain[k].Body.Orbit.At(depart);
            (V3 r2, V3 v2) = chain[k + 1].Body.Orbit.At(arrive);
            if (Lambert(r1, r2, arrive - depart, system.Mu) is not { } arc)
                return null;
            var leg = new PlanLeg { Depart = depart, Arrive = arrive, From = r1, To = r2, Velocity = arc.V1, Leaving = arc.V1 - v1, Arriving = arc.V2 - v2, Mu = system.Mu };
            if (burns?[k] is { } burn && !Kick(leg, burn, v1, v2))
                return null;
            legs.Add(leg);
            depart = arrive;
        }
        var stops = new List<PlanStop>(n + 1);
        double dv = 0.0, penalty = 0.0;
        foreach (PlanLeg leg in legs)
            dv += leg.Burn?.Dv ?? 0.0;
        for (int k = 0; k <= n; k++)
        {
            PlanEvent e = chain[k].Event;
            PlanBody b = chain[k].Body;
            PlanLeg? into = k > 0 ? legs[k - 1] : null, away = k < n ? legs[k] : null;
            var at = new PlanStop { T = into?.Arrive ?? away!.Depart };
            if (into == null)
                at.Dv = DepartCost(chain[k], away!.Leaving!.Value);
            else if (away != null && e.Then == Outcome.PassOn)
            {
                at.Take(Flyby(b, into.Arriving!.Value, away.Leaving!.Value, e));
                penalty += at.Penalty;
            }
            else
            {
                at.Take(chain[k].Arrive(system, into.Arrive, into.Arriving!.Value, into.To));
                if (away != null)
                {
                    at.ArriveDv = at.Dv;
                    at.DepartAt = away.Depart;
                    (HeldOrbit? orbit, at.DepartDv) = chain[k].Leave(system, into.Arrive, into.Arriving!.Value, away.Leaving!.Value);
                    at.Orbit ??= orbit;
                    at.Dv += at.DepartDv.Value;
                }
                penalty += at.Penalty;
                at.Dv += at.Land?.ShiftDv ?? 0.0;
            }
            // The price of an arrival that goes on to a moon goes as far as the moon.
            if (chain[k].Moon == null)
                penalty += PlanLimits.Burnt(e, chain[k].Tours ? at.ArriveDv ?? at.Dv : at.Dv);
            dv += at.Dv;
            stops.Add(at);
        }
        return (legs, stops, dv, penalty);
    }

    private static (double[] Times, double Cost) Polish(PlanSystem system, List<StarEvent> chain, MissionPlan plan, double start, double[] times, List<bool> held, double dayDv)
    {
        int[] free = Enumerable.Range(0, times.Length).Where(i => !held[i]).ToArray();
        double[] All(double[] x)
        {
            var t = (double[])times.Clone();
            for (int i = 0; i < free.Length; i++)
                t[free[i]] = x[i];
            return t;
        }
        var cost = new StarPlan(system, chain, plan, start, dayDv, held.ToArray(), Array.Empty<double>());
        double Cost(double[] x) => cost.Cost(All(x), null);
        double[] at = free.Select(i => times[i]).ToArray();
        foreach (double step in new[] { 12.0, 3.0, 0.6 })
            at = Minimise(at, Enumerable.Repeat(step, at.Length).ToArray(), Cost, 90 * at.Length, 0.02);
        return (All(at), Cost(at));
    }

    #endregion
}
