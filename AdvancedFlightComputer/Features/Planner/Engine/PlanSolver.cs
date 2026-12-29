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
    /// <param name="quick">Whether there is a plan inside the limits counts, not the cheapest one.</param>
    /// <param name="near">A solution of a plan like this one. Its dates and burns are moved to fit this plan, and stand when the search finds nothing cheaper.</param>
    public static PlanSolution Solve(PlanSystem system, MissionPlan plan, CancellationToken stop = default, PlanRefine? refine = null, PlanNear? near = null, bool quick = false)
    {
        PlanSolution own = ByDates(system, plan, stop, refine, near, quick), s = own.For(plan);
        // The search does not know when an orbit passes over a site, so an arrival without a pass moves a little.
        int last = plan.Last;
        // Other limits that break are not up to these few days.
        if (s.Ok && !s.Holds && s.Broken.All(r => r.Event == last && r.Quantity.Name is "SITE MISS" or "PASS" or "SUN ELEVATION" or "SOLAR TIME") && s.Legs[^1].Centre == null && s.Stops[last].Land is { Mode: LandingMode.Orbit } && plan.Events[last].Hold == null)
        {
            double t = s.Stops[last].T;
            double[] shifts = new[] { -1.0, 1.0, -3.0, 3.0, -7.0, 7.0, -15.0, 15.0, -30.0, 30.0 }.Where(days => !(plan.Events[last].Limits[LimitOn.Time] is { } dates && dates.Off(t + days) > 0.0)).ToArray();
            // The ways past the moons stay as they were found. A few dates at a time, and the nearest that holds counts.
            foreach (double[] few in shifts.Chunk(4))
            {
                var others = new PlanSolution[few.Length];
                try
                {
                    Parallel.For(0, few.Length, i => others[i] = SolveWays(system, own.Plan.With(last, own.Plan.Events[last] with { Hold = t + few[i] }), stop, null, PlanNear.Of(s)));
                }
                catch (AggregateException) when (stop.IsCancellationRequested)
                {
                    stop.ThrowIfCancellationRequested();
                }
                if (others.FirstOrDefault(o => o.Holds) is { } other)
                    return other.For(plan);
            }
        }
        return s;
    }

    /// <summary>The departure is far enough off to look for a sooner one.</summary>
    public static bool MayWait(PlanSolution? s) => s is { Holds: true } && s.Plan.Events[0].Hold == null && s.Stops[0].T - s.Plan.Earliest >= 60.0;

    /// <summary>
    /// The plan again in the first half of its wait for the departure, when leaving sooner costs little more, or null. Its own window ends there, so solving it again gives the same answer.
    /// </summary>
    public static PlanSolution? Earlier(PlanSystem system, PlanSolution s, CancellationToken stop = default, PlanRefine? refine = null)
    {
        const double MostMore = 0.1;
        if (!MayWait(s))
            return null;
        MissionPlan plan = s.Plan with { Window = Math.Round(0.5 * (s.Stops[0].T - s.Plan.Earliest)) };
        PlanSolution sooner = Solve(system, plan, stop);
        if (sooner.Ok && refine != null && Solve(system, plan, stop, refine, PlanNear.Of(sooner)) is var better)
            sooner = Cheaper(sooner, better);
        return sooner.Holds && sooner.Dv < (1.0 + MostMore) * s.Dv ? sooner : null;
    }

    // A moon with a latest arrival leaves open how much of the time goes to the way to its planet. The search about the star does not see the way on, so a few shares are tried.
    private static PlanSolution ByDates(PlanSystem system, MissionPlan plan, CancellationToken stop, PlanRefine? refine, PlanNear? near, bool quick)
    {
        int planet = -1;
        double most = double.PositiveInfinity;
        for (int i = 1, root = -1; i < plan.Events.Count; i++)
        {
            if (Primary(i - 1) != Primary(i))
                root = i;
            if (root > 0 && i > root && plan.Events[root].Hold == null && plan.Events[i].Limits[LimitOn.Time]?.Most is { } late && late < most)
                (planet, most) = (root, late);
        }
        if (planet < 0)
            return SolveWays(system, plan, stop, refine, near);
        PlanEvent at = plan.Events[planet];
        double start = plan.Earliest;
        // When the cheapest plan is early enough by itself, it is the answer.
        MissionPlan open = Free(plan);
        PlanSolution first = SolveWays(system, open, stop, refine, near);
        if (first.Ok && PlanClash.As(system, first, plan) is var early && early.Broken.All(r => r.Quantity.Name != "ARRIVE"))
            return early;
        PlanSolution? whole = null;
        if (quick)
        {
            PlanSolution s = SolveWays(system, plan, stop, null, near);
            // Another share of the time only helps against dates.
            if (s.Holds || s.Ok && s.Broken.All(r => r.Quantity.Name != "ARRIVE"))
                return s;
            whole = s;
        }
        Bound own = at.Limits[LimitOn.Time] ?? default;
        var tries = quick ? new List<MissionPlan>() : new List<MissionPlan> { plan };
        foreach (double days in quick ? new[] { 40.0, 150.0 } : new[] { 15.0, 40.0, 80.0, 150.0, 280.0 })
        {
            double cap = most - days;
            if (cap > start && !(own.Most <= cap) && !(own.Least >= cap))
                tries.Add(plan.With(planet, at with { Limits = at.Limits.With(LimitOn.Time, own with { Most = cap }) }));
        }
        if (tries.Count == 0)
            return whole!;
        var found = new PlanSolution[tries.Count];
        try
        {
            Parallel.For(0, tries.Count, new ParallelOptions { MaxDegreeOfParallelism = 4 }, i =>
            {
                PlanSolution s = SolveWays(system, tries[i], stop, null, near);
                found[i] = s.Ok ? PlanClash.As(system, s, plan) : s;
                tries[i] = s.Plan;
            });
        }
        catch (AggregateException) when (stop.IsCancellationRequested)
        {
            stop.ThrowIfCancellationRequested();
        }
        int best = 0;
        for (int i = 1; i < found.Length; i++)
        {
            if (found[i].Ok && (!found[best].Ok || ReferenceEquals(Cheaper(found[best], found[i]), found[i])))
                best = i;
        }
        if (whole is { Ok: true } && (!found[best].Ok || ReferenceEquals(Cheaper(found[best], whole), whole)))
            return whole;
        if (refine == null || !found[best].Ok)
            return found[best];
        PlanSolution better = SolveWays(system, tries[best], stop, refine, PlanNear.Of(found[best]));
        return better.Ok ? Cheaper(found[best], PlanClash.As(system, better, plan)) : found[best];

        string Primary(int i)
        {
            PlanBody body = system[plan.Events[i].Body];
            return (body.Parent ?? body).Name;
        }

        // Without the latest arrivals at the moons.
        MissionPlan Free(MissionPlan p)
        {
            for (int i = planet + 1; i < p.Events.Count; i++)
            {
                if (system[p.Events[i].Body].IsMoon && p.Events[i].Limits[LimitOn.Time] is { Most: { } } dates)
                    p = p.With(i, p.Events[i] with { Limits = p.Events[i].Limits.With(LimitOn.Time, dates with { Most = null }) });
            }
            return p;
        }
    }

    private static PlanSolution SolveWays(PlanSystem system, MissionPlan plan, CancellationToken stop, PlanRefine? refine, PlanNear? near)
    {
        var open = new List<int>();
        for (int i = 1; i < plan.Events.Count - 1; i++)
        {
            if (plan.Events[i].Moon != MoonPath.Best || !PlanEdit.PicksMoonPath(system, plan, i))
                continue;
            // An orbit the user asked for after a moon is there to stop in.
            if (PlanEdit.WayOut(system, plan, i) && !plan.Events[i].Auto)
            {
                plan = plan.With(i, plan.Events[i] with { Moon = MoonPath.Set });
                continue;
            }
            // The event is only there for the moon, and the craft passes that one: it does not stop at the planet either.
            bool passes = plan.Events[i].Auto && plan.Events[PlanEdit.WayIn(system, plan, i) ? i + 1 : i - 1].Then == Outcome.PassOn;
            plan = plan.With(i, plan.Events[i] with { Moon = !PlanEdit.DirectToMoon(system, plan, i) ? MoonPath.Orbit : passes ? MoonPath.Direct : MoonPath.Best });
            if (plan.Events[i].Moon == MoonPath.Best)
                open.Add(i);
        }
        PlanSolution One(MissionPlan p, PlanRefine? how, PlanNear? from) => Checked(system, SolveOne(system, p, stop, how, from));
        if (open.Count == 0)
        {
            // The search for burns starts from the plan without them, and never gives a dearer one.
            if (refine != null && near == null && One(plan, null, null) is { Ok: true } plain)
                return Cheaper(plain, One(plan, refine, PlanNear.Of(plain)));
            return One(plan, refine, near);
        }
        // Each way to a moon and from it at first, one place at a time, then the search for burns on the cheapest.
        PlanSolution best = One(open.Aggregate(plan, (p, i) => p.With(i, p.Events[i] with { Moon = MoonPath.Orbit })), null, near);
        foreach (int i in open)
            best = Cheaper(best, One(best.Plan.With(i, best.Plan.Events[i] with { Moon = MoonPath.Direct }), null, near));
        if (best.Ok && refine != null)
            best = Cheaper(best, One(best.Plan, refine, PlanNear.Of(best)));
        return best;
    }

    /// <summary>The better of two solutions of a plan: one that holds its limits, and then the cheaper one.</summary>
    public static PlanSolution Cheaper(PlanSolution a, PlanSolution b)
        => a.Ok != b.Ok ? a.Ok ? a : b : a.Holds != b.Holds ? a.Holds ? a : b : b.Ok && Cost(b) < Cost(a) ? b : a;

    private static PlanSolution Checked(PlanSystem system, PlanSolution s)
    {
        s.Broken = PlanCheck.Breaches(system, s);
        return s;
    }

    /// <param name="leaves">When the way out from a moon passes the planet, as the tour before found it. The leg after it then starts at that time.</param>
    private static PlanSolution SolveOne(PlanSystem system, MissionPlan plan, CancellationToken stop, PlanRefine? refine, PlanNear? near, double? leaves = null, int joins = 0)
    {
        IReadOnlyList<PlanEvent> events = plan.Events;
        if (events.Count < 2)
            return PlanSolution.Fail(plan, "NO DESTINATION");
        for (int i = 0; i < events.Count; i++)
            if (!events[i].Modelled)
                return PlanSolution.Fail(plan, $"NOT MODELLED: E{i + 1} WITH THIS MEANS AND END");
        PlanBody BodyOf(int i) => system[events[i].Body];

        // A craft at the moon where the plan starts makes a system of its own. The rest starts from the orbit that ends in.
        PlanBody home = BodyOf(0);
        int inner = 1;
        while (home is { IsMoon: true, Craft: false } && inner < events.Count && (BodyOf(inner).Parent == home || (BodyOf(inner) == home && BodyOf(inner - 1).Parent == home)))
            inner++;
        // So does a craft at the planet where it starts, when the plan leaves that planet right after it.
        int met = 1;
        while (home is { IsMoon: false, Craft: false } && met < events.Count && BodyOf(met) is { Craft: true } craft && craft.Parent == home)
            met++;
        if (met > 1 && met < events.Count && BodyOf(met) != home && BodyOf(met).Parent != home)
            inner = met;
        if (inner > 1 && inner < events.Count)
            return Onward(system, plan, inner, stop, refine, near);

        // Every block is an event about the star with the events about its moons.
        var blocks = new List<List<int>>();
        for (int i = 0; i < events.Count; i++)
        {
            PlanBody body = BodyOf(i);
            if (blocks.Count > 0)
            {
                List<int> last = blocks[^1];
                PlanBody root = Centre(last);
                if (body.Parent == root || (body == root && BodyOf(last[^1]).IsMoon))
                {
                    last.Add(i);
                    continue;
                }
            }
            blocks.Add(new List<int> { i });
        }
        PlanBody Centre(List<int> block) => inner > 1 ? home : BodyOf(block[0]).Parent ?? BodyOf(block[0]);

        // The plan may start at a moon. Every other moon needs an event at its planet first.
        for (int k = 0; k < blocks.Count; k++)
        {
            if (BodyOf(blocks[k][0]).IsMoon && (k > 0 || blocks[k].Count < 2))
                return PlanSolution.Fail(plan, "MOON EVENT HAS NO PARENT ORBIT");
        }

        var stops = new PlanStop[events.Count];
        var legs = new PlanLeg[events.Count - 1];

        // The craft passes a planet on the way to its moon, or from there.
        bool In(List<int> block) => PlanEdit.WayIn(system, plan, block[0]) && events[block[0]].Moon == MoonPath.Direct;
        bool Out(int i) => PlanEdit.WayOut(system, plan, i) && events[i].Moon == MoonPath.Direct;
        List<(int, PlanEvent)> Of(List<int> block) => block.Select(i => (i, events[i])).ToList();
        PlanEvent After(int i) => OrbitAfter(system, events[i]) is var o ? Make(events[i], o.Pe, o.Ap) with { Then = Outcome.Orbit } : null!;

        var found = new List<TourWay>();
        TourWay? Known(List<int> block) => near?.Tour(block.Select(i => events[i].Body));

        void Put(List<int> block, TourResult tour)
        {
            if (tour.Way != null)
                found.Add(tour.Way);
            for (int k = 0; k < tour.Hops.Count; k++)
            {
                Hop hop = tour.Hops[k];
                int from = block[k], to = block[k + 1];
                legs[to - 1] = hop.Leg;
                if (k == 0 && In(block))
                {
                    var there = new PlanStop { T = hop.Leg.Arrive };
                    there.Take(hop.Arrival);
                    stops[from] = new PlanStop { T = hop.Leg.Depart, Direct = true };
                    stops[to] = there;
                    continue;
                }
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
                var next = new PlanStop { T = hop.Leg.Arrive, Direct = Out(to) };
                next.Take(hop.Arrival);
                stops[to] = next;
            }
        }

        double start = plan.Earliest;
        List<StarEvent> chain = blocks.Select(b => StarEvent.Of(system, events[b[0]])).ToList();
        PlanChart? chart = null;
        List<int> first = blocks[0];
        // From the orbit the craft is in. Its plane is a part of the price.
        if (first.Count == 1 && events[first[0]].Parked is { } own)
            chain[0] = chain[0] with { Held = own };
        PlanBody centre = Centre(first);
        TourState Free(double t) => new(t, Free: true, BodyOf(first[0]) != centre ? null : events[first[0]].Parked is { } parked ? parked.From(centre, t) : new HeldOrbit(t, V3.Zero, V3.Zero, events[first[0]].Pe, events[first[0]].Pe), null);
        // A tour that ends on the way out to the star has to know that leg first.
        bool outFirst = first.Count > 1 && Out(first[^1]);
        if (outFirst)
        {
            int from = first.Last(i => events[i].Stops && i != first[^1]);
            start += first.Where(i => i != first[0]).Sum(i => events[i].Stay);
            chain[0] = BodyOf(from).IsMoon ? StarEvent.Of(system, Make(events[first[^1]], events[first[^1]].Pe, events[first[^1]].Ap)) with { MoonOut = new MoonCost(system, events[first[^1]], After(from), true) }
                : StarEvent.Of(system, OrbitAfter(system, events[from]) is var o ? Make(events[from], o.Pe, o.Ap) : null!);
            // The craft leaves the moon up to half a turn of it before or after the leg starts, and that is still inside the dates.
            if (events[first[0]].Hold == null)
            {
                double room = Math.Min(0.6 * BodyOf(first[^2]).Period, 0.2 * plan.Window);
                Bound dates = events[first[0]].Limits[LimitOn.Time] ?? default;
                chain[0] = chain[0] with { Event = chain[0].Event with { Limits = chain[0].Event.Limits.With(LimitOn.Time, new Bound(dates.Least, Math.Min(dates.Most ?? double.PositiveInfinity, plan.Earliest + plan.Window) - room)) } };
            }
            if (events[from].Hold is { } at && from == first[0])
                chain[0] = chain[0] with { Event = chain[0].Event with { Limits = chain[0].Event.Limits.With(LimitOn.Time, new Bound(at, at + BodyOf(first[1]).Period)) } };
            if (leaves is { } passes)
                chain[0] = chain[0] with { Event = chain[0].Event with { Limits = LimitSet.None.With(LimitOn.Time, Bound.At(passes)) } };
        }
        else if (first.Count > 1)
        {
            TourState state = Free(start);
            // Three turns of the slowest moon show every place of it. From a long orbit it is left near the periapsis, which comes once a turn.
            double window = Math.Min(plan.Window, Math.Max(40.0, 3.0 * Math.Max(first.Where(i => BodyOf(i) != centre).Max(i => BodyOf(i).Period), BodyOf(first[0]) == centre && events[first[0]].Parked is { } around ? PeriodOf(centre, around.Pe, around.Ap) : 0.0)));
            // The search starts inside the window, and the closer look after it has to stay there too.
            List<(int, PlanEvent)> tourEvents = Of(first);
            if (!plan.UnderWay && events[first[0]].Limits[LimitOn.Time] == null)
                tourEvents[0] = (first[0], events[first[0]] with { Limits = events[first[0]].Limits.With(LimitOn.Time, new Bound(null, plan.Earliest + plan.Window)) });
            var way = new Tour(system, centre, tourEvents, plan, stop) { Known = Known(first), How = refine };
            TourResult tour = way.Solve(state, window);
            if (tour.Failure.Length > 0)
                return PlanSolution.Fail(plan, tour.Failure);
            stops[first[0]] = new PlanStop { T = tour.Hops[0].Leg.Depart };
            Put(first, tour);
            if (blocks.Count == 1)
                chart = way.Chart(state, tour.Way!, window);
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
                List<int> block = blocks[k];
                if (In(block))
                {
                    bool onOut = Out(block[^1]);
                    int ends = block.Skip(1).FirstOrDefault(i => events[i].Stops && !Out(i));
                    chain[k] = chain[k] with
                    {
                        Way = new Tour(system, BodyOf(root), Of(block), plan, stop) { WayIn = true, WayOut = onOut },
                        Moon = ends > 0 && BodyOf(ends).IsMoon ? new MoonCost(system, events[root], events[ends], true, plan.Aim) : null,
                        Ends = ends > 0 ? events[ends] : null,
                        LastStay = events[block[^1]].Stay,
                        // Nothing but passes: the block is a pass of the planet.
                        Event = ends > 0 ? events[root] with { Limits = events[root].Limits.With(LimitOn.Inc, null).With(LimitOn.Lan, null), Stay = block.Skip(1).Sum(i => events[i].Stay) }
                            : k == blocks.Count - 1 ? events[root] : PlanEdit.Make(BodyOf(root), GoalChoice.Flyby) with { Limits = LimitSet.None.With(LimitOn.Pe, new Bound(PlanLimits.SafeAlt(BodyOf(root)), null)).With(LimitOn.Time, events[root].Limits[LimitOn.Time]) },
                    };
                }
                else if (block.Count > 1 && PlanEdit.PicksOrbit(system, plan, root))
                    chain[k] = chain[k] with { Moon = new MoonCost(system, events[root], events[root + 1], false, plan.Aim) };
            }
            for (int k = 1; k < blocks.Count - 1; k++)
            {
                if (blocks[k].Count < 2)
                    continue;
                int from = blocks[k][^1];
                if (Out(from))
                {
                    from = blocks[k].LastOrDefault(i => events[i].Stops && i != blocks[k][^1] && !(i == blocks[k][0] && In(blocks[k])), -1);
                    if (from < 0)
                        continue;
                    if (BodyOf(from).IsMoon)
                        chain[k] = chain[k] with { MoonOut = new MoonCost(system, events[blocks[k][^1]], After(from), true) };
                }
                if (!BodyOf(from).IsMoon)
                    chain[k] = chain[k] with { Leaves = OrbitAfter(system, events[from]) };
            }
            StarResult star = default!;
            double waited = 0.0;
            var tours = new TourResult?[blocks.Count];
            for (int k = 1; k < blocks.Count; k++)
                chain[k] = chain[k] with { Event = InsideMoons(system, events, blocks[k], chain[k]), Tours = blocks[k].Count > 1 };
            // The wait for the next good transfer can be at a stop, or on a turn about the star before it or after it. Far out a turn takes decades.
            for (int k = 1; k < blocks.Count; k++)
            {
                bool waits = chain[k].Event.Stops && k < blocks.Count - 1 || chain[k - 1].Event.Stops && k > 1;
                if (waits)
                    chain[k] = chain[k] with { Event = MayTurn(chain[k - 1].Body, chain[k].Body, chain[k].Event) };
            }
            // The stays settle first, because each refinement takes long.
            PlanRefine? now = null;
            for (int it = 0; ; it++)
            {
                star = SolveStar(system, chain, plan, start, now, near, stop);
                if (star.Failure.Length > 0)
                    return PlanSolution.Fail(plan, star.Failure);
                bool again = false;
                // A tour before the planets starts as early as it can. With a longest stay it has to start later.
                if (first.Count > 1 && !outFirst && events[first[^1]].Limits[LimitOn.Stay]?.Most is { } longest && star.Stops[0].T - (start - events[first[^1]].Stay) - longest is var over && over > 0.01
                    && events[first[0]].Limits[LimitOn.Time] == null && plan.Window > over + 1.0)
                    waited = over;
                for (int k = 1; k < blocks.Count; k++)
                {
                    List<int> block = blocks[k];
                    if (block.Count < 2)
                        continue;
                    PlanStop at = star.Stops[k];
                    if (chain[k].Way != null)
                    {
                        tours[k] = star.Tours[k];
                        if (k < blocks.Count - 1 && !Out(block[^1]) && tours[k]!.End.T + events[block[^1]].Stay is var over2 && over2 > star.Legs[k].Depart + 0.01)
                        {
                            again = true;
                            chain[k] = chain[k] with { Event = chain[k].Event with { Stay = over2 - at.T + 3.0 } };
                        }
                        continue;
                    }
                    TourEntry? entry = null;
                    if (chain[k].Moon is { } moon)
                    {
                        V3 arriving = star.Legs[k - 1].Arriving!.Value;
                        (double least, double most) = moon.Apoapses();
                        entry = new TourEntry((ap, roll) => moon.Captured(ap, roll, arriving, at.T), least, most, moon.Roll(arriving), moon.Starts(arriving, at.T).ToArray());
                    }
                    HeldOrbit orbit = OrbitOfArrival(system, events[block[0]], star.Legs[k - 1].Arriving!.Value, at.T + (at.BrakeDays ?? 0.0));
                    PlanLeg? away = k < blocks.Count - 1 ? star.Legs[k] : null;
                    bool goes = Out(block[^1]);
                    TourResult tour = new Tour(system, BodyOf(block[0]), Of(block), plan, stop, entry) { Leaving = goes ? null : away?.Leaving, WayOut = goes, Known = Known(block), How = now }
                        .Solve(new TourState(orbit.T, false, orbit, null), 0.0, goes ? new TourExit(away!.Leaving!.Value, away.Depart, away.Days) : null);
                    if (tour.Failure.Length > 0)
                        return PlanSolution.Fail(plan, tour.Failure);
                    tours[k] = tour;
                    // The dates after it depend on the orbit it ends in.
                    if (k < blocks.Count - 1 && HeldAfter(tour) is { } held)
                    {
                        again |= it < 2 && Math.Abs(PlanLeave.Burn(chain[k].Body, held.ToPeriapsis, held.Normal, chain[k].Body.Radius + held.Pe, chain[k].Body.Radius + held.Ap, star.Legs[k].Leaving!.Value) - (at.DepartDv ?? 0.0)) > 2.0;
                        chain[k] = chain[k] with { Held = held };
                    }
                    // On the way out the craft has to be at the last moon near the date of the leg.
                    double ready = goes ? tour.Hops[^1].Leg.Depart - 0.7 * BodyOf(block[^2]).Period : tour.End.T + events[block[^1]].Stay;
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
                if (chain[k].Way != null)
                {
                    Put(block, tours[k]!);
                    if (k < blocks.Count - 1 && !Out(block[^1]))
                    {
                        PlanStop end = stops[block[^1]];
                        end.DepartAt = star.Legs[k].Depart;
                        end.DepartDv = at.DepartDv ?? 0.0;
                        end.ArriveDv ??= end.Dv;
                        end.Dv += end.DepartDv.Value;
                    }
                    continue;
                }
                if (k == 0 && outFirst)
                {
                    PlanLeg away = star.Legs[0];
                    double early = Math.Max(plan.Earliest, away.Depart - block.Sum(i => events[i].Stay) - 3.0 * BodyOf(block[^2]).Period - 10.0);
                    if (events[block[0]].Hold is { } held)
                        early = Math.Min(early, held);
                    TourResult tour = new Tour(system, centre, Of(block), plan, stop) { WayOut = true, Known = Known(block), How = refine }.Solve(Free(early), away.Depart - early, new TourExit(away.Leaving!.Value, away.Depart, away.Days));
                    if (tour.Failure.Length > 0)
                        return PlanSolution.Fail(plan, tour.Failure);
                    // The leg about the star has to start when the craft passes the planet, so it is solved again from that time.
                    if (joins < 4 && tour.Hops[^1].PassesAt is var passed && Math.Abs(passed - away.Depart) > 0.02
                        && SolveOne(system, plan, stop, refine, near, passed, joins + 1) is { Ok: true } joined)
                        return joined;
                    stops[block[0]] = new PlanStop { T = tour.Hops[0].Leg.Depart };
                    Put(block, tour);
                    continue;
                }
                // The search about the star had an estimate that went as far as the moon.
                if (chain[k].Moon != null)
                {
                    TourResult tour = tours[k]!;
                    HeldOrbit picked = tour.Start.Orbit!.Value;
                    double speed = star.Legs[k - 1].Arriving!.Value.Length;
                    at.Orbit = picked;
                    at.Dv = chain[k].Moon!.Capture(speed, picked.Ap);
                    if (at.ArriveDv != null)
                        at.ArriveDv = at.Dv;
                    if (Aerocapture.Of(chain[k].Body, events[block[0]] with { Ap = picked.Ap }, speed) is { } air)
                    {
                        // The lift from the height of the pass, and not from the middle of the air.
                        at.Dv += air.TrimDv;
                        if (at.ArriveDv != null)
                            at.ArriveDv = at.Dv;
                        (at.AirAp, at.CaptureDv, at.RaiseDv, at.BrakeDays, at.WindowKm) = (picked.Ap, 0.0, at.Dv, tour.Start.T - at.T, air.WindowKm);
                        at.Penalty += air.Penalty - chain[k].Moon!.Window(speed);
                    }
                    else
                        at.NoAir = events[block[0]].Means == Means.Air;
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
                    if (Out(block[^1]))
                        continue;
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
            // The grid knows the first moon of a planet only. The ways between moons after it hardly change with its dates.
            double beyond = 0.0;
            foreach (int i in blocks.SelectMany(b => b.Skip(1)).Where(i => PlanEdit.Place(system, events[i].Body).IsMoon && PlanEdit.Place(system, events[i - 1].Body).IsMoon))
                beyond += (stops[i - 1].DepartDv ?? 0.0) + (legs[i - 1].Burn?.Dv ?? 0.0) + (stops[i].ArriveDv ?? stops[i].Dv) + stops[i].Penalty;
            chart = chart?.Plus(beyond);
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
            stops[i].FromStar = (BodyOf(i).Parent ?? BodyOf(i)).FromStar(stops[i].T);
        }
        foreach (PlanLeg leg in legs)
        {
            leg.Mu = leg.Centre?.Mu ?? system.Mu;
            dv += leg.Burn?.Dv ?? 0.0;
        }
        return new PlanSolution { Plan = plan, Legs = legs, Stops = stops, Dv = dv, Penalty = penalty, Chart = chart, Tours = found };
    }

    // The events at the moon where the plan starts, and then the rest from the orbit they end in.
    private static PlanSolution Onward(PlanSystem system, MissionPlan plan, int inner, CancellationToken stop, PlanRefine? refine, PlanNear? near)
    {
        PlanSolution a = SolveOne(system, plan with { Events = plan.Events.Take(inner).ToArray() }, stop, refine, near);
        if (!a.Ok)
            return PlanSolution.Fail(plan, a.Failure);
        PlanEvent end = plan.Events[inner - 1], start = plan.Events[0];
        PlanStop last = a.Stops[^1];
        PlanBody at = system[end.Body];
        double early = last.T + (last.BrakeDays ?? 0.0) + end.Stay, height = at.Craft ? at.Orbit.SemiMajor - at.Parent!.Radius : OrbitAfter(system, end).Pe;
        PlanEvent leaves = start with
        {
            Pe = height, Ap = height, Hold = null, Limits = LimitSet.None, FromSite = false,
            // Beside a craft the plane is that of the craft.
            Parked = at.Craft ? new HeldOrbit(early, PlanMath.Basis(at.Orbit.Normal).U, at.Orbit.Normal, height, height) : null,
        };
        PlanSolution b = SolveOne(system, plan with { Events = plan.Events.Skip(inner).Prepend(leaves).ToArray(), Earliest = early, Window = Math.Max(1.0, plan.Window - (early - plan.Earliest)) }, stop, refine, near);
        if (!b.Ok)
            return PlanSolution.Fail(plan, b.Failure);
        PlanStop from = b.Stops[0];
        last.ArriveDv ??= last.Dv;
        last.DepartAt = from.T;
        last.DepartDv = from.Dv;
        last.Dv += from.Dv;
        last.Penalty += from.Penalty;
        return new PlanSolution { Plan = plan, Legs = a.Legs.Concat(b.Legs).ToArray(), Stops = a.Stops.Concat(b.Stops.Skip(1)).ToArray(), Dv = a.Dv + b.Dv, Penalty = a.Penalty + b.Penalty, Chart = a.Chart?.Plus(b.Dv + b.Penalty), Tours = a.Tours.Concat(b.Tours).ToArray() };
    }

    /// <summary>What the solver holds two solutions of a plan against each other by, m/s.</summary>
    public static double Cost(PlanSolution s) => s.Dv + s.Penalty + (s.Plan.Aim == PlanAim.LeastTime ? DayDv * (s.Stops[^1].T - s.Stops[0].T) : 0.0);

    // The dates at the moons as dates at their planet: a moon asked for early needs an early planet. How long the way between them takes shows later.
    private static PlanEvent InsideMoons(PlanSystem system, IReadOnlyList<PlanEvent> events, List<int> block, StarEvent root)
    {
        PlanEvent e = root.Event;
        if (e.Hold != null || block.Count < 2)
            return e;
        bool direct = root.Way != null;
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
            FlybyCost turn = flyby ? Flyby(moon, legs[i - 2].Arriving!.Value, leaving, before) : default;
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
        /// <summary>The way on to a moon, which the cost of the arrival takes in as an estimate.</summary>
        public MoonCost? Moon { get; init; }
        /// <summary>The way past a moon straight from the arrival, or null. The estimate of the arrival stands for it until <see cref="Join"/> finds the real one.</summary>
        public Tour? Way { get; init; }
        /// <summary>The first event after the pass of a moon, whose price stands for the arrival.</summary>
        public PlanEvent? Ends { get; init; }
        /// <summary>The way out from a moon, as an arrival there flown backwards.</summary>
        public MoonCost? MoonOut { get; init; }
        /// <summary>Days in all stops of the block.</summary>
        public double LastStay { get; init; }

        /// <summary>What leaving costs without the direction of the orbit.</summary>
        public double LeaveBySpeed(V3 leave) => MoonOut?.Of(leave) ?? BurnFromOrbit(Body, leave.Length, Leaves.Pe, Leaves.Ap);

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
                return (null, LeaveBySpeed(leave));
            (HeldOrbit orbit, double dv) = PlanLeave.After(system, Event, arrive, leave, t + Brakes);
            return (orbit.HasPlane ? orbit : null, dv);
        }

        private readonly double _brakes = Event.Dips ? Braking(Body, Event).Days : 0.0;
        /// <summary>Days of drag passes after the arrival, before the stay counts. With an orbit that the tour picks they are a part of the tour.</summary>
        public double Brakes => Moon == null ? _brakes : 0.0;

        public ArrivalCost Arrive(PlanSystem system, double t, V3 arrive, V3 fromStar)
        {
            ArrivalCost cost = ArriveFree(system, t, arrive, fromStar);
            if (Moon != null)
                cost.Penalty += Outside(Body, Event, arrive);
            return cost;
        }

        private ArrivalCost ArriveFree(PlanSystem system, double t, V3 arrive, V3 fromStar)
            => Moon != null ? new ArrivalCost { Dv = Moon.Of(arrive), Penalty = Moon.Window(arrive.Length) } : Way == null ? PlanCosts.Arrive(system, Event, t, arrive, fromStar)
                : Ends != null ? PlanCosts.Arrive(system, Ends, t, arrive, fromStar) : default;

        public static StarEvent Of(PlanSystem system, PlanEvent e) => new(e, system[e.Body], OrbitAfter(system, e));
    }

    private sealed record StarResult(string Failure, List<PlanLeg> Legs, List<PlanStop> Stops, PlanChart? Chart)
    {
        /// <summary>The ways past moons, by event about the star.</summary>
        public TourResult?[] Tours { get; init; } = Array.Empty<TourResult?>();
    }

    private sealed class Grid
    {
        public required double[] Depart, Arrive;
        public double Least, Most;
        public V3[] From = Array.Empty<V3>(), To = Array.Empty<V3>();
        public double[] Cost = Array.Empty<double>();
        public int[] Next = Array.Empty<int>();
        public V3[] Leaving = Array.Empty<V3>(), Arriving = Array.Empty<V3>();
        public bool[] Flies = Array.Empty<bool>();
        /// <summary>The cheapest way on from the stop this leg ends at, for each departure there, with its column.</summary>
        public (double Cost, int Column)[]? Leave;
    }

    // The planets from Jupiter on, km.
    private const double Outer = 4.0 * Au;

    /// <summary>An event with a turn about the star allowed on the way to it, next to a stop.</summary>
    internal static PlanEvent MayTurn(PlanBody from, PlanBody to, PlanEvent e) => e.MostTurns == null && Math.Max(from.Orbit.SemiMajor, to.Orbit.SemiMajor) < Outer ? e with { MostTurns = 1 } : e;

    private static (double Least, double Most) FlightDays(PlanSystem system, PlanBody a, PlanBody b)
    {
        if (a == b)
            return (0.35 * a.Period, 1.9 * a.Period);
        double h = Hohmann(system.Mu, a.Orbit.SemiMajor, b.Orbit.SemiMajor);
        // Flights without a full turn stay cheap for longer than one would think, and a short departure window may leave only those.
        return (0.3 * h, 3.5 * h);
    }

    /// <summary>The transfer about the star with the lowest speeds at its ends, among those with up to so many turns on the way.</summary>
    private static (V3 V1, V3 V2, int Turns)? Transfer(PlanSystem system, (V3 R, V3 V) from, (V3 R, V3 V) to, double days, int turns)
    {
        (V3 V1, V3 V2, int Turns)? best = Lambert(from.R, to.R, days, system.Mu) is { } plain ? (plain.V1, plain.V2, 0) : null;
        if (turns == 0)
            return best;
        double Speeds((V3 V1, V3 V2) arc) => (arc.V1 - from.V).Length + (arc.V2 - to.V).Length;
        for (int n = Math.Min(turns, MostTurns(from.R, to.R, days, system.Mu)); n > 0; n--)
        {
            for (int side = -1; side <= 1; side += 2)
            {
                if (Lambert(from.R, to.R, days, system.Mu, null, side * n) is { } arc && (best is not { } b || Speeds(arc) < Speeds((b.V1, b.V2))))
                    best = (arc.V1, arc.V2, side * n);
            }
        }
        return best;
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
            longest += PlanTour.Turns(e, true) * 2.0 * Hohmann(system.Mu, chain[k].Body.Orbit.SemiMajor, chain[k + 1].Body.Orbit.SemiMajor);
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
            int turns = PlanTour.Turns(chain[k + 1].Event, true);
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
                    if (days < g.Least || days > g.Most || Transfer(system, p[i], q[j], days, turns) is not { } arc)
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
                        double x = next.Cost[c] + there.LeaveBySpeed(next.Leaving[c]);
                        if (x < leave[i].Cost)
                            leave[i] = (x, l);
                    }
                }
            }
            g.Leave = leave;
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
                    bool limited = PlanAir.Passes(b, e) || PlanLimits.HasPlane(e) || e.Limits[LimitOn.Pe]?.Most != null;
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
                // Without a way on the cell stays closed, whatever a day is worth.
                if (x >= NoWay)
                    continue;
                if (k == 0)
                    x += DepartCost(chain[0], g.Leaving[c]) - dayDv * g.Depart[i];
                g.Cost[c] = x;
                g.Next[c] = pick;
            }
        }

        Grid head = grids[0];
        int width = head.Arrive.Length;
        var best = new List<(double Cost, int[] Way)>();
        for (int i = 0; i < head.Depart.Length; i++)
        {
            // A short flight and a long one are different ways to go, so every dip over the arrivals counts.
            for (int j = 0; j < width; j++)
            {
                double At(int k) => k >= 0 && k < width ? head.Cost[i * width + k] : NoWay;
                if (At(j) < NoWay && At(j) <= At(j - 1) && At(j) < At(j + 1))
                    best.Add((At(j), WayOf(0, i * width + j)));
            }
        }
        if (best.Count == 0)
            return new StarResult("NO TRANSFER INSIDE DATE LIMITS", new(), new(), null);
        // The cells of the cheapest way through the grids from a cell of one leg on.
        int[] WayOf(int k, int c)
        {
            var way = new int[n - k];
            for (int l = k; l < n; c = grids[l++].Next[c])
                way[l - k] = c;
            return way;
        }
        // Dates of the cells of a way through the grids.
        double[] DatesOf(int[] way)
        {
            var times = new List<double>();
            for (int k = 0; k < n; k++)
            {
                Grid g = grids[k];
                int m = g.Arrive.Length;
                if (k == 0 || chain[k].Event.Stops)
                    times.Add(g.Depart[way[k] / m]);
                times.Add(g.Arrive[way[k] % m]);
            }
            return times.ToArray();
        }
        // The same way as far as each stop, with every other good time to leave it.
        IEnumerable<int[]> Waits(int[] way)
        {
            for (int k = 0; k < n - 1; k++)
            {
                if (grids[k].Leave is not { } leave)
                    continue;
                Grid next = grids[k + 1];
                double from = grids[k].Arrive[way[k] % grids[k].Arrive.Length] + chain[k + 1].Brakes, most = chain[k + 1].Event.Limits[LimitOn.Stay]?.Most ?? double.PositiveInfinity;
                double At(int d) => d >= 0 && d < leave.Length && next.Depart[d] >= from + chain[k + 1].Event.Stay && next.Depart[d] <= from + most ? leave[d].Cost : NoWay;
                for (int d = 0; d < leave.Length; d++)
                {
                    if (At(d) < NoWay && At(d) <= At(d - 1) && At(d) < At(d + 1))
                        yield return way.Take(k + 1).Concat(WayOf(k + 1, d * next.Arrive.Length + leave[d].Column)).ToArray();
                }
            }
        }
        // The grid leaves a stop by speed alone. What the plane and the long axis of the orbit there add shows for a whole way, so the choice is made again among the good ones.
        bool stopover = chain.Skip(1).Take(n - 1).Any(c => c.Event.Stops);
        if (stopover)
        {
            const double Near = 2000.0;
            const int Looks = 4000, Ways = 100;
            double floor = best.Min(r => r.Cost);
            int[] cells = Enumerable.Range(0, head.Cost.Length).Where(c => head.Cost[c] < floor + Near).ToArray();
            int step = Math.Max(1, cells.Length / Looks);
            best = best.Select(r => r.Way).Concat(cells.Where((_, i) => i % step == 0).Select(c => WayOf(0, c))).Concat(best.OrderBy(r => r.Cost).Take(Ways).SelectMany(r => Waits(r.Way)))
                .Select(w => (Way: w, Real: Evaluate(system, chain, DatesOf(w))))
                .Where(x => x.Real != null).Select(x => (x.Real!.Value.Dv + x.Real.Value.Penalty + dayDv * (x.Real.Value.Stops[^1].T - x.Real.Value.Stops[0].T), x.Way)).ToList();
            stop.ThrowIfCancellationRequested();
            if (best.Count == 0)
                return new StarResult("NO TRANSFER INSIDE DATE LIMITS", new(), new(), null);
        }
        bool Differs(int[] a, int[] b, bool rows)
        {
            for (int k = 0; k < n; k++)
            {
                Grid g = grids[k];
                int m = g.Arrive.Length;
                double Days(int c) => g.Arrive[c % m] - g.Depart[c / m];
                if (rows && k == 0 && Math.Abs(a[k] / m - b[k] / m) > 3 || Math.Abs(Math.Log(Days(a[k]) / Days(b[k]))) > 0.25)
                    return true;
            }
            return false;
        }
        // A flight that takes another time comes before the same flight on another day: in a short window the days next to the best one would take every place.
        var seeds = new List<(double Cost, int[] Way)>();
        int places = stopover ? 12 : 7;
        foreach (bool days in new[] { false, true })
        {
            foreach (var row in best.OrderBy(r => r.Cost))
            {
                if (seeds.Count >= places)
                    break;
                if (seeds.All(s => Differs(s.Way, row.Way, days)))
                    seeds.Add(row);
            }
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
            found.Add(Polish(system, chain, plan, start, DatesOf(seed.Way), held, dayDv));
        }
        found = found.OrderBy(f => f.Cost).ToList();
        var all = new StarPlan(system, chain, plan, start, dayDv, held.ToArray(), grids.Select(g => g.Most).ToArray());
        (double[] Times, PlanSeed?[] Burns, double Cost)? known = Approach(all, near, stop);
        (double[] Times, PlanSeed?[] Burns) answer = refine != null ? Refine(all, found, known, refine, stop)
            : known is { } k0 && k0.Cost < found[0].Cost ? (k0.Times, k0.Burns) : (found[0].Times, new PlanSeed?[n]);
        double[]?[]? ways = null;
        if (chain.Any(c => c.Way != null))
        {
            // What the pass of a moon asks for shows only here, so good dates that differ get their try too, when there is time for it.
            var met = found.Take(refine != null ? 3 : 0).Select(f => (f.Times, Burns: new PlanSeed?[n])).Prepend(answer).Select(x => Join(all, x.Times, x.Burns, stop)).Where(j => j != null).Select(j => j!.Value).ToList();
            if (met.Count == 0)
                return new StarResult("NO WAY PAST THE MOON", new(), new(), null);
            (answer.Times, answer.Burns, ways) = met.MinBy(j => all.Cost(j.Times, j.Burns, j.Ways));
        }
        if (Evaluate(system, chain, answer.Times, answer.Burns, ways) is not { } result)
            return new StarResult("NO CONVERGENCE", new(), new(), null);
        var chart = new PlanChart(head.Depart[0], head.Depart[^1], head.Arrive[0], head.Arrive[^1], head.Depart.Length, width, head.Cost.Select(x => (float)x).ToArray());
        return new StarResult("", result.Legs, result.Stops, chart) { Tours = result.Tours };
    }

    private static double DepartCost(StarEvent e, V3 leaving) => e.Held is { } ? e.Leave(null!, 0.0, V3.Zero, leaving).Dv : e.MoonOut != null ? e.LeaveBySpeed(leaving) : BurnFromOrbit(e.Body, leaving.Length, e.Event.Pe, e.Event.Ap);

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

    private static (List<PlanLeg> Legs, List<PlanStop> Stops, double Dv, double Penalty, TourResult?[] Tours)? Evaluate(PlanSystem system, List<StarEvent> chain, double[] times, PlanSeed?[]? burns = null, double[]?[]? ways = null)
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
            int most = PlanTour.Turns(chain[k + 1].Event, true);
            if (Transfer(system, (r1, v1), (r2, v2), arrive - depart, most) is not { } arc)
                return null;
            var leg = new PlanLeg { Turns = arc.Turns, Depart = depart, Arrive = arrive, From = r1, To = r2, Velocity = arc.V1, Leaving = arc.V1 - v1, Arriving = arc.V2 - v2, Mu = system.Mu };
            if (burns?[k] is { } burn && !Kick(leg, burn, v1, v2, chain[k].Body, chain[k + 1].Body))
                return null;
            // A kick is no way around the limit on turns: it would leave a burn of nothing on the way.
            if (leg.Burn != null && chain[k].Body != chain[k + 1].Body && leg.Sweep().AngleDeg > 360.0 * (most + 1))
                return null;
            legs.Add(leg);
            depart = arrive;
        }
        var stops = new List<PlanStop>(n + 1);
        double dv = 0.0, penalty = 0.0;
        TourResult?[] tours = ways == null ? Array.Empty<TourResult?>() : new TourResult?[n + 1];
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
            else if (ways?[k] is { } g && chain[k].Way is { } way)
            {
                if (way.Run(new TourState(into.Arrive, false, null, null, into.Arriving), g, ExitOf(way, away)) is not { } run)
                    return null;
                tours[k] = new TourResult("", run.Hops, run.End);
                foreach (Hop hop in run.Hops)
                {
                    at.Dv += hop.LeaveDv + hop.Arrival.Dv;
                    penalty += hop.Arrival.Penalty;
                }
                if (away != null && !way.WayOut)
                {
                    at.ArriveDv = at.Dv;
                    at.DepartAt = away.Depart;
                    at.DepartDv = run.End.Orbit is { HasPlane: true } o ? PlanLeave.Burn(b, o.ToPeriapsis, o.Normal, b.Radius + o.Pe, b.Radius + o.Ap, away.Leaving!.Value) : chain[k].LeaveBySpeed(away.Leaving!.Value);
                    at.Dv += at.DepartDv.Value;
                    penalty += PlanTour.LateDv * Math.Max(0.0, run.End.T + chain[k].LastStay - away.Depart);
                }
            }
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
            if (chain[k].Moon == null && chain[k].Way == null)
                penalty += PlanLimits.Burnt(e, chain[k].Tours ? at.ArriveDv ?? at.Dv : at.Dv);
            dv += at.Dv;
            stops.Add(at);
        }
        return (legs, stops, dv, penalty, tours);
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
