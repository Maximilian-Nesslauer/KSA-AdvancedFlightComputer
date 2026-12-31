using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>
/// What is left of a plan in flight after an edit, as a plan of its own from where the craft is. In orbit at a stop it starts from that orbit. On the way it starts from the coast the craft is on, which is a body
/// about the same centre like any other, and the date at the next stop holds. What is behind the craft stays as it was flown.
/// </summary>
public sealed class PlanRest
{
    // The second is how far a coast may be off the one to its target before another arrival is looked for, km/s.
    private const double Minute = 1.0 / 1440.0, Astray = 0.02;

    /// <summary>The bodies, with the craft on its coast.</summary>
    public required PlanSystem System { get; init; }
    /// <summary>The events left, after the craft as the start.</summary>
    public required MissionPlan Plan { get; init; }
    /// <summary>The whole plan. The events behind the craft are the flown ones, whatever the edit made of them.</summary>
    public required MissionPlan Whole { get; init; }
    /// <summary>The index in the whole plan of the next stop.</summary>
    public required int First { get; init; }
    /// <summary>When the craft is at the next stop, on the way there.</summary>
    public double Arrive { get; private init; }
    /// <summary>The craft holds an orbit at the stop before.</summary>
    public required bool InOrbit { get; init; }
    private PlanFlight Held { get; init; } = null!;
    /// <summary>The bodies of the whole plan.</summary>
    public required PlanSystem Bodies { get; init; }
    private double Now { get; init; }

    /// <summary>How far the indexes of the events of <see cref="Plan"/> are behind those of the whole.</summary>
    public int Shift => First - 1;

    /// <summary>The craft has left the place where its plan starts.</summary>
    public static bool Departed(PlanSystem system, PlanFlight held, in CraftState now)
    {
        if (held.Legs.Count == 0 || held.At(system, now).Leg > 0)
            return true;
        FlownLeg leg = held.Legs[0];
        if (leg.From == held.Craft)
            return now.T > leg.Depart || now.Centre != leg.Centre;
        // On the way to a moon it is still on a closed orbit about the planet. Long before the departure an orbit that passes the moon is chance.
        return now.Centre != held.Stops[0].Body || !(PlanNext.Shape(now.R, now.V, Mu(system, now.Centre)).E < 1.0) || (now.T > leg.Depart - 0.1 * (leg.Arrive - leg.Depart) && PlanNext.Meets(system, leg, now));
    }

    /// <summary>The craft holds the orbit of the stop that its leg leads to.</summary>
    public static bool Arrived(PlanSystem system, PlanFlight held, in CraftState now)
    {
        FlownLeg leg = held.Legs[held.Leg];
        FlownStop at = held.Stops[held.Leg + 1];
        if (system.Find(at.Body) is not { } b)
            return false;
        if (b.Craft)
            return PlanNext.Beside(b, now);
        if (at.Then != Outcome.Orbit || now.Centre != b.Name)
            return false;
        (double pe, double e, _) = PlanNext.Shape(now.R, now.V, b.Mu);
        // Back from a moon it comes in on a closed orbit.
        return e < 1.0 && pe * (1.0 + e) / (1.0 - e) is var ap && ap < b.Sphere && (leg.Centre != b.Name || ap < 1.1 * Math.Max(at.Ap, at.AirAp) + 100.0);
    }

    /// <summary>
    /// An edited plan with the events behind the craft as they were flown, and the first of them that the edit had changed, or -1. A plan with another sequence there stays as it is.
    /// </summary>
    public static (MissionPlan Plan, int Changed) Keep(PlanSystem system, PlanFlight held, MissionPlan edited, in CraftState now)
    {
        held = held.At(system, now);
        bool there = Arrived(system, held, now);
        int first = held.Leg + (there ? 2 : 1), changed = -1;
        if (held.Plan is not { } flown || edited.Events.Count < first || Enumerable.Range(0, first).Any(i => edited.Events[i].Body != flown.Events[i].Body || edited.Events[i].Craft != flown.Events[i].Craft))
            return (edited, -1);
        PlanEvent[] events = edited.Events.ToArray();
        for (int i = 0; i < first; i++)
        {
            // How long the craft stays where it is now is still open.
            PlanEvent was = there && i == first - 1 ? flown.Events[i] with { Limits = flown.Events[i].Limits.With(LimitOn.Stay, events[i].Limits[LimitOn.Stay]) } : flown.Events[i];
            if (events[i] != was && changed < 0)
                changed = i;
            events[i] = was;
        }
        return (changed < 0 ? edited : edited.With(events), changed);
    }

    /// <summary>The rest of an edited plan of this flight, or null with the reason.</summary>
    public static PlanRest? Of(PlanSystem system, PlanFlight held, MissionPlan edited, CraftState now, out string why)
    {
        why = "";
        held = held.At(system, now);
        PlanSystem seen = held.Seen(system);
        if (held.Plan is not { } flown || held.Solved?.In(seen, flown) is not { } was)
        {
            why = held.Plan == null ? "EVENTS OF THE FLOWN PLAN ARE NOT IN THIS SAVE. USE PLAN FROM CRAFT." : "FLOWN PLAN CANNOT BE READ. USE PLAN FROM CRAFT.";
            return null;
        }
        bool there = Arrived(system, held, now);
        int first = held.Leg + (there ? 2 : 1);
        CraftState on = now;
        if (!there && Coming(system, held, ref on, ref first) is { Length: > 0 } no)
        {
            why = no;
            return null;
        }
        // Another kind of event in the past is no edit of this flight.
        if (edited.Events.Count < first || Enumerable.Range(0, first).Any(i => edited.Events[i].Body != flown.Events[i].Body || edited.Events[i].Craft != flown.Events[i].Craft))
        {
            why = "EVENTS BEHIND THE CRAFT ARE CHANGED. USE PLAN FROM CRAFT.";
            return null;
        }
        PlanEvent[] whole = Keep(system, held, edited, now).Plan.Events.ToArray();
        // The leg out of a sphere can be behind the leg that the flight counts.
        for (int i = 0; i < first; i++)
            whole[i] = there && i == first - 1 ? whole[i] : flown.Events[i];
        if (whole.Length == first)
        {
            why = "NO EVENT LEFT TO FLY.";
            return null;
        }
        if (there)
        {
            PlanEvent start = FromOrbit(system, held.Stops[first - 1], whole[first - 1], now, Math.Min(held.Stops[first - 1].T, now.T) + (was.Stops[first - 1].BrakeDays ?? 0.0));
            if (start.Limits[LimitOn.Time] is { Most: { } latest } && latest < now.T)
            {
                why = "STAY AT " + whole[first - 1].Body.ToUpperInvariant() + " IS OVER.";
                return null;
            }
            // The stop is the start of the rest, and the way on from it may still take a turn about the star, as in the whole plan.
            PlanEvent[] ahead = whole.Skip(first).Prepend(start).ToArray();
            static PlanBody Planet(PlanBody b) => b.Parent is { } parent ? Planet(parent) : b;
            PlanBody leaves = Planet(system[start.Body]);
            int away = Array.FindIndex(ahead, e => Planet(system[e.Body]) != leaves);
            if (away > 0)
                ahead[away] = PlanSolver.MayTurn(leaves, Planet(system[ahead[away].Body]), ahead[away]);
            return new PlanRest { System = system, Plan = edited.With(ahead) with { Earliest = now.T, UnderWay = true }, Whole = edited.With(whole), First = first, InOrbit = true, Held = held, Bodies = seen, Now = now.T };
        }

        FlownLeg leg = held.Legs[first - 1];
        PlanEvent next = whole[first];
        double arrive = held.Stops[first].T;
        // A craft or a rock about the same body starts with the same arrival.
        if (next.Body != flown.Events[first].Body)
        {
            why = "NEXT STOP IS NOT " + NameOf(flown.Events[first]) + " ANY MORE. USE PLAN FROM CRAFT.";
            return null;
        }
        if (next.Limits[LimitOn.Time]?.Off(arrive) > Minute)
        {
            why = "ARRIVAL AT " + NameOf(next) + " IS SET BY THE COAST. USE PLAN FROM CRAFT.";
            return null;
        }
        PlanBody? centre = system.Find(leg.Centre);
        double mu = centre?.Mu ?? system.Mu;
        PlanBody point = PlanBody.Point(held.Craft, centre, PlanEllipse.Of(on.R, on.V, on.T, mu)), target = system[next.Body];
        // The coast is the same conic all the way, so the start can lie back on it. From further off the search, which aims at the middle of a body, hardly sees where the pass is. Half a turn has no plane.
        double turn = Math.Min(point.Period, 2.0 * Math.Max(leg.Arrive - leg.Depart, Minute));
        // How far the coast is from one that is at the target at a time, km/s, where it is best joined, and the speed at the target.
        (double Leave, double Off, double Fast) Joined(double at)
        {
            (double Leave, double Off, double Fast) best = (0.0, double.PositiveInfinity, 0.0);
            foreach (double share in new[] { 0.1, 0.2, 0.3, 0.4 })
            {
                double t = at - share * turn;
                (V3 r, V3 v) = point.Orbit.At(t);
                if (Lambert(r, target.Orbit.At(at).R, at - t, mu, point.Orbit.Normal) is { } arc && (arc.V1 - v).Length is var off && off < best.Off)
                    best = (t, off, (arc.V2 - target.Orbit.At(at).V).Length);
            }
            return best;
        }
        (double leave, double least, double fast) = target == centre ? default : Joined(arrive);
        // Among moons the last burn can have moved the arrival, and the coast says to when.
        if (centre != null && least > Astray)
        {
            double step = 0.01 * Math.Min(turn, target.Period), middle = arrive;
            for (int round = 0; round < 4; round++, step *= 0.1)
            {
                foreach (double at in Enumerable.Range(-12, 25).Select(i => middle + i * step).ToArray())
                {
                    if (at > on.T && next.Limits[LimitOn.Time]?.Off(at) is not > Minute && Joined(at) is var found && found.Off + found.Fast < least + fast)
                        (arrive, leave, least, fast) = (at, found.Leave, found.Off, found.Fast);
                }
                middle = arrive;
            }
        }
        if (target == centre)
            leave = Math.Max(leg.Depart, arrive - 0.4 * turn);
        else if (!double.IsFinite(least))
        {
            why = "NO COAST TO " + NameOf(next) + ". USE PLAN FROM CRAFT.";
            return null;
        }
        PlanEvent from = PlanEdit.Start(point) with { Hold = leave };
        PlanEvent[] left = whole.Skip(first).Prepend(from).ToArray();
        left[1] = next with { Hold = arrive };
        return new PlanRest
        {
            System = new PlanSystem(system.Star, system.Mu, system.All.Where(b => b.Name != point.Name).Append(point)), Plan = edited.With(left) with { Earliest = leave, UnderWay = true }, Whole = edited.With(whole), First = first, InOrbit = false, Arrive = arrive,
            Held = held, Bodies = seen, Now = now.T,
        };
    }

    private static string NameOf(PlanEvent e) => (e.Then == Outcome.Craft ? e.Craft : e.Body).ToUpperInvariant();

    private static double Mu(PlanSystem system, string centre) => system.Find(centre)?.Mu ?? system.Mu;

    /// <summary>The coast that comes to the next stop: before the sphere of influence the craft came into, after the one it leaves, and after the burn still to come on the way. Returns why there is none, or empty.</summary>
    private static string Coming(PlanSystem system, PlanFlight held, ref CraftState on, ref int first)
    {
        if (system.Find(on.Centre) is { } b && b.Name != held.Legs[held.Leg].To && b.Name == held.Legs[held.Leg].Centre && !(PlanNext.Shape(on.R, on.V, b.Mu).E < 1.0) && V3.Dot(on.R, on.V) > 0.0)
            return "WAIT UNTIL THE CRAFT IS AT " + held.Legs[held.Leg].To.ToUpperInvariant() + ".";
        if (system.Find(on.Centre) is { } here && !(PlanNext.Shape(on.R, on.V, here.Mu).E < 1.0))
        {
            FlownLeg now = held.Legs[held.Leg];
            // The burn that leaves an orbit can be shortly before periapsis.
            bool leaves = here.Name == now.To ? held.Stops[held.Leg + 1].Then != Outcome.PassOn && held.Leg + 1 < held.Legs.Count && on.T > 0.5 * (held.Stops[held.Leg + 1].T + held.Legs[held.Leg + 1].Depart) : here.Name != now.Centre;
            // Backwards, the way in is a way out.
            bool inward = V3.Dot(on.R, on.V) < 0.0 && !leaves;
            double days = PlanNext.TimeTo(on.R, inward ? -on.V : on.V, here.Mu, here.Sphere, outward: true) * (inward ? -1.0 : 1.0);
            if (!double.IsFinite(days))
                return "CRAFT IS NOT ON THE WAY OF THE PLAN.";
            (V3 r, V3 v) = Coast(on.R, inward ? -on.V : on.V, Math.Abs(days), here.Mu);
            (V3 rb, V3 vb) = here.Orbit.At(on.T + days);
            on = new CraftState(here.Parent?.Name ?? "", rb + r, vb + (inward ? -v : v), on.T + days);
            first = inward ? here.Name == now.Centre ? held.Leg : first : held.At(system, on).Leg + 1;
        }
        FlownLeg leg = held.Legs[first - 1];
        if (leg.FixAt is { } fix && fix > on.T && leg.Centre == on.Centre)
        {
            (V3 r, V3 v) = Coast(on.R, on.V, fix - on.T, Mu(system, on.Centre));
            on = new CraftState(on.Centre, r, v + leg.FixChange, fix);
        }
        if (leg.BurnAt is { } at && at > on.T && leg.Centre == on.Centre)
        {
            (V3 r, V3 v) = Coast(on.R, on.V, at - on.T, Mu(system, on.Centre));
            on = new CraftState(on.Centre, r, v + leg.BurnChange, at);
        }
        return leg.Centre == on.Centre && PlanNext.Shape(on.R, on.V, Mu(system, on.Centre)).E < 1.0 ? "" : "CRAFT IS NOT ON A CLOSED COAST TO " + leg.To.ToUpperInvariant() + ". WAIT UNTIL IT IS THERE.";
    }

    // The orbit the craft is in, or the one that drag passes end in.
    private static PlanEvent FromOrbit(PlanSystem system, FlownStop at, PlanEvent e, in CraftState now, double free)
    {
        PlanBody b = system[now.Centre];
        (double pe, double ec, V3 normal) = PlanNext.Shape(now.R, now.V, b.Mu);
        double ap = pe * (1.0 + ec) / (1.0 - ec) - b.Radius, low = pe - b.Radius;
        V3 toPe = V3.Cross(now.V, V3.Cross(now.R, now.V)) * (1.0 / b.Mu) - now.R.Unit();
        double t = now.T + (ec > 1e-5 ? PlanNext.TimeTo(now.R, now.V, b.Mu, pe * (1.0 + 1e-12), outward: true) : 0.0);
        if (e.Lowers && ap > 1.2 * e.FinalAp)
            (low, ap) = (e.Pe, e.FinalAp);
        var orbit = new HeldOrbit(double.IsFinite(t) ? t : now.T, ec > 1e-5 ? toPe.Unit() : now.R.Unit(), normal, low, Math.Max(low, ap));
        Bound? stay = e.Limits[LimitOn.Stay];
        double least = Math.Max(now.T, free + (stay?.Least ?? 0.0));
        return PlanEdit.Start(b) with { Pe = orbit.Pe, Ap = orbit.Ap, Parked = orbit, Limits = LimitSet.None.With(LimitOn.Time, new Bound(least > now.T ? least : null, free + stay?.Most)) };
    }

    /// <summary>Solves the rest, as an answer to the whole plan.</summary>
    public PlanSolution Solve(PlanNear? near = null, PlanRefine? refine = null, CancellationToken stop = default) => Join(PlanSolver.Solve(System, Plan, stop, refine, near));

    /// <summary>What is known of the whole plan, for the search of the rest to start from.</summary>
    public PlanNear? Near(PlanSolution? whole)
    {
        if (whole is not { Ok: true } || whole.Plan.Events.Count <= First)
            return null;
        var legs = new List<PlanNear.Leg>();
        for (int i = First - 1; i < whole.Legs.Count; i++)
        {
            PlanLeg leg = whole.Legs[i];
            // The way in is a part of the coast of the craft now, without a burn.
            if (leg.Centre == null)
                legs.Add(new(i == First - 1 ? Plan.Events[0].Body : whole.Plan.Events[i].Body, whole.Plan.Events[i + 1].Body, i == First - 1 && !InOrbit ? Plan.Earliest : leg.Depart, leg.Arrive,
                    leg.Burn is { } burn && (i >= First || InOrbit) ? new PlanSeed(burn.Share, burn.Kick) : null));
        }
        return new PlanNear(legs) { Tours = whole.Tours };
    }

    /// <summary>The solution of <see cref="Plan"/> as one of the whole plan, with what is behind the craft as it was.</summary>
    /// <param name="plan">The whole plan it answers, when that is another one than <see cref="Whole"/>.</param>
    public PlanSolution Join(PlanSolution rest, MissionPlan? plan = null)
    {
        plan ??= Whole;
        if (!rest.Ok)
            return PlanSolution.Fail(plan, rest.Failure);
        PlanSolution was = Held.Solved!.In(Bodies, Held.Plan!)!;
        var stops = new List<PlanStop>();
        var legs = new List<PlanLeg>();
        for (int i = 0; i < First; i++)
        {
            stops.Add(was.Stops[i].Copy());
            if (i == 0)
                continue;
            // A body passed at its sphere of influence has another time than the leg that aims at it.
            if (!stops[i].Direct)
                stops[i].T = Held.Stops[i].T;
            legs.Add(was.Legs[i - 1]);
        }
        if (InOrbit)
        {
            PlanStop at = stops[^1], from = rest.Stops[0];
            double arrive = at.ArriveDv ?? at.Dv - (at.DepartDv ?? 0.0);
            at.T = Math.Min(at.T, Now);
            at.ArriveDv = arrive;
            at.DepartDv = from.Dv;
            at.DepartAt = rest.Legs[0].Depart;
            at.Dv = arrive + from.Dv;
            at.Penalty = from.Penalty;
            (at.Revs, at.PhaseAp, at.PhasePe, at.PhaseDv, at.PlaneDv, at.TransferDv) = (from.Revs, from.PhaseAp, from.PhasePe, from.PhaseDv, from.PlaneDv, from.TransferDv);
            legs.AddRange(rest.Legs);
        }
        else
        {
            PlanLeg way = was.Legs[First - 1], coast = rest.Legs[0];
            // A leg that came to another date is drawn as the coast it became.
            if (Math.Abs(way.Arrive - coast.Arrive) < Minute)
            {
                way = way.Copy();
                way.Arriving = coast.Arriving;
            }
            else
                way = coast;
            legs.Add(way);
            legs.AddRange(rest.Legs.Skip(1));
        }
        stops.AddRange(rest.Stops.Skip(1));
        var whole = new PlanSolution
        {
            Plan = plan, Legs = legs, Stops = stops, Dv = stops.Sum(s => s.Dv) + legs.Sum(l => l.BurnDv), Penalty = stops.Skip(Shift).Sum(s => s.Penalty), Tours = rest.Tours,
        };
        return Judged(whole, plan);
    }

    // As the answer to a plan. What has happened breaks no limit any more, except a stay that goes on.
    private PlanSolution Judged(PlanSolution s, MissionPlan plan)
    {
        PlanSolution own = s.For(plan);
        own.Broken = PlanCheck.Breaches(Bodies, own).Where(r => r.Event >= First || (InOrbit && r.Event == First - 1 && r.Quantity.Name is "STAY" or "TIME AFTER BRAKING")).ToArray();
        return own;
    }

    /// <summary>A trial without a limit of the rest as one of the whole plan, or null for a limit that only the rest has.</summary>
    public LimitTrial? Join(LimitTrial t)
    {
        // How long the craft stays at a stop is a date of departure for the rest.
        // The date at the next stop is held by the coast and by no limit.
        ActiveLimit? Own(ActiveLimit l) => l is { Event: 1, Quantity: "ARRIVE" } && !InOrbit ? null : l.Event > 0 ? l with { Event = l.Event + Shift } : PlanLimits.Active(Bodies, Whole).FirstOrDefault(a => a.Event == Shift && a.Quantity == "STAY");
        if (Own(t.Limit) is not { } limit || t.Also.Any(l => Own(l) == null))
            return null;
        var own = new LimitTrial(limit, t.Solution, null) { Also = t.Also.Select(l => Own(l)!).ToArray() };
        PlanSolution whole = Join(t.Solution, own.Drop(Whole));
        return own with { Solution = whole, Value = t.Value is { } v && t.Limit.Event > 0 ? v with { Event = v.Event + Shift } : null };
    }

    /// <summary>What stands in the way of the rest, for the whole plan.</summary>
    public PlanClash Join(PlanClash c)
    {
        LimitTrial[] trials = c.Clash.Select(Join).OfType<LimitTrial>().ToArray();
        // One with another date at the next stop is not on this coast.
        PlanSolution? near = trials.Length > 0 ? trials.Select(t => t.Solution).OrderBy(PlanSolver.Cost).First() : c.Nearest is { Ok: true } all && (InOrbit || Math.Abs(all.Legs[0].Arrive - Arrive) < Minute) ? Join(all) : null;
        return new(trials, near == null ? null : Judged(near, Whole), c.Found is { } found ? Join(found) : null);
    }

    /// <summary>The flight that goes on with a solution of the whole plan. What is behind the craft stays, with the leg it is on.</summary>
    public PlanFlight Take(PlanSolution whole)
    {
        PlanFlight now = PlanFlight.Of(Bodies, whole, Held.Craft);
        FlownLeg[] legs = now.Legs.ToArray();
        FlownStop[] stops = now.Stops.ToArray();
        for (int i = 0; i < First; i++)
        {
            if (i < First - 1 || !InOrbit)
                legs[i] = Held.Legs[i];
            stops[i] = i == First - 1 && InOrbit ? stops[i] with { T = Held.Stops[i].T } : Held.Stops[i];
        }
        if (!InOrbit)
        {
            legs[First - 1] = legs[First - 1] with { Arrive = Held.Legs[First - 1].Arrive + Arrive - Held.Stops[First].T };
            stops[First] = stops[First] with { T = Arrive };
        }
        return now with { Legs = legs, Stops = stops, Leg = Held.Leg };
    }

    /// <summary>The craft is still at the same place of the plan, and no departure that the solution has is over.</summary>
    public bool Fits(PlanSystem system, PlanFlight held, PlanSolution whole, in CraftState now)
        => Of(system, held, whole.Plan, now, out _) is { } again && again.First == First && again.InOrbit == InOrbit && (!InOrbit || whole.Legs[First - 1].Depart > now.T);

    /// <summary>
    /// A flight of an older save has no events. When the plan kept from the page has the same stops, its events with the dates of the flight give the mission again. Null when they do not.
    /// </summary>
    public static PlanFlight? Restored(PlanSystem system, PlanFlight held, MissionPlan page, CancellationToken stop = default)
    {
        if (held.Plan != null || !IsPlanOf(system, held, page))
            return null;
        PlanEvent[] events = page.Events.Select((e, i) => e with { Hold = i == 0 ? held.Legs[0].Depart : held.Stops[i].T, FromSite = false }).ToArray();
        var legs = held.Legs.Where(l => l.Centre.Length == 0).Select(l => new PlanNear.Leg(l.From, l.To, l.Depart, l.Arrive,
            l.BurnAt is { } at && system.Find(l.From) is { } from ? PlanSeed.Of(system, l.From, l.To, l.Depart, l.Arrive, at, from.Orbit.At(l.Depart).V + l.Leaving) : null)).ToArray();
        MissionPlan dated = page.With(events) with { Earliest = held.Legs[0].Depart };
        PlanSolution s = PlanSolver.Solve(system, dated, stop, near: new PlanNear(legs));
        if (!s.Ok || Enumerable.Range(1, page.Last).Any(i => Math.Abs(s.Legs[i - 1].Arrive - held.Stops[i].T) > 1.0))
            return null;
        s = s.For(page);
        s.Broken = Array.Empty<PlanReading>();
        return held with { Plan = page with { Flight = held.Craft }, Solved = new KeptSolution(system, s) };
    }

    /// <summary>The plan has the stops of a flight. The dates of a plan are not in its events.</summary>
    public static bool IsPlanOf(PlanSystem system, PlanFlight held, MissionPlan plan)
        => plan.Events.Count == held.Stops.Count && plan.Events.Zip(held.Stops).Skip(1).All(x => x.First.Body == x.Second.Body && system.Find(x.First.Body) is { } b
            && (x.First.Then == x.Second.Then || (x.First.Moon != MoonPath.Set && x.Second.Then == Outcome.PassOn))
            && (x.First.Then != Outcome.Orbit || x.First.Dips || b.Craft || x.Second.Then != Outcome.Orbit || Math.Abs(Math.Min(b.Radius + x.First.Pe, 0.5 * (b.Radius + b.Sphere)) - x.Second.Pe) < 1.0)
            && (x.First.Then != Outcome.Ground || x.Second.Site is not { } site || (Math.Abs(site.Lat - x.First.Lat) < 1e-6 && Math.Abs(site.Lon - x.First.Lon) < 1e-6)))
            && plan.Events[0].Body == held.Stops[0].Body;
}
