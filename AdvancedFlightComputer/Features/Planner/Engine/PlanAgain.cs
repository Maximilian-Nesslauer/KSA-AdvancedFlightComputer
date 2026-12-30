using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>
/// The rest of a flown plan solved again after a burn, from the coast that the craft is really on about the star. The dates, the burns and the burns on the way are free inside the limits of the player, the next
/// arrival too, so a correction can become a part of a burn on the way. It takes the place of the held plan only when flying it costs clearly less.
/// </summary>
/// <param name="Flight">The flight with the new rest behind what is flown, or null when the held one stays.</param>
/// <param name="Why">Why it stays.</param>
/// <param name="Held">What the held plan and the new one cost from here to the end, m/s, both flown on as in <see cref="PlanRoll"/>.</param>
public sealed record PlanAgain(PlanFlight? Flight, string Why, double Held = double.NaN, double New = double.NaN)
{
    /// <summary>What a change has to save: m/s, a share of what is left, and m/s for each burn more. Less is noise of the search, and the plan would change to and fro.</summary>
    private const double LeastMs = 10.0, LeastShare = 0.01, BurnMs = 10.0;
    // With the aim at the least time a plan solved again may not be there later than this, days.
    private const double LaterDays = 0.5;
    // A start this small is none, km/s.
    private const double NoStart = 2e-3;

    private static PlanAgain Stays(string why) => new(null, why);

    /// <summary>Whether the rest can be solved from here: the craft is on a closed coast about the star to an event that is some days off.</summary>
    public static bool Can(PlanSystem system, PlanFlight held, in CraftState now)
    {
        const double LeastDays = 5.0;
        FlownLeg leg = held.At(system, now).Legs[held.At(system, now).Leg];
        return held is { Plan: not null, Solved: not null } && now.Centre.Length == 0 && leg.Centre.Length == 0 && now.T > leg.Depart && leg.Arrive - now.T > LeastDays
            && PlanNext.Shape(now.R, now.V, system.Mu).E < 0.98 && system.Find(leg.To) is { } to && !PlanNext.Beside(to, now);
    }

    public static PlanAgain Find(PlanSystem system, PlanFlight held, CraftState now, CraftLimits limits, PlanRefine refine, CancellationToken stop = default)
    {
        held = held.At(system, now);
        PlanSystem seen = held.Seen(system);
        if (!Can(system, held, now) || held.Solved!.In(seen, held.Plan!) is not { Ok: true } was)
            return Stays("NOT ON A COAST ABOUT THE STAR");
        PlanRoll old = PlanRoll.Of(seen, held, now, limits, stop);
        double oldEnd = End(was, old);
        MissionPlan plan = held.Plan!;
        int first = held.Leg + 1;
        FlownLeg leg = held.Legs[held.Leg];
        PlanBody craft = PlanBody.Point(held.Craft, null, PlanEllipse.Of(now.R, now.V, now.T, system.Mu));
        var with = new PlanSystem(system.Star, system.Mu, system.All.Where(b => b.Name != craft.Name).Append(craft));
        PlanEvent[] left = plan.Events.Skip(first).Prepend(PlanEdit.Start(craft)).ToArray();
        left[1] = left[1] with { MostTurns = left[1].MostTurns ?? (leg.Turns > 0 ? leg.Turns : null) };
        // Time was the choice of the player, so delta-v saved does not pay for a later end.
        if (plan.Aim == PlanAim.LeastTime && old.Arrives && left[^1].Hold == null && left[^1].Limits[LimitOn.Time] is var dates && !(dates?.Most < oldEnd))
            left[^1] = left[^1] with { Limits = left[^1].Limits.With(LimitOn.Time, new Bound(dates?.Least, Math.Max(dates?.Least ?? 0.0, oldEnd))) };
        double from = now.T + limits.LeadDays;
        var rest = new MissionPlan { Events = left, Earliest = from, Window = Math.Max(1.0, 0.9 * (leg.Arrive - from)), Aim = plan.Aim, UnderWay = true };
        PlanNear near = Near(with, craft, held, was, from);
        PlanSolution plain = PlanSolver.Solve(with, rest, stop, null, near), best = PlanSolver.Cheaper(plain, PlanSolver.Solve(with, rest, stop, refine, near));
        if (!best.Holds)
            return Stays(best.Ok ? "NO OTHER WAY INSIDE THE LIMITS" : best.Failure);
        PlanSolution whole = Join(seen, held, was, best, now, craft);
        if (whole.Broken.Count > 0)
            return Stays("NO OTHER WAY INSIDE THE LIMITS");
        if (!whole.Legs.Skip(first).Select(l => l.Centre).SequenceEqual(was.Legs.Skip(first).Select(l => l.Centre)) || !whole.Stops.Skip(first).Select(s => s.Direct).SequenceEqual(was.Stops.Skip(first).Select(s => s.Direct)))
            return Stays("OTHER SEQUENCE");
        PlanFlight flight = Flown(seen, held, whole);
        PlanRoll now2 = PlanRoll.Of(seen, flight, now, limits, stop);
        double heldDv = old.Dv + After(was, old), newDv = now2.Dv + After(whole, now2), newEnd = End(whole, now2);
        PlanAgain Kept(string why) => new(null, why, heldDv, newDv);
        if (!now2.Arrives)
            return Kept("NEW WAY NOT FLOWN: " + now2.Why);
        if (Breaks(seen, plan, old, now2) is { Length: > 0 } broken)
            return Kept("NEW WAY OFF LIMIT: " + broken);
        if (plan.Aim == PlanAim.LeastTime && old.Arrives && newEnd > oldEnd + LaterDays)
            return Kept("NEW WAY LATER");
        // Nothing saved by a plan that has no way on: any that has one is better.
        if (old.Arrives && !(newDv < heldDv - Math.Max(LeastMs, LeastShare * heldDv) - BurnMs * Math.Max(0, now2.Burns - old.Burns)))
            return Kept("HELD PLAN IS AS GOOD");
        return new(flight with { Changed = new PlanChange(old.Arrives ? newDv - heldDv : null, newEnd - oldEnd, now.T) }, "", heldDv, newDv);
    }

    // The dates and burns ahead as they were planned: the coast as it is up to the burn on the way.
    private static PlanNear Near(PlanSystem with, PlanBody craft, PlanFlight held, PlanSolution was, double from)
    {
        FlownLeg leg = held.Legs[held.Leg];
        double depart = leg.FixAt is { } fix && fix > from ? fix : from;
        V3 leaves = craft.Orbit.At(depart).V + (depart > from ? leg.FixChange : V3.Zero);
        var legs = new List<PlanNear.Leg> { new(craft.Name, leg.To, depart, leg.Arrive, leg.BurnAt is { } at && at > depart + 1.0 ? PlanSeed.Of(with, craft.Name, leg.To, depart, leg.Arrive, at, leaves) : null) };
        for (int i = held.Leg + 1; i < held.Legs.Count; i++)
            if (held.Legs[i].Centre.Length == 0)
                legs.Add(new(was.Plan.Events[i].Body, held.Legs[i].To, held.Legs[i].Depart, held.Legs[i].Arrive, was.Legs[i].Burn is { } b ? new PlanSeed(b.Share, b.Kick) : null));
        return new PlanNear(legs) { Tours = was.Tours };
    }

    /// <summary>The new rest behind what is flown, as an answer to the whole plan. The start of the rest is a correction on the leg that the craft is on.</summary>
    private static PlanSolution Join(PlanSystem system, PlanFlight held, PlanSolution was, PlanSolution rest, in CraftState now, PlanBody craft)
    {
        int first = held.Leg + 1;
        FlownLeg leg = held.Legs[held.Leg];
        PlanLeg own = was.Legs[held.Leg], next = rest.Legs[0];
        // Back along the coast to the body it left, when no burn since has bent it.
        double start = leg.Depart;
        (V3 r, V3 v) = Coast(now.R, now.V, start - now.T, system.Mu);
        if (system.Find(leg.From) is not { Craft: false } home || (r - home.Orbit.At(start).R).Length > 3.0 * home.Sphere)
            (start, r, v) = (now.T, now.R, now.V);
        PlanLeg way = next.Copy();
        (way.Depart, way.From, way.Velocity, way.Leaving, way.Lead) = (start, r, v, own.Leaving, Array.Empty<PlanLead>());
        V3 before = craft.Orbit.At(next.Depart).V;
        way.Trim = new PlanBurn(next.Depart, next.From, before, next.Velocity, 0.0, V3.Zero);
        if (way.Burn is { } burn)
        {
            way.Burn = burn = burn with { Share = (burn.T - start) / way.Days };
            // Straight on to the burn on the way, from where the coast has the craft then.
            if (way.Trim.Change.Length < NoStart && craft.Orbit.At(burn.T) is var there && PlanSolver.Nearest(there.R, next.To, next.Arrive - burn.T, system.Mu, burn.After, null, Math.Abs(next.Turns)) is { } arc)
            {
                way.Trim = null;
                way.Burn = burn with { Position = there.R, Before = there.V, After = arc.V1 };
                way.Arriving = arc.V2 - system[leg.To].Orbit.At(next.Arrive).V;
            }
        }
        var stops = was.Stops.Take(first).Select(s => s.Copy()).ToList();
        for (int i = 1; i < first; i++)
            if (!stops[i].Direct)
                stops[i].T = held.Stops[i].T;
        stops.AddRange(rest.Stops.Skip(1));
        PlanLeg[] legs = was.Legs.Take(held.Leg).Append(way).Concat(rest.Legs.Skip(1)).ToArray();
        var whole = new PlanSolution { Plan = held.Plan!, Legs = legs, Stops = stops, Dv = stops.Sum(s => s.Dv) + legs.Sum(l => l.BurnDv), Penalty = stops.Skip(first).Sum(s => s.Penalty), Tours = rest.Tours };
        // What has happened breaks no limit any more.
        whole.Broken = PlanCheck.Breaches(system, whole).Where(b => b.Event >= first).ToArray();
        return whole;
    }

    // What is flown stays, with the leg the craft is on.
    private static PlanFlight Flown(PlanSystem system, PlanFlight held, PlanSolution whole)
    {
        PlanFlight flight = PlanFlight.Of(system, whole, held.Craft);
        FlownLeg own = held.Legs[held.Leg];
        FlownLeg[] legs = held.Legs.Take(held.Leg).Append(flight.Legs[held.Leg] with { From = own.From, Depart = own.Depart, Leaving = own.Leaving, Pole = own.Pole }).Concat(flight.Legs.Skip(held.Leg + 1)).ToArray();
        return flight with { Legs = legs, Stops = held.Stops.Take(held.Leg + 1).Concat(flight.Stops.Skip(held.Leg + 1)).ToArray(), Leg = held.Leg, Left = held.Left };
    }

    // What the plan has after the place where the flight was priced to: what else happens at that event, and everything after it, with what the plan pays for its wishes.
    private static double After(PlanSolution s, PlanRoll roll)
    {
        PlanStop at = s.Stops[roll.Stop];
        double rest = at.Dv - (roll.Passes.TryGetValue(roll.Stop, out PlanRoll.Pass pass) && pass.Burn > 0.0 ? at.Capture() : 0.0);
        return Math.Max(0.0, rest) + s.Stops.Skip(roll.Stop + 1).Sum(x => x.Dv) + s.Legs.Skip(roll.Stop).Sum(l => l.BurnDv) + s.Stops.Skip(1).Sum(x => x.Penalty);
    }

    // The date of the last event when the flight comes to its first stop as flown.
    private static double End(PlanSolution s, PlanRoll roll) => !roll.Arrives ? s.Stops[^1].T : roll.Stop == s.Stops.Count - 1 ? roll.T : Math.Max(s.Stops[^1].T, roll.T);

    // The limits that the flight breaks clearly, and further than the held one: the burns aim at one place, and what is left of the errors moves the others.
    private static string Breaks(PlanSystem system, MissionPlan plan, PlanRoll held, PlanRoll found)
    {
        foreach ((int stop, PlanRoll.Pass pass) in found.Passes)
        {
            LimitSet limits = plan.Events[stop].Limits;
            PlanBody b = system[plan.Events[stop].Body];
            PlanRoll.Pass? old = held.Arrives && held.Passes.TryGetValue(stop, out PlanRoll.Pass own) ? own : null;
            bool Off(LimitOn on, Func<PlanRoll.Pass, double> read, double tolerance)
            {
                if (limits[on] is not { } bound)
                    return false;
                double By(PlanRoll.Pass p) => on == LimitOn.Lan ? bound.OffAngle(read(p)) : bound.Off(read(p));
                return By(pass) > Math.Max(tolerance, old is { } was ? By(was) : 0.0);
            }
            if (Off(LimitOn.Time, p => p.T, 1.0))
                return "ARRIVE";
            if (Off(LimitOn.Speed, p => p.Speed, 0.05))
                return "V INF";
            if (Off(LimitOn.Burn, p => p.Burn, 10.0))
                return "DV";
            if (b.Craft)
                continue;
            // An orbit has its own altitude, which the last trims aim at.
            if (plan.Events[stop].Then == Outcome.PassOn && Off(LimitOn.Pe, p => p.Pe - b.Radius, Math.Max(10.0, 0.05 * b.Radius)))
                return "PE ALT";
            if (Off(LimitOn.Inc, p => Acos(b.ToBody(p.Normal).Z) / Deg, 2.0))
                return "INC";
            if (Off(LimitOn.Lan, p => PlanLimits.Lan(b.ToBody(p.Normal)), 2.0))
                return "LAN";
        }
        return "";
    }
}
