using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

public enum NextKind { None, Departure, DeepSpace, Correction, Capture, Flyby, PassTrim, PassRaise, Phasing, Match, Trim }

/// <summary>What the craft can do, for the burns.</summary>
/// <param name="CutoffMs">How far a burn ends from the velocity it aims at whatever its size, m/s.</param>
/// <param name="ShareError">The part of the error that grows with the burn, as a share of it.</param>
/// <param name="LeadDays">The time between now and the earliest burn.</param>
public readonly record struct CraftLimits(double CutoffMs, double ShareError, double LeadDays);

/// <summary>One burn to create, or the reason there is none. The change of velocity is in km/s in the common frame, about <see cref="Centre"/>.</summary>
public sealed record NextBurn
{
    public NextKind Kind { get; init; }
    public string Centre { get; init; } = "";
    /// <summary>The body the burn aims at.</summary>
    public string Target { get; init; } = "";
    public double T { get; init; }
    public V3 Change { get; init; }
    /// <summary>The error of the arrival without a burn, and the error the cutoff leaves after it, km across the approach.</summary>
    public double MissBefore { get; init; } = double.NaN;
    public double MissAfter { get; init; } = double.NaN;
    /// <summary>The error the arrival can bear, km.</summary>
    public double Bearable { get; init; } = double.NaN;
    /// <summary>The periapsis that the coast after the burn has at the target, as a radius, km.</summary>
    public double PeRadius { get; init; } = double.NaN;
    /// <summary>The next thing is a pass through the air: the apoapsis to come out with, as a radius, km, or 0.</summary>
    public double AirPassAp { get; init; }
    /// <summary>The velocity far from the body to come out with, km/s, or zero, and the plane of the pass. Common frame.</summary>
    public V3 AirPassOut { get; init; }
    public V3 AirPassNormal { get; init; }
    /// <summary>The apoapsis a capture leaves, as a radius, km.</summary>
    public double ApRadius { get; init; } = double.NaN;
    /// <summary>The craft gets to the target at another date than the plan has, days. NaN when the date stays.</summary>
    public double Arrives { get; init; } = double.NaN;
    /// <summary>When the craft gets to the target with this burn, days, or NaN when it is the plan's date.</summary>
    public double Due { get; init; } = double.NaN;
    /// <summary>The burn is not at an apsis, though it changes the orbit about the target.</summary>
    public bool Late { get; init; }
    /// <summary>What the plan has for this departure, burn on the way, flyby burn or capture, m/s, or 0. A correction has none unless the plan was solved again in flight. A burn on the way from orbits about its centre and a capture at a moon after a stop at its planet have none.</summary>
    public double PlannedDv { get; init; }
    /// <summary>What the craft waits for comes at this time, days, or NaN.</summary>
    public double Until { get; init; } = double.NaN;
    /// <summary>The craft is on its way to a landing at this place of the target, deg.</summary>
    public GroundSite? Site { get; init; }
    /// <summary>A step of the way that the plan itself has, so its dates stay.</summary>
    public bool KeepsDates { get; init; }
    /// <summary>Another correction is expected after this one.</summary>
    public bool TrimLater { get; init; }
    /// <summary>Why there is no burn, or what the craft waits for.</summary>
    public string Why { get; init; } = "";

    public double Dv => Change.Length * 1000.0;
    public bool Ready => Kind != NextKind.None;

    public static NextBurn No(string why, string target = "") => new() { Why = why, Target = target };
}

/// <summary>
/// The next burn of a plan that is flown, worked out from where the craft is. The spheres of influence have their real size here: the craft leaves one, coasts about the next body, and enters
/// another, as the patched conics of the game do.
/// </summary>
public static class PlanNext
{
    private const double StepKmS = 1e-5;

    /// <summary>Whether the coast of the craft passes near the target of the leg on its own.</summary>
    public static bool Meets(PlanSystem system, FlownLeg leg, in CraftState now)
    {
        if (system.Find(leg.To) is not { } to || now.Centre != leg.Centre || to.Name == leg.Centre)
            return false;
        double mu = Mu(system, now.Centre), span = Math.Min(Turn(now, mu) is { } turn ? turn : 2.0 * (leg.Arrive - leg.Depart), InSphere(system, now));
        // A craft moves on an orbit much like the one it is reached from, so only the place at the arrival counts.
        if (to.Craft)
            return leg.Arrive > now.T - 0.25 * span && Nearest(to, now, mu, Math.Max(0.0, leg.Arrive - now.T - 0.25 * span), 0.5 * span).Distance < 0.01 * to.Orbit.SemiMajor;
        // With turns on the way the target is there at the end of them, and not before.
        if (leg.Turns > 0 && leg.Arrive > now.T)
            return Nearest(to, now, mu, Math.Max(0.0, leg.Arrive - now.T - 0.5 * span), span).Distance < Math.Max(3.0 * to.Sphere, 0.02 * to.Orbit.SemiMajor);
        (double pass, double distance) = Nearest(to, now, mu, 0.0, span);
        // A round orbit that stays clear of the one of the moon is where the plan starts, however large the sphere of the moon is.
        if (leg.From == leg.Centre && Shape(now.R, now.V, mu) is var (pe, e, _) && e < 0.05 && to.Orbit.At(now.T + pass).R.Length is var its && (its < pe - to.Sphere || its > pe * (1.0 + e) / (1.0 - e) + to.Sphere))
            return false;
        return distance < Math.Max(3.0 * to.Sphere, leg.Centre.Length > 0 ? 0.02 * to.Orbit.SemiMajor : 0.0);
    }

    /// <summary>Days until the craft leaves the sphere of influence it is in, or infinity.</summary>
    private static double InSphere(PlanSystem system, in CraftState now)
        => now.Centre.Length > 0 && system.Find(now.Centre) is { Sphere: > 0.0 } b && TimeTo(now.R, now.V, b.Mu, b.Sphere, outward: true) is var days && !double.IsNaN(days) ? days : double.PositiveInfinity;

    public static NextBurn Find(PlanSystem system, PlanFlight flight, in CraftState now, in CraftLimits limits, CancellationToken stop = default)
    {
        NextBurn found = Search(system, flight, now, limits, stop);
        if (found.Ready && flight.Legs.Count > 0)
            found = found with { PlannedDv = Planned(flight, found) };
        if (!found.Ready && flight.Legs.Count > 0)
            found = found with { Until = Until(system, flight, now, found) };
        return found;
    }

    private static double Planned(PlanFlight flight, NextBurn burn) => burn.Kind switch
    {
        NextKind.Departure => flight.Stops[flight.LeavesFrom(burn)].LeaveDv,
        // From orbits about the centre the departure and the burn on the way share the cost another way than the plan has it, and only their sum counts.
        NextKind.DeepSpace when flight.Legs.Skip(flight.Leg).Any(l => l.To == burn.Target && l.Centre == burn.Centre && l.Lead != null) => 0.0,
        NextKind.DeepSpace => 1000.0 * flight.Legs[flight.Leg].BurnChange.Length,
        NextKind.Correction when burn.Centre == flight.Legs[flight.Leg].Centre && flight.Legs[flight.Leg].FixAt is { } at && Math.Abs(burn.T - at) < FixDays + 1.0 => 1000.0 * flight.Legs[flight.Leg].FixChange.Length,
        NextKind.Flyby => flight.Stops[flight.Leg + 1].FlybyDv,
        // From an orbit at a stop to a moon of it, the way is found anew for the least of both burns, so a dearer capture can come with a cheaper departure.
        NextKind.Capture when flight.Leg > 0 && flight.Legs[flight.Leg] is var leg && leg.From == leg.Centre => 0.0,
        NextKind.Capture => flight.Stops[flight.Leg + 1].CaptureDv,
        _ => 0.0,
    };

    // When a wait is over: at the edge of the sphere the craft is in, at the edge of the one it comes to, or at periapsis.
    private static double Until(PlanSystem system, PlanFlight flight, in CraftState now, NextBurn wait)
    {
        FlownLeg leg = flight.Legs[flight.Leg];
        bool Says(string start) => wait.Why.StartsWith(start, StringComparison.Ordinal);
        double days = double.NaN;
        if (Says("LEAVING") || Says("NO BURN AT THIS FLYBY"))
            days = InSphere(system, now);
        else if ((Says("ON COURSE FOR") || Says("DRAG PASS")) && system.Find(now.Centre) is { } b)
            days = TimeTo(now.R, now.V, b.Mu, Shape(now.R, now.V, b.Mu).Pe * (1.0 + 1e-12), outward: true);
        else if ((Says("NEXT TRIM") || Says("ON COURSE")) && now.Centre == leg.Centre && system.Find(leg.To) is { Sphere: > 0.0 } to)
        {
            double mu = Mu(system, now.Centre), span = Math.Min(Turn(now, mu) ?? double.PositiveInfinity, Math.Min(2.0 * (leg.Arrive - leg.Depart), InSphere(system, now)));
            CraftState s = now;
            // The search has the time of the pass already. Looking for it again can find the nearest place of another turn.
            double near = wait.Due > now.T ? wait.Due - now.T : Nearest(to, s, mu, From(leg, s, span), span).T, low = 0.0, high = near;
            double Gap(double t) => (Coast(s.R, s.V, t, mu).R - to.Orbit.At(s.T + t).R).Length - to.Sphere;
            // The way in starts within the last few spheres of the approach.
            low = Math.Max(0.0, near - 4.0 * to.Sphere / Math.Max(0.1, RelativeSpeed(to, s, s.T + near, mu)) / DayS);
            if (Gap(high) < 0.0 && Gap(low) > 0.0)
            {
                for (int i = 0; i < 40; i++)
                {
                    double middle = 0.5 * (low + high);
                    (low, high) = Gap(middle) > 0.0 ? (middle, high) : (low, middle);
                }
                days = high;
            }
        }
        return double.IsFinite(days) ? now.T + days : double.NaN;
    }

    private static NextBurn Search(PlanSystem system, PlanFlight flight, in CraftState now, in CraftLimits limits, CancellationToken stop)
    {
        if (flight.Legs.Count == 0)
            return NextBurn.No("NO PLAN");
        FlownLeg leg = flight.Legs[flight.Leg];
        FlownStop to = At(flight, flight.Leg + 1);
        if (system.Find(leg.To) is not { } target)
            return NextBurn.No("BODY NOT FOUND", leg.To);
        // A leg can come back to the body it leaves.
        if (now.Centre == leg.To && now.Centre != leg.Centre && !(leg.From == leg.To && now.T < 0.5 * (leg.Depart + leg.Arrive)))
            return AtBody(system, flight, now, limits, stop);
        if (now.Centre == leg.Centre)
        {
            if (leg.FixAt is { } due && due > now.T + limits.LeadDays * 0.5 && Fix(system, leg, to, target, now, limits, stop) is { } planned)
                return planned;
            if (Beside(target, now) && flight.Leg == flight.Legs.Count - 1)
                return NextBurn.No("AT " + target.Name.ToUpperInvariant() + ". THE LAST KILOMETRES ARE NOT PLANNED HERE", target.Name);
            if (PlanOwnWay.Next(system, flight, leg, to, target, now, limits, out bool going, out bool other, stop) is { } own)
                return own;
            bool under = going || !other && ((leg.From != leg.Centre && !(system.Find(leg.From) is { } last && Beside(last, now))) || Coasting(system, leg, target, now) || !(Shape(now.R, now.V, Mu(system, now.Centre)).E < 1.0));
            if (!under)
                return Onward(system, leg, to, target, now, limits, stop);
            if (target.Name == leg.Centre)
                return AtBody(system, flight, now, limits, stop);
            if (leg.BurnAt is { } at && at > now.T + limits.LeadDays * 0.5)
                return OnTheWay(system, leg, to, target, now, limits, stop);
            // The craft itself is the start: its departure is a burn on its own orbit about the star.
            if (leg.From == flight.Craft && leg.Depart > now.T + limits.LeadDays * 0.5)
                return FromOrbit(system, leg, to, target, now, limits, stop);
            if (After(flight, flight.Leg) is { } far && ThroughPass(system, leg, to, far.Leg, far.To, target, now, limits, stop) is { } past)
                return past;
            NextBurn next = Back(system, flight, leg, to, target, now, limits, Correct(system, leg, to, target, now, limits, stop), stop);
            if (target.Craft && to.Then != Outcome.PassOn && !next.Ready)
                return Meeting(system, leg, target, now, limits) ?? next;
            return next.Ready ? next : Early(system, flight, to, target, now, limits, stop) ?? next;
        }
        if (system.Find(now.Centre) is { } here && (here.Parent?.Name ?? "") == leg.Centre)
        {
            if (now.Centre != leg.From)
                return NextBurn.No("PLAN LEAVES FROM " + leg.From.ToUpperInvariant() + ", CRAFT IS AT " + now.Centre.ToUpperInvariant(), leg.To);
            return Escape(system, leg, to, here, target, now, limits, stop, on: Star(flight, flight.Leg));
        }
        return NextBurn.No("CRAFT IS NOT ON THE WAY OF THE PLAN", leg.To);
    }

    // How far the burn of a transfer about the star may move from its date in the plan, days.
    private const double FixDays = 3.0;

    /// <summary>The correction that a plan solved again in flight has on this leg. Null once there is nothing left of it, and the usual corrections do the rest.</summary>
    private static NextBurn? Fix(PlanSystem system, FlownLeg leg, FlownStop to, PlanBody target, CraftState now, CraftLimits limits, CancellationToken stop)
        => FromOrbit(system, leg with { Depart = leg.FixAt!.Value, FixAt = null }, to, target, now, limits, stop) is { Ready: true } burn && burn.Change.Length > Math.Max(1e-3, 2.0 * limits.CutoffMs / 1000.0) ? burn with { Kind = NextKind.Correction } : null;

    /// <summary>The burn at a flyby of a body whose sphere is so small that the craft is at periapsis minutes after it enters. It is planned from outside, as the capture there is.</summary>
    private static NextBurn? Early(PlanSystem system, PlanFlight flight, FlownStop to, PlanBody target, CraftState now, CraftLimits limits, CancellationToken stop)
    {
        FlownLeg leg = flight.Legs[flight.Leg];
        if (to.Then != Outcome.PassOn || !(to.FlybyDv > 1.0) || target.Name == leg.Centre || flight.Leg + 1 >= flight.Legs.Count || flight.Legs[flight.Leg + 1] is not { } on || on.Centre == target.Name || system.Find(on.To) is not { } goal)
            return null;
        double mu = Mu(system, now.Centre);
        Miss miss = Arrive(system, leg, to, target, now.R, now.V, now.T, leg.Arrive, mu);
        if (!miss.Enters || miss.Pe < 1.02 * target.Radius || !(miss.Time > now.T + limits.LeadDays))
            return null;
        (V3 r, V3 v) = Coast(now.R, now.V, miss.Time - now.T, mu);
        (V3 rb, V3 vb) = target.Orbit.At(miss.Time);
        if ((r - rb).Length > target.Sphere || Entering(target, now.R, now.V, now.T, miss.Time, r - rb, v - vb, mu) is not { } s || miss.Time - s.T > 0.1 + limits.LeadDays)
            return null;
        return Escape(system, on, flight.Stops[flight.Leg + 2], target, goal, s, limits, stop, miss.Time, Star(flight, flight.Leg + 1)) is { Ready: true } burn ? burn with { MissBefore = miss.Size } : null;
    }

    /// <summary>The craft flies next to another one, so the way to it is over.</summary>
    internal static bool Beside(PlanBody other, in CraftState now) => other.Craft && (other.Parent?.Name ?? "") == now.Centre && other.Orbit.At(now.T) is var at && (now.R - at.R).Length < 200.0 && (now.V - at.V).Length < 0.02;

    /// <summary>The burn at the nearest approach to a craft that takes its velocity.</summary>
    private static NextBurn? Meeting(PlanSystem system, FlownLeg leg, PlanBody target, CraftState now, CraftLimits limits)
    {
        double mu = Mu(system, now.Centre), span = Turn(now, mu) is { } turn ? turn : 2.0 * (leg.Arrive - leg.Depart), days = Nearest(target, now, mu, Math.Max(0.0, leg.Arrive - now.T - 0.25 * span), 0.5 * span).T, at = now.T + days;
        if (!(days > 0.5 * limits.LeadDays))
            return null;
        (V3 r, V3 v) = Coast(now.R, now.V, days, mu);
        (V3 there, V3 its) = target.Orbit.At(at);
        return new NextBurn { Kind = NextKind.Match, Centre = now.Centre, Target = target.Name, T = at, Change = its - v, MissBefore = (r - there).Length };
    }

    // A correction this large is another transfer, and one this much larger than any use helps nobody, km/s.
    private const double FarOff = 0.5;
    internal const double TooFar = 5.0;

    /// <summary>
    /// A craft far off its course, after a burn that ended much too early. The way back to the dates of the plan can cost more than the whole transfer, so the arrival is free: the cheapest of all transfers
    /// from the coast the craft is on. Where the next event needs the date of this one, only the plan's own way counts.
    /// </summary>
    private static NextBurn Back(PlanSystem system, PlanFlight flight, FlownLeg leg, FlownStop to, PlanBody target, CraftState now, CraftLimits limits, NextBurn own, CancellationToken stop)
    {
        // A closed orbit about a planet comes back, and another turn can be cheaper than a large correction now. After a pass through air a small one can lead to a dear arrival.
        if (own.Kind == NextKind.Correction && (own.Change.Length > 0.05 || flight.Stops[flight.Leg].ByAir) && leg.Centre.Length > 0 && target.Name != leg.Centre && !target.Craft && to.Then != Outcome.PassOn && to.Through.Length == 0
            && system.Find(leg.Centre) is { } b && Shape(now.R, now.V, b.Mu) is { E: > 0.05 and < 1.0 } o && o.Pe > b.Radius + b.EntryAlt && Steps(b, leg, to, target, now, now.T + limits.LeadDays, limits, stop, again: Again(system, b, target)) is { } way)
        {
            (V3 r, V3 v) = Coast(now.R, now.V, own.T - now.T, b.Mu);
            var after = new CraftState(now.Centre, r, v + own.Change, own.T);
            double near = Nearest(target, after, b.Mu, 0.0, Math.Max(0.01, 1.5 * (to.T - own.T))).T;
            if (way.Cost < own.Change.Length + Stopping(target, to, RelativeSpeed(target, after, own.T + near, b.Mu)) + DayKmS * (own.T + near - now.T) - 0.03)
                return Onward(system, leg, to, target, now, limits, stop);
        }
        bool lost = !own.Ready && own.Why == "NO CORRECTION FOUND" && own.MissBefore > 1.5 * Math.Max(target.Sphere, 1e4);
        if (!lost && !(own.Kind == NextKind.Correction && own.Change.Length > FarOff))
            return own;
        if (target.Name != leg.Centre && to.Through.Length == 0 && to.Then != Outcome.PassOn && Anew(system, leg, to, target, now, limits, stop) is { } fresh && (lost || fresh.Change.Length < own.Change.Length - 0.05))
            own = fresh;
        // From a pass to the next moon the aim through the pass counted on this transfer, at the date of the plan. The trims after it do the rest.
        if (!own.Ready && lost && flight.Leg > 0 && PlanThrough.Applies(leg, to, target) && !(leg.BurnAt > now.T) && system.Find(leg.Centre) is { } about && now.T + limits.LeadDays is var at && at < leg.Arrive)
        {
            (V3 r, V3 v) = Coast(now.R, now.V, at - now.T, about.Mu);
            CraftState? Fly(V3 dv) => new CraftState(now.Centre, r, v + dv, at);
            if (Transfer(leg with { BurnAt = null }, r, target.Orbit.At(leg.Arrive).R, leg.Arrive - at, about.Mu, v) is { } arc && (Sight(system, leg with { BurnAt = null }, to, target, Fly, arc.V1 - v, about.Mu) ?? arc.V1 - v) is var change)
                own = Sent(system, leg with { BurnAt = null }, to, target, Fly(change)!.Value, change, now.Centre, at, limits, NextKind.Correction);
        }
        return own.Ready && own.Change.Length < TooFar ? own : NextBurn.No("OFF COURSE. NO BURN WITHIN 5 KM/S REACHES " + target.Name.ToUpperInvariant(), target.Name) with { MissBefore = own.MissBefore };
    }

    // The burn that ends an arrival with this speed far from the body.
    internal static double Stopping(PlanBody target, FlownStop to, double far) => target.Craft || !(target.Mu > 0.0) ? far
        : to.Ap > 0.0 ? Math.Sqrt(Math.Max(0.0, target.FarSq(far) + 2.0 * target.Mu / to.Pe)) - Math.Sqrt(2.0 * target.Mu * (1.0 / to.Pe - 1.0 / (to.Pe + to.Ap))) : 0.3 * far;

    // A transfer from the coast of the craft with both dates free, by what the burn and the arrival cost.
    private static NextBurn? Anew(PlanSystem system, FlownLeg leg, FlownStop to, PlanBody target, CraftState now, CraftLimits limits, CancellationToken stop, bool depart = false)
    {
        const int Flights = 80;
        int starts = 40;
        double mu = Mu(system, now.Centre), from = now.T + limits.LeadDays, days = leg.Arrive - leg.Depart;
        double? turn0 = Turn(now, mu);
        double wait = turn0 is { } turn ? Math.Min(turn, 3.0 * days) : days, room = 0.95 * InSphere(system, now) - limits.LeadDays;
        wait = Math.Max(limits.LeadDays, Math.Min(wait, room));
        if (depart && turn0 is { } own)
        {
            // Two crafts stand right for each other once in the time in which one gains a turn on the other.
            wait = Math.Clamp(1.1 / Math.Max(1e-6, Math.Abs(1.0 / own - 1.0 / target.Period)), own, 30.0);
            starts = (int)Math.Clamp(12.0 * wait / own, 40.0, 240.0);
        }
        FlownLeg free = leg with { BurnAt = null, Turns = 0 };
        double Cost(double t, double flight)
        {
            if (t < from || flight < 0.02 * days)
                return 1e9;
            (V3 r, V3 v) = Coast(now.R, now.V, t - now.T, mu);
            (V3 rb, V3 vb) = target.Orbit.At(t + flight);
            if (Transfer(free, r, rb, flight, mu, v) is not { } arc)
                return 1e9;
            double stopDv = Stopping(target, to, (arc.V2 - vb).Length);
            // A year is worth a little.
            return (arc.V1 - v).Length + stopDv + 1e-4 * (t + flight - now.T);
        }
        (double Cost, double T, double Flight) best = (1e8, 0.0, 0.0);
        for (int i = 0; i < starts; i++)
        {
            stop.ThrowIfCancellationRequested();
            double t = from + wait * i / (starts - 1.0);
            for (int j = 0; j < Flights; j++)
            {
                double flight = days * 0.25 * Math.Pow(12.0, j / (Flights - 1.0)), cost = Cost(t, flight);
                if (cost < best.Cost)
                    best = (cost, t, flight);
            }
        }
        if (!(best.Cost < 1e7))
            return null;
        double[] x = { best.T, best.Flight };
        foreach (double share in new[] { 0.02, 0.004 })
            x = Minimise(x, new[] { share * wait, share * best.Flight }, y => Cost(y[0], y[1]), 200, 1e-7);
        (double at, double arrive) = (x[0], x[0] + x[1]);
        FlownLeg moved = free with { Depart = at, Arrive = arrive };
        (V3 R, V3 V) s = Coast(now.R, now.V, at - now.T, mu);
        V3 guess = Unbent(moved, s.R, target.Orbit.At(arrive).R, arrive - at, mu, s.V) - s.V;
        if (Sight(system, moved, to with { T = arrive }, target, dv => new CraftState(now.Centre, s.R, s.V + dv, at), guess, mu) is not { } change)
            return null;
        return Sent(system, moved, to with { T = arrive }, target, new CraftState(now.Centre, s.R, s.V + change, at), change, now.Centre, at, limits, depart ? NextKind.Departure : NextKind.Correction) with { Arrives = arrive, Due = arrive };
    }

    // The leg that the craft flies on after a pass without a burn, with its end.
    private static (FlownLeg Leg, FlownStop To)? After(PlanFlight flight, int leg)
    {
        FlownStop at = flight.Stops[leg + 1];
        if (at.Then != Outcome.PassOn || at.FlybyDv > 1.0 || at.ByAir || at.Through.Length > 0 || at.Away.Length > 0.0 || leg + 1 >= flight.Legs.Count)
            return null;
        return Star(flight, leg + 1) ?? (flight.Legs[leg + 1], flight.Stops[leg + 2]);
    }

    // The leg about the star after a leg that only leaves a planet, with its end.
    private static (FlownLeg Leg, FlownStop To)? Star(PlanFlight flight, int leg) => flight.Stops[leg + 1].Away.Length > 0.0 && leg + 1 < flight.Legs.Count ? (flight.Legs[leg + 1], flight.Stops[leg + 2]) : null;

    private static double Mu(PlanSystem system, string centre) => centre.Length == 0 ? system.Mu : system[centre].Mu;

    // The transfer about the centre is under way: the coast meets the target.
    private static bool Coasting(PlanSystem system, FlownLeg leg, PlanBody target, in CraftState now) => target.Name != leg.Centre && Meets(system, leg, now);

    #region Coasts

    // Where the search for the nearest approach begins: with turns on the way, half a turn before the arrival.
    private static double From(FlownLeg leg, in CraftState now, double span) => leg.Turns > 0 ? Math.Max(0.0, leg.Arrive - now.T - 0.5 * span) : 0.0;

    // The transfer of a leg from a place. With turns on the way it is the one that starts most like a velocity.
    internal static (V3 V1, V3 V2)? Transfer(FlownLeg leg, V3 r, V3 to, double days, double mu, V3 like) => PlanSolver.Nearest(r, to, days, mu, like, leg.Pole != V3.Zero ? leg.Pole : null, leg.Turns);

    /// <summary>Days for one turn of the orbit, or null when it is open.</summary>
    private static double? Turn(in CraftState s, double mu) => 2.0 / s.R.Length - V3.Dot(s.V, s.V) / mu is var alpha && alpha > 0.0 ? 2.0 * Math.PI / (Math.Sqrt(mu * alpha) * alpha) / DayS : null;

    internal static (double T, double Distance) Nearest(PlanBody to, CraftState s, double mu, double from, double span)
    {
        const int Samples = 160;
        double Gap(double t) => (Coast(s.R, s.V, t, mu).R - to.Orbit.At(s.T + t).R).Length;
        double best = double.MaxValue, at = from, step = span / Samples;
        void Look(double a, double b)
        {
            double wide = (b - a) / Samples;
            for (int i = 0; i <= Samples; i++)
            {
                double t = a + i * wide, gap = Gap(t);
                if (gap < best)
                    (best, at, step) = (gap, t, wide);
            }
        }
        Look(from, from + span);
        // On a long orbit the time near the target is a small part of the whole.
        if (Turn(s, mu) is { } turn && Shape(s.R, s.V, mu) is var o && o.E > 0.3)
        {
            double pe = TimeTo(s.R, s.V, mu, o.Pe * (1.0 + 1e-12), outward: true), ap = o.Pe * (1.0 + o.E) / (1.0 - o.E), rt = to.Orbit.SemiMajor;
            if (rt < ap)
            {
                double p = o.Pe * (1.0 + o.E), width = 1.3 * TimeFromPeriapsis(o.E, o.Pe, mu, Acos((p / Math.Max(rt, o.Pe * 1.05) - 1.0) / o.E));
                for (double middle = pe - turn; middle - width < from + span; middle += turn)
                    if (middle + width > from)
                        Look(Math.Max(from, middle - width), Math.Min(from + span, middle + width));
            }
        }
        (double x, double least) = Golden(Gap, Math.Max(from, at - step), Math.Min(from + span, at + step), 40);
        return least < best ? (x, least) : (at, best);
    }

    internal static (double X, double F) Golden(Func<double, double> f, double a, double b, int steps)
    {
        const double K = 0.6180339887498949;
        double c = b - K * (b - a), d = a + K * (b - a), fc = f(c), fd = f(d);
        for (int i = 0; i < steps; i++)
        {
            if (fc < fd)
            {
                (b, d, fd) = (d, c, fc);
                c = b - K * (b - a);
                fc = f(c);
            }
            else
            {
                (a, c, fc) = (c, d, fd);
                d = a + K * (b - a);
                fd = f(d);
            }
        }
        return fc < fd ? (c, fc) : (d, fd);
    }

    /// <summary>The orbit elements that a burn needs: periapsis radius, eccentricity and normal.</summary>
    internal static (double Pe, double E, V3 Normal) Shape(V3 r, V3 v, double mu)
    {
        V3 h = V3.Cross(r, v);
        double e = (V3.Cross(v, h) * (1.0 / mu) - r.Unit()).Length;
        return (V3.Dot(h, h) / mu / (1.0 + e), e, h.Unit());
    }

    /// <summary>Days until the craft next passes a radius on its way out or in, or NaN when it never does.</summary>
    internal static double TimeTo(V3 r, V3 v, double mu, double radius, bool outward)
    {
        (double pe, double e, _) = Shape(r, v, mu);
        double p = pe * (1.0 + e), cos = (p / radius - 1.0) / Math.Max(e, 1e-12);
        if (!(Math.Abs(cos) <= 1.0))
            return double.NaN;
        double here = Math.Acos(Math.Clamp((p / r.Length - 1.0) / Math.Max(e, 1e-12), -1.0, 1.0)) * (V3.Dot(r, v) < 0.0 ? -1.0 : 1.0), there = Math.Acos(cos) * (outward ? 1.0 : -1.0);
        double days = TimeFromPeriapsis(e, pe, mu, there) - TimeFromPeriapsis(e, pe, mu, here);
        if (days < 0.0)
            days += e < 1.0 ? 2.0 * Math.PI * Math.Sqrt(Math.Pow(pe / (1.0 - e), 3.0) / mu) / DayS : double.NaN;
        return days;
    }

    /// <summary>The state about the parent after the craft has left the sphere of a body, or null when it stays.</summary>
    internal static CraftState? Leave(PlanBody b, V3 r, V3 v, double t)
    {
        double days = TimeTo(r, v, b.Mu, b.Sphere, outward: true);
        if (double.IsNaN(days))
            return null;
        (V3 r2, V3 v2) = Coast(r, v, days, b.Mu);
        (V3 rb, V3 vb) = b.Orbit.At(t + days);
        return new CraftState(b.Parent?.Name ?? "", rb + r2, vb + v2, t + days);
    }

    #endregion

    #region Aims

    /// <summary>
    /// The error of an arrival in km, across the approach: along the line to the periapsis asked for and out of its plane. Outside the sphere of a body the path is straight there, so both grow evenly with a burn.
    /// </summary>
    /// <param name="Late">How far the body moves on in the error of the time, km. Counts only for an arrival that has to keep its time.</param>
    private readonly record struct Miss(double In, double Out, double Time, double Pe, V3 Normal, bool Enters, double Late = 0.0)
    {
        public double Size => Math.Sqrt(In * In + Out * Out + Late * Late);
    }

    /// <summary>The arrival of a coast about the centre at the target, near a time.</summary>
    private static Miss Arrive(PlanSystem system, FlownLeg leg, FlownStop to, PlanBody target, V3 r, V3 v, double t, double near, double mu)
    {
        if (target.Name == leg.Centre)
            return Within(target, to, r, v, t);
        // The nearest approach, by the relative motion near it. The first guess is good, because the plan has the time. A craft that is late is past it.
        near = Math.Max(near, t);
        double at = near;
        (V3 rb, V3 vb) = (V3.Zero, V3.Zero);
        V3 d = V3.Zero, w = V3.Zero;
        for (int i = 0; i < 30; i++)
        {
            (V3 rc, V3 vc) = Coast(r, v, Math.Max(0.0, at - t), mu);
            (rb, vb) = target.Orbit.At(at);
            (d, w) = (rc - rb, vc - vb);
            double shift = Math.Clamp(-V3.Dot(d, w) / V3.Dot(w, w) / DayS, -0.1 * (near - t) - 0.01, 0.1 * (near - t) + 0.01);
            at = Math.Max(t, at + shift);
            if (Math.Abs(shift) < 1e-9)
                break;
        }
        if (target.Craft || !(target.Sphere > 0.0))
            return new Miss(d.Length, 0.0, at, d.Length, V3.Zero, false);
        if (d.Length < target.Sphere && Entering(target, r, v, t, at, d, w, mu) is { } edge)
            return Within(target, to, edge.R, edge.V, edge.T);
        // The steps have not come to the nearest approach. The offset across the way says nothing then, so the whole distance counts.
        if (Math.Abs(V3.Dot(d, w.Unit())) > Math.Max(1e3, 1e-3 * d.Length))
            return new Miss(d.Length, d.Length, at, d.Length, V3.Zero, false);
        // It passes outside: the straight line past the body stands for the bent one.
        double speed = Math.Max(1e-6, w.Length);
        return Across(target, to, d, w.Unit(), Math.Sqrt(Math.Max(1e-12, speed * speed - 2.0 * target.Mu / Math.Max(d.Length, target.Sphere))), at, d.Length, V3.Cross(d, w).Unit(), false);
    }

    /// <summary>The state about a body where a coast enters its sphere, from its place and velocity against the body at a time inside.</summary>
    private static CraftState? Entering(PlanBody target, V3 r, V3 v, double t, double at, V3 d, V3 w, double mu)
    {
        // Back along the coast to where it enters the sphere.
        double inside = at, outside = at - 1.05 * Math.Sqrt(target.Sphere * target.Sphere - V3.Dot(d, d)) / w.Length / DayS;
        double Gap(double x)
        {
            (V3 rc, _) = Coast(r, v, Math.Max(0.0, x - t), mu);
            return (rc - target.Orbit.At(x).R).Length - target.Sphere;
        }
        for (int i = 0; i < 20 && outside > t && Gap(outside) < 0.0; i++)
            outside -= 0.2 * (at - outside);
        outside = Math.Max(outside, t);
        for (int i = 0; i < 60; i++)
        {
            double middle = 0.5 * (inside + outside);
            if (Gap(middle) < 0.0)
                inside = middle;
            else
                outside = middle;
        }
        (V3 re, V3 ve) = Coast(r, v, inside - t, mu);
        (V3 rb, V3 vb) = target.Orbit.At(inside);
        return new CraftState(target.Name, re - rb, ve - vb, inside);
    }

    /// <summary>The capture at a body whose sphere is so small that the craft is at periapsis minutes after it enters. It is planned from outside. Null for other bodies and other goals.</summary>
    private static NextBurn? Ahead(FlownStop to, PlanBody target, CraftState now, Miss miss, double bear, double mu, CraftLimits limits)
    {
        if (!(to.Ap > 0.0) || to.Then == Outcome.PassOn || !miss.Enters || miss.Pe < 1.02 * target.Radius || !(miss.Time > now.T + limits.LeadDays))
            return null;
        (V3 r, V3 v) = Coast(now.R, now.V, miss.Time - now.T, mu);
        (V3 rb, V3 vb) = target.Orbit.At(miss.Time);
        if ((r - rb).Length > target.Sphere || Entering(target, now.R, now.V, now.T, miss.Time, r - rb, v - vb, mu) is not { } s || miss.Time - s.T > 0.1 + limits.LeadDays)
            return null;
        return Slow(target, s, miss.Time, to.Ap, NextKind.Capture) with { MissBefore = miss.Size, Bearable = bear };
    }

    /// <summary>The error of a coast inside the sphere of the target, or about the target itself.</summary>
    private static Miss Within(PlanBody b, FlownStop to, V3 r, V3 v, double t)
    {
        (double pe, double e, V3 normal) = Shape(r, v, b.Mu);
        double days = TimeTo(r, v, b.Mu, pe * (1.0 + 1e-12), outward: true);
        double time = t + (double.IsNaN(days) ? 0.0 : days);
        double energy = V3.Dot(v, v) - 2.0 * b.Mu / r.Length;
        if (!(energy > 1e-9) || V3.Dot(r, v) >= 0.0)
        {
            // A closed orbit, on the way back from a moon. The place of the craft now is on the line both planes share.
            V3 u = r.Unit(), wanted = Plane(to.Normal, u), side = V3.Cross(u, wanted);
            return new Miss(pe - to.Pe, to.Pe * V3.Dot(normal, side) * (V3.Dot(normal, wanted) < 0.0 ? -1.0 : 1.0), time, pe, normal, true);
        }
        // The asymptote comes from the hyperbola, and the offset from it is the miss.
        double a = b.Mu / energy;
        V3 toPe = (V3.Cross(v, V3.Cross(r, v)) * (1.0 / b.Mu) - r.Unit()).Unit(), along = V3.Cross(normal, toPe);
        double nu = Math.Acos(-1.0 / e);
        V3 s = (toPe * Math.Cos(nu) - along * Math.Sin(nu)) * -1.0;
        return Across(b, to, V3.Cross(s, normal) * (a * Math.Sqrt(e * e - 1.0)), s, Math.Sqrt(energy), time, pe, normal, true);
    }

    private static V3 Plane(V3 normal, V3 square)
    {
        V3 n = normal - square * V3.Dot(normal, square);
        return n.Length > 1e-6 ? n.Unit() : Basis(square).U;
    }

    private static Miss Across(PlanBody b, FlownStop to, V3 offset, V3 s, double vinf, double t, double pe, V3 normal, bool enters)
    {
        V3 n = Plane(to.Normal, s), towards = V3.Cross(s, n);
        double wanted = Impact(b, to.Pe, vinf);
        return new Miss(V3.Dot(offset, towards) - wanted, V3.Dot(offset, n), t, pe, normal, enters, to.Through.Length > 0 ? (t - to.T) * DayS * vinf : 0.0);
    }

    internal static double Impact(PlanBody b, double pe, double vinf) => pe * Math.Sqrt(1.0 + 2.0 * b.Mu / (pe * vinf * vinf));

    #endregion

    #region Corrections

    /// <summary>
    /// The smallest burn at one time that removes the miss, and how many km the miss moves for each km/s there, in the worst direction. With <paramref name="hold"/> the arrival keeps its time as well.
    /// </summary>
    private static (V3 Change, double Growth, Miss After)? Aim(PlanSystem system, FlownLeg leg, FlownStop to, PlanBody target, V3 r, V3 v, double t, double near, double mu, bool inside, bool hold, double speed)
        => Aim(dv => inside ? Within(target, to, r, v + dv, t) : Arrive(system, leg, to, target, r, v + dv, t, near, mu), hold || to.Through.Length > 0 ? to.T : null, speed);

    /// <param name="Fly">The arrival after a change of velocity.</param>
    /// <param name="time">The arrival time to keep, or null.</param>
    /// <param name="around">The distance of the aim from the body, km, to let the aim move around it, or 0 to keep the side asked for.</param>
    private static (V3 Change, double Growth, Miss After)? Aim(Func<V3, Miss> Fly, double? time, double speed, double around = 0.0)
    {
        bool hold = time != null;
        int rows = hold ? 3 : 2;
        double offIn = 0.0, offOut = 0.0;
        double[] Rows(Miss m) => hold ? new[] { m.In, m.Out, (m.Time - time!.Value) * DayS * speed } : new[] { m.In - offIn, m.Out - offOut };
        V3 dv = V3.Zero;
        Miss now = Fly(dv);
        double growth = 0.0;
        for (int i = 0; i < 20; i++)
        {
            double[] f = Rows(now);
            var j = new double[rows, 3];
            for (int k = 0; k < 3; k++)
            {
                V3 step = k == 0 ? new V3(StepKmS, 0.0, 0.0) : k == 1 ? new V3(0.0, StepKmS, 0.0) : new V3(0.0, 0.0, StepKmS);
                double[] up = Rows(Fly(dv + step)), down = Rows(Fly(dv - step));
                for (int q = 0; q < rows; q++)
                    j[q, k] = (up[q] - down[q]) / (2.0 * StepKmS);
            }
            if (i == 0)
                growth = Growth(j);
            if (i == 0 && around > 0.0)
            {
                // The side that takes the smallest burn from here.
                double least = double.MaxValue;
                for (int q = 0; q < 72; q++)
                {
                    double x = around * (Math.Cos(q * 5.0 * Deg) - 1.0), y = around * Math.Sin(q * 5.0 * Deg);
                    if (Least(j, new[] { now.In - x, now.Out - y }, 2) is { } there && there.Length < least)
                        (least, offIn, offOut) = (there.Length, x, y);
                }
                f = Rows(now);
            }
            if (Least(j, f, rows) is not { } change || !double.IsFinite(change.Length))
                return null;
            // Shorter steps while a full one makes it worse.
            double before = Norm(f), share = 1.0;
            bool better = false;
            for (int q = 0; q < 8; q++, share *= 0.5)
            {
                Miss tried = Fly(dv + change * share);
                if (Norm(Rows(tried)) < before)
                {
                    dv += change * share;
                    now = tried;
                    better = true;
                    break;
                }
            }
            if (!better || Norm(Rows(now)) < 1e-3)
                break;
        }
        return (dv, growth, now);
    }

    private static double Norm(double[] f) => Math.Sqrt(f.Sum(x => x * x));

    // The largest singular value of the first two rows.
    private static double Growth(double[,] j)
    {
        double a = 0.0, b = 0.0, c = 0.0;
        for (int k = 0; k < 3; k++)
        {
            a += j[0, k] * j[0, k];
            b += j[0, k] * j[1, k];
            c += j[1, k] * j[1, k];
        }
        return Math.Sqrt(0.5 * (a + c) + Math.Sqrt(0.25 * (a - c) * (a - c) + b * b));
    }

    /// <summary>The shortest vector x with J x = -f.</summary>
    private static V3? Least(double[,] j, double[] f, int rows)
    {
        // y from (J J^T) y = -f, and x = J^T y.
        var m = new double[rows, rows + 1];
        for (int a = 0; a < rows; a++)
        {
            for (int b = 0; b < rows; b++)
                for (int k = 0; k < 3; k++)
                    m[a, b] += j[a, k] * j[b, k];
            m[a, rows] = -f[a];
        }
        for (int a = 0; a < rows; a++)
        {
            int pivot = a;
            for (int b = a + 1; b < rows; b++)
                if (Math.Abs(m[b, a]) > Math.Abs(m[pivot, a]))
                    pivot = b;
            if (!(Math.Abs(m[pivot, a]) > 0.0))
                return null;
            for (int k = 0; k <= rows; k++)
                (m[a, k], m[pivot, k]) = (m[pivot, k], m[a, k]);
            for (int b = 0; b < rows; b++)
            {
                if (b == a)
                    continue;
                double q = m[b, a] / m[a, a];
                for (int k = a; k <= rows; k++)
                    m[b, k] -= q * m[a, k];
            }
        }
        double[] x = new double[3];
        for (int k = 0; k < 3; k++)
            for (int a = 0; a < rows; a++)
                x[k] += j[a, k] * m[a, rows] / m[a, a];
        return new V3(x[0], x[1], x[2]);
    }

    /// <summary>The error in km across the approach that an arrival can bear.</summary>
    internal static double Bearable(PlanBody b, FlownStop to, double vinf)
    {
        if (b.Craft)
            return 10.0;
        if (to.Through.Length > 0)
            return Math.Max(200.0, 0.02 * to.Pe);
        double high = to.Pe - b.Radius;
        double pe = to.Entry || to.ByAir ? EntryWindow.PeError(b, to.Ship, vinf, to.Pe, to.AirAp, to.AirOut.Length) : Math.Max(10.0, (to.Then == Outcome.PassOn ? 0.01 : 0.05) * high);
        if (b.Sphere > b.Radius)
            pe = Math.Min(pe, 0.2 * (b.Sphere - b.Radius));
        // The offset changes faster than the periapsis, because the body pulls the path in.
        double slope = vinf > 1e-3 ? (Impact(b, to.Pe + 1.0, vinf) - Impact(b, to.Pe, vinf)) : 1.0;
        return pe * Math.Max(1.0, slope);
    }

    /// <summary>
    /// A correction on the way. An early burn is small, because its effect has long to grow, but the error at its cutoff grows as long. So the plan is the cheapest of two burns: this one, and a
    /// trim at the first place where the cutoff error alone stays inside what the arrival can bear. A course that is far off gets an early burn, and one that is nearly right waits for that place.
    /// </summary>
    private static NextBurn Correct(PlanSystem system, FlownLeg leg, FlownStop to, PlanBody target, CraftState now, CraftLimits limits, CancellationToken stop, bool inside = false)
    {
        double mu = Mu(system, now.Centre), near = Math.Max(to.T, now.T + 1e-3);
        if (!inside && target.Name != leg.Centre)
        {
            double span = leg.Centre.Length > 0 && Turn(now, mu) is { } turn ? Math.Min(turn, InSphere(system, now)) : Math.Max(2.0 * (to.T - now.T), 0.3 * (leg.Arrive - leg.Depart));
            (double t, double distance) = Nearest(target, now, mu, From(leg, now, span), span);
            // A pass that comes too early for its leg does not count as the stop, so another one that is about as near goes first.
            double early = leg.Arrive - 0.1 * (leg.Arrive - leg.Depart) - now.T;
            if (to.Dated && leg.Turns > 0 && leg.Centre.Length > 0 && t < early && Nearest(target, now, mu, early, span) is var due && due.Distance < 2.0 * distance)
                t = due.T;
            // Turns before the date of a pass that has to keep it, the craft can come by the moon as well.
            double days = leg.Arrive - now.T, about = 0.1 * (leg.Arrive - leg.Depart);
            if (to.Dated && leg.Centre.Length > 0 && days > 0.0 && Nearest(target, now, mu, Math.Max(0.0, days - about), about + Math.Min(days, about)) is var own && own.Distance < Math.Max(3.0 * target.Sphere, 0.02 * target.Orbit.SemiMajor))
                t = own.T;
            near = now.T + t;
        }
        Miss First() => inside ? Within(target, to, now.R, now.V, now.T) : Arrive(system, leg, to, target, now.R, now.V, now.T, near, mu);
        Miss miss = First();
        double end = miss.Time;
        if (inside || target.Name == leg.Centre)
        {
            // The last place is well above the air.
            double days = TimeTo(now.R, now.V, target.Mu, Math.Max(Math.Max(3.0 * target.Radius, 1.5 * to.Pe), 1.1 * miss.Pe), outward: false);
            end = double.IsNaN(days) ? now.T : now.T + days;
        }
        else if (target.Sphere > 0.0)
            end -= Math.Min(target.Sphere > 1000.0 ? 0.1 : 0.01, 0.5 * (end - now.T)) + 1.1 * target.Sphere / Math.Max(0.1, RelativeSpeed(target, now, miss.Time, mu)) / DayS;
        // Time for the capture has to stay after the last trim, when it cannot wait for the inside of the sphere.
        if (!inside && target.Sphere < 1000.0)
            end = Math.Min(end, miss.Time - 2.5 * limits.LeadDays);
        double from = now.T + limits.LeadDays;
        // The craft has been there, so a trim of this approach has no use.
        if (!inside && !target.Craft && target.Name != leg.Centre && !(miss.Time > from) && now.T > 0.5 * (leg.Depart + leg.Arrive) && target.Orbit.At(now.T) is var body && V3.Dot(now.R - body.R, now.V - body.V) > 0.0)
            return NextBurn.No("NO CORRECTION FOUND", target.Name) with { MissBefore = Math.Max((now.R - body.R).Length, 2.0 * Math.Max(target.Sphere, 1e4)) };
        if (!(end > from) && !inside && target.Name != leg.Centre && Ahead(to, target, now, miss, Bearable(target, to, RelativeSpeed(target, now, miss.Time, mu)), mu, limits) is { } late)
            return late;
        if (!(end > from) && inside && Bearable(target, to, Math.Sqrt(Math.Max(0.0, V3.Dot(now.V, now.V) - 2.0 * mu / now.R.Length))) is var bears && miss.Size <= bears)
            return NextBurn.No("ON COURSE", target.Name) with { MissBefore = miss.Size, Bearable = bears, PeRadius = miss.Pe };
        if (!(end > from))
            return NextBurn.No(inside ? "TOO LATE TO CORRECT" : "NEXT TRIM INSIDE THE SPHERE OF INFLUENCE", target.Name) with { MissBefore = miss.Size, PeRadius = miss.Pe };

        double relative = inside || target.Name == leg.Centre ? Math.Sqrt(Math.Max(1e-6, V3.Dot(now.V, now.V) - 2.0 * target.Mu / now.R.Length)) : RelativeSpeed(target, now, miss.Time, mu);
        double bear = Bearable(target, to, target.Name == leg.Centre ? 0.0 : relative), cutoff = limits.CutoffMs / 1000.0;
        if (miss.Size <= bear && !inside && target.Name != leg.Centre && Ahead(to, target, now, miss, bear, mu, limits) is { } ahead)
            return ahead;
        if (miss.Size <= bear)
            return NextBurn.No("ON COURSE", target.Name) with { MissBefore = miss.Size, Bearable = bear, PeRadius = miss.Pe, Due = inside ? double.NaN : miss.Time };

        const int Places = 36;
        var found = new List<(double T, V3 Change, double Growth, Miss After, bool Hold)>();
        for (int i = 0; i < Places; i++)
        {
            stop.ThrowIfCancellationRequested();
            // Even steps in the logarithm of the time to go.
            double go = (near - from) * Math.Pow(Math.Max(1e-4, (near - end) / Math.Max(1e-9, near - from)), i / (Places - 1.0)), t = Math.Clamp(near - go, from, end);
            if (inside || target.Name == leg.Centre)
                t = from + (end - from) * i / (Places - 1.0);
            (V3 r, V3 v) = Coast(now.R, now.V, t - now.T, mu);
            if (Aim(system, leg, to, target, r, v, t, near, mu, inside, false, relative) is not { } free || free.After.Size > bear)
                continue;
            // The ground turns under a landing, so its time is worth a little.
            if (to.Entry && !inside && Aim(system, leg, to, target, r, v, t, near, mu, inside, true, relative) is { } held && held.After.Size <= bear && held.Change.Length < free.Change.Length + 0.02)
                found.Add((t, held.Change, free.Growth, held.After, true));
            else
                found.Add((t, free.Change, free.Growth, free.After, false));
        }
        if (found.Count == 0)
            return NextBurn.No("NO CORRECTION FOUND", target.Name) with { MissBefore = miss.Size, Bearable = bear, PeRadius = miss.Pe };
        int trim = found.FindIndex(x => x.Growth * cutoff <= 0.5 * bear);
        if (trim < 0)
            trim = Enumerable.Range(0, found.Count).MinBy(i => found[i].Growth);
        // A late burn on a slow way to a moon moves the arrival, and the capture with it.
        double[] stops = found.Select(x => inside || !(to.Ap > 0.0) || to.Then == Outcome.PassOn || target.Craft || target.Name == leg.Centre ? 0.0
            : Stopping(target, to, Coast(now.R, now.V, x.T - now.T, mu) is var (r, v) ? RelativeSpeed(target, new CraftState(now.Centre, r, v + x.Change, x.T), x.After.Time, mu) : 0.0)).ToArray();
        // What the errors of this burn cost to take out at the place of the trim.
        double Cost(int i) => found[i].Change.Length + stops[i] - stops[trim] + (i == trim ? 0.0 : (cutoff + limits.ShareError * found[i].Change.Length) * found[i].Growth / Math.Max(1e-9, found[trim].Growth));
        int best = Enumerable.Range(0, trim + 1).MinBy(Cost);
        // Two burns have to earn the second one.
        if (Cost(trim) - Cost(best) < Math.Max(2.0 * cutoff, 0.1 * Cost(best)))
            best = trim;
        // Minutes inside a very small sphere leave no time for a last trim there, and in a large one it can cost a lot. So a burn too small to be of use waits on the way until the same miss takes a larger one.
        if (!inside && (target.Sphere < 1000.0 || miss.Size / target.Sphere * relative > 0.005) && found[best].Change.Length < 2.0 * cutoff && found.FindIndex(best, x => x.Change.Length >= 2.0 * cutoff) is var later && later >= 0)
            best = later;
        var pick = found[best];
        double left = (cutoff + limits.ShareError * pick.Change.Length) * pick.Growth;
        // A burn no larger than its own error helps nobody. Closer in the same miss takes a larger one.
        if (!inside && pick.Change.Length < 2.0 * cutoff && target.Sphere > 0.0 && target.Name != leg.Centre)
            return Ahead(to, target, now, miss, bear, mu, limits) ?? NextBurn.No("ON COURSE. LAST TRIM INSIDE THE SPHERE OF INFLUENCE", target.Name) with { MissBefore = miss.Size, Bearable = bear, PeRadius = miss.Pe, Due = miss.Time };
        return new NextBurn
        {
            Kind = NextKind.Correction, Centre = now.Centre, Target = target.Name, T = pick.T, Change = pick.Change, MissBefore = miss.Size, MissAfter = left, Bearable = bear, PeRadius = pick.After.Pe,
            TrimLater = left > bear,
        };
    }

    /// <summary>
    /// The correction before a pass that has no burn. The plan has its bodies as points, and a pass makes a small error a large one. So the aim is the body after it, through the spheres on the way, and not
    /// the place that the plan has. Null when no small burn gets there, and the plan's own aim counts then.
    /// </summary>
    private static NextBurn? ThroughPass(PlanSystem system, FlownLeg way, FlownStop past, FlownLeg leg, FlownStop to, PlanBody body, CraftState now, CraftLimits limits, CancellationToken stop)
    {
        if (system.Find(leg.To) is not { } goal || !(body.Sphere > 0.0))
            return null;
        PlanBody? centre = system.Find(way.Centre);
        double mu = Mu(system, way.Centre), span = centre != null ? Turn(now, mu) ?? 400.0 : Math.Max(2.0 * (past.T - now.T), 0.3 * (way.Arrive - way.Depart));
        bool on = PlanThrough.Applies(leg, to, goal);
        // Its date is the plan's. The moon that the craft comes from is still nearer than that at first.
        double days = way.Arrive - now.T, about = 0.1 * (way.Arrive - way.Depart), near = now.T + (on && days > 0.0 ? Nearest(body, now, mu, Math.Max(0.0, days - about), about + Math.Min(days, about)) : Nearest(body, now, mu, From(way, now, span), span)).T;
        double least = Math.Min(past.Pe, body.Radius + PlanLimits.SafeAlt(body)) - 0.01 * body.Radius, enough = Math.Max(1e-3, 2.0 * limits.CutoffMs / 1000.0), last = near - 2.0 * limits.LeadDays - 1.3 * body.Sphere / RelativeSpeed(body, now, near, mu) / DayS;
        NextBurn? none = null, best = null;
        double total = double.PositiveInfinity;
        foreach (double share in new[] { 0.0, 0.5, 0.85, 0.97 })
        {
            stop.ThrowIfCancellationRequested();
            double at = now.T + Math.Max(limits.LeadDays, share * (near - now.T));
            if (!(at < last))
                break;
            (V3 r, V3 v) = Coast(now.R, now.V, at - now.T, mu);
            CraftState? In(V3 dv)
            {
                double x = near;
                (V3 d, V3 w) = (V3.Zero, V3.Zero);
                for (int i = 0; i < 20; i++)
                {
                    (V3 rc, V3 vc) = Coast(r, v + dv, x - at, mu);
                    (V3 rm, V3 vm) = body.Orbit.At(x);
                    (d, w) = (rc - rm, vc - vm);
                    double shift = -V3.Dot(d, w) / V3.Dot(w, w) / DayS, most = 0.1 * (near - at);
                    x = Math.Max(at + 1e-4, x + Math.Clamp(shift, -most, most));
                    if (Math.Abs(shift) < 1e-9)
                        break;
                }
                return d.Length < body.Sphere ? Entering(body, r, v + dv, at, x, d, w, mu) : null;
            }
            CraftState? Fly(V3 dv) => In(dv) is { } i && Leave(body, i.R, i.V, i.T) is { } o ? centre != null && leg.Centre != way.Centre ? Leave(centre, o.R, o.V, o.T) : o : null;
            double outer = Mu(system, leg.Centre), beside = RelativeSpeed(body, new CraftState(way.Centre, r, v, at), near, mu), late = 0.25 * (leg.Arrive - leg.Depart);
            Miss Far(V3 dv) => Fly(dv) is { } s ? Arrive(system, leg, to, goal, s.R, s.V, s.T, Math.Max(leg.Arrive, s.T + 0.1 * late), outer) : new Miss(1e12, 1e12, 0.0, 0.0, V3.Zero, false);
            bool dated = leg.BurnAt != null || goal.Craft;
            // From the course as it is, and from passes at several heights in the plane of the plan.
            var starts = new List<(V3 Change, double Off)> { (V3.Zero, dated ? 0.0 : Far(V3.Zero).Size) };
            foreach (double high in new[] { 0.7, 0.85, 1.0, 1.1, 1.2, 1.35, 1.5, 1.8, 2.3, 3.0, 4.0 })
            {
                double pe1 = Math.Max(least, past.Pe * high);
                if (Aim(system, way, past with { Pe = pe1 }, body, r, v, at, near, mu, false, false, beside) is { } there && there.Change.Length < 0.3 && In(there.Change) != null)
                    starts.Add((there.Change, dated ? Math.Abs(high - 1.0) : Far(there.Change).Size));
            }
            if (on)
            {
                CraftState? Safe(V3 dv) => In(dv) is { } i && Shape(i.R, i.V, body.Mu).Pe >= least ? Fly(dv) : null;
                (V3 Change, double Total)? found = PlanThrough.Least(system, leg, to, body, goal, Safe, starts.Select(x => x.Change), outer, limits.CutoffMs / 1000.0, out double without);
                if (without < 1e2 && none == null && In(V3.Zero) is { } course)
                {
                    none = NextBurn.No("ON COURSE", body.Name) with { PeRadius = Shape(course.R, course.V, body.Mu).Pe };
                    total = without;
                }
                // A burn that waits has to be worth it.
                if (found is { } sent && sent.Change.Length < 0.3 && sent.Total < total - 0.002 && In(sent.Change) is { } then)
                {
                    best = new NextBurn { Kind = NextKind.Correction, Centre = way.Centre, Target = body.Name, T = at, Change = sent.Change, PeRadius = Shape(then.R, then.V, body.Mu).Pe, TrimLater = true };
                    total = sent.Total;
                }
                continue;
            }
            // The one that comes nearest there. A burn has to take out at least half of the miss.
            V3? Rough() => starts.Where(x => x.Off < 0.25 * goal.Sphere && Math.Abs(Far(x.Change).Time - leg.Arrive) < late).OrderBy(x => x.Change.Length > 0.0 ? 2.0 * x.Off : x.Off).Select(x => (V3?)x.Change).FirstOrDefault();
            V3? sight = null;
            foreach ((V3 guess, _) in starts.OrderBy(x => x.Off).Take(3).Append(starts[0]).Distinct())
            {
                V3? one = null;
                if (dated)
                    one = Sight(system, leg, to, goal, Fly, guess, outer);
                // The date there moves with the pass: to hold it takes a burn as large as the error of the speed.
                else if (Fly(guess) != null && Aim(dv => Far(guess + dv), null, 1.0) is { } aim && aim.After.Size < Near(leg, goal) && Math.Abs(aim.After.Time - leg.Arrive) < late)
                    one = guess + aim.Change;
                if (one is { } found && (sight == null || found.Length < sight.Value.Length))
                    sight = found;
            }
            // Without an exact aim a pass that comes near the body still does: a small burn after it takes out the rest, where the next place on this leg can take a large one.
            if (sight == null && !dated && goal.Name != leg.Centre)
                sight = Rough();
            if (sight is not { } fix || fix.Length > 0.3 || In(fix) is not { } pass || Shape(pass.R, pass.V, body.Mu).Pe is var pe && pe < least)
                continue;
            if (fix.Length < enough)
            {
                none ??= NextBurn.No("ON COURSE", body.Name) with { PeRadius = pe };
                continue;
            }
            // An early burn is small for most errors, but not for all, and a burn that waits has to be worth it. What is too small to burn now can have grown to a large miss at the pass.
            if (best == null || fix.Length < 0.6 * best.Dv / 1000.0)
                best = new NextBurn { Kind = NextKind.Correction, Centre = way.Centre, Target = body.Name, T = at, Change = fix, PeRadius = pe, TrimLater = true };
        }
        return best ?? none;
    }

    // What a correction after the pass takes out for next to nothing.
    private static double Near(FlownLeg leg, PlanBody goal) => goal.Name == leg.Centre ? 200.0 : Math.Max(1e5, 0.05 * goal.Sphere);

    /// <summary>The same inside the sphere of the body, before its periapsis. Null when there is nothing to gain, and the plan's own aim counts then.</summary>
    /// <param name="centre">What the craft is about after the body, or empty for the star.</param>
    private static NextBurn? ThroughSphere(PlanSystem system, FlownStop past, FlownLeg leg, FlownStop to, PlanBody body, string centre, CraftState now, double periapsis, CraftLimits limits)
    {
        if (system.Find(leg.To) is not { } goal || goal.Craft || leg.BurnAt != null && !PlanThrough.Applies(leg, to, goal))
            return null;
        double at = now.T + limits.LeadDays, outer = Mu(system, leg.Centre), late = (leg.Centre.Length > 0 ? 0.25 : 0.1) * (leg.Arrive - leg.Depart);
        if (!(at < periapsis - limits.LeadDays))
            return NextBurn.No("NO BURN AT THIS FLYBY", body.Name) with { PeRadius = Shape(now.R, now.V, body.Mu).Pe };
        PlanBody? parent = leg.Centre != centre ? system.Find(centre) : null;
        (V3 r, V3 v) = Coast(now.R, now.V, limits.LeadDays, body.Mu);
        CraftState? Fly(V3 dv) => Leave(body, r, v + dv, at) is { } o ? parent != null ? Leave(parent, o.R, o.V, o.T) : o : null;
        Miss Far(V3 dv) => Fly(dv) is { } s ? Arrive(system, leg, to, goal, s.R, s.V, s.T, Math.Max(leg.Arrive, s.T + 0.1 * late), outer) : new Miss(1e12, 1e12, 0.0, 0.0, V3.Zero, false);
        if (Fly(V3.Zero) == null)
            return null;
        if (PlanThrough.Applies(leg, to, goal))
        {
            double low = Math.Min(Shape(r, v, body.Mu).Pe, body.Radius + PlanLimits.SafeAlt(body)) - 0.01 * body.Radius;
            CraftState? Safe(V3 dv) => Shape(r, v + dv, body.Mu).Pe >= low ? Fly(dv) : null;
            return PlanThrough.Least(system, leg, to, body, goal, Safe, new[] { Aim(dv => Within(body, past, r, v + dv, at), null, 1.0)?.Change ?? V3.Zero }, outer, limits.CutoffMs / 1000.0, out _) is { } way && way.Change.Length < 0.3
                ? new NextBurn { Kind = NextKind.Correction, Centre = body.Name, Target = goal.Name, T = at, Change = way.Change, PeRadius = Shape(r, v + way.Change, body.Mu).Pe, TrimLater = true }
                : NextBurn.No("NO BURN AT THIS FLYBY", body.Name) with { PeRadius = Shape(r, v, body.Mu).Pe };
        }
        // From the course as it is, and from the pass of the plan: more than one height can lead there, and the arrivals differ.
        (V3 Change, double Pe, double Cost)? best = null;
        double least = Math.Min(Shape(r, v, body.Mu).Pe, body.Radius + PlanLimits.SafeAlt(body)) - 0.01 * body.Radius;
        foreach (V3 start in new[] { V3.Zero, Aim(dv => Within(body, past, r, v + dv, at), null, 1.0)?.Change ?? V3.Zero }.Distinct())
        {
            if (Fly(start) == null || Aim(dv => Far(start + dv), null, 1.0) is not { } aim || aim.After.Size > Near(leg, goal) || Math.Abs(aim.After.Time - leg.Arrive) > late)
                continue;
            V3 change = start + aim.Change;
            double pe = Shape(r, v + change, body.Mu).Pe;
            if (change.Length > 0.3 || pe < least || Fly(change) is not { } s)
                continue;
            double cost = change.Length + (to.Ap > 0.0 ? Stopping(goal, to, RelativeSpeed(goal, s, aim.After.Time, outer)) : 0.0);
            if (best == null || cost < best.Value.Cost)
                best = (change, pe, cost);
        }
        if (best is not { } found)
            return null;
        return found.Change.Length < Math.Max(1e-3, 2.0 * limits.CutoffMs / 1000.0)
            ? NextBurn.No("NO BURN AT THIS FLYBY", body.Name) with { PeRadius = found.Pe }
            : new NextBurn { Kind = NextKind.Correction, Centre = body.Name, Target = goal.Name, T = at, Change = found.Change, PeRadius = found.Pe, TrimLater = true };
    }
    private static double RelativeSpeed(PlanBody target, in CraftState now, double t, double mu) => (Coast(now.R, now.V, Math.Max(0.0, t - now.T), mu).V - target.Orbit.At(t).V).Length;

    #endregion

    #region Departures

    /// <summary>The point about the centre that a leg has to reach first, and when: the target itself, or the place of the burn on the way.</summary>
    internal static (V3 P, double T) First(FlownLeg leg, PlanBody target) => leg.BurnAt is { } at ? (leg.BurnPlace, at) : (target.Orbit.At(leg.Arrive).R, leg.Arrive);

    /// <summary>
    /// The burn that brings the craft to the target beside its body. It first finds the way to the place itself, and then the small change that sets the periapsis and the plane, with the arrival time
    /// free: half a turn away no burn moves the path out of its plane, and the centre is still in reach.
    /// </summary>
    /// <param name="dearer">Takes the side and the plane asked for also when they cost much more than any other.</param>
    /// <param name="fly">The state after a change of velocity once it is about the centre of the leg, or null when it never gets there.</param>
    private static V3? Sight(PlanSystem system, FlownLeg leg, FlownStop to, PlanBody target, Func<V3, CraftState?> fly, V3 guess, double mu, bool dearer = false)
    {
        (V3 P, double T) aim = First(leg, target);
        if (Reach(dv => fly(dv) is { } s && s.T < aim.T ? Coast(s.R, s.V, aim.T - s.T, mu).R : null, aim.P, guess, leg.Turns > 0 ? 0.03 : 0.5) is not { } found)
            return null;
        if (leg.BurnAt != null || target.Craft || !(target.Sphere > 0.0) || !(to.Pe > 0.0))
            return found.Left < 1000.0 ? found.Change : null;
        if (!(found.Left < 0.5 * target.Sphere))
            return null;
        Miss Fly(V3 dv) => fly(found.Change + dv) is { } s ? Arrive(system, leg, to, target, s.R, s.V, s.T, aim.T, mu) : new Miss(1e12, 1e12, 0.0, 0.0, V3.Zero, false);
        double? time = to.Through.Length > 0 ? to.T : null;
        double speed = fly(found.Change) is { } out1 ? RelativeSpeed(target, out1, aim.T, mu) : 1.0, enough = Math.Max(100.0, 0.05 * to.Pe);
        V3? dear = null;
        if (Aim(Fly, time, speed) is { } sight && sight.After.Size < enough)
        {
            dear = found.Change + sight.Change;
            if (dear.Value.Length < 0.03 + 1.01 * found.Change.Length)
                return dear;
        }
        // Half a turn away the burn cannot pick the side of the body. The craft passes on the side that is in reach, and a correction on the way picks the plane. On the way to a moon of the body the time
        // counts more than the side, so the burn aims at the body itself.
        if (time != null)
            return found.Change;
        return Aim(Fly, null, speed, Impact(target, to.Pe, speed)) is { } any && Math.Abs(any.After.Pe - to.Pe) < enough ? found.Change + any.Change
            : dearer && dear?.Length < 0.3 + found.Change.Length ? dear : null;
    }

    /// <summary>The correction for a leg at its start outside the sphere left, km/s, or infinity. An aim from deep inside that costs more went astray: weeks from the edge, a metre per second is millions of km there.</summary>
    private static double Outside(PlanSystem system, FlownLeg leg, PlanBody target, CraftState? edge)
        => edge is { } s && First(leg, target) is var (p, at) && at > s.T && Transfer(leg, s.R, p, at - s.T, Mu(system, leg.Centre), s.V) is { } arc ? (arc.V1 - s.V).Length : double.PositiveInfinity;

    /// <summary>
    /// <see cref="Sight"/> for a leg about a planet with the arrival time moved a little where that makes the burn and the arrival cheaper: near half a turn between tilted orbits the cost changes fast
    /// with it. A leg about the star keeps its time, because the next legs count on it.
    /// </summary>
    private static (V3 Change, FlownLeg Leg)? Freed(PlanSystem system, FlownLeg leg, FlownStop to, PlanBody target, Func<V3, CraftState?> fly, Func<FlownLeg, V3> guess, double mu)
    {
        (V3 Change, FlownLeg Leg, double Cost)? best = null;
        void Try(double t, bool dearer = false)
        {
            FlownLeg moved = leg with { Arrive = t };
            if (Sight(system, moved, to, target, fly, guess(moved), mu, dearer) is not { } change || fly(change) is not { } s)
                return;
            double cost = change.Length + (t > s.T ? (Coast(s.R, s.V, t - s.T, mu).V - target.Orbit.At(t).V).Length : 0.0);
            if (best == null || cost < best.Value.Cost)
                best = (change, moved, cost);
        }
        Try(leg.Arrive);
        if (leg.Centre.Length > 0 && leg.BurnAt == null && to.Through.Length == 0 && !to.Dated)
        {
            double days = leg.Arrive - leg.Depart, middle = leg.Arrive;
            foreach (double width in new[] { 0.02, 0.004 })
            {
                for (int i = -10; i <= 10; i++)
                    if (i != 0)
                        Try(middle + width * i * days);
                middle = best?.Leg.Arrive ?? middle;
            }
        }
        if (best == null)
            Try(leg.Arrive, dearer: true);
        // Where the side costs much, or can't be had at all, the burn aims at the body itself, and a correction on the way picks the side.
        if (leg.BurnAt == null && !target.Craft && target.Sphere > 0.0 && guess(leg) is var plain && (best == null || best.Value.Change.Length > plain.Length + 0.1)
            && Reach(dv => fly(dv) is { } s && s.T < leg.Arrive ? Coast(s.R, s.V, leg.Arrive - s.T, mu).R : null, target.Orbit.At(leg.Arrive).R, plain, leg.Turns > 0 ? 0.03 : 0.5) is { } straight
            && straight.Left < 0.5 * target.Sphere && (best == null || straight.Change.Length < best.Value.Change.Length - 0.1))
            return (straight.Change, leg);
        return best is { } found ? (found.Change, found.Leg) : null;
    }

    private static V3 Unbent(FlownLeg leg, V3 r, V3 want, double days, double mu, V3 fallback) => Transfer(leg, r, want, days, mu, fallback)?.V1 ?? fallback;

    /// <summary>The change of velocity that brings a coast to a place at a time, by Newton steps on the coast itself.</summary>
    /// <param name="most">The longest step, km/s. After turns on the way many velocities reach the place, and short steps keep to the one nearest the guess.</param>
    private static (V3 Change, double Left)? Reach(Func<V3, V3?> fly, V3 want, V3 guess, double most = 0.5)
    {
        V3 dv = guess;
        if (fly(dv) is not { } p)
            return null;
        V3 off = p - want;
        for (int i = 0; i < (most < 0.5 ? 40 : 15) && off.Length > 1.0; i++)
        {
            var j = new double[3, 3];
            for (int k = 0; k < 3; k++)
            {
                V3 step = k == 0 ? new V3(StepKmS, 0.0, 0.0) : k == 1 ? new V3(0.0, StepKmS, 0.0) : new V3(0.0, 0.0, StepKmS);
                if (fly(dv + step) is not { } up || fly(dv - step) is not { } down)
                    return null;
                V3 d = (up - down) * (0.5 / StepKmS);
                (j[0, k], j[1, k], j[2, k]) = (d.X, d.Y, d.Z);
            }
            if (Least(j, new[] { off.X, off.Y, off.Z }, 3) is not { } change)
                return null;
            double share = Math.Min(1.0, most / Math.Max(1e-9, change.Length));
            bool better = false;
            for (int q = 0; q < 10; q++, share *= 0.5)
            {
                if (fly(dv + change * share) is { } next && (next - want).Length < off.Length)
                {
                    dv += change * share;
                    off = next - want;
                    better = true;
                    break;
                }
            }
            if (!better)
                break;
        }
        return (dv, off.Length);
    }

    internal static NextBurn FromOrbit(PlanSystem system, FlownLeg leg, FlownStop to, PlanBody target, CraftState now, CraftLimits limits, CancellationToken stop, bool dated = false, Func<CraftState, double, double>? again = null)
    {
        double mu = Mu(system, now.Centre), alpha = 2.0 / now.R.Length - V3.Dot(now.V, now.V) / mu;
        if (target.Name == leg.Centre)
            return NextBurn.No("NO BURN FOR THIS LEG", target.Name);
        double period = alpha > 0.0 ? 2.0 * Math.PI / (Math.Sqrt(mu * alpha) * alpha) / DayS : 0.0, from = now.T + limits.LeadDays;
        // About the star the date is the plan's. About a planet the craft picks its place on the orbit.
        double half = leg.Centre.Length == 0 ? Math.Min(FixDays, 0.02 * (leg.Arrive - leg.Depart)) : (dated ? 0.05 : 0.5) * period;
        double first = Math.Max(from, leg.Depart - half), last = Math.Max(first + 2.0 * half, leg.Depart + half);
        (V3 P, double T) aim = First(leg, target);
        double met = again?.Invoke(now, last) ?? double.PositiveInfinity;
        double Cost(double t)
        {
            if (!(aim.T - t > 1e-3) || t > met)
                return 1e9;
            (V3 r, V3 v) = Coast(now.R, now.V, t - now.T, mu);
            if (Transfer(leg, r, aim.P, aim.T - t, mu, v) is not { } arc)
                return 1e9;
            // A start inward may not go through the body.
            if (leg.Centre.Length > 0 && V3.Dot(r, arc.V1) < 0.0 && Shape(r, arc.V1, mu).Pe < system[leg.Centre].Radius + system[leg.Centre].EntryAlt)
                return 1e9;
            if (again != null && double.IsFinite(again(new CraftState(now.Centre, r, arc.V1, t), aim.T)))
                return 1e9;
            // About a planet a cheap start can meet the moon much too fast.
            return (arc.V1 - v).Length + (leg.Centre.Length > 0 && leg.BurnAt == null && to.Then != Outcome.PassOn ? Stopping(target, to, (arc.V2 - target.Orbit.At(aim.T).V).Length) : 0.0);
        }
        double at = Best(Cost, first, last, stop);
        if (!(Cost(at) < 1e8))
            return NextBurn.No("NO TRANSFER FROM THIS ORBIT", target.Name);
        (V3 R, V3 V) s = Coast(now.R, now.V, at - now.T, mu);
        V3 Guess(FlownLeg l) => First(l, target) is var p ? Unbent(l, s.R, p.P, p.T - at, mu, s.V) - s.V : V3.Zero;
        if (Freed(system, leg, to, target, dv => new CraftState(now.Centre, s.R, s.V + dv, at), Guess, mu) is not { } sent)
            return NextBurn.No("NO TRANSFER FROM THIS ORBIT", target.Name);
        V3 change = sent.Change;
        return Sent(system, sent.Leg, to, target, new CraftState(now.Centre, s.R, s.V + change, at), change, now.Centre, at, limits, NextKind.Departure);
    }

    /// <summary>The next burn from an orbit about a planet, or about the star: straight to the transfer from a round orbit, and in steps from a long one.</summary>
    private static NextBurn Onward(PlanSystem system, FlownLeg leg, FlownStop to, PlanBody target, CraftState now, CraftLimits limits, CancellationToken stop)
    {
        if (target.Craft && leg.Centre.Length > 0)
            return Anew(system, leg, to, target, now, limits, stop, depart: true) ?? FromOrbit(system, leg, to, target, now, limits, stop);
        if (leg.Centre.Length == 0 || target.Name == leg.Centre || system.Find(leg.Centre) is not { } b || Shape(now.R, now.V, b.Mu) is not { E: > 0.05 and < 1.0 })
            return FromOrbit(system, leg, to, target, now, limits, stop);
        Func<CraftState, double, double>? again = Again(system, b, target);
        if (Steps(b, leg, to, target, now, now.T + limits.LeadDays, limits, stop, again: again) is not { } s)
            return FromOrbit(system, leg, to, target, now, limits, stop);
        if (s.First == null)
        {
            // The burn the plan has on the way belongs to its own transfer, and not to this one. So do its dates.
            NextBurn go = FromOrbit(system, leg with { Depart = s.Leave, Arrive = s.Arrive, BurnAt = null }, to, target, now, limits, stop, dated: true, again: again);
            return go.Ready ? go with { Arrives = s.Arrive } : go;
        }
        // A departure that ended a little early is on its way already. One burn from there can be better than whole turns more.
        if (now.T > leg.Depart && to.Through.Length == 0 && to.Then != Outcome.PassOn && Anew(system, leg, to, target, now, limits, stop) is { } straight && straight.Change.Length < TooFar
            && (again == null || double.IsPositiveInfinity(again(now, straight.T))))
        {
            (V3 r, V3 v) = Coast(now.R, now.V, straight.T - now.T, b.Mu);
            (V3 r2, V3 v2) = Coast(r, v + straight.Change, straight.Arrives - straight.T, b.Mu);
            if (straight.Change.Length + Stopping(target, to, (v2 - target.Orbit.At(straight.Arrives).V).Length) + DayKmS * (straight.Arrives - now.T) < s.Cost - 0.01)
                return straight;
        }
        return new NextBurn { Kind = NextKind.Phasing, Centre = b.Name, Target = target.Name, T = s.At, Change = s.First.Value, PeRadius = s.Pe, ApRadius = s.Ap, Due = s.Arrive, TrimLater = true };
    }

    /// <summary>The cheapest way found from a long orbit to a moon.</summary>
    /// <param name="First">The burn before the transfer, or null when the transfer is next.</param>
    private readonly record struct Way(double Cost, V3? First, double At, double Leave, double Arrive, double Pe, double Ap);

    // What a day about the planet is worth, km/s, and one between the pass of a moon and the date that the leg about the star after it counts on.
    internal const double DayKmS = 3e-4, DateKmS = 3e-3;

    // A stop with what comes after it, for a moon that the craft passes on its way out of the planet.
    private static FlownStop At(PlanFlight flight, int stop) => flight.Stops[stop] is { Then: Outcome.PassOn } pass && stop + 1 < flight.Stops.Count ? pass with { Beyond = flight.Stops[stop + 1].Away } : flight.Stops[stop];

    // The burn at the pass of a moon that leaves the planet as the leg about the star needs it, km/s.
    private static double Beyond(PlanBody b, PlanBody moon, FlownStop to, V3 arrive, double t)
    {
        (V3 r, V3 v) = moon.Orbit.At(t);
        double least = 10.0;
        foreach (int side in new[] { -1, 1 })
        {
            if (PlanHyperbola.Out(b, r, to.Beyond, side) is { } way)
                least = Math.Min(least, 1e-3 * PlanCosts.Flyby(moon, arrive, way.V - v, to.Pe - moon.Radius).Dv);
        }
        return least + DateKmS * Math.Abs(t - to.T);
    }
    // What a burn more has to save, km/s. Each one is work for the pilot.
    private const double Another = 0.01;

    /// <summary>The burn at the moon of a way, km/s. One that is passed on the way to the star has to send the craft on: far from its date and on the wrong side of the orbit nothing does.</summary>
    internal static double AtMoon(PlanBody b, PlanBody moon, FlownStop to, V3 against, double at) => to.Beyond.Length > 0.0 ? Beyond(b, moon, to, against, at)
        : against.Length is var v && to.Ap > 0.0 ? Math.Abs(Math.Sqrt(Math.Max(0.0, moon.FarSq(v) + 2.0 * moon.Mu / to.Pe)) - Math.Sqrt(2.0 * moon.Mu * (1.0 / to.Pe - 1.0 / (to.Pe + to.Ap)))) : 0.0;

    /// <summary>What the cheapest way from a long orbit to a moon costs with its arrival and its days, km/s, whatever the plan has. Infinity when there is none.</summary>
    internal static double Cheapest(PlanSystem system, PlanBody b, FlownLeg leg, FlownStop to, PlanBody target, CraftState now, CraftLimits limits, CancellationToken stop)
        => Steps(b, leg, to, target, now, now.T + limits.LeadDays, limits, stop, again: Again(system, b, target))?.Cost ?? double.PositiveInfinity;

    /// <summary>The apoapsis for a capture at another time than the plan's, with which the first orbits that the plan waits in still end at their date.</summary>
    private static double Kept(PlanBody b, PlanLead lead, double at, double pe, double planned)
    {
        double turns = (lead.To - lead.From) * DayS / (2.0 * Math.PI * Math.Sqrt(Math.Pow(0.5 * (lead.Pe + lead.Ap), 3.0) / b.Mu));
        if (!(turns > 0.0) || !(lead.To > at))
            return planned;
        double ap = 2.0 * Math.Cbrt(b.Mu * Math.Pow((lead.To - at) * DayS / (turns * 2.0 * Math.PI), 2.0)) - pe;
        return ap > 0.6 * lead.Ap && ap < 1.6 * lead.Ap && ap < 0.95 * b.Sphere ? ap : planned;
    }

    /// <summary>The apoapsis for a capture that has the moon in its place afterwards, at the least cost of the capture and what follows.</summary>
    private static double Settle(PlanBody b, FlownLeg next, FlownStop to, PlanBody moon, CraftState now, double at, double planned, CraftLimits limits, CancellationToken stop)
    {
        (V3 r, V3 v) = Coast(now.R, now.V, at - now.T, b.Mu);
        double rp = r.Length, speed = Math.Sqrt(2.0 * b.Mu * (1.0 / rp - 1.0 / (rp + planned)));
        V3 flat = (v - r.Unit() * V3.Dot(v, r.Unit())).Unit();
        return Steps(b, next, to, moon, new CraftState(b.Name, r, flat * speed, at), at, limits, stop, v.Length) is { } s ? s.Ap : planned;
    }

    /// <summary>
    /// The transfer itself at one of the next periapses; or first a burn at apoapsis that lifts the periapsis and turns the orbit to the plane of the transfer; or before that one a burn at periapsis
    /// that moves the apoapsis, so that the moon stands right.
    /// </summary>
    /// <param name="again">See <see cref="Again"/>. A way that meets this moon does not count.</param>
    /// <param name="arriving">The speed at periapsis before a capture there, km/s, when the orbit is not there yet: only the ways that start with that burn count.</param>
    private static Way? Steps(PlanBody b, FlownLeg leg, FlownStop to, PlanBody target, CraftState now, double from, CraftLimits limits, CancellationToken stop, double arriving = 0.0, bool trims = true, Func<CraftState, double, double>? again = null)
    {
        stop.ThrowIfCancellationRequested();
        double mu = b.Mu;
        (double pe, double e, V3 normal) = Shape(now.R, now.V, mu);
        double ap = pe / (1.0 - e) * (1.0 + e), rm = target.Orbit.SemiMajor;
        V3 toPe = (V3.Cross(now.V, V3.Cross(now.R, now.V)) * (1.0 / mu) - now.R.Unit()).Unit();
        double Period(double rp, double ra) => 2.0 * Math.PI * Math.Sqrt(Math.Pow(0.5 * (rp + ra), 3.0) / mu) / DayS;
        double Speed(double r, double other) => Math.Sqrt(2.0 * mu * (1.0 / r - 1.0 / (r + other)));
        bool capture = arriving > 0.0;
        // How long the transfer takes. A leg of the plan that starts far out on the way in is longer than that.
        double days = Math.Max(0.05, Math.Min(leg.Arrive - Math.Max(leg.Depart, leg.BurnAt ?? leg.Depart), 0.5 * Period(pe, Math.Max(pe, rm))));
        double turn = Period(pe, ap), atPe = capture ? now.T : now.T + TimeTo(now.R, now.V, mu, pe * (1.0 + 1e-12), outward: true);
        while (atPe - turn > from)
            atPe -= turn;
        while (atPe < from)
            atPe += turn;
        double atAp = atPe - 0.5 * turn > from ? atPe - 0.5 * turn : atPe + 0.5 * turn, latest = Math.Max(leg.Depart + turn, from + 4.0 * turn), met = again?.Invoke(now, latest) ?? double.PositiveInfinity;
        bool Free(V3 r, V3 v, double t, double until) => again == null || double.IsPositiveInfinity(again(new CraftState(b.Name, r, v, t), until));
        Way? best = null;
        void Take(in Way w)
        {
            if (best == null || w.Cost < best.Value.Cost)
                best = w;
        }
        // The transfer from periapsis at rq.
        (V3 V1, double Moon)? Arc(double rq, double t, double d)
        {
            (V3 r, V3 v) = target.Orbit.At(t + d);
            return Transfer(leg, toPe * rq, r, d, mu, now.V) is { } arc && Shape(toPe * rq, arc.V1, mu).Pe > 0.98 * pe ? (arc.V1, AtMoon(b, target, to, arc.V2 - v, t + d)) : null;
        }
        // The transfer next.
        V3 along = V3.Cross(normal, toPe) * Speed(pe, ap);
        for (double t = atPe; t < latest && !capture; t += turn)
        {
            double Now(double d) => Arc(pe, t, d) is { } a ? (a.V1 - along).Length + a.Moon + DayKmS * (t + d - now.T) : 1e6;
            // With the periapsis near the moon's orbit the arc is as long as it takes to meet the moon, and not as long as the plan's. Half a turn of the moon covers that.
            double shortest = 0.1 * days, longest = Math.Max(3.0 * days, 0.5 * target.Period);
            int count = (int)Math.Ceiling(Math.Log(longest / shortest) / Math.Log(1.12));
            (double least, double at) = (double.MaxValue, days);
            for (int i = 0; i <= count; i++)
            {
                double d = shortest * Math.Pow(longest / shortest, (double)i / count), c = Now(d);
                if (c < least)
                    (least, at) = (c, d);
            }
            (double x, double f) = Golden(Now, at / 1.12, at * 1.12, 20);
            double after = f < least ? x : at;
            if (Math.Min(f, least) < 1e5 && t < met && Free(toPe * pe, Arc(pe, t, after)!.Value.V1, t, t + after))
                Take(new Way(Math.Min(f, least), null, t, t, t + after, pe, ap));
            // Or on the way in: a small burn there moves the time at the moon, where one at periapsis has only hours left for it.
            double Inward(double start, double arrive)
            {
                if (!(start >= from && start < t && start < met && arrive - start > 0.01))
                    return 1e6;
                (V3 r, V3 v) = Coast(now.R, now.V, start - now.T, mu);
                (V3 there, V3 its) = target.Orbit.At(arrive);
                return InwardStart.Transfer(r, v, there, arrive - start, mu, leg.Pole != V3.Zero ? leg.Pole : null, leg.Turns, 0.98 * pe) is { } arc ? (arc.V1 - v).Length + AtMoon(b, target, to, arc.V2 - its, arrive) + DayKmS * (arrive - now.T) : 1e6;
            }
            double inward = Math.Min(t - from, 0.5 * turn);
            bool FreeInward(double start, double arrive)
            {
                (V3 r, V3 v) = Coast(now.R, now.V, start - now.T, mu);
                return again == null || Transfer(leg, r, target.Orbit.At(arrive).R, arrive - start, mu, v) is { } arc && Free(r, arc.V1, start, arrive);
            }
            (double Cost, double Start, double Arrive) early = (1e5, 0.0, 0.0);
            foreach ((double start, double arrive) in InwardStart.Tries(t, inward, target))
            {
                if (Inward(start, arrive) is var c && c < early.Cost && FreeInward(start, arrive))
                    early = (c, start, arrive);
            }
            if (early.Cost < 1e5)
            {
                double[] y = { early.Start, early.Arrive };
                foreach (double share in new[] { 1.0, 0.1 })
                    y = Minimise(y, new[] { share * 0.1 * (t - early.Start), share * target.Period / InwardStart.Meetings }, z => Inward(z[0], z[1]), 150, 1e-7);
                if (!FreeInward(y[0], y[1]))
                    y = new[] { early.Start, early.Arrive };
                Take(new Way(Inward(y[0], y[1]), null, y[0], y[0], y[1], pe, ap));
            }
        }

        // A burn at apoapsis first. With a trim the apoapsis is another one, and the burns start at the periapsis before it.
        (double Cost, V3 Plane, double T)? Turned(double ra, double rq, double d, int k, bool trim)
        {
            if (!(rq >= 0.98 * pe && rq <= ra && ra < 0.95 * b.Sphere && d > 0.01))
                return null;
            double middle = trim ? atPe + 0.5 * Period(pe, ra) : atAp, t = middle + (k + 0.5) * Period(rq, ra);
            if (Arc(rq, t, d) is not { } a)
                return null;
            V3 n = V3.Cross(toPe, a.V1);
            if (!(n.Length > 1e-9))
                return null;
            n = n.Unit();
            double turned = (n * Speed(ra, rq) - normal * Speed(ra, pe)).Length, go = (a.V1 - V3.Cross(n, toPe) * Speed(rq, ra)).Length, trimmed = capture ? Math.Abs(arriving - Speed(pe, ra)) : trim ? Math.Abs(Speed(pe, ra) - Speed(pe, ap)) : 0.0;
            return (trimmed + turned + go + a.Moon + DayKmS * (t + d - now.T), n, t);
        }
        // Where an orbit meets the plane of the moon as far out as the moon is, and how far the moon is from there at that time, rad.
        V3 z = target.Orbit.Normal;
        double up = V3.Dot(toPe, z), flat = Math.Sqrt(Math.Max(0.0, 1.0 - up * up));
        (double Off, double Days)? Meets(double ra, double rq, int k, bool trim)
        {
            double ec = (ra - rq) / (ra + rq), far = (rq * (1.0 + ec) / rm - 1.0) / Math.Max(ec, 1e-9);
            if (!(Math.Abs(far) < 1.0) || !(ra < 0.95 * b.Sphere))
                return null;
            double sin = Math.Sqrt(1.0 - far * far), rise = -up * far / sin;
            if (flat < 1e-6 || Math.Abs(rise) > flat)
                return null;
            V3 q = (z - toPe * up) * (rise / (flat * flat)) + V3.Cross(z, toPe) * (Math.Sqrt(flat * flat - rise * rise) / (flat * flat)), place = toPe * far + q * sin;
            double go = TimeFromPeriapsis(ec, rq, mu, Acos(far)), middle = trim ? atPe + 0.5 * Period(pe, ra) : atAp;
            V3 moon = target.Orbit.At(middle + (k + 0.5) * Period(rq, ra) + go).R;
            return (Math.Atan2(V3.Dot(z, V3.Cross(moon, place)), V3.Dot(moon, place)), go);
        }
        var moved = new List<(double Cost, double Ra, double Leave, double Arrive)>();
        foreach (bool trim in capture ? new[] { true } : trims ? new[] { false, true } : new[] { false })
        {
            for (int k = 0; k < 6 && atAp + k * turn < latest && (trim ? atPe : atAp) < met; k++)
            {
                stop.ThrowIfCancellationRequested();
                var starts = new List<(double Cost, double Ra, double Rq, double D)>();
                void Start(double ra, double rq, double d)
                {
                    if (Turned(ra, rq, d, k, trim) is { } w)
                        starts.Add((w.Cost, ra, rq, d));
                }
                // The moon stands right where the angle passes zero along the number that sets the time.
                void Scan(int count, Func<int, (double Ra, double Rq)> at)
                {
                    (double Off, double Days)? last = null;
                    for (int i = 0; i <= count; i++)
                    {
                        (double ra, double rq) = at(i);
                        var m = Meets(ra, rq, k, trim);
                        if (m is { } here && last is { } before && here.Off * before.Off <= 0.0 && Math.Abs(here.Off - before.Off) < 2.0)
                        {
                            double w = Math.Abs(before.Off) / Math.Max(1e-12, Math.Abs(before.Off) + Math.Abs(here.Off));
                            (double ra0, double rq0) = at(i - 1);
                            Start(ra0 + w * (ra - ra0), rq0 + w * (rq - rq0), before.Days + w * (here.Days - before.Days));
                        }
                        last = m;
                    }
                }
                double Lifted(double share) => pe + share * Math.Max(0.0, Math.Min(rm, ap) - pe);
                if (trim)
                {
                    // Far apart in time, a turn of the moon is a small change of the apoapsis.
                    const double Range = 1.3;
                    foreach (double share in new[] { 0.0, 0.3, 0.5, 0.65, 0.8, 0.9, 0.96, 0.985, 0.997 })
                        Scan(240, i => (Math.Min(ap * Math.Pow(Range, i / 120.0 - 1.0), 0.94 * b.Sphere), Lifted(share)));
                }
                else
                    Scan(400, i => (ap, Lifted(0.999 * Math.Sqrt(i / 400.0))));
                for (int i = 0; i <= 10; i++)
                    foreach (double d in new[] { 0.1, 0.3, 1.0, 2.0 })
                        Start(ap, Lifted(0.999 * i / 10.0), days * d);
                starts.Sort((x, y) => x.Cost.CompareTo(y.Cost));
                foreach ((double cost, double ra, double rq, double d) in starts.Take(4))
                {
                    if (best != null && cost > 1.8 * best.Value.Cost)
                        break;
                    double Cost(double[] x) => Turned(trim ? ra * (1.0 + x[2]) : ra, rq + x[1] * rm, d * Math.Exp(x[0]), k, trim) is { } w ? w.Cost : 1e6;
                    double[] step = trim ? new[] { 0.05, -0.005, 0.002 } : new[] { 0.05, -0.005 }, y = new double[step.Length];
                    for (int i = 0; i < 3; i++)
                        y = Minimise(y, step.Select(s => s / Math.Pow(4.0, i)).ToArray(), Cost, 200, 1e-7);
                    (double ra2, double rq2, double d2) = (trim ? ra * (1.0 + y[2]) : ra, rq + y[1] * rm, d * Math.Exp(y[0]));
                    if (Turned(ra2, rq2, d2, k, trim) is not { } done)
                        continue;
                    if (trim)
                    {
                        moved.Add((done.Cost, ra2, done.T, done.T + d2));
                        continue;
                    }
                    double at = atAp;
                    V3 after = V3.Cross(done.Plane, toPe) * -Speed(ra2, rq2);
                    V3 burn = after - Coast(now.R, now.V, at - now.T, mu).V;
                    // A burn that does nothing is no step.
                    if (burn.Length > 5e-4 && Free(Coast(now.R, now.V, at - now.T, mu).R, after, at, done.T))
                        Take(new Way(done.Cost + Another, burn, at, done.T, done.T + d2, rq2, ra2));
                }
            }
        }
        // The apoapsis of the plan suits a start on the way in, which is not among these.
        if (capture)
            moved.Add((0.0, ap, leg.Depart, leg.Arrive));
        // A burn at periapsis ends a little off, and on a long orbit that moves the time at the moon by days. So each way counts with what follows from both sides of the error.
        moved.Sort((x, y) => x.Cost.CompareTo(y.Cost));
        var tried = new List<double>();
        foreach ((double cost, double ra, double t, double arrive) in moved)
        {
            if (tried.Count == (capture ? 6 : 5) || (best != null && cost > best.Value.Cost))
                break;
            if (tried.Any(x => Math.Abs(x / ra - 1.0) < 2e-3))
                continue;
            tried.Add(ra);
            double before = capture ? arriving : Speed(pe, ap), speed = Speed(pe, ra), burn = Math.Abs(speed - before), off = 0.7 * (limits.CutoffMs / 1000.0 + limits.ShareError * burn), sum = 0.0;
            foreach (double sign in new[] { -1.0, 1.0 })
            {
                var orbit = new CraftState(b.Name, toPe * pe, V3.Cross(normal, toPe) * (speed + sign * off), atPe);
                sum += 0.5 * (Shape(orbit.R, orbit.V, mu).E < 1.0 && Steps(b, leg, to, target, orbit, atPe + 1e-3, limits, stop, trims: false, again: again) is { } s ? s.Cost : 1e3);
            }
            if (burn > 5e-4)
                Take(new Way(burn + sum + DayKmS * (atPe - now.T) + (capture ? 0.0 : Another), V3.Cross(normal, toPe) * speed - Coast(now.R, now.V, atPe - now.T, mu).V, atPe, t, arrive, pe, ra));
        }
        return best;
    }

    /// <summary>The burn on the way to a body, from where the craft will be at its time.</summary>
    private static NextBurn OnTheWay(PlanSystem system, FlownLeg leg, FlownStop to, PlanBody target, CraftState now, CraftLimits limits, CancellationToken stop)
    {
        double mu = Mu(system, now.Centre), at = Math.Max(leg.BurnAt!.Value, now.T + limits.LeadDays);
        FlownLeg rest = leg with { BurnAt = null };
        (V3 R, V3 V) s = Coast(now.R, now.V, at - now.T, mu);
        if ((PlanThrough.Applies(leg, to, target) ? PlanThrough.ToBurn(system, leg, to, target, now, mu, limits) : ToBurnPlace(leg, target, now, s.R, mu, limits)) is { } early)
            return early;
        CraftState? Burnt(V3 dv) => new CraftState(now.Centre, s.R, s.V + dv, at);
        // A craft that is not quite on the planned coast needs another burn than the plan has.
        if ((Sight(system, rest, to, target, Burnt, leg.BurnChange, mu) ?? Sight(system, rest, to, target, Burnt, Unbent(rest, s.R, First(rest, target).P, leg.Arrive - at, mu, s.V + leg.BurnChange) - s.V, mu, dearer: true)) is not { } change
            // To a moon the burn can aim at the moon itself. The corrections after it pick the side.
            && !(PlanThrough.Applies(rest, to, target) && Transfer(rest, s.R, target.Orbit.At(leg.Arrive).R, leg.Arrive - at, mu, s.V + leg.BurnChange) is { } plain && (change = plain.V1 - s.V).Length < 2.0 * leg.BurnChange.Length + 0.05))
            return NextBurn.No("NO WAY ON FROM THE BURN PLACE", target.Name);
        return Sent(system, rest, to, target, new CraftState(now.Centre, s.R, s.V + change, at), change, now.Centre, at, limits, NextKind.DeepSpace);
    }

    /// <summary>
    /// A correction towards the place of the burn on the way, when the craft will be so far from it that the burn and the arrival after it cost more. A burn shortly before a body is like that: a small offset
    /// there is another arrival speed. Null when it is not worth it.
    /// </summary>
    private static NextBurn? ToBurnPlace(FlownLeg leg, PlanBody target, CraftState now, V3 there, double mu, CraftLimits limits)
    {
        double burn = leg.BurnAt!.Value, from = now.T + limits.LeadDays;
        if (!(burn > from + 10.0 * limits.LeadDays) || leg.BurnPlace.Length == 0.0)
            return null;
        V3 aim = target.Orbit.At(leg.Arrive).R;
        V3 after = Coast(now.R, now.V, burn - now.T, mu).V + leg.BurnChange;
        if (Transfer(leg, leg.BurnPlace, aim, leg.Arrive - burn, mu, after) is not { } planned || Transfer(leg, there, aim, leg.Arrive - burn, mu, after) is not { } then)
            return null;
        (V3 r, V3 v) = Coast(now.R, now.V, from - now.T, mu);
        if (Reach(dv => Coast(r, v + dv, burn - from, mu).R, leg.BurnPlace, V3.Zero) is not { } way || way.Left > 1000.0)
            return null;
        double harm = 0.5 * (then.V2 - planned.V2).Length, cost = way.Change.Length;
        return cost > 2.0 * limits.CutoffMs / 1000.0 && cost < 0.5 * harm
            ? new NextBurn { Kind = NextKind.Correction, Centre = now.Centre, Target = target.Name, T = from, Change = way.Change, MissBefore = (there - leg.BurnPlace).Length, MissAfter = (limits.CutoffMs / 1000.0 + limits.ShareError * cost) * (burn - from) * DayS }
            : null;
    }

    /// <summary>The burn that leaves a body for a place far away, from the orbit about it or at a flyby.</summary>
    private static NextBurn Escape(PlanSystem system, FlownLeg leg, FlownStop to, PlanBody here, PlanBody target, CraftState now, CraftLimits limits, CancellationToken stop, double? fixedAt = null, (FlownLeg Leg, FlownStop To)? on = null)
    {
        double mu = here.Mu, outer = Mu(system, leg.Centre), alpha = 2.0 / now.R.Length - V3.Dot(now.V, now.V) / mu, from = now.T + limits.LeadDays;
        bool bound = alpha > 0.0 && Shape(now.R, now.V, mu) is var o && o.Pe / (1.0 - o.E) * (1.0 + o.E) < here.Sphere;
        double period = bound ? 2.0 * Math.PI / (Math.Sqrt(mu * alpha) * alpha) / DayS : 0.0;
        bool home = target.Name == leg.Centre;
        // The legs know the velocity at the edge of the sphere, where the body still bends the path.
        V3 Away(V3 r, V3 edge)
        {
            V3 far = here.Far(edge), v = Outbound(r, far, mu);
            if (!(here.Sphere > r.Length))
                return v;
            for (int i = 0; i < 4 && Edge(r, v) is { } at; i++)
            {
                far = (far + (edge - at) * (far.Length / edge.Length)).Unit() * far.Length;
                v = Outbound(r, far, mu);
            }
            return v;
        }
        V3? Edge(V3 r, V3 v) => TimeTo(r, v, mu, here.Sphere, outward: true) is var days && double.IsFinite(days) ? Coast(r, v, days, mu).V : null;
        V3 wanted = leg.Leaving;
        // The velocity far away that the leg needs when it starts at t.
        V3 Needs(double t, FlownLeg? other = null)
        {
            if (to.Away.Length > 0.0)
            {
                // From where the moon is then, past the planet to the velocity of the leg after this one.
                (V3 rm, V3 vm) = here.Orbit.At(t);
                V3[] ways = new[] { -1, 1 }.Select(side => PlanHyperbola.Out(target, rm, to.Away, side)).Where(w => w != null).Select(w => w!.Value.V - vm).ToArray();
                return ways.Length > 0 ? ways.MinBy(w => (w - wanted).Length) : wanted;
            }
            if (home)
                return wanted;
            (V3 rb, V3 vb) = here.Orbit.At(t);
            (V3 p, double at) = First(other ?? leg, target);
            return at - t > 1e-3 && Transfer(leg, rb, p, at - t, outer, vb + wanted) is { } arc ? arc.V1 - vb : wanted;
        }
        double best = fixedAt ?? 0.0;
        string leaving = "LEAVING " + here.Name.ToUpperInvariant() + ". CORRECTION AFTER THE SPHERE OF INFLUENCE";
        if (!bound && fixedAt == null)
        {
            // The departure burn can have ended early, as with a stage that burnt out. The rest of it is cheapest close to the body, so there is less time to get ready.
            double soon = now.T + 0.6 * limits.LeadDays;
            if (Leave(here, now.R, now.V, now.T) is not { } gone || !(gone.T > soon))
                return NextBurn.No(leaving, target.Name);
            V3 far = Edge(now.R, now.V) ?? now.V, needs = Needs(now.T);
            (V3 rs, V3 vs) = Coast(now.R, now.V, soon - now.T, mu);
            // Before the periapsis there is still a better place to come.
            if (V3.Dot(rs, vs) <= 0.0 && TimeTo(now.R, now.V, mu, Shape(now.R, now.V, mu).Pe * (1.0 + 1e-12), outward: true) is var low && double.IsFinite(low) && now.T + low < gone.T)
            {
                soon = now.T + low;
                (rs, vs) = Coast(now.R, now.V, low, mu);
            }
            double rest = (Away(rs, needs) - vs).Length, after = (needs - far).Length;
            if (!(rest > 0.02) || !(rest < after - Math.Max(0.02, 0.05 * after)))
                return NextBurn.No(leaving, target.Name);
            best = soon;
        }
        else if (fixedAt == null)
        {
            // An orbit of days that a burn cut short left moves the date, and the way out with it.
            bool drifts = period > 0.5;
            double first = Math.Max(from, leg.Depart - 0.5 * period);
            V3 v = Needs(first + 0.5 * period);
            // On a long orbit the turn to the plane of the way out is cheap at the apoapsis before.
            if (Shape(now.R, now.V, mu) is { E: > 0.05 } held && !home)
            {
                double far = held.Pe / (1.0 - held.E) * (1.0 + held.E), at = now.T + TimeTo(now.R, now.V, mu, held.Pe * (1.0 + 1e-12), outward: true) + 0.5 * period;
                if (at - period > from)
                    at -= period;
                at += period * Math.Floor(Math.Max(0.0, leg.Depart - 0.25 * period - at) / period);
                V3 toPe = (V3.Cross(now.V, V3.Cross(now.R, now.V)) * (1.0 / mu) - now.R.Unit()).Unit();
                if (at > from && PlanLeave.Turned(here, toPe, held.Normal, held.Pe, far, drifts ? Needs(at + 0.5 * period) : v) is { TurnDv: > 5.0 } way && (way.TurnDv + way.LeaveDv < 1000.0 * Cost(Best(Cost, first, first + period, stop)) - 5.0))
                {
                    V3 slow = Coast(now.R, now.V, at - now.T, mu).V;
                    return new NextBurn { Kind = NextKind.Phasing, Centre = now.Centre, Target = target.Name, T = at, Change = V3.Cross(toPe, way.Normal) * slow.Length - slow, PeRadius = held.Pe, ApRadius = far, TrimLater = true };
                }
            }
            double Cost(double t)
            {
                (V3 r, V3 v0) = Coast(now.R, now.V, t - now.T, mu);
                V3 v1 = Away(r, drifts ? Needs(t) : v);
                if (V3.Dot(r, v1) < 0.0 && Shape(r, v1, mu).Pe < here.Radius + here.EntryAlt)
                    return 1e9;
                return (v1 - v0).Length;
            }
            best = Best(Cost, first, first + period, stop);
            if (!(Cost(best) < 1e8))
                return NextBurn.No("NO WAY OUT FROM THIS ORBIT", target.Name);
            // A moon in the way bends the path or stops it. It moves on in a day or two, which is little on the way to another body.
            if (!home && leg.Centre != now.Centre)
            {
                for (int k = 0; k * period < 3.0 && k < 60; k++)
                {
                    (V3 r, V3 v0) = Coast(now.R, now.V, best + k * period - now.T, mu);
                    if (Cost(best + k * period) < Cost(best) + 0.05 && !MoonInTheWay(system, here, r, Away(r, drifts ? Needs(best + k * period) : v), best + k * period))
                    {
                        best += k * period;
                        break;
                    }
                }
            }
        }
        (V3 R, V3 V) s = Coast(now.R, now.V, best - now.T, mu);
        V3 guess = Away(s.R, Needs(best)) - s.V, change = guess;
        if (on is { } star)
        {
            // Through the sphere of the planet to the next body: the craft is weeks inside it, and the legs meet at a point.
            PlanBody goal = system[star.Leg.To];
            CraftState? Out(V3 dv) => Leave(here, s.R, s.V + dv, best) is { } o ? Leave(target, o.R, o.V, o.T) : null;
            if (Sight(system, star.Leg, star.To, goal, Out, guess, Mu(system, star.Leg.Centre)) is { } through && through.Length < guess.Length + Outside(system, star.Leg, goal, Out(guess)))
                change = through;
            // A pass on the wrong side of the orbit of the moon, as after a capture that missed the first pass. No burn there is the one of the plan.
            if (fixedAt != null && change.Length > TooFar)
                return NextBurn.No("OFF COURSE. NO BURN WITHIN 5 KM/S REACHES " + goal.Name.ToUpperInvariant(), goal.Name);
            return new NextBurn { Kind = fixedAt == null ? NextKind.Departure : NextKind.Flyby, Centre = now.Centre, Target = target.Name, T = best, Change = change, TrimLater = true };
        }
        if (home)
        {
            // Back down to the planet of a moon: the periapsis and the plane there are the aim.
            Miss Fly(V3 dv) => Leave(here, s.R, s.V + dv, best) is { } outside ? Within(target, to, outside.R, outside.V, outside.T) : new Miss(1e9, 1e9, 0.0, 0.0, V3.Zero, false);
            if (Aim(dv => Fly(guess + dv), null, 1.0) is not { } back)
                return NextBurn.No("NO WAY OUT FROM THIS ORBIT", target.Name);
            change = guess + back.Change;
            Miss end = back.After;
            return end.Size > 200.0 ? NextBurn.No("NO WAY OUT FROM THIS ORBIT", target.Name) : new NextBurn { Kind = NextKind.Departure, Centre = now.Centre, Target = target.Name, T = best, Change = change, PeRadius = end.Pe, TrimLater = true };
        }
        // What the arrival costs, for a goal that stops there.
        double Stops(V3 v, double t) => to.Then == Outcome.PassOn ? 0.0 : Stopping(target, to, (v - target.Orbit.At(t).V).Length);
        if (fixedAt != null && leg.BurnAt is { } later && later > best)
        {
            // The burn far out can take a part of this one. Together they are the least that still meets the target in time.
            double Both(V3 dv)
            {
                if (Leave(here, s.R, s.V + dv, best) is not { } o || o.T >= later)
                    return 1e6;
                (V3 r, V3 v) = Coast(o.R, o.V, later - o.T, outer);
                return Transfer(leg, r, target.Orbit.At(leg.Arrive).R, leg.Arrive - later, outer, v + leg.BurnChange) is { } arc ? dv.Length + (arc.V1 - v).Length + Stops(arc.V2, leg.Arrive) : 1e6;
            }
            double[] least = { 0.0, 0.0, 0.0 };
            double lowest = double.MaxValue;
            foreach (double part in new[] { 0.0, 0.5, 1.0 })
            {
                double[] x = { part * guess.X, part * guess.Y, part * guess.Z };
                foreach (double size in new[] { 0.05, 0.02, 0.005, 0.001 })
                    x = Minimise(x, new[] { size, size, size }, y => Both(new V3(y[0], y[1], y[2])), 300, 1e-6);
                if (Both(new V3(x[0], x[1], x[2])) is var sum && sum < lowest)
                    (least, lowest) = (x, sum);
            }
            change = new V3(least[0], least[1], least[2]);
            if (Both(change) < 1e5)
                return change.Length < 2.0 * limits.CutoffMs / 1000.0
                    ? NextBurn.No("NO BURN AT THIS FLYBY", here.Name)
                    : new NextBurn { Kind = NextKind.Flyby, Centre = now.Centre, Target = target.Name, T = best, Change = change, TrimLater = true };
            change = guess;
        }
        // The transfer starts where the craft leaves the sphere, not at the body, and with turns on the way that small difference grows large. So the way out follows the transfer from there.
        V3 Start(FlownLeg l)
        {
            V3 far = Needs(best, l), dv = Away(s.R, far) - s.V;
            for (int i = 0; i < 8 && l.Turns > 0; i++)
            {
                (V3 p, double at) = First(l, target);
                if (Leave(here, s.R, s.V + dv, best) is not { } o || !(at - o.T > 1e-3) || Transfer(l, o.R, p, at - o.T, outer, o.V) is not { } arc)
                    break;
                far += arc.V1 - o.V;
                dv = Away(s.R, far) - s.V;
            }
            return dv;
        }
        (V3 Change, FlownLeg Leg)? found = Freed(system, leg, to, target, dv => Leave(here, s.R, s.V + dv, best), Start, outer);
        double plain = (Away(s.R, Needs(best)) - s.V).Length;
        if ((leg.Turns > 0 || fixedAt == null) && !(found?.Change.Length < plain + 0.05))
        {
            // After many turns, or weeks on the way out of a large sphere, a metre per second moves the arrival so far that the steps to it get lost. A small correction outside the sphere is part of the way then.
            double days = leg.Arrive - leg.Depart, wide = to.Dated || leg.BurnAt != null || leg.Centre.Length == 0 ? 0.0 : 0.05 * days;
            double Loose(V3 dv, double shift)
            {
                if (Math.Abs(shift) > wide || Leave(here, s.R, s.V + dv, best) is not { } o)
                    return 1e6;
                FlownLeg l = leg with { Arrive = leg.Arrive + shift };
                (V3 p, double at) = First(l, target);
                return at - o.T > 1e-3 && Transfer(l, o.R, p, at - o.T, outer, o.V) is { } arc ? dv.Length + (arc.V1 - o.V).Length + (leg.BurnAt == null ? Stops(arc.V2, at) : 0.0) : 1e6;
            }
            V3 first = Away(s.R, Needs(best)) - s.V;
            // The least time for a number of turns can be longer from there than from the body. Then a date to keep has to move a little too.
            if (to.Dated && leg.Turns > 0 && leg.BurnAt == null && leg.Centre.Length > 0 && Loose(first, 0.0) > first.Length + 1.0)
                wide = 0.02 * days;
            double[] x = { first.X, first.Y, first.Z, new[] { 0.0, 0.5 * wide, wide }.MinBy(later => Loose(first, later)) };
            foreach (double size in new[] { 0.05, 0.02, 0.005 })
                x = wide > 0.0 ? Minimise(x, new[] { size, size, size, 0.2 * wide * size / 0.05 }, y => Loose(new V3(y[0], y[1], y[2]), y[3]), 400, 1e-6)
                    : Minimise(new[] { x[0], x[1], x[2] }, new[] { size, size, size }, y => Loose(new V3(y[0], y[1], y[2]), 0.0), 300, 1e-6).Append(0.0).ToArray();
            V3 loose = new(x[0], x[1], x[2]);
            if (Loose(loose, x[3]) < 1e5 && loose.Length < (found?.Change.Length ?? 1e6) - 0.05)
                found = (loose, leg with { Arrive = leg.Arrive + x[3] });
        }
        // The steps to the place of a burn on the way can end at a start that costs much more than the way out in its direction.
        if (leg.BurnAt != null && found?.Change.Length > plain + 0.3)
            found = null;
        if (found is not { } sent || Leave(here, s.R, s.V + sent.Change, best) is not { } out2)
            // Minutes after a burn that stopped early the exact aim can be out of reach, and so can the place of a burn on the way. The way out in the right direction is worth most of it, and a correction does the rest.
            return (!bound || leg.BurnAt != null) && fixedAt == null ? new NextBurn { Kind = NextKind.Departure, Centre = now.Centre, Target = target.Name, T = best, Change = guess, TrimLater = true } : NextBurn.No("NO WAY OUT FROM THIS ORBIT", target.Name);
        change = sent.Change;
        // The burn was whole after all.
        if (!bound && fixedAt == null && change.Length < 0.02)
            return NextBurn.No(leaving, target.Name);
        return Sent(system, sent.Leg, to, target, out2, change, now.Centre, best, limits, fixedAt == null ? NextKind.Departure : NextKind.Flyby);
    }

    /// <summary>
    /// When a craft on a coast about a planet comes into the sphere of a moon that is not the target, up to some time, or infinity. Its orbit still crosses that of the moon it has left, and with about the same
    /// period both are back at the same place. A long way in crosses the orbits of the other moons. Null when there is no other moon.
    /// </summary>
    private static Func<CraftState, double, double>? Again(PlanSystem system, PlanBody b, PlanBody target)
    {
        PlanBody[] moons = system.All.Where(m => !m.Craft && m.Parent == b && m != target && m.Sphere > 0.0).ToArray();
        if (moons.Length == 0)
            return null;
        return (s, until) =>
        {
            (double pe, double e, _) = Shape(s.R, s.V, b.Mu);
            double ap = e < 1.0 ? pe / (1.0 - e) * (1.0 + e) : double.PositiveInfinity, first = double.PositiveInfinity;
            foreach (PlanBody moon in moons)
            {
                double low = moon.Orbit.SemiMajor * (1.0 - moon.Orbit.Eccentricity) - 1.1 * moon.Sphere, high = moon.Orbit.SemiMajor * (1.0 + moon.Orbit.Eccentricity) + 1.1 * moon.Sphere;
                if (ap < low || pe > high)
                    continue;
                // No faster than this towards each other.
                double fastest = (Math.Sqrt(Math.Max(0.0, V3.Dot(s.V, s.V) + 2.0 * b.Mu * (1.0 / pe - 1.0 / s.R.Length))) + 1.5 * moon.Orbit.At(s.T).V.Length) * DayS;
                bool near = true;
                for (double t = s.T; t < Math.Min(until, first);)
                {
                    double gap = (Coast(s.R, s.V, t - s.T, b.Mu).R - moon.Orbit.At(t).R).Length - 1.1 * moon.Sphere;
                    // It is still next to the moon at first.
                    near &= gap < 0.5 * moon.Sphere;
                    if (!near && gap <= 0.0)
                    {
                        first = t;
                        break;
                    }
                    t += Math.Max(gap, 0.1 * moon.Sphere) / fastest;
                }
            }
            return first;
        };
    }

    /// <summary>Whether a way out of the sphere of a body goes through the sphere of one of its moons.</summary>
    internal static bool MoonInTheWay(PlanSystem system, PlanBody b, V3 r, V3 v, double t)
    {
        PlanBody[] moons = system.All.Where(m => !m.Craft && m.Parent == b && m.Sphere > 0.0).ToArray();
        double days = moons.Length > 0 ? TimeTo(r, v, b.Mu, b.Sphere, outward: true) : double.NaN;
        if (double.IsNaN(days))
            return false;
        double speed = Math.Sqrt(Math.Max(0.01, V3.Dot(v, v) - 2.0 * b.Mu / r.Length + 2.0 * b.Mu / b.Sphere));
        foreach (PlanBody moon in moons)
        {
            // Steps that no sphere fits between.
            int steps = (int)Math.Clamp(4.0 * days * DayS * speed / moon.Sphere, 40.0, 2000.0);
            for (int i = 1; i <= steps; i++)
            {
                double at = days * i / steps;
                if ((Coast(r, v, at, b.Mu).R - moon.Orbit.At(t + at).R).Length < 1.1 * moon.Sphere)
                    return true;
            }
        }
        return false;
    }

    /// <summary>The velocity at a place that leaves the body with a velocity far away.</summary>
    internal static V3 Outbound(V3 r, V3 far, double mu)
    {
        double v = far.Length;
        V3 s = far.Unit(), u = r.Unit();
        double cos = Math.Max(-1.0 + 1e-9, V3.Dot(s, u)), d = Math.Sqrt(mu / (r.Length * (1.0 + cos)) + v * v / 4.0);
        return s * (d + v / 2.0) + u * (d - v / 2.0);
    }

    // The lowest of many samples over a span, and then a closer look around it.
    private static double Best(Func<double, double> cost, double from, double to, CancellationToken stop)
    {
        const int Samples = 360;
        double best = double.MaxValue, at = from, step = (to - from) / Samples;
        for (int i = 0; i <= Samples; i++)
        {
            double c = cost(from + i * step);
            if (c < best)
                (best, at) = (c, from + i * step);
        }
        stop.ThrowIfCancellationRequested();
        (double x, double f) = Golden(cost, Math.Max(from, at - step), Math.Min(to, at + step), 40);
        return f < best ? x : at;
    }

    // With what the coast after the burn does at the target.
    private static NextBurn Sent(PlanSystem system, FlownLeg leg, FlownStop to, PlanBody target, CraftState after, V3 change, string centre, double at, CraftLimits limits, NextKind kind)
    {
        var burn = new NextBurn { Kind = kind, Centre = centre, Target = target.Name, T = at, Change = change, TrimLater = true };
        if (leg.BurnAt != null || target.Craft)
            return burn;
        Miss m = Arrive(system, leg, to, target, after.R, after.V, after.T, leg.Arrive, Mu(system, leg.Centre));
        return burn with { PeRadius = m.Pe, MissAfter = m.Size };
    }

    #endregion

    #region At a body

    private static NextBurn AtBody(PlanSystem system, PlanFlight flight, CraftState now, CraftLimits limits, CancellationToken stop)
    {
        FlownLeg leg = flight.Legs[flight.Leg];
        FlownStop to = At(flight, flight.Leg + 1);
        PlanBody b = system[now.Centre];
        FlownLeg? next = flight.Leg + 1 < flight.Legs.Count ? flight.Legs[flight.Leg + 1] : null;
        double speed2 = V3.Dot(now.V, now.V), energy = speed2 - 2.0 * b.Mu / now.R.Length;
        (double pe, double e, _) = Shape(now.R, now.V, b.Mu);
        bool open = !(e < 1.0) || pe / (1.0 - e) * (1.0 + e) > b.Sphere, inbound = V3.Dot(now.R, now.V) < 0.0;
        // Back from a moon the craft arrives on a closed orbit. It is there once the apoapsis is down.
        bool back = !open && leg.To == leg.Centre && leg.From != leg.Centre && (to.Entry || pe / (1.0 - e) * (1.0 + e) > 1.1 * to.Ap + 100.0
            // The pass of the moon can have done the capture and still have missed the periapsis.
            || (to.Then == Outcome.Orbit && now.T < to.T && Math.Abs(pe - to.Pe) > Math.Max(15.0, 0.1 * (to.Pe - b.Radius))));
        if (Star(flight, flight.Leg) is { } far && system.Find(far.Leg.To) is { } goal)
        {
            // What the moon left of the error is cheapest to take out at once.
            double soon = now.T + limits.LeadDays;
            (V3 r, V3 v) = Coast(now.R, now.V, limits.LeadDays, b.Mu);
            if (Leave(b, r, v, soon) != null && Sight(system, far.Leg, far.To, goal, dv => Leave(b, r, v + dv, soon), V3.Zero, Mu(system, far.Leg.Centre)) is { } fix && fix.Length > Math.Max(1e-3, 2.0 * limits.CutoffMs / 1000.0)
                && fix.Length < Outside(system, far.Leg, goal, Leave(b, r, v, soon)))
                return new NextBurn { Kind = NextKind.Correction, Centre = b.Name, Target = goal.Name, T = soon, Change = fix, TrimLater = true };
        }
        if (to.Away.Length > 0.0)
            return NextBurn.No("LEAVING " + b.Name.ToUpperInvariant() + ". CORRECTION AFTER THE SPHERE OF INFLUENCE", next?.To ?? b.Name);
        if (open || back)
        {
            // The burn that leaves an orbit can be shortly before periapsis.
            if (open && next != null && to.Then != Outcome.PassOn && now.T > 0.5 * (to.T + next.Depart))
                return NextBurn.No("LEAVING " + b.Name.ToUpperInvariant() + ". CORRECTION AFTER THE SPHERE OF INFLUENCE", next.To);
            if (!inbound && !back && to.Then is Outcome.Orbit or Outcome.Craft or Outcome.Ground && !inbound && !back && Late(b, to, now, limits) is { } late)
            {
                // After the burn that leaves the orbit, going on costs less than another capture and another departure.
                if (next is { } on && on.Centre != b.Name && Leave(b, now.R, now.V, now.T) is { } edge && 1000.0 * (edge.V - b.Orbit.At(edge.T).V - on.Leaving).Length < late.Dv + to.LeaveDv)
                    return Escape(system, on, flight.Stops[flight.Leg + 2], b, system[on.To], now, limits, stop, on: Star(flight, flight.Leg + 1));
                return late;
            }
            if (!inbound && !back)
                return next != null && to.Then == Outcome.PassOn ? NextBurn.No("LEAVING " + b.Name.ToUpperInvariant(), next.To) : NextBurn.No("PERIAPSIS HAS PASSED", b.Name);
            double toPe = TimeTo(now.R, now.V, b.Mu, pe * (1.0 + 1e-12), outward: true), at = now.T + toPe;
            if (next != null && After(flight, flight.Leg) is { } later && ThroughSphere(system, to, later.Leg, later.To, b, next.Centre, now, at, limits) is { } through)
                return through;
            // First the last look at the approach.
            NextBurn trim = Correct(system, leg, to, b, now, limits, stop, inside: true);
            // A trim after the periapsis helps no arrival. A capture that left the apoapsis past the edge of the sphere ends right there.
            if (trim.Ready && trim.T < at)
                return trim;
            // Too late for a trim, guidance is what is left to make up for the error, as long as the path meets the air.
            bool tooLate = trim.Why.StartsWith("TOO LATE", StringComparison.Ordinal) && pe > b.Radius && pe < b.Radius + b.EntryAlt;
            if ((to.Entry || to.ByAir) && !tooLate && !trim.Why.StartsWith("ON COURSE", StringComparison.Ordinal))
                return trim;
            if (to.Entry)
                return NextBurn.No(tooLate ? "TOO LATE TO CORRECT. ENTRY GUIDANCE IS ON LAND" : "ON COURSE FOR THE ENTRY. ENTRY GUIDANCE IS ON LAND", b.Name) with { MissBefore = trim.MissBefore, Bearable = trim.Bearable, PeRadius = pe, Site = to.Site };
            if (to.ByAir)
                return NextBurn.No(tooLate ? "TOO LATE TO CORRECT. ENGAGE AEROPASS ON LAND" : "ON COURSE FOR THE AIR PASS. ENGAGE AEROPASS ON LAND", b.Name) with { MissBefore = trim.MissBefore, Bearable = trim.Bearable, PeRadius = pe, AirPassAp = to.AirAp, AirPassOut = to.AirOut, AirPassNormal = to.Normal };
            if (to.Then == Outcome.PassOn)
            {
                // The burn at the periapsis can end seconds before it.
                if (next != null && toPe < 2.0 / 1440.0)
                    return NextBurn.No("LEAVING " + b.Name.ToUpperInvariant(), next.To);
                if (next != null && to.FlybyDv > 1.0 && next.Centre != b.Name && !(at > now.T + limits.LeadDays))
                    return NextBurn.No("TOO LATE FOR THE BURN AT THIS FLYBY", b.Name) with { PeRadius = pe };
                if (next == null || !(to.FlybyDv > 1.0) || next.Centre == b.Name)
                    return NextBurn.No("NO BURN AT THIS FLYBY", b.Name) with { PeRadius = pe };
                return Escape(system, next, flight.Stops[flight.Leg + 2], b, system[next.To], now, limits, stop, at, Star(flight, flight.Leg + 1));
            }
            if (!(at > now.T + limits.LeadDays))
                return Late(b, to, now, limits) ?? NextBurn.No("PERIAPSIS IS TOO CLOSE. CAPTURE AFTER IT", b.Name) with { PeRadius = pe };
            double high = to.Ap;
            if (to.FreeAp && next != null && system.Find(next.To) is { Craft: false } moon)
                high = flight.Stops[flight.Leg + 2].Dated && next.Lead is { Count: > 0 } lead ? Kept(b, lead[0], at, pe, to.Ap) : Settle(b, next, At(flight, flight.Leg + 2), moon, now, at, to.Ap, limits, stop);
            return Slow(b, now, at, high, NextKind.Capture);
        }
        double ap = pe / (1.0 - e) * (1.0 + e);
        if (to.Dip > 0.0 && Passes(b, to, now, pe, ap, limits) is { } pass)
            return pass;
        if (Unsafe(b, to, now, pe, ap, limits) is { } lift)
            return lift;
        if (next != null && next.Centre == b.Name)
        {
            if (PlanOwnWay.Next(system, flight, next, At(flight, flight.Leg + 2), system[next.To], now, limits, out bool going, out _, stop) is { } own)
                return own;
            return going ? Search(system, flight with { Leg = flight.Leg + 1 }, now, limits, stop) : Onward(system, next, At(flight, flight.Leg + 2), system[next.To], now, limits, stop);
        }
        if (next != null)
            return Escape(system, next, flight.Stops[flight.Leg + 2], b, system[next.To], now, limits, stop, on: Star(flight, flight.Leg + 1));
        if (to.Then == Outcome.Orbit && to.Dip == 0.0 && to.Ap > 0.0)
        {
            double Loose(double r) => Math.Max(15.0, 0.1 * (r - b.Radius));
            double period = 2.0 * Math.PI * Math.Sqrt(Math.Pow(0.5 * (pe + ap), 3.0) / b.Mu) / DayS, low = now.T + TimeTo(now.R, now.V, b.Mu, pe * (1.0 + 1e-12), outward: true), top = low - 0.5 * period;
            double Soon(double t) => t > now.T + limits.LeadDays ? t : t + period * Math.Ceiling((now.T + limits.LeadDays - t) / period);
            if (Math.Abs(pe - to.Pe) > Loose(to.Pe))
                return Slow(b, now, Soon(top), to.Pe, NextKind.Trim);
            if (Math.Abs(ap - to.Ap) > Loose(to.Ap))
                return Slow(b, now, Soon(low), to.Ap, NextKind.Trim);
        }
        return NextBurn.No(to.Then switch
        {
            Outcome.Ground when pe < b.Radius + b.EntryAlt => "LANDING UNDER WAY",
            Outcome.Ground => "IN ORBIT. LAND > DEORBIT FLIES THE LANDING",
            Outcome.Craft => "IN ORBIT. THE RENDEZVOUS IS NOT PLANNED HERE",
            _ => "PLAN COMPLETE",
        }, b.Name) with { PeRadius = pe, ApRadius = ap, Site = to.Site };
    }

    // The lowest periapsis that a craft can go round with, km, not above the one asked for.
    private static double Floor(PlanBody b, FlownStop to) => b.Radius + Math.Min(Math.Max(1.05 * b.EntryAlt, 0.3 * (to.Pe - b.Radius)), Math.Max(to.Pe - b.Radius, 1.05 * b.EntryAlt));

    /// <summary>The capture after the periapsis has passed: the burn that keeps the craft here for the least delta-v, the rest at the next periapsis counted in. Null when the craft is out of the sphere by then.</summary>
    private static NextBurn? Late(PlanBody b, FlownStop to, CraftState now, CraftLimits limits)
    {
        if (to.ByAir || to.Entry || !(to.Ap > 0.0) || !(b.Sphere > b.Radius))
            return null;
        double wait = 0.6 * limits.LeadDays;
        (V3 r, V3 v) = Coast(now.R, now.V, wait, b.Mu);
        double pe = Shape(r, v, b.Mu).Pe, least = Math.Max(Floor(b, to), 0.98 * Math.Min(pe, to.Pe));
        if (V3.Dot(r, v) < 0.0 || r.Length > 0.9 * b.Sphere)
            return null;
        double Speed(double ra) => Math.Sqrt(2.0 * b.Mu * (1.0 / least - 1.0 / (least + ra)));
        (double Cost, V3 Change)? best = null;
        foreach (double high in new[] { to.Ap, 0.3 * b.Sphere, 0.5 * b.Sphere, 0.8 * b.Sphere })
        {
            if (high < Math.Max(to.Ap, 1.05 * r.Length) || Reach(b, r, v, least, high) is not { } change)
                continue;
            double cost = change.Length + Speed(high) - Speed(to.Ap);
            if (best == null || cost < best.Value.Cost)
                best = (cost, change);
        }
        if (best is not { } take)
            return null;
        (double low, double e, _) = Shape(r, v + take.Change, b.Mu);
        return new NextBurn { Kind = NextKind.Capture, Centre = b.Name, Target = b.Name, T = now.T + wait, Change = take.Change, PeRadius = low, ApRadius = low * (1.0 + e) / (1.0 - e), Late = true, TrimLater = true };
    }

    /// <summary>The orbit goes into the ground or the air though nothing there is planned: the burn that lifts it out, at apoapsis when the craft gets there first.</summary>
    private static NextBurn? Unsafe(PlanBody b, FlownStop to, CraftState now, double pe, double ap, CraftLimits limits)
    {
        double floor = b.Radius + b.EntryAlt;
        if (to.Then == Outcome.Craft && b.Craft || to.Dip > 0.0 || to.ByAir || to.Entry || !(to.Pe > floor) || pe > floor)
            return null;
        double toPe = TimeTo(now.R, now.V, b.Mu, pe * (1.0 + 1e-12), outward: true), half = Math.PI * Math.Sqrt(Math.Pow(0.5 * (pe + ap), 3.0) / b.Mu) / DayS, toAp = toPe - half;
        if (toAp > limits.LeadDays)
            return Slow(b, now, now.T + toAp, to.Pe, NextKind.Trim);
        double wait = Math.Min(0.6 * limits.LeadDays, 0.5 * toPe);
        (V3 r, V3 v) = Coast(now.R, now.V, wait, b.Mu);
        double lift = Math.Min(Floor(b, to), 0.999 * r.Length);
        if (!(r.Length > floor) || Reach(b, r, v, lift, Math.Max(1.05 * Math.Max(ap, to.Ap), 1.05 * r.Length)) is not { } change)
            return NextBurn.No("ORBIT MEETS " + (b.EntryAlt > 0.0 ? "THE AIR" : "THE GROUND"), b.Name) with { PeRadius = pe };
        (double low, double e, _) = Shape(r, v + change, b.Mu);
        return new NextBurn { Kind = NextKind.Trim, Centre = b.Name, Target = b.Name, T = now.T + wait, Change = change, PeRadius = low, ApRadius = low * (1.0 + e) / (1.0 - e), Late = true, TrimLater = true };
    }

    /// <summary>The smallest change of velocity in the plane of the flight that leaves a periapsis no lower and an apoapsis no higher than asked, or null.</summary>
    private static V3? Reach(PlanBody b, V3 r, V3 v, double least, double most)
    {
        V3 up = r.Unit(), along = V3.Cross(V3.Cross(r, v), r).Unit();
        bool Holds(V3 change) => Shape(r, v + change, b.Mu) is var o && o.E < 1.0 && o.Pe >= least && o.Pe * (1.0 + o.E) / (1.0 - o.E) <= most;
        if (Holds(V3.Zero))
            return V3.Zero;
        double Size(double angle)
        {
            V3 way = along * Math.Cos(angle) + up * Math.Sin(angle);
            double low = 0.0;
            for (double size = 1e-4; size < TooFar; size *= 1.15)
            {
                if (!Holds(way * size))
                {
                    low = size;
                    continue;
                }
                double high = size;
                for (int i = 0; i < 30; i++)
                {
                    double middle = 0.5 * (low + high);
                    (low, high) = Holds(way * middle) ? (low, middle) : (middle, high);
                }
                return high;
            }
            return 1e3;
        }
        const int Ways = 90;
        double step = 2.0 * Math.PI / Ways;
        double best = Enumerable.Range(0, Ways).Select(i => i * step).MinBy(Size);
        (double angle, double size) = Golden(Size, best - step, best + step, 30);
        if (Size(best) is var plain && plain < size)
            (angle, size) = (best, plain);
        return size < TooFar ? (along * Math.Cos(angle) + up * Math.Sin(angle)) * size : null;
    }

    /// <summary>A burn against the flight at an apsis that brings the other apsis to a radius.</summary>
    private static NextBurn Slow(PlanBody b, CraftState now, double at, double other, NextKind kind)
    {
        (V3 r, V3 v) = Coast(now.R, now.V, at - now.T, b.Mu);
        double rp = r.Length, wanted = Math.Sqrt(2.0 * b.Mu * (1.0 / rp - 1.0 / (rp + Math.Max(other, 1.0))));
        V3 flat = (v - r.Unit() * V3.Dot(v, r.Unit())).Unit();
        return new NextBurn { Kind = kind, Centre = b.Name, Target = b.Name, T = at, Change = flat * wanted - v, PeRadius = Math.Min(rp, other), ApRadius = Math.Max(rp, other) };
    }

    /// <summary>Between drag passes: the periapsis is kept at the height of the passes, and lifted out of the air when the apoapsis is low enough. Null when the passes are over.</summary>
    private static NextBurn? Passes(PlanBody b, FlownStop to, CraftState now, double pe, double ap, CraftLimits limits)
    {
        double air = b.Radius + b.EntryAlt;
        bool low = to.RaiseTo > 0.0 || ap <= to.FinalAp * (1.0 + 1e-3) + 5.0;
        if (low && pe > air)
            return null;
        double period = 2.0 * Math.PI * Math.Sqrt(Math.Pow(0.5 * (pe + ap), 3.0) / b.Mu) / DayS, toPe = TimeTo(now.R, now.V, b.Mu, pe * (1.0 + 1e-12), outward: true), at = now.T + toPe + 0.5 * period;
        while (at - period > now.T + limits.LeadDays)
            at -= period;
        while (at < now.T + limits.LeadDays)
            at += period;
        if (low)
            return Slow(b, now, at, Math.Max(to.RaiseTo > 0.0 ? to.RaiseTo : to.FinalAp, air + 10.0), NextKind.PassRaise);
        if (Math.Abs(pe - to.Dip) <= EntryAir.Slack(b.EntryAlt))
            return NextBurn.No("DRAG PASS NEXT. ENGAGE AEROPASS ON LAND", b.Name) with { PeRadius = pe, ApRadius = ap, AirPassAp = to.FinalAp };
        return Slow(b, now, at, to.Dip, NextKind.PassTrim);
    }

    #endregion
}
