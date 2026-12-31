using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>
/// The departure of the plan itself from an orbit about a planet, for a pass that has to keep its date. The cheapest way to the moon alone comes there at another time and speed, and everything after the pass
/// counts on those. So the steps are those of the plan: a burn at periapsis that moves the apoapsis, one at apoapsis that turns the orbit and moves the periapsis, and the transfer. Their sizes come from
/// the orbit that the craft has, so that it is at periapsis at the date of the departure.
/// </summary>
internal static class PlanOwnWay
{
    // What a burn more has to save, km/s.
    private const double Another = 0.01, Least = 0.001;
    // The errors of two burns grow over the turns after them, so another moon stays this many of its spheres of influence away.
    private const double Wide = 1.5;

    /// <summary>A way to the departure: the periapsis with a burn or NaN, the apoapsis with one or NaN, the full turns after them, and the numbers of the search.</summary>
    /// <param name="X">The apoapsis and the periapsis as radii, the time of the transfer after the last periapsis, days, and the turn of the plane about the apsides, rad.</param>
    private readonly record struct Steps(double Raise, double Lift, int Turns, double[] X);

    private readonly record struct Path(double Cost, double Ap, double Pe, V3 Normal, double Leave, V3 Going);

    /// <summary>
    /// The next burn of the plan's own way, or null when the craft is past it, or too far from it for it to be worth it. To a goal that has no date to keep, it is also null when <see cref="PlanNext.Steps"/>
    /// finds a cheaper way there.
    /// </summary>
    /// <param name="going">The coast leads to the pass of the plan at its date, so no departure is left.</param>
    /// <param name="other">The craft still waits for its departure and has a better way to its goal than this one, even where its orbit comes near the goal by chance.</param>
    public static NextBurn? Next(PlanSystem system, PlanFlight flight, FlownLeg leg, FlownStop to, PlanBody target, CraftState now, CraftLimits limits, out bool going, out bool other, CancellationToken stop)
    {
        going = other = false;
        if (!(to.Dated || leg.BurnAt != null) || leg.Lead is not { } lead || leg.From != leg.Centre || now.Centre != leg.Centre || system.Find(leg.Centre) is not { } b)
            return null;
        double mu = b.Mu, from = now.T + limits.LeadDays;
        (double pe0, double e0, V3 n0) = PlanNext.Shape(now.R, now.V, mu);
        double ap0 = pe0 / (1.0 - e0) * (1.0 + e0);
        (V3 aim, double due) = PlanNext.First(leg with { BurnAt = leg.BurnAt > now.T ? leg.BurnAt : null }, target);
        // A departure from deep down that ended a little off misses by several spheres of influence, and a small burn takes that out.
        bool past = !(from < leg.Depart + 0.02), reaches = due > now.T && (Coast(now.R, now.V, due - now.T, mu).R - aim).Length < Math.Max((past ? 6.0 : 3.0) * target.Sphere, 0.02 * target.Orbit.SemiMajor);
        if (!(e0 is > 0.05 and < 1.0) || !(ap0 < b.Sphere) || past)
        {
            going = reaches;
            return null;
        }
        other = !to.Dated;
        V3 toPe = (V3.Cross(now.V, V3.Cross(now.R, now.V)) * (1.0 / mu) - now.R.Unit()).Unit();
        // A plan can also leave at once from the orbit the craft is in.
        (V3 normal, double pePlan, double apPlan, double begins) = lead.Count > 0 ? (lead[^1].Normal, lead[^1].Pe, lead[^1].Ap, lead[0].From) : (n0, pe0, ap0, now.T);
        V3 planned = (normal - toPe * V3.Dot(normal, toPe)).Unit();
        double Period(double rp, double ra) => 2.0 * Math.PI * Math.Sqrt(Math.Pow(0.5 * (rp + ra), 3.0) / mu) / DayS;
        double Speed(double r, double other) => Math.Sqrt(2.0 * mu * (1.0 / r - 1.0 / (r + other)));
        double turn = Period(pe0, ap0), atPe = now.T + PlanNext.TimeTo(now.R, now.V, mu, pe0 * (1.0 + 1e-12), outward: true), floor = Math.Max(0.98 * Math.Min(pe0, pePlan), b.Radius + b.EntryAlt);
        while (atPe - turn > from)
            atPe -= turn;
        while (atPe < from)
            atPe += turn;
        // On the last turn the aim through the pass moves its periapsis for what follows, and a burn back to that of the plan would undo it.
        if (to.Dated && leg.BurnAt == null && due > now.T && due - from < turn && PlanNext.Nearest(target, now, mu, Math.Max(0.0, due - now.T - 0.02 * turn), 0.04 * turn).Distance < target.Sphere)
        {
            going = true;
            return null;
        }
        // The arrival at a goal without a date, as the steps of PlanNext count it, and what the plan itself has for all that follows its departure.
        bool stops = to.Ap > 0.0 || to.Beyond.Length > 0.0;
        double Arrival(V3 off) => to.Dated ? (off - leg.Arriving).Length : stops ? PlanNext.AtMoon(b, target, to, off, leg.Arrive) : Math.Max(0.0, off.Length - leg.Arriving.Length);
        double rest = to.Dated ? 0.0 : leg.BurnChange.Length + Arrival(leg.Arriving);

        // What the transfer from a state costs. Before a pass that keeps its date, what its arrival is off the plan's counts, since the pass can't take that out. Before a goal, all that is left to burn does.
        (double Cost, V3 Going)? Go(V3 r, V3 v, double t)
        {
            // A plan has no edge about its centre. The craft leaves the sphere of influence there, and does not come back in time.
            bool Out(V3 r, V3 v, double days) => PlanNext.TimeTo(r, v, mu, b.Sphere, outward: true) < days;
            if (!(due - t > 1e-3) || !(t >= from) || PlanNext.Transfer(leg, r, aim, due - t, mu, leg.Going) is not { } arc || V3.Dot(r, arc.V1) < 0.0 && PlanNext.Shape(r, arc.V1, mu).Pe < floor || Out(r, arc.V1, due - t))
                return null;
            double cost = (arc.V1 - v).Length;
            V3 end = arc.V2;
            if (leg.BurnAt != null)
            {
                if (PlanNext.Transfer(leg with { Turns = 0 }, aim, target.Orbit.At(leg.Arrive).R, leg.Arrive - due, mu, arc.V2 + leg.BurnChange) is not { } last || Out(aim, last.V1, leg.Arrive - due))
                    return null;
                cost += to.Dated ? Math.Max(0.0, (last.V1 - arc.V2).Length - leg.BurnChange.Length) : (last.V1 - arc.V2).Length;
                end = last.V2;
            }
            return (cost + Arrival(end - target.Orbit.At(leg.Arrive).V), arc.V1);
        }
        Path? Fly(in Steps s, double[] x)
        {
            bool raise = !double.IsNaN(s.Raise), lift = !double.IsNaN(s.Lift);
            double ra = raise ? x[0] : ap0, rq = lift ? x[1] : pe0;
            if (!(ra < 0.95 * b.Sphere) || !(rq >= floor) || !(rq < ra))
                return null;
            V3 n = lift ? planned * Math.Cos(x[3]) + V3.Cross(toPe, planned) * Math.Sin(x[3]) : n0;
            double moved = raise ? Math.Abs(Speed(pe0, ra) - Speed(pe0, ap0)) : 0.0, turned = lift ? (n * Speed(ra, rq) - n0 * Speed(ra, pe0)).Length : 0.0;
            // A burn that does next to nothing is no step.
            if (raise && moved < Least || lift && turned < Least)
                return null;
            double cost = moved + turned + (raise ? Another : 0.0) + (lift ? Another : 0.0), last = raise ? s.Raise : atPe;
            if (lift)
                last = (raise ? s.Raise + 0.5 * Period(pe0, ra) : s.Lift) - 0.5 * Period(rq, ra);
            last += s.Turns * Period(rq, ra);
            (V3 r, V3 v) = Coast(toPe * rq, V3.Cross(n, toPe) * Speed(rq, ra), x[2], mu);
            return Go(r, v, last + x[2]) is { } go ? new Path(cost + go.Cost, ra, rq, n, last + x[2], go.Going) : null;
        }

        var tries = new List<(double Cost, Steps Way)>();
        void Try(in Steps s)
        {
            if (Fly(s, s.X) is { } p)
                tries.Add((p.Cost, s));
        }
        // The number that has the craft at periapsis at the date of the departure. A longer turn comes later.
        static double? Root(Func<double, double> late, double low, double high)
        {
            if (!(late(low) < 0.0) || !(late(high) > 0.0))
                return null;
            for (int i = 0; i < 40; i++)
            {
                double middle = 0.5 * (low + high);
                (low, high) = late(middle) < 0.0 ? (middle, high) : (low, middle);
            }
            return 0.5 * (low + high);
        }
        // No earlier than the plan starts, less the turn that the place of the craft on its orbit is off.
        double first = Math.Max(from, begins - 1.5 * turn), most = Math.Min(0.94 * b.Sphere, 1.6 * Math.Max(ap0, apPlan)), lowest = Math.Max(1.05 * pe0, 0.6 * Math.Min(ap0, apPlan)), pe1 = Math.Max(floor, pePlan), highest = Math.Min(0.9 * ap0, 2.5 * Math.Max(pe0, pe1));
        for (double t = atPe; t < leg.Depart - 0.1 * turn; t += turn)
        {
            stop.ThrowIfCancellationRequested();
            if (t < first)
                continue;
            for (int k = 1; k <= 12; k++)
            {
                double at = t;
                int turns = k;
                if (Root(ra => at + turns * Period(pe0, ra) - leg.Depart, lowest, most) is { } plain)
                    Try(new Steps(t, double.NaN, k, new[] { plain, pe0, 0.0, 0.0 }));
                if (Root(ra => at + 0.5 * Period(pe0, ra) + (turns - 0.5) * Period(pe1, ra) - leg.Depart, lowest, most) is { } raised)
                    Try(new Steps(t, 0.0, k, new[] { raised, pe1, 0.0, 0.0 }));
            }
        }
        for (double t = atPe - 0.5 * turn > from ? atPe - 0.5 * turn : atPe + 0.5 * turn; t < leg.Depart; t += turn)
        {
            if (t < first)
                continue;
            for (int k = 1; k <= 12; k++)
            {
                double at = t;
                int turns = k;
                if (Root(rq => at + (turns - 0.5) * Period(rq, ap0) - leg.Depart, floor, highest) is { } lifted)
                    Try(new Steps(double.NaN, t, k, new[] { ap0, lifted, 0.0, 0.0 }));
                if (Math.Abs(t + (k - 0.5) * Period(pe1, ap0) - leg.Depart) < 0.1 * turn)
                    Try(new Steps(double.NaN, t, k, new[] { ap0, pe1, 0.0, 0.0 }));
            }
        }
        // The transfer next, from anywhere on the orbit near its date.
        for (int k = Math.Max(0, (int)Math.Round((leg.Depart - atPe) / turn) - 1); atPe + (k - 0.5) * turn < leg.Depart + 0.5 * turn; k++)
            for (int i = -17; i <= 17; i++)
                Try(new Steps(double.NaN, double.NaN, k, new[] { ap0, pe0, TimeFromPeriapsis(e0, pe0, mu, i * 10.0 * Deg), 0.0 }));
        // Far out a degree is days, and a plan can leave at apoapsis itself.
        for (int i = -10; i <= 10; i++)
        {
            double leave = leg.Depart + 0.01 * i * turn, k = Math.Round((leave - atPe) / turn);
            if (leave > from)
                Try(new Steps(double.NaN, double.NaN, (int)k, new[] { ap0, pe0, leave - atPe - k * turn, 0.0 }));
        }
        tries.Sort((x, y) => x.Cost.CompareTo(y.Cost));

        var found = new List<(Path Path, Steps Way)>();
        // Some of each kind, since the start says little about the end.
        foreach (var (_, way) in tries.GroupBy(x => (double.IsNaN(x.Way.Raise), double.IsNaN(x.Way.Lift))).SelectMany(g => g.Take(5)))
        {
            stop.ThrowIfCancellationRequested();
            double[] x = way.X, step = { 0.002 * ap0, 0.02 * pe0, 0.002 * turn, 0.005 };
            for (int i = 0; i < 3; i++)
                x = Minimise(x, step.Select(s => s / Math.Pow(4.0, i)).ToArray(), y => Fly(way, y)?.Cost ?? 1e6, 250, 1e-8);
            if (Fly(way, x) is { } done)
                found.Add((done, way));
        }
        // A capture on another day than the plan's makes the departure dearer, and the cheapest way to the moon alone costs more still.
        bool captured = flight.Legs[flight.Leg] != leg;
        double worth = rest + 1.3 * flight.Stops[captured ? flight.Leg + 1 : flight.Leg].LeaveDv / 1000.0 + (captured ? PlanNext.TooFar : 0.1);
        // The cheapest way found anew, with what the days cost taken alike on both sides and the burn on the way as one more for the pilot.
        double? anew = null;
        foreach ((Path p, Steps way) in found.OrderBy(x => x.Path.Cost))
        {
            if (p.Cost > worth)
                break;
            if (!to.Dated && p.Cost + Another + PlanNext.DayKmS * (leg.Arrive - now.T) > (anew ??= PlanNext.Cheapest(system, b, leg, to, target, now, limits, stop)))
                break;
            bool raise = !double.IsNaN(way.Raise), lift = !double.IsNaN(way.Lift);
            if (!Clear(system, b, target, toPe, n0, pe0, p, raise ? way.Raise : lift ? way.Lift : double.NaN, raise, lift, now, due, mu, leg.BurnAt != null))
                continue;
            if (!raise && !lift)
            {
                NextBurn go = PlanNext.FromOrbit(system, leg with { Depart = p.Leave }, to, target, now, limits, stop, dated: true);
                // What is left to do is no more than the trims on the way do.
                going = reaches && (p.Cost - rest < Another || go.Dv < 1000.0 * Another);
                other &= !going;
                return !going && go.Ready ? go : null;
            }
            double at = raise ? way.Raise : way.Lift;
            V3 after = raise ? V3.Cross(n0, toPe) * Speed(pe0, p.Ap) : V3.Cross(p.Normal, toPe) * -Speed(ap0, p.Pe);
            return new NextBurn
            {
                Kind = NextKind.Phasing, Centre = b.Name, Target = target.Name, T = at, Change = after - Coast(now.R, now.V, at - now.T, mu).V, PeRadius = raise ? pe0 : p.Pe, ApRadius = p.Ap, Due = leg.Arrive, TrimLater = true,
                KeepsDates = true,
            };
        }
        return null;
    }

    // No moon is in the way of the orbits and the transfer after them.
    private static bool Clear(PlanSystem system, PlanBody b, PlanBody target, V3 toPe, V3 n0, double pe0, in Path p, double burn, bool raise, bool lift, in CraftState now, double due, double mu, bool stops)
    {
        double Speed(double r, double other) => Math.Sqrt(2.0 * mu * (1.0 / r - 1.0 / (r + other)));
        CraftState s = now;
        bool To(double t, V3 v, in CraftState at, out CraftState next)
        {
            (V3 r, V3 before) = Coast(at.R, at.V, t - at.T, mu);
            next = new CraftState(b.Name, r, v == V3.Zero ? before : v, t);
            return PlanStray.Of(system, b, at, t, wide: Wide) == null;
        }
        if (raise)
        {
            if (!To(burn, V3.Cross(n0, toPe) * Speed(pe0, p.Ap), s, out s))
                return false;
            burn += Math.PI * Math.Sqrt(Math.Pow(0.5 * (pe0 + p.Ap), 3.0) / mu) / DayS;
        }
        if (lift && !To(burn, V3.Cross(p.Normal, toPe) * -Speed(p.Ap, p.Pe), s, out s))
            return false;
        return To(p.Leave, p.Going, s, out s) && PlanStray.Of(system, b, s, due, stops ? null : target, wide: Wide) == null;
    }
}
