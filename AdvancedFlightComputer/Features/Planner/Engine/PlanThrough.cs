using System;
using System.Collections.Generic;
using System.Linq;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>
/// The aim of a pass of a moon that another moon follows: the least of the burn now, the correction after the pass, the burn on the way and the arrival. A miss after the pass is often cheaper to take out there
/// than before it, and a pass at exactly the periapsis of the plan can lead far away from the place of the next burn.
/// </summary>
internal static class PlanThrough
{
    // A burn has to save at least this, km/s.
    private const double Worth = 0.005;
    /// <summary>A planned burn at a pass under this, m/s, goes into the corrections before and after it.</summary>
    public const double SmallDv = 30.0;

    /// <summary>Whether what follows the pass is a leg to another moon, or back to the same one.</summary>
    public static bool Applies(FlownLeg leg, FlownStop to, PlanBody goal) => leg.Centre.Length > 0 && goal is { Craft: false, Sphere: > 0.0 } && goal.Name != leg.Centre && to.Through.Length == 0 && to.Beyond.Length == 0.0;

    /// <summary>What the rest of a leg costs from a state about its centre, km/s, with the arrival this many days later than planned.</summary>
    /// <param name="trims">A correction at this state is still to come.</param>
    private static double After(FlownLeg leg, FlownStop to, PlanBody goal, in CraftState s, double later, double mu, bool trims)
    {
        double arrive = leg.Arrive + later;
        (V3 rb, V3 vb) = goal.Orbit.At(arrive);
        double End(V3 v) => to.Dated && leg.Arriving != V3.Zero ? (v - vb - leg.Arriving).Length : PlanNext.Stopping(goal, to, (v - vb).Length);
        double least = 1e3;
        if (leg.BurnAt is { } burn && burn > s.T + 1e-3)
        {
            // By the place of the burn, or with the burn where the craft is then.
            if (trims && PlanNext.Transfer(leg, s.R, leg.BurnPlace, burn - s.T, mu, s.V) is { } first && PlanNext.Transfer(leg, leg.BurnPlace, rb, arrive - burn, mu, first.V2 + leg.BurnChange) is { } then)
                least = (first.V1 - s.V).Length + (then.V1 - first.V2).Length + End(then.V2);
            (V3 r, V3 v) = Coast(s.R, s.V, burn - s.T, mu);
            return PlanNext.Transfer(leg, r, rb, arrive - burn, mu, v + leg.BurnChange) is { } on ? Math.Min(least, (on.V1 - v).Length + End(on.V2)) : least;
        }
        return arrive > s.T + 1e-3 && PlanNext.Transfer(leg, s.R, rb, arrive - s.T, mu, s.V) is { } arc ? (arc.V1 - s.V).Length + End(arc.V2) : least;
    }

    /// <summary>The change of velocity with the least cost of all that follows, and what it saves against none, km/s. Null when no change is worth it.</summary>
    /// <param name="from">The body of the pass, or null after it.</param>
    /// <param name="fly">The state about the centre of the leg after a change, or null when it gets no such thing.</param>
    /// <param name="starts">Changes to look from, besides none.</param>
    public static (V3 Change, double Total)? Least(PlanSystem system, FlownLeg leg, FlownStop to, PlanBody? from, PlanBody goal, Func<V3, CraftState?> fly, IEnumerable<V3> starts, double mu, double cutoff, out double without)
    {
        double days = leg.Arrive - leg.Depart, free = to.Dated ? 0.0 : 0.1 * days;
        double Cost(double[] x) => Math.Abs(x[3]) <= free && new V3(x[0], x[1], x[2]) is var dv && fly(dv) is { } s ? dv.Length + After(leg, to, goal, s, x[3], mu, from != null) : 1e3 + new V3(x[0], x[1], x[2]).Length;
        double[] Search(double[] x, double step)
        {
            for (int i = 0; i < 3; i++, step /= 8.0)
                x = Minimise(x, new[] { step, step, step, 0.1 * free + 1e-12 }, Cost, 250, 1e-9);
            return x;
        }
        double[] none = { 0.0, 0.0, 0.0, 0.0 };
        without = Cost(none);
        if (free > 0.0)
        {
            (double later, double least) = PlanNext.Golden(t => Cost(new[] { 0.0, 0.0, 0.0, t }), -0.02 * days, 0.02 * days, 25);
            if (least < without)
                (none[3], without) = (later, least);
        }
        // A way that another moon bends leads nowhere.
        double Stray(double[] x) => system.Find(leg.Centre) is { } b && fly(new V3(x[0], x[1], x[2])) is { } s
            && (leg.BurnAt is { } burn && burn > s.T ? PlanStray.Of(system, b, s, burn, null, from, 1.3) : PlanStray.Of(system, b, s, leg.Arrive + x[3], goal, from, 1.3)) != null ? 1.0 : 0.0;
        double bent = Stray(none);
        without += bent;
        (double[] X, double Cost) best = (none, without);
        int tried = 0;
        foreach (double[] start in starts.Select(s => new[] { s.X, s.Y, s.Z, none[3] }).OrderBy(Cost).Take(3).Prepend(none))
        {
            // The others are for when the first two do not get there.
            if (tried++ > 1 && best.Cost < 1e2 && bent == 0.0)
                break;
            double[] x = Search(start, 0.005);
            if (Cost(x) is var plain && plain < best.Cost && Stray(x) is var by && plain + by < best.Cost)
                (best, bent) = ((x, plain + by), by);
        }
        V3 change = new(best.X[0], best.X[1], best.X[2]);
        return best.Cost < 1e3 && best.Cost < without - Math.Max(Worth, 2.0 * cutoff) && change.Length > 2.0 * cutoff ? (change, best.Cost) : null;
    }

    /// <summary>The correction on the way to the place of a burn, or null when the craft does as well without one.</summary>
    public static NextBurn? ToBurn(PlanSystem system, FlownLeg leg, FlownStop to, PlanBody goal, CraftState now, double mu, in CraftLimits limits)
    {
        // Before the departure the orbits to wait in are not on the way yet.
        double at = Math.Max(now.T + limits.LeadDays, leg.Depart);
        if (!Applies(leg, to, goal) || !(leg.BurnAt > at + 10.0 * limits.LeadDays))
            return null;
        (V3 r, V3 v) = Coast(now.R, now.V, at - now.T, mu);
        return Least(system, leg, to, null, goal, dv => new CraftState(leg.Centre, r, v + dv, at),
            PlanNext.Transfer(leg, r, leg.BurnPlace, leg.BurnAt.Value - at, mu, v) is { } there ? new[] { there.V1 - v } : Array.Empty<V3>(), mu, limits.CutoffMs / 1000.0, out _) is { } way
            ? new NextBurn { Kind = NextKind.Correction, Centre = leg.Centre, Target = goal.Name, T = at, Change = way.Change, TrimLater = true } : null;
    }
}
