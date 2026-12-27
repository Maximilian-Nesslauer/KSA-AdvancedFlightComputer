using System;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>What a pass through the air can do from one speed far out to another: the angles that work, and how far it turns the path at the margins of them, deg from the one direction far out to the other.</summary>
public readonly record struct AirWay(EntryAngles Angles, double TurnLow, double TurnHigh)
{
    public bool Ok => Angles.Ok;
}

/// <summary>A pass through the air that goes on to another body. The air takes the speed off and turns the path, and a burn after it does the rest.</summary>
public static class PlanAir
{
    private const double SpeedStep = 0.25;

    public static bool Passes(PlanBody b, PlanEvent e) => e.Means == Means.Air && e.Then == Outcome.PassOn && b.Air != null && e.Ship != null;

    /// <summary>The periapsis altitudes of the window of a pass, km.</summary>
    public static (double Low, double High)? Window(PlanBody b, PlanEvent e, double far, double leaves)
    {
        if (!Passes(b, e))
            return null;
        EntryWindow w = b.Air!.For(e.Ship!.Value);
        AirWay way = w.Through(far, leaves);
        double speed = w.TopSpeed(far);
        return (w.PeOf(speed, way.Angles.Steep) - b.Radius, w.PeOf(speed, way.Angles.Shallow) - b.Radius);
    }

    /// <summary>The pass that leaves the least to a burn after it.</summary>
    public static FlybyCost Pass(PlanBody b, V3 arrive, V3 leave, PlanEvent e)
    {
        EntryWindow w = b.Air!.For(e.Ship!.Value);
        V3 x = b.ToBody(arrive), z = b.ToBody(leave), n = V3.Cross(x, z);
        double a = x.Length, c = z.Length, off = 0.0;
        if (PlanLimits.HasPlane(e))
            (n, off) = PlanLimits.Plane(x, e, n.Length > 1e-9 * a * c ? n : null);
        else
            n = n.Length > 1e-9 * a * c ? n.Unit() : PlanLimits.Plane(x, e).Normal;
        V3 ahead = x * (1.0 / a);
        (double Miss, FlybyCost Cost)? best = null;

        void Try(double leaves)
        {
            AirWay way = w.Through(a, leaves);
            if (!way.Ok)
                return;
            // The other way round is a turn of more than half a circle.
            foreach (int side in new[] { 1, -1 })
            {
                V3 normal = n * side, y = V3.Cross(normal, ahead);
                double wanted = Turn(Math.Atan2(V3.Dot(z, y), V3.Dot(z, ahead)) / Deg, 360.0), low = Math.Min(way.TurnLow, way.TurnHigh), high = Math.Max(way.TurnLow, way.TurnHigh), turn = Math.Clamp(wanted, low, high);
                if (wanted - high > 360.0 - wanted + low)
                    turn = low;
                V3 got = (ahead * Math.Cos(turn * Deg) + y * Math.Sin(turn * Deg)) * leaves;
                double miss = 1000.0 * (got - z).Length;
                miss = miss < 0.01 ? 0.0 : miss;
                if (best != null && miss >= best.Value.Miss)
                    continue;
                double share = Math.Abs(way.TurnHigh - way.TurnLow) < 1e-6 ? 0.5 : Math.Clamp((turn - way.TurnLow) / (way.TurnHigh - way.TurnLow), 0.0, 1.0), speed = w.TopSpeed(a);
                double window = w.PeOf(speed, way.Angles.Shallow) - w.PeOf(speed, way.Angles.Steep);
                best = (miss, new FlybyCost(miss, w.PeOf(speed, way.Angles.Low + share * (way.Angles.High - way.Angles.Low)), turn, miss, normal, Aerocapture.Thin(window))
                {
                    Air = b.FromBody(got), WindowKm = window,
                });
            }
        }

        double most = Math.Max(0.02, a - 0.01), first = Math.Clamp(c, 0.02, most);
        Try(first);
        if (best == null)
        {
            // The nearest speeds with a window, on either side.
            foreach (int way in new[] { 1, -1 })
            {
                double none = first, some = double.NaN;
                for (int i = 1; i < 200 && double.IsNaN(some); i++)
                {
                    double at = first + way * i * SpeedStep;
                    if (at <= 0.02 - SpeedStep || at >= most + SpeedStep)
                        break;
                    at = Math.Clamp(at, 0.02, most);
                    if (w.Through(a, at).Ok)
                        some = at;
                    else
                        none = at;
                }
                if (double.IsNaN(some))
                    continue;
                for (int i = 0; i < 12; i++)
                {
                    double middle = 0.5 * (none + some);
                    if (w.Through(a, middle).Ok)
                        some = middle;
                    else
                        none = middle;
                }
                Try(some);
            }
        }
        double fast = PlanLimits.Fast(e, a) + PlanLimits.Tilted(off);
        if (best is { } found)
            return found.Cost with { Penalty = found.Cost.Penalty + fast };
        double all = 1000.0 * (leave - arrive).Length;
        return new FlybyCost(all, b.Radius + b.EntryAlt, 0.0, all, n, Aerocapture.Thin(0.0) + fast) { WindowKm = 0.0 };
    }
}
