using System;
using System.Collections.Generic;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>A coast that comes into the sphere of influence of a moon where the plan has none: when, and how near to it, km.</summary>
internal readonly record struct Stray(PlanBody Moon, double T, double Distance);

/// <summary>
/// Looks for moons in the way of the coasts about a planet. The legs have the moons as points, so a leg or an orbit it waits in can go through a sphere of influence that bends it into another path.
/// </summary>
internal static class PlanStray
{
    /// <summary>The first moon in the way of a leg, or of the orbits before its departure. The bodies at its ends count only away from those ends.</summary>
    /// <param name="from">The body the leg leaves, as <paramref name="to"/>, or the centre.</param>
    /// <param name="wide">How many times its size a sphere of influence counts as.</param>
    public static Stray? Of(PlanSystem system, PlanLeg leg, PlanBody from, PlanBody to, double wide = 1.0)
    {
        if (leg.Centre is not { } b)
            return null;
        List<PlanBody> moons = Moons(system, b);
        if (moons.Count == 0)
            return null;
        foreach (PlanLead lead in leg.Lead)
        {
            double speed = Math.Sqrt(2.0 * b.Mu * lead.Ap / (lead.Pe * (lead.Pe + lead.Ap)));
            // Each starts at an apsis.
            bool top = lead.Start > 0.5 * Math.PI;
            V3 u = top ? -lead.ToPeriapsis : lead.ToPeriapsis;
            if (Arc(moons, b.Mu, u * (top ? lead.Ap : lead.Pe), V3.Cross(lead.Normal, u) * (top ? speed * lead.Pe / lead.Ap : speed), lead.From, lead.To, null, null, wide) is { } waiting)
                return waiting;
        }
        if (leg.Burn is not { } burn)
            return Arc(moons, b.Mu, leg.From, leg.Velocity, leg.Depart, leg.Arrive, from, to, wide);
        return Arc(moons, b.Mu, leg.From, leg.Velocity, leg.Depart, burn.T, from, null, wide) ?? Arc(moons, b.Mu, burn.Position, burn.After, burn.T, leg.Arrive, null, to, wide);
    }

    /// <summary>The first moon in the way of a coast about a planet.</summary>
    /// <param name="to">The body that the coast leads to, or null.</param>
    /// <param name="from">The one that it comes from, or null.</param>
    public static Stray? Of(PlanSystem system, PlanBody b, in CraftState s, double until, PlanBody? to = null, PlanBody? from = null, double wide = 1.1) => Arc(Moons(system, b), b.Mu, s.R, s.V, s.T, until, from, to, wide);

    private static List<PlanBody> Moons(PlanSystem system, PlanBody b)
    {
        var moons = new List<PlanBody>();
        foreach (PlanBody m in system.All)
            if (!m.Craft && m.Parent == b && m.Sphere > 0.0)
                moons.Add(m);
        return moons;
    }

    private static Stray? Arc(List<PlanBody> moons, double mu, V3 r, V3 v, double t0, double t1, PlanBody? from, PlanBody? to, double wide)
    {
        if (!(t1 > t0))
            return null;
        (double pe, double e, _) = PlanNext.Shape(r, v, mu);
        double p = pe * (1.0 + e), ap = e < 1.0 ? p / (1.0 - e) : double.PositiveInfinity, turn = e < 1.0 ? 2.0 * Math.PI * Math.Sqrt(Math.Pow(pe / (1.0 - e), 3.0) / mu) / DayS : 0.0;
        // The time since a periapsis at a radius on the way out.
        double Since(double radius) => TimeFromPeriapsis(e, pe, mu, Acos((p / radius - 1.0) / Math.Max(e, 1e-12)));
        double low0 = t0 - Since(Math.Clamp(r.Length, pe, ap)) * (V3.Dot(r, v) < 0.0 ? -1.0 : 1.0), energy = V3.Dot(v, v) - 2.0 * mu / r.Length;
        Stray? first = null;
        foreach (PlanBody m in moons)
        {
            double sphere = wide * m.Sphere, near = m.Orbit.SemiMajor * (1.0 - m.Orbit.Eccentricity) - sphere, far = m.Orbit.SemiMajor * (1.0 + m.Orbit.Eccentricity) + sphere;
            if (ap < near || pe > far)
                continue;
            double inner = pe >= near ? 0.0 : Since(near), outer = ap <= far ? 0.5 * turn : Since(far);
            // No faster than this towards each other.
            double fastest = (Math.Sqrt(Math.Max(0.0, energy + 2.0 * mu / Math.Max(pe, near))) + Math.Sqrt(m.Orbit.SpeedMu * (1.0 + m.Orbit.Eccentricity) / (m.Orbit.SemiMajor * (1.0 - m.Orbit.Eccentricity)))) * DayS;
            double Gap(double t) => (Coast(r, v, t - t0, mu).R - m.Orbit.At(t).R).Length - sphere;
            double Step(double gap) => Math.Max(Math.Abs(gap), 0.05 * sphere) / fastest;
            // The visits at the ends belong to the plan.
            double begin = t0, end = t1;
            while (m == from && begin < t1 && Gap(begin) is var g && g < 0.0)
                begin += Step(g);
            while (m == to && end > begin && Gap(end) is var g && g < 0.0)
                end -= Step(g);
            // Only the parts of each turn that are as far out as the moon.
            int k = turn > 0.0 ? (int)Math.Floor((begin - low0) / turn) : 0, last = turn > 0.0 ? (int)Math.Ceiling((end - low0) / turn) : 0;
            for (; k <= last && first?.Moon != m; k++)
            {
                for (int side = -1; side <= 1; side += 2)
                {
                    double at = low0 + k * turn, a = Math.Max(begin, side < 0 ? at - outer : at + inner), z = Math.Min(Math.Min(end, first?.T ?? end), side < 0 ? at - inner : at + outer);
                    while (a < z)
                    {
                        double gap = Gap(a);
                        if (gap <= 0.0)
                        {
                            double least = gap;
                            for (double t = a; t < t1 && gap <= 0.0; t += Step(gap))
                                least = Math.Min(least, gap = Gap(t));
                            first = new Stray(m, a, least + sphere);
                            break;
                        }
                        a += Step(gap);
                    }
                    if (first?.Moon == m)
                        break;
                }
            }
        }
        return first;
    }
}
