using System;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>The way out of a planet that the leg after it needs: the velocity far out, km/s, when the leg starts, and how many days it takes.</summary>
internal readonly record struct TourExit(V3 Leave, double At, double Days);

/// <summary>Open ways about a planet that pass a place: from an arrival velocity far out, or to a departure velocity.</summary>
internal static class PlanHyperbola
{
    /// <summary>The velocity that a way out has far from the body, or at the edge of its sphere when it is no hyperbola.</summary>
    public static V3 Far(V3 r, V3 v, PlanBody b)
    {
        double energy = V3.Dot(v, v) - 2.0 * b.Mu / r.Length;
        if (!(energy > 1e-9))
            return PlanNext.TimeTo(r, v, b.Mu, b.Sphere, outward: true) is var days && double.IsFinite(days) ? Coast(r, v, days, b.Mu).V : V3.Zero;
        V3 h = V3.Cross(r, v), e = V3.Cross(v, h) * (1.0 / b.Mu) - r.Unit(), toPe = e.Unit();
        double cos = -1.0 / e.Length;
        return (toPe * cos + V3.Cross(h.Unit(), toPe) * System.Math.Sqrt(1.0 - cos * cos)) * System.Math.Sqrt(energy);
    }

    /// <summary>The hyperbola with an arrival velocity far out that passes a point on the near or the far side of the planet: the velocity there, and the days since periapsis.</summary>
    /// <param name="side">1 or -1.</param>
    public static (V3 V, double Days)? Through(PlanBody planet, V3 r, V3 arrive, int side)
    {
        double mu = planet.Mu, d = r.Length, speed = arrive.Length;
        V3 u = arrive.Unit(), out_ = r.Unit();
        double open = 1.0 - V3.Dot(u, out_);
        if (open < 1e-9)
            return null;
        double k = side * Math.Sqrt(mu / (d * open) + speed * speed / 4.0);
        V3 v = u * (k + speed / 2.0) - out_ * (k - speed / 2.0), h = V3.Cross(r, v);
        double p = V3.Dot(h, h) / mu;
        if (p < 1e-6 * d)
            return null;
        double e = (V3.Cross(v, h) * (1.0 / mu) - out_).Length, rp = p / (1.0 + e), climb = V3.Dot(r, v);
        // On the way out it has passed the planet.
        if (climb > 0.0 && rp < planet.Radius + planet.EntryAlt)
            return null;
        double days = TimeFromPeriapsis(e, rp, mu, Acos((p / d - 1.0) / e));
        return (v, climb < 0.0 ? -days : days);
    }

    /// <summary>The same way flown backwards: the velocity at a place that goes out to a velocity far away, and the days since periapsis there.</summary>
    public static (V3 V, double Days)? Out(PlanBody planet, V3 r, V3 leave, int side) => Through(planet, r, -leave, side) is { } w ? (-w.V, -w.Days) : null;

    /// <summary>When a craft that would pass the planet at a time meets a moon on the way, and its velocity there. Null when it hits the planet first.</summary>
    public static (double T, V3 R, V3 V)? Meet(PlanBody planet, PlanBody moon, double t, V3 arrive, int side)
    {
        double at = t;
        for (int i = 0; i < 60; i++)
        {
            V3 r = moon.Orbit.At(at).R;
            if (Through(planet, r, arrive, side) is not { } way)
                return null;
            double miss = t + way.Days - at;
            if (Math.Abs(miss) <= 1e-8)
                return (at, r, way.V);
            at += i < 20 ? miss : 0.5 * miss;
        }
        return null;
    }

    // From a place on the way out to the edge of the sphere of influence, or well outside the moon where a planet has none.
    private static double ToSphere(PlanBody planet, V3 r, V3 v)
        => planet.Sphere > r.Length && PlanNext.TimeTo(r, v, planet.Mu, planet.Sphere, outward: true) is var days && !double.IsNaN(days) ? days : 2.5 * r.Length / v.Length / DayS;

    /// <summary>The way in to a moon, from the edge of the sphere of influence.</summary>
    public static PlanLeg In(PlanBody planet, double t, V3 r, V3 v, V3 moonV)
    {
        double days = ToSphere(planet, r, -v);
        (V3 from, V3 back) = Coast(r, -v, days, planet.Mu);
        return new PlanLeg { Depart = t - days, Arrive = t, From = from, Velocity = -back, To = r, Arriving = v - moonV, Centre = planet, Mu = planet.Mu };
    }

    /// <summary>The way out from a moon, to the edge of the sphere of influence.</summary>
    public static PlanLeg Out(PlanBody planet, double t, V3 r, V3 v, V3 moonV)
    {
        double days = ToSphere(planet, r, v);
        return new PlanLeg { Depart = t, Arrive = t + days, From = r, Velocity = v, To = Coast(r, v, days, planet.Mu).R, Leaving = v - moonV, Normal = V3.Cross(r, v).Unit(), Centre = planet, Mu = planet.Mu };
    }
}
