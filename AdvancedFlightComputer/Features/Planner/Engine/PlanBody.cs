using System;
using System.Collections.Generic;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>An ellipse in the common frame of the plan, about the parent of the body on it. Times are days on the clock of the plan.</summary>
/// <param name="ToPeriapsis">Unit vector to the periapsis.</param>
/// <param name="Along">Unit vector 90 deg ahead of it in the orbit.</param>
/// <param name="Mean0">Mean anomaly at time 0, rad.</param>
/// <param name="Rate">Mean motion, rad per day.</param>
/// <param name="SpeedMu">The gravity the speed comes from, km^3/s^2.</param>
public sealed record PlanEllipse(V3 ToPeriapsis, V3 Along, double SemiMajor, double Eccentricity, double Mean0, double Rate, double SpeedMu)
{
    public (V3 R, V3 V) At(double t)
    {
        double e = Eccentricity, nu = PlanMath.TrueAnomaly(e, PlanMath.Turn(Mean0 + Rate * t, 2.0 * Math.PI));
        double p = SemiMajor * (1.0 - e * e), r = p / (1.0 + e * Math.Cos(nu)), v = Math.Sqrt(SpeedMu / p);
        double sin = Math.Sin(nu), cos = Math.Cos(nu);
        return ((ToPeriapsis * cos + Along * sin) * r, ToPeriapsis * (-v * sin) + Along * (v * (e + cos)));
    }

    public V3 Normal => V3.Cross(ToPeriapsis, Along);

    /// <summary>The ellipse through a state at a time, about a body of gravity <paramref name="mu"/>.</summary>
    public static PlanEllipse Of(V3 r, V3 v, double t, double mu)
    {
        double distance = r.Length, a = 1.0 / (2.0 / distance - V3.Dot(v, v) / mu);
        V3 h = V3.Cross(r, v), normal = h.Unit();
        V3 toPe = V3.Cross(v, h) * (1.0 / mu) - r * (1.0 / distance);
        double e = toPe.Length;
        V3 p = e > 1e-9 ? toPe.Unit() : r.Unit(), q = V3.Cross(normal, p);
        if (!(e > 1e-9))
            e = 0.0;
        double nu = Math.Atan2(V3.Dot(r, q), V3.Dot(r, p));
        double anomaly = 2.0 * Math.Atan2(Math.Sqrt(1.0 - e) * Math.Sin(nu / 2.0), Math.Sqrt(1.0 + e) * Math.Cos(nu / 2.0));
        double rate = Math.Sqrt(mu / (a * a * a)) * PlanMath.DayS;
        return new PlanEllipse(p, q, a, e, anomaly - e * Math.Sin(anomaly) - rate * t, rate, mu);
    }
}

/// <summary>A body or a craft of the plan. Fixed once made, so a worker can read it.</summary>
public sealed class PlanBody
{
    public required string Name { get; init; }
    public required PlanEllipse Orbit { get; init; }
    public double Mu { get; init; }
    public double Radius { get; init; }
    /// <summary>Altitude of the top of the atmosphere, km. 0 without one.</summary>
    public double EntryAlt { get; init; }
    /// <summary>No ground to land on.</summary>
    public bool Giant { get; init; }
    /// <summary>A small body around the star. It has the low orbits of a moon.</summary>
    public bool Small { get; init; }
    /// <summary>The body it orbits, or null around the star.</summary>
    public PlanBody? Parent { get; init; }
    /// <summary>The lowest orbit to plan with, km.</summary>
    public double LowAlt { get; init; }
    /// <summary>Radius of the sphere of influence, km.</summary>
    public double Sphere { get; init; }
    /// <summary>The square of the speed far out of a craft that has this speed at the edge of the sphere of influence, km^2/s^2. A leg between bodies knows only that one, because this body does not pull on it.</summary>
    public double FarSq(double speed) => speed * speed - (Sphere > 0.0 ? 2.0 * Mu / Sphere : 0.0);
    internal V3 Far(V3 edge) => edge * (Math.Sqrt(Math.Max(1e-4, FarSq(edge.Length))) / Math.Max(1e-9, edge.Length));
    /// <summary>The highest orbit that still belongs to it, as a radius, km.</summary>
    public double Hill { get; init; }
    /// <summary>Longitude of the prime meridian in the frame of the body at time 0, deg, and its rate, deg per day.</summary>
    public double Spin0 { get; init; }
    public double SpinRate { get; init; }
    /// <summary>The prime meridian faces the parent.</summary>
    public bool FacesParent { get; init; }
    /// <summary>The axes of the body frame, not turning, in the common frame. Z is the spin axis.</summary>
    public V3 AxisX { get; init; } = new(1.0, 0.0, 0.0);
    public V3 AxisY { get; init; } = new(0.0, 1.0, 0.0);
    public V3 AxisZ { get; init; } = V3.UnitZ;
    /// <summary>A craft: a point to meet, without gravity.</summary>
    public bool Craft { get; init; }
    /// <summary>A sphere of influence of fewer radii than this has no room for an orbit.</summary>
    public const double LeastSphere = 1.5;
    /// <summary>A moon whose sphere of influence is under its ground or hardly above it, as at Phobos and Deimos. Nothing can orbit it, so it is met like a craft.</summary>
    public bool Rock { get; init; }

    /// <summary>A point to meet, a craft or a moon that nothing can orbit. The costs divide by a radius, so it has one of ten metres and next to no gravity.</summary>
    public static PlanBody Point(string name, PlanBody? parent, PlanEllipse orbit, bool rock = false)
        => new() { Name = name, Parent = parent, Orbit = orbit, Craft = true, Rock = rock, Mu = 1e-9, Radius = 0.01 };

    /// <summary>What the craft can fly in the air here, or null while its aerodynamics are not known.</summary>
    public EntryAir? Air { get; init; }

    public bool IsMoon => Parent != null;

    /// <summary>It turns too slowly to pick a landing site by the arrival time.</summary>
    public bool Slow => IsMoon || Craft || Math.Abs(SpinRate) < 20.0;

    /// <summary>A landing has to go through an orbit: no air to brake in, or too slow a turn.</summary>
    public bool LandsFromOrbit => Slow || !(EntryAlt > 0.0);

    public double Period => 2.0 * Math.PI / Orbit.Rate;

    /// <summary>The altitude of a craft above the body it orbits, km.</summary>
    public double CraftAlt => Craft && Parent != null ? Orbit.SemiMajor - Parent.Radius : 0.0;

    /// <summary>The normal of the orbit in the frame of the parent.</summary>
    public V3 NormalInParent => Parent!.ToBody(Orbit.Normal);

    public V3 ToBody(V3 v) => new(V3.Dot(AxisX, v), V3.Dot(AxisY, v), V3.Dot(AxisZ, v));

    public V3 FromBody(V3 v) => AxisX * v.X + AxisY * v.Y + AxisZ * v.Z;

    /// <summary>Longitude of the prime meridian in the body frame, deg.</summary>
    public double Spin(double t)
    {
        if (!FacesParent)
            return Spin0 + SpinRate * t;
        return PlanMath.Longitude(ToBody(-Orbit.At(t).R));
    }

    /// <summary>The position about the star.</summary>
    public V3 FromStar(double t) => Parent is { } parent ? parent.Orbit.At(t).R + Orbit.At(t).R : Orbit.At(t).R;

    public override string ToString() => Name;
}

/// <summary>The star and every body a plan can name.</summary>
public sealed class PlanSystem
{
    private readonly Dictionary<string, PlanBody> _byName = new(StringComparer.Ordinal);

    public PlanSystem(string star, double mu, IEnumerable<PlanBody> bodies)
    {
        Star = star;
        Mu = mu;
        foreach (PlanBody body in bodies)
        {
            if (_byName.TryAdd(body.Name, body))
                All.Add(body);
        }
    }

    public string Star { get; }
    public double Mu { get; }
    public List<PlanBody> All { get; } = new();

    public PlanBody this[string name] => _byName[name];

    public PlanBody? Find(string name) => _byName.GetValueOrDefault(name);

    public bool Has(string name) => _byName.ContainsKey(name);
}
