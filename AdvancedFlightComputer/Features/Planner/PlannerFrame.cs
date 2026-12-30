using System;
using System.Collections.Generic;
using System.Linq;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Planner.Engine;
using Brutal.Numerics;
using KSA;

namespace AdvancedFlightComputer.Features.Planner;

/// <summary>
/// Reads the bodies and the craft of the game into a <see cref="PlanSystem"/>. The common frame is the CCE frame of the star, a body frame is the CCI frame of that body, and the clock is the game time in
/// days. Main thread only. The result holds no game object, so a worker can use it.
/// </summary>
internal static class PlannerFrame
{
    public const double DayS = 86400.0;
    private const double MostEccentricity = 0.98;
    /// <summary>As in RouteFrame: a body further from its ellipse than this share of its distance means that this reading is wrong.</summary>
    private const double DriftLimit = 1e-4;
    /// <summary>Planets below this radius count as small bodies, and above the other as giants, km.</summary>
    private const double SmallRadius = 1500.0, GiantRadius = 20000.0;

    public static double Now => Universe.GetElapsedSeconds() / DayS;

    /// <summary>Where the craft is, as the start of a plan: the body it orbits, or the craft itself on an orbit about the star. Empty without a craft.</summary>
    public static string PlaceOf(Vehicle? source) => source is not { IsDisposed: false, Parent: not null } ? "" : source.Parent is IOrbiter ? source.Parent.Id : source.Id;

    /// <param name="source">The craft to plan for, or null to plan without one.</param>
    /// <exception cref="InvalidOperationException">The system can't be used, with the reason.</exception>
    public static PlanSystem Read(Vehicle? source, double checkSpanDays)
    {
        if (Universe.CurrentSystem is not { } game)
            throw new InvalidOperationException("NO BODIES");
        IParentBody? place = source is { IsDisposed: false } ? source.Parent : null;
        IParentBody star = place ?? game.HomeBody ?? game.GetWorldSun() ?? throw new InvalidOperationException("NO BODIES");
        while (star is IOrbiter orbiter)
            star = orbiter.Parent;
        UniverseTime now = Universe.GetElapsedTime();
        doubleQuat common = star.GetCci2Cce();

        var bodies = new Dictionary<IParentBody, PlanBody>();
        var all = new List<PlanBody>();
        // Planets first, then the moons, so that a parent is there before its children.
        foreach (Astronomical body in game.All.AsSpan())
        {
            if (body is Vehicle || body is not IOrbiter orbiter || body is not IParentBody self || orbiter.Parent != star || Usable(body, orbiter) is not { } orbit || !(self.Mu > 0.0) || !(self.MeanRadius > 0.0))
                continue;
            if (Celestial(body.Id, self, orbit, null, common, now, checkSpanDays) is not { } planet)
                continue;
            bodies[self] = planet;
            all.Add(planet);
        }
        all.Sort((a, b) => a.Orbit.SemiMajor.CompareTo(b.Orbit.SemiMajor));
        var moons = new List<PlanBody>();
        foreach (Astronomical body in game.All.AsSpan())
        {
            if (body is Vehicle || body is not IOrbiter orbiter || body is not IParentBody self || orbiter.Parent == star || !bodies.TryGetValue(orbiter.Parent, out PlanBody? planet) || planet.Parent != null
                || Usable(body, orbiter) is not { } orbit || !(self.Mu > 0.0) || !(self.MeanRadius > 0.0))
                continue;
            if (Celestial(body.Id, self, orbit, planet, orbiter.Parent.GetCci2Cce(), now, checkSpanDays) is not { } moon)
                continue;
            moons.Add(moon);
            bodies[self] = moon;
        }
        moons.Sort((a, b) => a.Orbit.SemiMajor.CompareTo(b.Orbit.SemiMajor));
        all.AddRange(moons);
        foreach (Astronomical body in game.All.AsSpan())
        {
            if (body is not Vehicle craft || craft.IsDisposed || craft.Parent is not { } parent || Usable(craft, craft) is not { } orbit)
                continue;
            PlanBody? around = null;
            if (parent != star && !bodies.TryGetValue(parent, out around))
                continue;
            // The craft that flies the plan is a place to start from only on its own orbit about the star.
            if (ReferenceEquals(craft, source) && parent != star)
                continue;
            if (Ellipse(craft.Id, orbit, parent, parent == star ? common : parent.GetCci2Cce(), now, checkSpanDays) is { } ellipse)
                all.Add(PlanBody.Point(craft.Id, around, ellipse));
        }
        var system = new PlanSystem(star is Astronomical named ? named.Id : "STAR", star.Mu / 1e9, all);
        if (system.All.All(b => b.Craft))
            throw new InvalidOperationException("NO BODIES");
        return system;
    }

    private static Orbit? Usable(Astronomical body, IOrbiter orbiter)
    {
        if (orbiter.Orbit is not { } orbit || !orbit.IsBound() || !(orbit.Eccentricity < MostEccentricity) || !(orbit.Period > 0.0) || !double.IsFinite(orbit.Period))
            return null;
        // A landed craft has an orbit through the ground.
        return body is Vehicle craft && !(orbit.Periapsis > craft.Parent.GetNearSurfaceRadius()) ? null : orbit;
    }

    private static PlanBody? Celestial(string id, IParentBody body, Orbit orbit, PlanBody? parent, doubleQuat parentToCommon, UniverseTime now, double checkSpanDays)
    {
        if (Ellipse(id, orbit, orbit.Parent, parentToCommon, now, checkSpanDays) is not { } ellipse)
            return null;
        double radius = body.MeanRadius / 1000.0, air = body is AtmosphericBody ? Math.Max(0.0, body.GetNearSurfaceRadius() / 1000.0 - radius) : 0.0;
        double clear = Math.Max(0.0, body.GetNearSurfaceRadius() / 1000.0 - radius), sphere = double.IsFinite(body.SphereOfInfluence) ? Math.Max(0.0, body.SphereOfInfluence / 1000.0) : 0.0;
        if (parent != null && sphere > 0.0 && sphere <= PlanBody.LeastSphere * radius)
            return PlanBody.Point(id, parent, ellipse, rock: true);
        // Below this air the game has none to brake in, and the highest ground stands in its place.
        bool small = parent == null && radius < SmallRadius;
        double low = Math.Ceiling(1.2 * clear / 10.0) * 10.0;
        if (parent != null || small)
            low = Math.Max(low, Math.Max(5.0, Math.Round(0.06 * radius / 10.0) * 10.0));

        EntryAir? over = null;
        if (air > 0.0 && body.GetPhysicalAtmosphere() is { Height: > 0.0 } physical)
            over = new EntryAir(body.Mu / 1e9, radius, air, h => h * 1000.0 < physical.Height ? physical.ComputeConditionsAtAltitude(h * 1000.0).Density : 0.0);

        doubleQuat toCommon = body.GetCci2Cce();
        double t = now.Seconds(), rate = Math.Abs(body.GetAngularVelocity()) * DayS / PlanMath.Deg;
        double here = PrimeMeridian(body, now);
        // A hundredth of a turn later shows which way it turns.
        if (rate > 0.0 && PlanMath.Wrap(PrimeMeridian(body, new UniverseTime(t + 3.6 / rate * DayS)) - here, 360.0) < 0.0)
            rate = -rate;
        return new PlanBody
        {
            Name = id, Parent = parent, Orbit = ellipse, Mu = body.Mu / 1e9, Radius = radius, EntryAlt = air, Air = over, LowAlt = low, Small = small, Giant = radius > GiantRadius,
            Sphere = sphere, Hill = sphere > radius ? sphere : 1e12, SpinRate = rate, Spin0 = PlanMath.Turn(here - rate * (t / DayS), 360.0),
            AxisX = Vector(double3.UnitX.Transform(toCommon)), AxisY = Vector(double3.UnitY.Transform(toCommon)), AxisZ = Vector(double3.UnitZ.Transform(toCommon)),
        };
    }

    private static double PrimeMeridian(IParentBody body, UniverseTime at) => PlanMath.Longitude(Vector(double3.UnitX.Transform(body.GetCcf2Cci(at))));

    // The period of the game sets the rate, because it need not follow from the gravity of the parent alone.
    private static PlanEllipse? Ellipse(string id, Orbit orbit, IParentBody parent, doubleQuat toCommon, UniverseTime now, double checkSpanDays)
    {
        double epoch = now.Seconds(), day = epoch / DayS;
        var state = orbit.GetStateVectorsAt(now);
        PlanEllipse ellipse = PlanEllipse.Of(Vector(state.PositionCci.Transform(toCommon)) * 1e-3, Vector(state.VelocityCci.Transform(toCommon)) * 1e-3, day, parent.Mu / 1e9);
        double rate = 2.0 * Math.PI * DayS / orbit.Period;
        ellipse = ellipse with { Rate = rate, Mean0 = PlanMath.Turn(ellipse.Mean0 + (ellipse.Rate - rate) * day, 2.0 * Math.PI) };
        foreach (double share in new[] { 0.31, 1.0 })
        {
            double later = day + share * checkSpanDays;
            V3 real = Vector(orbit.GetStateVectorsAt(new UniverseTime(later * DayS)).PositionCci.Transform(toCommon)) * 1e-3;
            if ((ellipse.At(later).R - real).Length <= DriftLimit * real.Length)
                continue;
            LogHelper.WarnOnce("planner:drift:" + id, $"[AFC] The mission planner leaves {id} out: its orbit is not the ellipse the planner reads.");
            return null;
        }
        return ellipse;
    }

    /// <summary>The gravity of a centre of a coast, km3/s2: a body, or the star for an empty name.</summary>
    public static double MuOf(string centre)
    {
        if (Universe.CurrentSystem is { } game)
            foreach (Astronomical body in game.All.AsSpan())
                if (body is IParentBody parent && (centre.Length > 0 ? body.Id == centre : body is not IOrbiter))
                    return parent.Mu / 1e9;
        return double.NaN;
    }

    /// <summary>The craft stands on the ground of a body.</summary>
    public static bool OnGround(Vehicle? source) => source is { IsDisposed: false, Parent: IOrbiter } && source.Situation.HasAnyContact();

    /// <summary>The first event: from the orbit of the craft, or from the ground under it. Without a craft that the plan can start at, from a low orbit about the home body.</summary>
    public static PlanEvent Start(PlanSystem system, Vehicle? source)
    {
        PlanBody? place = system.Find(PlaceOf(source));
        PlanEvent e = PlanEdit.Start(place ?? system.Find(Universe.CurrentSystem?.HomeBody?.Id ?? "") ?? system.All.First(b => !b.Craft));
        if (place == null || source?.Parent is not IOrbiter)
            return e;
        if (source.Situation.HasAnyContact() || !(source.Orbit.Periapsis > source.Parent.GetNearSurfaceRadius()))
        {
            double3 lla = source.Parent.GetLlaFromCcf(source.Orbit.StateVectors.PositionCci.Transform(source.Parent.GetCci2Ccf()));
            return e with { FromSite = true, Site = PlanEvent.CraftSite, Lat = Math.Round(lla.X, 3), Lon = Math.Round(lla.Y, 3) };
        }
        double alt = Math.Round((source.Orbit.Periapsis - source.Parent.MeanRadius) / 1000.0, 1);
        double high = source.Orbit.Eccentricity < 1.0 ? Math.Round((source.Orbit.Apoapsis - source.Parent.MeanRadius) / 1000.0, 1) : double.NaN;
        // On its way out of the sphere of influence it has no orbit to wait in.
        if (!(high >= alt) || high + place.Radius > place.Hill)
            return e with { Pe = alt, Ap = alt, Inc = Math.Round(PlanMath.Acos(OrbitNormal(source).Z) / PlanMath.Deg, 2) };
        e = e with { Pe = alt, Ap = high, Inc = Math.Round(PlanMath.Acos(OrbitNormal(source).Z) / PlanMath.Deg, 2) };
        return ParkedOf(source, alt, high) is { } parked ? e with { Parked = parked } : e;
    }

    // Rounded, so that the plan is the same text while the craft coasts.
    private static HeldOrbit? ParkedOf(Vehicle source, double pe, double ap)
    {
        var state = source.Orbit.StateVectors;
        doubleQuat toCommon = source.Parent.GetCci2Cce();
        V3 r = Vector(state.PositionCci.Transform(toCommon)) * 1e-3, v = Vector(state.VelocityCci.Transform(toCommon)) * 1e-3;
        double mu = source.Parent.Mu * 1e-9;
        V3 h = V3.Cross(r, v), e = V3.Cross(v, h) * (1.0 / mu) - r.Unit();
        V3 n = h.Unit(), p = e.Length > 1e-5 ? e.Unit() : r.Unit();
        double now = Universe.GetElapsedTime().Seconds() / DayS, period = 2.0 * Math.PI * Math.Sqrt(Math.Pow(source.Parent.MeanRadius * 1e-3 + 0.5 * (pe + ap), 3.0) / mu) / DayS;
        double to = e.Length > 1e-5 ? PlanNext.TimeTo(r, v, mu, V3.Dot(h, h) / mu / (1.0 + e.Length) * (1.0 + 1e-12), outward: true) : 0.0;
        if (!double.IsFinite(to))
            return null;
        // The date is kept as a place in the turn, which does not move while the craft coasts.
        V3 Round(V3 x) => new(Math.Round(x.X, 6), Math.Round(x.Y, 6), Math.Round(x.Z, 6));
        return new HeldOrbit(Math.Round(now + to - period, 5), Round(p), Round(n), pe, ap);
    }

    private static V3 OrbitNormal(Vehicle source)
    {
        var state = source.Orbit.StateVectors;
        return V3.Cross(Vector(state.PositionCci), Vector(state.VelocityCci)).Unit();
    }

    private static V3 Vector(double3 v) => new(v.X, v.Y, v.Z);
}
