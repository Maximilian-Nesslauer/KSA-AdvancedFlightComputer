using System;
using System.Collections.Generic;
using AdvancedFlightComputer.Routes.Engine;
using Brutal.Numerics;
using KSA;
// The game may have types of the same names.
using Route = AdvancedFlightComputer.Routes.Engine.Route;
using Vector = AdvancedFlightComputer.Routes.Engine.Vector;

namespace AdvancedFlightComputer.Features.Routes;

/// <summary>
/// Reads the bodies of the game into a <see cref="RouteSystem"/>. A route starts either at the body the craft orbits, for destinations around the same centre
/// as that body (Earth to Jupiter), or at the craft itself, for destinations around the body it orbits. States are in the centre's CCI frame, and times count from the moment of the read.
/// Main thread only. The result holds no game object that a worker reads.
/// </summary>
internal sealed class RouteFrame : IDisposable
{
    /// <summary>Beyond the strongest ones no body turns a craft enough to matter, and the search gets slow.</summary>
    private const int MostBodies = 64;
    private const double MostEccentricity = 0.98;
    /// <summary>Room above the air or the highest terrain for the periapsis of a flyby.</summary>
    private const double SafeMargin = 1.01;
    /// <summary>A body may stray this share of its distance from the ellipse the search flies to. Every orbit of the game is such an ellipse, so more means that this reading is wrong.</summary>
    private const double DriftLimit = 1e-4;

    public required RouteSystem System { get; init; }
    public required double EpochS { get; init; }
    public required int From { get; init; }
    public required int To { get; init; }
    public required EndOrbit Parking { get; init; }
    /// <summary>The route starts at the craft itself, not at the body it orbits.</summary>
    public required bool FromCraft { get; init; }
    /// <summary>The craft stood on the body the route leaves, so it launches first.</summary>
    public required bool FromGround { get; init; }
    /// <summary>From the CCI frame of the centre to that of the body the route leaves. Both keep their orientation in space.</summary>
    public required doubleQuat ToStart { get; init; }
    /// <summary>From the CCI frame of the centre to its CCE frame, the one of the mission planner.</summary>
    public required doubleQuat ToCommon { get; init; }

    /// <summary>The direction a route leaves the start body in, in the CCI frame of that body.</summary>
    public Vector Asymptote(Route route)
    {
        Vector v = route.Legs[0].VinfOut;
        return ToVector(new double3(v.X, v.Y, v.Z).Transform(ToStart));
    }

    /// <summary>A vector of a route in the CCE frame of the centre.</summary>
    public Vector Common(Vector v) => ToVector(new double3(v.X, v.Y, v.Z).Transform(ToCommon));

    public string Name(int body) => System.Bodies[body].Name;

    public RouteBody Target => System.Bodies[To];

    public void Dispose() => System.Dispose();

    /// <summary>What a route of <paramref name="source"/> can end at: what orbits the same body, and what orbits the centre of that body.</summary>
    public static void Destinations(Vehicle source, List<TransferObject> list)
    {
        list.Clear();
        if (Universe.CurrentSystem == null || source.Parent is not { } parent)
            return;
        IParentBody? centre = (parent as IOrbiter)?.Parent;
        foreach (Astronomical body in Universe.CurrentSystem.All.AsSpan())
        {
            if (body is not IOrbiter orbiter || body.Id == source.Id || body.Id == parent.Id || !Usable(body, orbiter))
                continue;
            if (centre != null && orbiter.Parent == centre)
                list.Add(new TransferObject(body));
        }
        foreach (Astronomical body in Universe.CurrentSystem.All.AsSpan())
        {
            if (body is IOrbiter orbiter && body.Id != source.Id && orbiter.Parent == parent && Usable(body, orbiter))
                list.Add(new TransferObject(body));
        }
    }

    /// <summary>The periods the search ranges come from, s, or null when no route can be searched.</summary>
    public static (double Mu, double From, double To)? Periods(Vehicle source, IOrbiter destination)
    {
        if (Start(source, destination) is not { } start)
            return null;
        double from = start.From.Orbit.Period, to = destination.Orbit.Period;
        return from > 0.0 && to > 0.0 && double.IsFinite(from) && double.IsFinite(to) ? (start.Centre.Mu, from, to) : null;
    }

    /// <summary>The bodies a fixed sequence can name: those with gravity around the centre of the route.</summary>
    public static void FlybyBodies(Vehicle source, IOrbiter destination, List<string> ids)
    {
        ids.Clear();
        if (Universe.CurrentSystem == null || Start(source, destination) is not { } start)
            return;
        foreach (Astronomical body in Universe.CurrentSystem.All.AsSpan())
        {
            if (body is IOrbiter orbiter && body is IParentBody && orbiter.Parent == start.Centre && Usable(body, orbiter))
                ids.Add(body.Id);
        }
    }

    /// <exception cref="RouteException">The bodies can't be used, with the reason.</exception>
    public static RouteFrame Read(Vehicle source, IOrbiter destination, double checkSpanS)
    {
        if (Universe.CurrentSystem == null || Start(source, destination) is not { } start)
            throw new RouteException(RouteStatus.BadArgument, "NO ROUTE FROM THIS ORBIT");
        UniverseTime now = Universe.GetElapsedTime();
        double epoch = now.Seconds();

        var orbits = new List<Orbit>();
        var bodies = new List<RouteBody>();
        void Add(string id, IOrbiter orbiter)
        {
            RouteBody body = Body(id, orbiter, now);
            // One without usable gravity can still be an end of the route.
            bodies.Add(body.Mu < start.Centre.Mu && body.SafeRadius >= body.Radius && body.Radius > 0.0 ? body : body with { Mu = 0.0, Radius = 0.0, SafeRadius = 0.0, SphereOfInfluence = 0.0 });
            orbits.Add(orbiter.Orbit);
        }
        Add(start.From.Id, start.From);
        Add(destination.Id, destination);

        var others = new List<(double Mu, string Id, IOrbiter Orbiter)>();
        foreach (Astronomical body in Universe.CurrentSystem.All.AsSpan())
        {
            if (body is Vehicle || body is not IOrbiter orbiter || body is not IParentBody parent || orbiter.Parent != start.Centre
                || body.Id == start.From.Id || body.Id == destination.Id || !(parent.Mu > 0.0) || !Usable(body, orbiter))
                continue;
            others.Add((parent.Mu, body.Id, orbiter));
        }
        others.Sort((a, b) => b.Mu.CompareTo(a.Mu));
        for (int i = 0; i < Math.Min(others.Count, MostBodies - 2); i++)
            Add(others[i].Id, others[i].Orbiter);

        Vector pole = Vector.Cross(bodies[0].Position, bodies[0].Velocity);
        RouteSystem system = RouteSystem.Create(start.Centre.Mu, pole, bodies);
        try
        {
            for (int k = 0; k < bodies.Count; k++)
            {
                foreach (double share in new[] { 0.31, 1.0 })
                {
                    double drift = system.Drift(k, share * checkSpanS, (body, t) => ToVector(orbits[body].GetStateVectorsAt(new UniverseTime(epoch + t)).PositionCci));
                    if (!(drift <= DriftLimit))
                        throw new RouteException(RouteStatus.Internal, "ORBIT CHECK FAILED: " + bodies[k].Name);
                }
            }
        }
        catch
        {
            system.Dispose();
            throw;
        }
        return new RouteFrame
        {
            System = system,
            EpochS = epoch,
            From = 0,
            To = 1,
            Parking = start.FromCraft ? default : ParkingOf(source),
            FromCraft = start.FromCraft,
            FromGround = !start.FromCraft && source.Situation.HasAnyContact(),
            ToStart = start.FromCraft ? doubleQuat.Identity : doubleQuat.Concatenate(start.Centre.GetCci2Cce(), source.Parent.GetCce2Cci()),
            ToCommon = start.Centre.GetCci2Cce(),
        };
    }

    private static (IOrbiter From, IParentBody Centre, bool FromCraft)? Start(Vehicle source, IOrbiter destination)
    {
        if (source.IsDisposed || source.Parent is not { } parent || destination.Orbit == null)
            return null;
        if (destination.Parent == parent)
            return ClearOrbit(source.Orbit, parent) ? (source, parent, true) : null;
        return parent is IOrbiter body && body.Parent is { } centre && destination.Parent == centre && body.Orbit?.IsBound() == true ? (body, centre, false) : null;
    }

    private static bool Usable(Astronomical body, IOrbiter orbiter)
    {
        if (body is FixedStar || orbiter.Orbit is not { } orbit || !orbit.IsBound() || !(orbit.Eccentricity < MostEccentricity) || !(orbit.Period > 0.0) || !double.IsFinite(orbit.Period))
            return false;
        // A landed craft has an orbit through the ground.
        return body is not Vehicle vehicle || (!vehicle.IsDisposed && vehicle.Parent is { } parent && ClearOrbit(orbit, parent));
    }

    private static bool ClearOrbit(Orbit? orbit, IParentBody parent) => orbit?.IsBound() == true && orbit.Periapsis > parent.GetNearSurfaceRadius();

    private static RouteBody Body(string id, IOrbiter orbiter, UniverseTime now)
    {
        var state = orbiter.Orbit.GetStateVectorsAt(now);
        double mu = 0.0, radius = 0.0, safe = 0.0, sphere = 0.0;
        if (orbiter is not Vehicle && orbiter is IParentBody body && body.Mu > 0.0 && body.MeanRadius > 0.0)
        {
            mu = body.Mu;
            radius = body.MeanRadius;
            safe = Math.Max(body.GetNearSurfaceRadius(), radius) * SafeMargin;
            sphere = double.IsFinite(body.SphereOfInfluence) ? Math.Max(0.0, body.SphereOfInfluence) : 0.0;
        }
        return new RouteBody(id, ToVector(state.PositionCci), ToVector(state.VelocityCci), orbiter.Orbit.Period, mu, radius, safe, sphere);
    }

    /// <summary>The orbit of the craft, which the departure burn leaves at its periapsis, or the lowest orbit while it stands on the ground or falls.</summary>
    private static EndOrbit ParkingOf(Vehicle source)
        => ClearOrbit(source.Orbit, source.Parent) ? new EndOrbit(source.Orbit.Periapsis, source.Orbit.Eccentricity) : default;

    private static Vector ToVector(double3 v) => new(v.X, v.Y, v.Z);
}
