using System;
using System.Collections.Generic;
using AdvancedFlightComputer.Routes.Engine;
using Brutal.Numerics;
using KSA;
// The game may have types of the same names.
using Route = AdvancedFlightComputer.Routes.Engine.Route;
using Vector = AdvancedFlightComputer.Routes.Engine.Vector;

namespace AdvancedFlightComputer.Features.Routes;

/// <summary>The two ends of a route search and the body it flies about.</summary>
/// <param name="AtStart">The route leaves from the start of the plan itself, and not from the planet of the moon the plan starts at.</param>
internal readonly record struct RouteEnds(IOrbiter From, IOrbiter To, IParentBody Centre, bool AtStart);

/// <summary>
/// Reads the bodies of the game into a <see cref="RouteSystem"/>. A route runs between two bodies about the same centre, such as two planets or two moons of one planet. An end at another planet's moon, or at a
/// craft there, stands for its planet, and the plan adds the rest. A route to a moon of the body the craft orbits starts at the craft itself. States are in the centre's CCI frame, and times count from the moment
/// of the read. Main thread only. The result holds no game object that a worker reads.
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
    /// <summary>As in <see cref="RouteEnds"/>.</summary>
    public required bool AtStart { get; init; }
    public required string Centre { get; init; }
    /// <summary>From the CCI frame of the centre to its CCE frame, the one of the mission planner.</summary>
    public required doubleQuat ToCommon { get; init; }

    /// <summary>A vector of a route in the CCE frame of the centre.</summary>
    public Vector Common(Vector v) => ToVector(new double3(v.X, v.Y, v.Z).Transform(ToCommon));

    /// <summary>A vector of the CCE frame of the centre in the frame of the routes.</summary>
    public Vector Own(Vector v) => ToVector(new double3(v.X, v.Y, v.Z).Transform(ToCommon.Inverse()));

    public string Name(int body) => System.Bodies[body].Name;

    public RouteBody Target => System.Bodies[To];

    public void Dispose() => System.Dispose();

    /// <summary>The ends of a route between two places of the plan, or null when no route joins them.</summary>
    /// <param name="craft">The craft, for a route to a moon of the body it orbits. Null for none.</param>
    public static RouteEnds? Find(Vehicle? craft, string from, string to)
    {
        if (Universe.CurrentSystem is not { } system || from.Length == 0 || to.Length == 0 || from == to || system.Get(from) is not IOrbiter start || system.Get(to) is not IOrbiter end)
            return null;
        RouteEnds ends;
        if (start is IParentBody body && end.Parent == body)
        {
            if (craft is not { IsDisposed: false } || craft.Parent != body || craft.Id == to)
                return null;
            ends = new RouteEnds(craft, end, body, AtStart: true);
        }
        else if (start.Parent == end.Parent)
            ends = new RouteEnds(start, end, start.Parent, AtStart: true);
        else
        {
            IOrbiter first = Planet(start), last = Planet(end);
            if (first == last)
                return null;
            ends = new RouteEnds(first, last, first.Parent, first == start);
        }
        return Usable((Astronomical)ends.From, ends.From) && Usable((Astronomical)ends.To, ends.To) ? ends : null;
    }

    private static IOrbiter Planet(IOrbiter orbiter)
    {
        while (orbiter.Parent is IOrbiter above)
            orbiter = above;
        return orbiter;
    }

    /// <summary>The bodies a fixed sequence can name: those with gravity around the centre of the route.</summary>
    public static void FlybyBodies(in RouteEnds ends, List<string> ids)
    {
        ids.Clear();
        if (Universe.CurrentSystem == null)
            return;
        foreach (Astronomical body in Universe.CurrentSystem.All.AsSpan())
        {
            if (body is IOrbiter orbiter && body is IParentBody && orbiter.Parent == ends.Centre && Usable(body, orbiter))
                ids.Add(body.Id);
        }
    }

    /// <param name="parkAltKm">The altitude of the round orbit a route leaves a body from.</param>
    /// <exception cref="RouteException">The bodies can't be used, with the reason.</exception>
    public static RouteFrame Read(in RouteEnds ends, double parkAltKm, double checkSpanS)
    {
        if (Universe.CurrentSystem == null)
            throw new RouteException(RouteStatus.BadArgument, "NO BODIES");
        (IOrbiter from, IOrbiter to, IParentBody centre, bool atStart) = ends;
        UniverseTime now = Universe.GetElapsedTime();
        double epoch = now.Seconds();

        var orbits = new List<Orbit>();
        var bodies = new List<RouteBody>();
        void Add(string id, IOrbiter orbiter)
        {
            RouteBody body = Body(id, orbiter, now);
            // One without usable gravity can still be an end of the route.
            bodies.Add(body.Mu < centre.Mu && body.SafeRadius >= body.Radius && body.Radius > 0.0 ? body : body with { Mu = 0.0, Radius = 0.0, SafeRadius = 0.0, SphereOfInfluence = 0.0 });
            orbits.Add(orbiter.Orbit);
        }
        Add(from.Id, from);
        Add(to.Id, to);

        var others = new List<(double Mu, string Id, IOrbiter Orbiter)>();
        foreach (Astronomical body in Universe.CurrentSystem.All.AsSpan())
        {
            if (body is Vehicle || body is not IOrbiter orbiter || body is not IParentBody parent || orbiter.Parent != centre
                || body.Id == from.Id || body.Id == to.Id || !(parent.Mu > 0.0) || !Usable(body, orbiter))
                continue;
            others.Add((parent.Mu, body.Id, orbiter));
        }
        others.Sort((a, b) => b.Mu.CompareTo(a.Mu));
        for (int i = 0; i < Math.Min(others.Count, MostBodies - 2); i++)
            Add(others[i].Id, others[i].Orbiter);

        Vector pole = Vector.Cross(bodies[0].Position, bodies[0].Velocity);
        RouteSystem system = RouteSystem.Create(centre.Mu, pole, bodies);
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
            Parking = atStart && bodies[0].Mu > 0.0 ? new EndOrbit(Math.Max(bodies[0].Radius + parkAltKm * 1000.0, bodies[0].SafeRadius), 0.0) : default,
            AtStart = atStart,
            Centre = centre.Id,
            ToCommon = centre.GetCci2Cce(),
        };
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

    private static Vector ToVector(double3 v) => new(v.X, v.Y, v.Z);
}
