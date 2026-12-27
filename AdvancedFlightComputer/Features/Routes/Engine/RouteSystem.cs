using System.Text;
using static AdvancedFlightComputer.Routes.Engine.YarnballNative;

namespace AdvancedFlightComputer.Routes.Engine;

/// <summary>A central body and what orbits it, at an epoch of the caller. Immutable, so any number of threads can search it.</summary>
public sealed unsafe class RouteSystem : IDisposable
{
    private const string AbiFailure = "the Yarnball library has another interface version than this build of AFC";

    internal YarnballHandle Handle { get; }

    /// <summary>Gravitational parameter of the central body.</summary>
    public double Mu { get; }
    public IReadOnlyList<RouteBody> Bodies { get; }

    private RouteSystem(ulong id, double mu, IReadOnlyList<RouteBody> bodies)
    {
        Handle = new YarnballHandle(id);
        Mu = mu;
        Bodies = bodies;
    }

    /// <summary>A system from states at the epoch. Transfers go the way that is prograde about <paramref name="pole"/>.</summary>
    public static RouteSystem Create(double mu, Vector pole, IReadOnlyList<RouteBody> bodies)
    {
        CheckVersion();
        var native = new YbBody[bodies.Count];
        for (int k = 0; k < native.Length; k++)
        {
            RouteBody b = bodies[k];
            YbVec3 position = ToNative(b.Position), velocity = ToNative(b.Velocity);
            RouteStatus status = yb_elements_from_state(mu, in position, in velocity, out YbElements orbit);
            if (status != RouteStatus.Ok)
                throw new RouteException(status, $"{b.Name}: {LastError()}");
            if (!(b.Period >= 0.0) || !double.IsFinite(b.Period))
                throw new RouteException(RouteStatus.BadArgument, $"{b.Name}: the period is not a positive number");
            orbit.MeanMotion = b.Period > 0.0 ? Math.Tau / b.Period : 0.0;
            native[k] = new YbBody { Orbit = orbit, Mu = b.Mu, Radius = b.Radius, SafeRadius = b.SafeRadius, Soi = b.SphereOfInfluence };
        }
        YbVec3 up = ToNative(pole);
        ulong id;
        fixed (YbBody* first = native)
            Check(yb_system_create(mu, in up, first, (nuint)native.Length, out id));
        return new RouteSystem(id, mu, [.. bodies]);
    }

    /// <summary>The library's own Sun and planets at J2000, for checks. The bodies carry names and no states.</summary>
    internal static RouteSystem Solar()
    {
        CheckVersion();
        Check(yb_system_solar(out ulong id));
        string[] names = ["Mercury", "Venus", "Earth", "Mars", "Jupiter", "Saturn", "Uranus", "Neptune"];
        return new RouteSystem(id, 1.32712440018e20, [.. names.Select(name => new RouteBody(name, default, default, 0, 0, 0, 0))]);
    }

    public (Vector Position, Vector Velocity) State(int body, double time)
    {
        Check(yb_system_state(Handle, RouteProblem.Index(body), time, out YbVec3 r, out YbVec3 v));
        return (FromNative(r), FromNative(v));
    }

    /// <summary>
    /// How far a body strays from where <paramref name="truth"/> says it is, as a share of its distance from the centre.
    /// The search assumes unperturbed ellipses, so check it against the source of the bodies before trusting a route.
    /// </summary>
    public double Drift(int body, double time, Func<int, double, Vector> truth)
    {
        Vector actual = truth(body, time);
        return (State(body, time).Position - actual).Length / actual.Length;
    }

    /// <summary>The cheapest route per flyby sequence and launch window, cheapest first. With <paramref name="sequence"/>, the bodies after the departure, only that sequence.</summary>
    public IReadOnlyList<Route> Search(RouteProblem problem, IReadOnlyList<int>? sequence = null, RouteMonitor? monitor = null)
    {
        YbProblem native = problem.ToNative();
        uint[] order = [.. (sequence ?? []).Select(RouteProblem.Index)];
        ulong id;
        fixed (uint* first = order)
            Check(yb_search(Handle, in native, first, (nuint)order.Length, RouteMonitor.HandleOf(monitor), out id));
        GC.KeepAlive(problem);
        using var list = new YarnballHandle(id);
        Check(yb_routes_count(list, out uint count));
        var routes = new Route[count];
        YbLeg* legs = stackalloc YbLeg[MaxRoute];
        for (uint k = 0; k < count; k++)
        {
            Check(yb_routes_get(list, k, out YbRoute route, legs, MaxRoute));
            routes[k] = Read(in route, legs);
        }
        return routes;
    }

    /// <summary>The route through <paramref name="bodies"/> on <paramref name="dates"/>, with a powered flyby where needed.</summary>
    public Route Compute(RouteProblem problem, IReadOnlyList<int> bodies, IReadOnlyList<double> dates)
    {
        YbProblem native = problem.ToNative();
        (uint[] order, double[] times) = Itinerary(bodies, dates);
        YbLeg* legs = stackalloc YbLeg[MaxRoute];
        fixed (uint* b = order)
        fixed (double* t = times)
        {
            Check(yb_route_compute(Handle, in native, b, t, (nuint)order.Length, out YbRoute route, legs, MaxRoute));
            GC.KeepAlive(problem);
            return Read(in route, legs);
        }
    }

    public Porkchop Porkchop(int from, int to, (double Start, double End) departure, int departures, (double Min, double Max) flightTime, int flightTimes, RouteMonitor? monitor = null)
    {
        long cells = Math.Max(0L, departures) * Math.Max(0L, flightTimes);
        if (cells is 0 or > MaxCells)
            throw new RouteException(RouteStatus.BadArgument, $"{cells} porkchop cells, at least 1 and at most {MaxCells} are allowed");
        var grid = new YbGrid
        {
            From = RouteProblem.Index(from), To = RouteProblem.Index(to), NDep = (uint)departures, NTof = (uint)flightTimes,
            DepStart = departure.Start, DepEnd = departure.End, TofMin = flightTime.Min, TofMax = flightTime.Max,
        };
        var leave = new double[cells];
        var arrive = new double[cells];
        fixed (double* a = leave)
        fixed (double* b = arrive)
            Check(yb_porkchop(Handle, in grid, RouteMonitor.HandleOf(monitor), a, b, (nuint)cells));
        return new Porkchop(departures, flightTimes, leave, arrive);
    }

    public void Dispose() => Handle.Dispose();

    /// <summary>Objects alive in the library, to find leaks in tests.</summary>
    internal static long LiveHandles => (long)yb_live_handles();

    internal static (uint[] Bodies, double[] Dates) Itinerary(IReadOnlyList<int> bodies, IReadOnlyList<double> dates)
    {
        if (bodies.Count != dates.Count)
            throw new RouteException(RouteStatus.BadArgument, $"{bodies.Count} bodies but {dates.Count} dates");
        return ([.. bodies.Select(RouteProblem.Index)], [.. dates]);
    }

    private static void CheckVersion()
    {
        if (yb_abi_version() != AbiVersion)
            throw new RouteException(RouteStatus.Internal, AbiFailure);
    }

    internal static void Check(RouteStatus status)
    {
        if (status == RouteStatus.Cancelled)
            throw new OperationCanceledException();
        if (status != RouteStatus.Ok)
            throw new RouteException(status, LastError());
    }

    private static string LastError()
    {
        const int Capacity = 512;
        byte* text = stackalloc byte[Capacity];
        int length = (int)Math.Min(yb_last_error(text, Capacity), Capacity) - 1;
        return length > 0 ? Encoding.UTF8.GetString(text, length) : "unknown error";
    }

    internal static Route Read(in YbRoute route, YbLeg* legs)
    {
        var list = new RouteLeg[route.Bodies - 1];
        for (int k = 0; k < list.Length; k++)
        {
            ref YbLeg l = ref legs[k];
            list[k] = new RouteLeg
            {
                From = (int)l.BodyFrom,
                To = (int)l.BodyTo,
                Depart = l.Depart,
                BurnTime = l.Burn,
                Arrive = l.Arrive,
                FromPosition = FromNative(l.Body1Position),
                FromVelocity = FromNative(l.Body1Velocity),
                DepartVelocity = FromNative(l.Velocity1),
                BurnPosition = FromNative(l.BurnPosition),
                VelocityBefore = FromNative(l.VelocityBefore),
                VelocityAfter = FromNative(l.VelocityAfter),
                ToPosition = FromNative(l.Body2Position),
                ToVelocity = FromNative(l.Body2Velocity),
                ArriveVelocity = FromNative(l.Velocity2),
                Flyby = new Flyby(l.FlybyDv, l.FlybyRadius, l.FlybyTurn),
            };
        }
        return new Route
        {
            Legs = list,
            DepartureDv = route.DepartureDv,
            FlybyDv = route.FlybyDv,
            BurnDv = route.BurnDv,
            ArrivalDv = route.ArrivalDv,
            TotalDv = route.TotalDv,
            Score = route.Score,
            VinfLaunch = route.VinfLaunch,
            VinfArrive = route.VinfArrive,
        };
    }

    private static YbVec3 ToNative(Vector v) => new() { X = v.X, Y = v.Y, Z = v.Z };

    private static Vector FromNative(YbVec3 v) => new(v.X, v.Y, v.Z);
}
