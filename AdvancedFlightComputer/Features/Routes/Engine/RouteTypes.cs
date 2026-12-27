namespace AdvancedFlightComputer.Routes.Engine;

public readonly record struct Vector(double X, double Y, double Z)
{
    public double Length => Math.Sqrt(X * X + Y * Y + Z * Z);

    public static Vector operator +(Vector a, Vector b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static Vector operator -(Vector a, Vector b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static Vector operator *(Vector a, double k) => new(a.X * k, a.Y * k, a.Z * k);

    public static Vector Cross(Vector a, Vector b) => new(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
}

public sealed class RouteException(RouteStatus status, string message) : Exception(message)
{
    public RouteStatus Status { get; } = status;
}

/// <summary>
/// A body by its state at the epoch, around the central body. SI units.
/// </summary>
/// <param name="Period">Orbit period, s, or 0 to take it from the state.</param>
/// <param name="Mu">0 for a craft or a station.</param>
/// <param name="SafeRadius">The lowest flyby periapsis, from the centre.</param>
/// <param name="SphereOfInfluence">0 for the one Laplace's formula gives.</param>
public sealed record RouteBody(string Name, Vector Position, Vector Velocity, double Period, double Mu, double Radius, double SafeRadius, double SphereOfInfluence = 0.0);

/// <summary>The orbit left or entered at a body. Radius 0 stands for the lowest flyby radius.</summary>
public readonly record struct EndOrbit(double PeriapsisRadius, double Eccentricity);

/// <summary>
/// What an arrival at the target costs by its excess speed and its angle to a plane, m/s, in place of the burn into the capture orbit. For a target that is only a stop on the way, such as the planet of a moon.
/// Row i is at the speed <paramref name="topSpeed"/> * (i / speeds)^2, and column j at the angle 90 deg * (j / tilts)^2, on either side of the plane. Index i * (tilts + 1) + j.
/// </summary>
/// <param name="pole">The normal of the plane, in the frame of the system.</param>
/// <param name="variety">Routes of one sequence that cost about the same and arrive from directions this far apart, rad, are kept beside its best one.</param>
public sealed unsafe class ArrivalPrice(Vector pole, double topSpeed, int speeds, int tilts, ReadOnlySpan<double> prices, double variety = 0.0)
{
    // The library reads it through a pointer, and copies it.
    private readonly double[] _prices = Pinned(speeds, tilts, prices);

    private static double[] Pinned(int speeds, int tilts, ReadOnlySpan<double> prices)
    {
        if (speeds < 1 || tilts < 1 || prices.Length != (speeds + 1) * (tilts + 1))
            throw new RouteException(RouteStatus.BadArgument, $"{prices.Length} arrival prices for {speeds} by {tilts} steps");
        double[] copy = GC.AllocateUninitializedArray<double>(prices.Length, pinned: true);
        prices.CopyTo(copy);
        return copy;
    }

    internal void Write(ref YarnballNative.YbProblem problem)
    {
        problem.ArrivalDv = (double*)System.Runtime.InteropServices.Marshal.UnsafeAddrOfPinnedArrayElement(_prices, 0);
        problem.ArrivalSpeeds = (uint)speeds;
        problem.ArrivalTilts = (uint)tilts;
        problem.ArrivalTopSpeed = topSpeed;
        problem.ArrivalPole = new YarnballNative.YbVec3 { X = pole.X, Y = pole.Y, Z = pole.Z };
        problem.ArrivalVariety = variety;
    }
}

/// <summary>What to search for. Times in seconds from the epoch of the system.</summary>
public sealed record RouteProblem
{
    public required int From { get; init; }
    public required int To { get; init; }
    public int MaxFlybys { get; init; } = 2;

    /// <summary>Capture into <see cref="CaptureOrbit"/>, or fly past.</summary>
    public bool Capture { get; init; } = true;

    public required double LaunchStart { get; init; }
    public required double LaunchEnd { get; init; }

    /// <summary>The longest leg, and the latest arrival after <see cref="LaunchEnd"/>.</summary>
    public required double MaxLegTime { get; init; }

    /// <summary>Step of the date grid.</summary>
    public required double Step { get; init; }

    /// <summary>What a second of flight costs, in m/s of delta-v.</summary>
    public double TimeCost { get; init; }

    /// <summary>A margin for a search with <see cref="Arrival"/>. The prices of a moon lie further apart, and a refinement brings them closer.</summary>
    public const double ArrivalMargin = 0.35;

    /// <summary>Keep routes within this fraction of the best.</summary>
    public double Margin { get; init; } = 0.15;

    public EndOrbit ParkingOrbit { get; init; }
    public EndOrbit CaptureOrbit { get; init; }

    /// <summary>Prices the arrival in place of <see cref="CaptureOrbit"/>.</summary>
    public ArrivalPrice? Arrival { get; init; }

    /// <summary>Most bytes of tables one search may hold.</summary>
    public long MaxMemory { get; init; } = 1L << 30;

    /// <summary>Points into <see cref="Arrival"/>, so keep the problem alive until the call ends.</summary>
    internal YarnballNative.YbProblem ToNative()
    {
        YarnballNative.YbProblem native = Fields();
        Arrival?.Write(ref native);
        return native;
    }

    private YarnballNative.YbProblem Fields() => new()
    {
        From = Index(From),
        To = Index(To),
        MaxFlybys = Index(MaxFlybys),
        Capture = Capture ? 1u : 0u,
        LaunchStart = LaunchStart,
        LaunchEnd = LaunchEnd,
        MaxTof = MaxLegTime,
        Step = Step,
        TimeCost = TimeCost,
        Margin = Margin,
        ParkingRadius = ParkingOrbit.PeriapsisRadius,
        ParkingE = ParkingOrbit.Eccentricity,
        CaptureRadius = CaptureOrbit.PeriapsisRadius,
        CaptureE = CaptureOrbit.Eccentricity,
        MaxMemory = MaxMemory > 0 ? (ulong)MaxMemory : throw new ArgumentOutOfRangeException(nameof(MaxMemory)),
    };

    // A negative index becomes one no system has, which the library refuses by name.
    internal static uint Index(int value) => value < 0 ? uint.MaxValue : (uint)value;
}

/// <summary>A flyby at the start of a leg. <paramref name="Radius"/> is the periapsis, from the centre.</summary>
public readonly record struct Flyby(double Dv, double Radius, double Turn);

/// <summary>One leg: leave a body, coast, burn, coast on to the next body. States are in the frame of the system.</summary>
public sealed record RouteLeg
{
    public required int From { get; init; }
    public required int To { get; init; }
    public required double Depart { get; init; }
    public required double BurnTime { get; init; }
    public required double Arrive { get; init; }
    public required Vector FromPosition { get; init; }
    public required Vector FromVelocity { get; init; }
    /// <summary>Velocity of the craft as it leaves the first body.</summary>
    public required Vector DepartVelocity { get; init; }
    public required Vector BurnPosition { get; init; }
    public required Vector VelocityBefore { get; init; }
    public required Vector VelocityAfter { get; init; }
    public required Vector ToPosition { get; init; }
    public required Vector ToVelocity { get; init; }
    public required Vector ArriveVelocity { get; init; }
    /// <summary>Zeros on the first leg.</summary>
    public required Flyby Flyby { get; init; }

    public Vector VinfOut => DepartVelocity - FromVelocity;
    public Vector VinfIn => ArriveVelocity - ToVelocity;
    public Vector Burn => VelocityAfter - VelocityBefore;
}

/// <summary>A route and its costs, m/s.</summary>
public sealed record Route
{
    public required IReadOnlyList<RouteLeg> Legs { get; init; }
    public required double DepartureDv { get; init; }
    public required double FlybyDv { get; init; }
    public required double BurnDv { get; init; }
    public required double ArrivalDv { get; init; }
    public required double TotalDv { get; init; }
    /// <summary><see cref="TotalDv"/> plus the cost of flight time, which the search minimises.</summary>
    public required double Score { get; init; }
    public required double VinfLaunch { get; init; }
    public required double VinfArrive { get; init; }

    public double Depart => Legs[0].Depart;
    public double Arrive => Legs[^1].Arrive;
    public double FlightTime => Arrive - Depart;
    public int Flybys => Legs.Count - 1;

    /// <summary>The cheapest <paramref name="count"/> of a list, cheapest first, but one of each sequence before a second one of any. A refinement often turns the order of the sequences round.</summary>
    public static Route[] Pick(IEnumerable<Route> routes, int count)
        => [.. routes.OrderBy(route => route.Score).GroupBy(route => string.Join(' ', route.Bodies()))
            .SelectMany(same => same.Select((route, k) => (Route: route, Again: k > 0)))
            .OrderBy(r => r.Again).ThenBy(r => r.Route.Score).Take(count).Select(r => r.Route).OrderBy(route => route.Score)];

    public int[] Bodies() => [.. Legs.Select(leg => leg.From), Legs[^1].To];

    public double[] Dates() => [.. Legs.Select(leg => leg.Depart), Arrive];
}

/// <summary>Excess speeds over departure and flight time, m/s, NaN without a transfer. Index: flight time row * departures + departure.</summary>
public sealed record Porkchop(int Departures, int FlightTimes, double[] Departure, double[] Arrival);

/// <param name="Share">Of the work, 0 to 1. A rough guide for a search, because it can't know what it will prune.</param>
/// <param name="BestScore">m/s, infinite until a route is found.</param>
/// <param name="Route">Bodies of the sequence being searched.</param>
public readonly record struct RouteProgress(double Share, double BestScore, long Sequences, long Arcs, IReadOnlyList<int> Route)
{
    public static readonly RouteProgress Start = new(0.0, double.PositiveInfinity, 0, 0, []);
}
