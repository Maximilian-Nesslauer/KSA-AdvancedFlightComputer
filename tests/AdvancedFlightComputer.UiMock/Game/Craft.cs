using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Ui.Logic;
using AdvancedFlightComputer.Planner.Engine;
using Brutal.Numerics;

// Stand-ins for the craft of KSA and what it flies with.
namespace KSA;

public sealed class Vehicle : Astronomical, IOrbiter, IFollowable
{
    public bool IsDisposed;
    public Orbit Orbit { get; set; }
    public IParentBody Parent => Orbit.Parent;
    public Situation Situation;
    public object? Target;
    public FlightComputer FlightComputer { get; } = new();
    public FlightPlan FlightPlan { get; }
    public double MeanRadius => 10.0;
    string IOrbiter.Id => Id;

    #region Set by a scenario

    /// <summary>The stages, the first to burn first. The delta-v on board, the length of a burn and the bars come from them.</summary>
    internal StageFuel[] Stages { get; init; } = Array.Empty<StageFuel>();
    /// <summary>Of the engines of each stage, N.</summary>
    internal double[] Thrust { get; init; } = Array.Empty<double>();
    /// <summary>Why the craft takes no command, or empty: "NO SIGNAL." shows the console of a craft out of contact.</summary>
    internal string Refusal = "";
    /// <summary>An engine is on and has propellant. Without one the page asks for a stage.</summary>
    internal bool EngineRuns = true;

    #endregion

    internal Vehicle(string id, IParentBody parent, V3 r, V3 v, double days)
    {
        Id = id;
        Orbit = new Orbit(parent, r, v, days);
        FlightPlan = new FlightPlan(this);
    }

    public double TotalMass => Stages.Length > 0 ? Stages[0].StartMassKg : 1000.0;

    internal FiniteBurnPhase[] Phases => Stages.Zip(Thrust, (s, n) => new FiniteBurnPhase(n, n / s.ExhaustVelocityMs, s.FuelKg * s.ExhaustVelocityMs / n, true)).ToArray();

    public override double3 GetPositionEcl() => ((Astronomical)Parent).GetPositionEcl() + Orbit.At(Universe.GetElapsedTime().Days).R.Game() * 1000.0;
}

public struct Situation
{
    public bool OnGround;

    public readonly bool HasAnyContact() => OnGround;
}

public readonly record struct FiniteBurnPhase(double Thrust, double MassFlowRate, double MaxSeconds, bool StartsStage);

public sealed class PatchedConic(Orbit orbit)
{
    public Orbit Orbit => orbit;
    public BurnTrajectory? BurnTrajectory;
}

/// <summary>The arc of a burn. A burn here takes no time, so there is none.</summary>
public sealed class BurnTrajectory
{
    public object? NextParent;
    public double3 PositionCci, VelocityCci;
}

/// <summary>The coast the craft is on. The game also has the ones after each burn and each sphere of influence.</summary>
public sealed class FlightPlan(Vehicle craft)
{
    public PatchedConic? TryFindPatch(UniverseTime at) => new(craft.Orbit);
}

public sealed class Burn
{
    public UniverseTime Time;
    public double3 DeltaVVlf;
    public Vehicle Vehicle = null!;
    public bool IsGizmoActive;
    public FlightPlan? FlightPlan;

    public static Burn Create(UniverseTime point, double seconds, double3 dvVlf, PatchedConic patch, Vehicle craft) => new() { Time = new UniverseTime(seconds), DeltaVVlf = dvVlf, Vehicle = craft };
}

public sealed class BurnTarget
{
    public UniverseTime? StartedAt;
    public UniverseTime IgnitionTime, ImpulsiveInstant;
}

public sealed class BurnPlan
{
    public List<Burn> Burns { get; } = new();
    public int BurnCount => Burns.Count;
    public bool TryGetBurn(Burn burn) => Burns.Contains(burn);
    public Burn? FindFirstExecutableBurn() => Burns.FirstOrDefault();
}

public sealed class FlightComputer
{
    public BurnPlan BurnPlan { get; } = new();
    public BurnTarget? Burn;
}

public static class InputEvents
{
    public sealed class BurnUpdateData
    {
        public Burn Burn = null!;
        public FlightComputer FlightComputer = null!;
        public bool AddBurn, Autonomous;
    }

    public static readonly List<BurnUpdateData> BurnUpdateBuffer = new();

    /// <summary>The game takes these at the end of a frame.</summary>
    internal static void Apply()
    {
        foreach (BurnUpdateData e in BurnUpdateBuffer)
        {
            if (e.AddBurn)
                e.FlightComputer.BurnPlan.Burns.Add(e.Burn);
            e.FlightComputer.Burn = new BurnTarget { IgnitionTime = e.Burn.Time, ImpulsiveInstant = e.Burn.Time };
        }
        BurnUpdateBuffer.Clear();
    }
}

public static class VehicleMissionTransfer
{
    /// <summary>The body that the stock mission of the craft goes to, or null.</summary>
    public static string? FindDestinationId(Vehicle craft) => null;
}
