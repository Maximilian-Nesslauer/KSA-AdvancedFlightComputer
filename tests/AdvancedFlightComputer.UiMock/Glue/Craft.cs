using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Ui.Logic;
using Brutal.Numerics;
using KSA;

// By hand: the parts of AFC that ask the game about the craft. What a scenario should show is a field of Vehicle, and the answers here read it.
namespace AdvancedFlightComputer.Core
{
    internal static class CommsGate
    {
        public static string Refusal(Vehicle? craft) => craft?.Refusal ?? "";
        public static string PlanRefusal(Vehicle craft) => craft.Refusal;
        public static CommitSpec Gate(CommitSpec commit, Vehicle? craft) => craft == null ? commit : CommsCommitGate.Apply(commit, Refusal(craft));
    }

    internal enum FiniteBurnGoalKind { SameOrbit, Transfer, Apsis }

    internal readonly record struct FiniteBurnGoal(FiniteBurnGoalKind Kind)
    {
        public static FiniteBurnGoal SameOrbit => new(FiniteBurnGoalKind.SameOrbit);
        public static FiniteBurnGoal Transfer(UniverseTime? arrival) => new(FiniteBurnGoalKind.Transfer);
        public static FiniteBurnGoal Apsis => new(FiniteBurnGoalKind.Apsis);
    }

    internal static class FiniteBurns
    {
        public static ReadOnlySpan<FiniteBurnPhase> FullThrottlePhases(Vehicle craft) => craft.Phases;
        public static bool HasThrust(ReadOnlySpan<FiniteBurnPhase> phases) => !phases.IsEmpty && phases[0].Thrust > 0.0;
        public static int PhaseSignature(Vehicle craft) => craft.Phases.Length;

        public static PatchedConic? LastBurnPiece(FlightPlan plan) => null;
        public static double3 VlfToCci(Orbit orbit, UniverseTime at, double3 dvVlf) => dvVlf.Transform(orbit.GetStateVectorsAt(at).GetVlf2ParentCci() ?? doubleQuat.Identity);

        // The refiner is the one of the game. A burn here is flown at once, so it needs none.
        public static (UniverseTime BurnTime, double3 DvVlf) Refine(Orbit orbit, UniverseTime at, double3 dvVlf, ReadOnlySpan<FiniteBurnPhase> phases, in FiniteBurnGoal goal) => (at, dvVlf);
    }

    /// <summary>The toasts of the game only say in the terminal that they came.</summary>
    internal static class AfcAlerts
    {
        public static readonly List<string> Shown = new();

        public static void Warning(string text, Vehicle? vehicle = null)
        {
            Shown.Add(text);
            Console.WriteLine("ALERT: " + text);
        }
    }

    /// <summary>No save, so a plan ends with the program.</summary>
    internal static class SaveLoadObserver
    {
        public static string CurrentSaveId => "";
        public static DirectoryInfo? CurrentSaveDirectory => null;
    }
}

namespace AdvancedFlightComputer.Features.Transfer
{
    internal static class CourseCorrector
    {
        public static bool BurnPlanned(Vehicle craft) => craft.FlightComputer.BurnPlan.BurnCount > 0;
    }
}

namespace AdvancedFlightComputer.Features.Ui
{
    internal static class BurnModeInput
    {
        public static bool StockAutoOnNode(Vehicle craft) => false;
    }
}

namespace AdvancedFlightComputer.Features.Ui.Console
{
    /// <summary>The bindings of the game are not here, so the keys are free. The window does not listen to them.</summary>
    internal static class MapShortcut
    {
        public static string Hint => "Alt+M";
    }
}

namespace AdvancedFlightComputer.Features.Ui.Pictures
{
    internal static class BurnBars
    {
        public static StageFuel[] StagesOf(Vehicle craft) => craft.Stages;
    }
}

namespace AdvancedFlightComputer.Features.AutoStage
{
    internal static class StagingHelpers
    {
        public static bool HasActiveEngineWithPropellant(Vehicle craft) => craft.EngineRuns;
    }
}

namespace AdvancedFlightComputer.Features.LandingSites
{
    internal static class LandingSiteRegistry
    {
        internal static IReadOnlyList<LandingSite> On(IParentBody? parent) => Array.Empty<LandingSite>();
    }
}

namespace AdvancedFlightComputer.Features.Guidance
{
    public sealed record RouteLaunchAim(string BodyId, double DepartAtS, string Label, LiftOffPick Pick);

    public sealed record LiftOffPick(double IncDeg, double LanDeg, double LiftOffAtS, double ParkKm, string TargetId);

    public static class KsaAeroSweep
    {
        public sealed record Result;

        /// <summary>Done on the frame after it began.</summary>
        public sealed class Job
        {
            public bool TryTake(out Result result, out string error)
            {
                (result, error) = (new Result(), "");
                return true;
            }
        }
    }

    /// <summary>The hand-offs to LAUNCH and LAND only say in the terminal that they were pressed.</summary>
    public static class GuidanceWindow
    {
        internal static bool Launching(Vehicle craft) => false;
        internal static string RouteLaunchRefusal(Vehicle craft) => "";
        internal static void SetRouteLaunch(Vehicle craft, RouteLaunchAim aim) => Console.WriteLine("LAUNCH: " + aim);
        internal static void SetAeroPass(Vehicle craft, double apoapsisKm, double3 normal, double3 away) => Console.WriteLine($"AEROPASS: apoapsis {apoapsisKm:F0} km, away {away.Length():F0} m/s");
        internal static void SetLandingSite(Vehicle craft, double latDeg, double lonDeg) => Console.WriteLine($"LANDING SITE: {latDeg:F2}, {lonDeg:F2}");

        internal static bool StartEntryMeasure(Vehicle craft, IParentBody body, out KsaAeroSweep.Job job, out string error)
        {
            (job, error) = (new KsaAeroSweep.Job(), "");
            return true;
        }

        internal static bool EntryMeasured(Vehicle craft, KsaAeroSweep.Result aero, out double ballistic, out double liftToDrag, out double maxG, out double maxHeat, out double nose, out string why)
        {
            (ballistic, liftToDrag, maxG, maxHeat, nose, why) = (207.0, 0.35, 2.5, 600.0, 4.5, "");
            return true;
        }
    }
}

// Named by a using of the linked sources, with nothing of theirs in use.
namespace AdvancedFlightComputer.Features.Burns { }
namespace AdvancedFlightComputer.Features.MultiPass { }
