using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.ManeuverTools;
using Brutal.Logging;
using Brutal.Numerics;
using KSA;

namespace AdvancedFlightComputer.Features.MultiPass;

internal static class MultiPassController
{
    public static void Start(Vehicle source, string typeKey)
    {
        if (source.Orbit?.Parent == null) return;

        IManeuverIntent? intent = BuildIntent(source, typeKey);
        if (intent == null) return;

        StartWith(source, intent, MultiPassUI.PassCount, MultiPassUI.CurrentSplitMode);
    }

    internal static void StartWith(
        Vehicle source, IManeuverIntent intent, int passCount, SplitMode mode)
    {
        if (source.Orbit?.Parent == null) return;
        // The game would drop the first pass in the next frame and leave an execution without a burn. The check raises the stock alert.
        if (CommandDelay.Check(source) == CommandReach.NoSignal) return;

        var exec = new MultiPassExecution
        {
            SaveId = SaveLoadObserver.CurrentSaveId,
            VehicleId = source.Id,
            Intent = intent,
            Mode = mode,
            PassCountTotal = passCount,
            PassIndex = 0,
        };

        if (MultiPassDebug.Enabled)
            DefaultCategory.Log.Debug(
                $"[AFC] MultiPassController.StartWith: vehicle='{source.Id}' kind='{intent.Kind}' " +
                $"passes={passCount} mode={mode} saveId='{exec.SaveId}'");

        string? failure = MultiPassCommitter.TryCommitNext(source, exec, running: false);
        if (failure != null)
        {
            DefaultCategory.Log.Warning(
                $"[AFC] MultiPassController.StartWith: vehicle={source.Id} pass 0 could not be committed ({failure}); aborting.");
            AfcAlerts.Info($"Multi-pass failed: {failure}", Color.Red, 4.0, source);
            return;
        }

        MultiPassRegistry.Add(exec);
    }

    /// <summary>
    /// Ends the execution and deletes its planned pass. A running execution can always be cancelled.
    /// A first pass nobody has flown is a plan of the player, which the game keeps without signal, so the execution stays with it and the stock alert says why.
    /// </summary>
    internal static bool Cancel(Vehicle source)
    {
        if (source == null || !MultiPassRegistry.TryGet(source.Id, out var exec))
            return false;
        return CancelExecution(source, exec);
    }

    private static bool CancelExecution(Vehicle source, MultiPassExecution exec)
    {
        // Retain the completed trajectory and remove only the queued burn.
        Burn? pending = exec.TryResolveCurrentBurn(source.FlightComputer.BurnPlan);
        if (pending != null)
        {
            bool runs = CommsGate.Runs(exec);
            if (!runs && CommandDelay.Check(source) == CommandReach.NoSignal)
                return false;
            InputEvents.BurnUpdateBuffer.Add(new InputEvents.BurnUpdateData
            {
                Burn = pending,
                FlightComputer = source.FlightComputer,
                DeleteBurn = true,
                Autonomous = runs,
            });
        }
        if (MultiPassDebug.Enabled)
            DefaultCategory.Log.Debug(
                $"[AFC] MultiPass: vehicle={source.Id} user cancelled at pass " +
                $"{exec.PassIndex + 1}/{exec.PassCountTotal}.");

        MultiPassRegistry.Remove(source.Id);
        // A transfer multi-pass also drops its preview, so the overlay cannot outlive its registry entry.
        HohmannMultiPassUI.OnExecutionEnded(source.Id);
        return true;
    }

    private static IManeuverIntent? BuildIntent(Vehicle source, string typeKey)
    {
        if (source.Orbit?.Parent == null) return null;
        string parentId = source.Orbit.Parent.Id;

        if (typeKey == ManeuverTools.ManeuverTools.KeySetApoapsis
            || typeKey == ManeuverTools.ManeuverTools.KeySetPeriapsis)
        {
            bool isSetApoapsis = typeKey == ManeuverTools.ManeuverTools.KeySetApoapsis;
            double parentRadius = source.Orbit.Parent.MeanRadius;
            return new ApseIntent
            {
                IsSetApoapsis = isSetApoapsis,
                TargetRadiusMeters = OrbitToolForm.TargetAltitude + parentRadius,
                ParentId = parentId,
            };
        }

        if (typeKey == ManeuverTools.ManeuverTools.KeyMatchInclination)
        {
            IOrbiter? target = OrbitToolForm.GetSelectedTargetOrbiter();
            if (target == null) return null;
            return new MatchInclinationIntent
            {
                TargetId = target.Id,
                UseDescendingNode = OrbitToolForm.UseDescendingNode,
                ParentId = parentId,
            };
        }

        if (typeKey == ManeuverTools.ManeuverTools.KeySetInclination)
        {
            return new SetInclinationIntent
            {
                TargetInclinationRad = OrbitToolForm.TargetInclinationRad,
                Reference = OrbitToolForm.InclinationRef,
                UseDescendingNode = OrbitToolForm.UseDescendingNode,
                ParentId = parentId,
            };
        }

        if (typeKey == ManeuverTools.ManeuverTools.KeyCircularizeApoapsis
            || typeKey == ManeuverTools.ManeuverTools.KeyCircularizePeriapsis)
        {
            bool isAtApoapsis = typeKey == ManeuverTools.ManeuverTools.KeyCircularizeApoapsis;
            return new CircularizeIntent
            {
                IsAtApoapsis = isAtApoapsis,
                ParentId = parentId,
            };
        }

        return null;
    }
}
