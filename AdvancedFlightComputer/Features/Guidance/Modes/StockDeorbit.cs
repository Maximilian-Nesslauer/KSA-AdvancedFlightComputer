#nullable disable

using AdvancedFlightComputer.Core;
using Brutal.Numerics;
using KSA;

namespace AdvancedFlightComputer.Features.Guidance;

public static partial class GuidanceWindow
{
    // Stock Auto needs this long before ignition to turn the craft onto the burn, the lead FlightComputer.UpdateBurnTarget stores as BurnTarget.AlignmentStartTime.
    // The planner request has no burn target yet, so it estimates the lead the same way.
    // FlightComputer.UpdateRcsParams derives the flip time from RCS torque alone and leaves it infinite without RCS, so like stock only a finite value counts.
    private static double StockPreparationTime(FlightComputer fc) => float.IsFinite(fc.ConservativeFlipTime)
        ? Math.Max(PrepLeadTime, 2 * fc.ConservativeFlipTime) : PrepLeadTime;

    // The earlier of the stock alignment start and AFC's own preparation lead.
    private static double StockPreparationStart(BurnTarget target) =>
        Math.Min(target.AlignmentStartTime.Seconds(), target.IgnitionTime.Seconds() - PrepLeadTime);

    private static double StockDeorbitWarpTime(BurnTarget target) =>
        StockPreparationStart(target) - WarpLeadTime;

    private static void StepStockDeorbitWarp(Vehicle vehicle)
    {
        RetireEndedWarp(ref _s.DeorbitPowerWarp, _s.DeorbitWarpTime);
        if (!_s.DeorbitWarpRequested && _s.DeorbitPowerWarp is ProbeWarpRetry.None or ProbeWarpRetry.Spent)
            return;
        double target = StockDeorbitWarpTime(_s.DeorbitTarget);
        if (StepProbeWarpRetry(vehicle, ref _s.DeorbitPowerWarp, target))
        {
            _s.DeorbitWarpTime = target;
            _s.LandingStatus = "STOCK AUTO ARMED. WARPING TO TURN BEFORE BURN.";
        }
        if (!_s.DeorbitWarpRequested) return;
        _s.DeorbitWarpRequested = false;
        if (double.IsFinite(_s.DeorbitWarpTime) || Universe.IsAutoWarpActive)
            return;
        if (!ReferenceEquals(vehicle, Program.ControlledVehicle) || !CommsGate.MayFly(vehicle, _s.ArmedAtFull) || !double.IsFinite(target)
            || target <= SimNow() + 1)
        {
            _s.WarnLanding("STOCK AUTO ARMED. WARP NEEDS CRAFT IN FOCUS AND A FUTURE PREPARATION WINDOW.");
            return;
        }
        // This runs with the vehicle workers joined, after the console requests the action.
        Universe.AutoWarpTo(new UniverseTime(target));
        _s.DeorbitWarpTime = target;
        _s.LandingStatus = "STOCK AUTO ARMED. WARPING TO TURN BEFORE BURN.";
    }

    // FlightComputer.CopyFrom preserves the BurnTarget reference, so completion evidence survives removal of the node.
    // Stock raises RaisePendingAlerts on completion before post-step RCS pulses can nudge DeltaVToGoCci back positive on short burns.
    private static bool StockDeorbitComplete => _s.DeorbitAutoArmed && _s.DeorbitTarget != null
        && (_s.DeorbitBurnCompleted
            || (_s.DeorbitTarget.DeltaVTargetCci.LengthSquared() > 0
                && float3.Dot(_s.DeorbitTarget.DeltaVToGoCci, _s.DeorbitTarget.DeltaVTargetCci) <= 0));

    // BurnTarget.UpdateFromBurn takes ImpulsiveInstant from Burn.ImpulseTime, so the node is recorded and checked by that time too.
    private static bool StockDeorbitTargetUnchanged => _s.DeorbitTarget != null
        && Math.Abs(_s.DeorbitTarget.ImpulsiveInstant.Seconds() - _s.DeorbitNodeTime) < 0.001
        && (double3.Unpack(_s.DeorbitTarget.DeltaVTargetCci) - _s.DeorbitNodeDeltaVCci).Length()
            < Math.Max(0.001, _s.DeorbitNodeDeltaVCci.Length() * 1e-5);

    private static bool StockDeorbitNodeUnchanged => _s.DeorbitNode != null
        && Math.Abs(_s.DeorbitNode.ImpulseTime.Seconds() - _s.DeorbitNodeTime) < 0.001
        && (_s.DeorbitNode.DeltaVVlf - _s.DeorbitNodeDeltaV).Length() < 0.001
        && _s.DeorbitNode.PlannedThrottle == _s.DeorbitNodePlannedThrottle
        && !_s.DeorbitNode.IsInterstellar && _s.DeorbitNode.InterstellarBrake is null;

    // This runs in the PrepareWorker prefix, after the input queue is drained and before vehicle workers start.
    // ApplyAutopilot releases a claimed node once the phase leaves the stock phases, before this step runs.
    private static bool StepStockDeorbit(Vehicle vehicle, Orbit orbit, IParentBody parent)
    {
        if (!IsStockDeorbitPhase(_s.LandingPhase)) return false;
        if (_s.ControlAcquired)
        {
            ReleaseVehicle(vehicle, keepWaitingCoast: true);
            return true;
        }
        DeorbitPlan plan = _s.DeorbitPlan;
        if (plan == null || !DeorbitRequestCurrent(_s.DeorbitRequest, parent) || LandingSwitchesOff)
        {
            StopStockDeorbit(vehicle, DeorbitChangeText(plan, _s.DeorbitRequest, parent), keepNode: false);
            return true;
        }
        if (vehicle.Situation.HasAnyContact())
        {
            StopStockDeorbit(vehicle, "CONTACT DURING DEORBIT. STOCK AUTO STOPPED.", keepNode: false);
            return true;
        }
        if (_s.LandingPhase == LandingPhase.DeorbitCoast)
        {
            LoadStockDeorbitNode(vehicle, parent, plan);
            return true;
        }

        FlightComputer fc = vehicle.FlightComputer;
        bool currentTarget = ReferenceEquals(fc.Burn, _s.DeorbitTarget);
        // FlightComputer.EndAutoBurn removes a completed node that another burn follows and loads that burn, so another loaded target is a change only before completion.
        bool handedOn = StockDeorbitComplete && !fc.BurnPlan.TryGetBurn(_s.DeorbitNode);
        if (!StockDeorbitTargetUnchanged || !StockDeorbitNodeUnchanged || (!currentTarget && fc.Burn != null && !handedOn))
        {
            StopStockDeorbit(vehicle, "DEORBIT BURN OR LOADED TARGET CHANGED. LANDING STOPPED.", keepNode: true);
            return true;
        }
        _s.DeorbitLastResidual = _s.DeorbitTarget.DeltaVToGoCci.Length();
        bool nodeLoaded = currentTarget && ReferenceEquals(fc.BurnPlan.FindFirstExecutableBurn(), _s.DeorbitNode);
        if (_s.LandingPhase == LandingPhase.DeorbitNodePending)
            ArmStockDeorbitAuto(vehicle, plan, nodeLoaded);
        else
            MonitorStockDeorbit(vehicle, orbit, parent, plan, nodeLoaded);
        return true;
    }

    // FlightComputer.AddBurn loads the node in Manual, so Auto is selected only after the loaded target is verified.
    private static void LoadStockDeorbitNode(Vehicle vehicle, IParentBody parent, DeorbitPlan plan)
    {
        FlightComputer fc = vehicle.FlightComputer;
        if (plan.DepartureTime <= SimNow() + PrepLeadTime)
        { StopStockDeorbit(vehicle, "DEORBIT BURN WINDOW EXPIRED. REPEAT DEORBIT + LAND AT 1x.", keepNode: false); return; }
        if (fc.BurnPlan.FindFirstExecutableBurn() != null || fc.BurnMode == FlightComputerBurnMode.Auto)
        { StopStockDeorbit(vehicle, "DELETE PLANNED BURNS BEFORE LANDING", keepNode: true); return; }
        if (!TryTakeCraft(vehicle, acquire: false)) return;
        _s.DeorbitNodeClaimed = true;
        PatchedConic patch = vehicle.FlightPlan.TryFindPatch(new UniverseTime(plan.DepartureTime));
        if (patch == null || !ReferenceEquals(patch.Orbit.Parent, parent))
        { StopStockDeorbit(vehicle, "NO FLIGHT-PLAN PATCH AT DEORBIT TIME.", keepNode: false); return; }
        StateVectors state = patch.Orbit.GetStateVectorsAt(new UniverseTime(plan.DepartureTime));
        if (!DeorbitPlanner.SameState(state, plan.DeparturePosition, plan.DepartureVelocity - plan.DeltaV))
        { StopStockDeorbit(vehicle, "FLIGHT PLAN CHANGED AFTER DEORBIT SOLVE. REPEAT DEORBIT + LAND.", keepNode: false); return; }

        double3 dvVlf = plan.DeltaV.Transform(state.GetVlf2ParentCci().OrIdentity().Inverse());
        _s.DeorbitNodeDeltaV = dvVlf;
        _s.DeorbitNodeDeltaVCci = plan.DeltaV;
        _s.DeorbitNode = Burn.Create(patch.Orbit.GetPointAt(new UniverseTime(plan.DepartureTime)),
            plan.DepartureTime, dvVlf, patch, vehicle);
        if (_s.DeorbitRequest.Settings.EntryPeriapsis.HasValue)
            _s.DeorbitNode.PlannedThrottle = Math.Max(fc.ActiveEnginePerformanceMax.MinThrottle, 0.001f);
        _s.DeorbitNodePlannedThrottle = _s.DeorbitNode.PlannedThrottle;
        _s.DeorbitPreviewEngineSignature = DeorbitEngineSignature(vehicle);
        _s.DeorbitNodeTime = _s.DeorbitNode.ImpulseTime.Seconds();
        _s.DeorbitNode.IsGizmoActive = false;
        fc.AddBurn(_s.DeorbitNode);
        CommsGate.MarkUploadState(vehicle, _s.DeorbitNode);
        CommsGate.RegisterProgramBurn(_s.DeorbitNode);
        _s.DeorbitTarget = fc.Burn;
        if (!ReferenceEquals(fc.BurnPlan.FindFirstExecutableBurn(), _s.DeorbitNode) || !StockDeorbitTargetUnchanged)
        { StopStockDeorbit(vehicle, "STOCK COULD NOT LOAD DEORBIT BURN", keepNode: false); return; }

        // Stock previews the burn at the throttle set here, so the minimum throttle bounds its ignition lead and duration.
        ref ManualControlInputs preview = ref ManualInputs(vehicle);
        _s.DeorbitSavedThrottle = preview.EngineThrottle;
        _s.DeorbitPreviewThrottle = _s.DeorbitNode.PlannedThrottle ?? Math.Max(vehicle.GetMinThrottle(), 0.001f);
        _s.DeorbitThrottleHeld = true;
        preview.EngineOn = false;
        preview.EngineThrottle = _s.DeorbitPreviewThrottle;
        _s.LandingPhase = LandingPhase.DeorbitNodePending;
        _s.LandingStatus = "CHECKING STOCK IGNITION TIMING, ENGINE OFF";
    }

    private static void ArmStockDeorbitAuto(Vehicle vehicle, DeorbitPlan plan, bool nodeLoaded)
    {
        FlightComputer fc = vehicle.FlightComputer;
        ref ManualControlInputs inputs = ref ManualInputs(vehicle);
        if (!nodeLoaded || fc.BurnMode != FlightComputerBurnMode.Manual || inputs.EngineOn
            || inputs.EngineThrottle != _s.DeorbitPreviewThrottle)
        { StopStockDeorbit(vehicle, "CONTROLS CHANGED DURING STOCK TIMING CHECK. BURN STAYS MANUAL.", keepNode: true); return; }
        if (_s.DeorbitPreviewEngineSignature != DeorbitEngineSignature(vehicle))
        { StopStockDeorbit(vehicle, "ENGINE CONFIGURATION CHANGED. BURN STAYS MANUAL.", keepNode: true); return; }
        if (plan.DepartureTime <= SimNow() + PrepLeadTime)
        { StopStockDeorbit(vehicle, "STOCK TIMING NOT READY BEFORE PREPARATION WINDOW. BURN STAYS MANUAL.", keepNode: true); return; }
        // A new BurnTarget has no duration and an EndOfTime ignition until a vehicle worker updates it.
        if (_s.DeorbitTarget.IgnitionTime == UniverseTime.EndOfTime) return;

        double duration = _s.DeorbitTarget.BurnDuration;
        double ignition = _s.DeorbitTarget.IgnitionTime.Seconds();
        double preparationStart = StockPreparationStart(_s.DeorbitTarget);
        double latestFinish = plan.DepartureTime + duration / 2 + _s.DeorbitRequest.MinimumPulse;
        // FlightComputer.SolveBurnThrottle cannot select a throttle below its active engine minimum.
        // The stock estimate at that minimum bounds the ignition lead and burn finish before Auto is armed.
        bool minimumPreview = fc.ActiveEnginePerformanceMax.MinThrottle > 0
            && fc.PlannedBurnThrottle <= fc.ActiveEnginePerformanceMax.MinThrottle + 1e-6;
        bool boundedBurn = minimumPreview && duration > 0 && double.IsFinite(latestFinish + ignition + preparationStart)
            && latestFinish < plan.ArrivalTime - PrepLeadTime;
        if (!boundedBurn || preparationStart < SimNow())
        {
            GuidanceLog.Debug(vehicle, FormattableString.Invariant(
                $"stock timing check: measured throttle {fc.PlannedBurnThrottle:F3}, minimum {fc.ActiveEnginePerformanceMax.MinThrottle:F3}, duration {duration:F2} s, preparation {preparationStart - SimNow():F2} s, entry lead {plan.ArrivalTime - latestFinish:F2} s."));
            if (boundedBurn && RetryEntryWithStockPreparation(vehicle, plan.DepartureTime - preparationStart))
                return;
            StopStockDeorbit(vehicle, "NO BOUNDED STOCK BURN WINDOW WITH ENOUGH PREPARATION TIME. BURN STAYS MANUAL.", keepNode: true);
            return;
        }

        if (_s.DeorbitRequest.Settings.EntryPeriapsis is double target)
        {
            FiniteBurnResult? preview = null;
            foreach (PatchedConic patch in _s.DeorbitNode.FlightPlan.Patches)
                if (patch.BurnTrajectory is { } trajectory)
                    preview = trajectory;
            if (preview is not { } finite)
                return;
            IParentBody parent = _s.DeorbitRequest.Parent;
            Orbit cutoff = Orbit.CreateFromStateCci(parent, finite.Cutoff, finite.PositionCci,
                finite.VelocityCci, vehicle.Orbit.OrbitLineColor);
            double crossing = EntryDeorbitPlanner.InterfaceTime(cutoff, finite.Cutoff, parent.GetAtmosphereRadius());
            double periapsis = cutoff.GetPeriapsisPositionOrb().Length() - parent.MeanRadius;
            if (finite.End != FiniteBurnEnd.DeltaV || finite.StagingCount > 0 || finite.NextParent != null
                || Math.Abs(periapsis - target) > 2500.0 || !(crossing > finite.Cutoff.Seconds() + PrepLeadTime))
            {
                StopStockDeorbit(vehicle, "STOCK FINITE BURN MISSES THE ENTRY CORRIDOR. BURN STAYS MANUAL.", keepNode: true);
                return;
            }
            StateVectors interfaceState = cutoff.GetStateVectorsAt(new UniverseTime(crossing));
            _s.DeorbitPlan = plan with { ArrivalTime = crossing, ArrivalPosition = interfaceState.PositionCci,
                ArrivalVelocity = interfaceState.VelocityCci };
        }

        RestoreDeorbitPreviewThrottle(vehicle);
        if (!StockBurnMode.GiveBackAuto(vehicle, _s.DeorbitTarget))
        { StopStockDeorbit(vehicle, "STOCK COULD NOT ARM DEORBIT BURN. BURN STAYS MANUAL.", keepNode: true); return; }
        // In Manual, BurnPlan.CalculateNewFlightPlansFromFlightComputerOnly predicts the ignition of a node without a planned throttle at full throttle, while the duration checked above is for the preview throttle.
        // FlightComputer.BurnUpdated runs BurnTarget.UpdateFromBurn on the same loaded target, which clears PlannedIgnition, and marks the flight plans out of date, so stock predicts the ignition again at the Auto throttle.
        fc.BurnUpdated(_s.DeorbitNode);
        _s.DeorbitAutoArmed = true;
        _s.DeorbitBurnCompleted = false;
        _s.LandingPhase = LandingPhase.DeorbitBurn;
        _s.LandingStatus = "STOCK AUTO: ALIGN + DEORBIT BURN";
        GuidanceLog.Info(vehicle, $"stock deorbit node armed: time {plan.DepartureTime:F3} s, delta-v {plan.DeltaV.Length():F3} m/s, minimum-throttle duration {duration:F3} s.");
    }

    private static bool RetryEntryWithStockPreparation(Vehicle vehicle, double measuredPreparation)
    {
        // The main flight computer can lack the worker's measured turn time until it loads a burn.
        // Replan once from the stock target's actual preparation time and verify the replacement.
        DeorbitRequest request = _s.DeorbitRequest;
        if (!request.Settings.EntryPeriapsis.HasValue || _s.DeorbitEntryMeasuredPreparation > 0.0
            || !(measuredPreparation > 0.0) || !double.IsFinite(measuredPreparation))
            return false;
        ReleaseStockDeorbit(vehicle);
        _s.DeorbitEntryMeasuredPreparation = measuredPreparation;
        GuidanceLog.Info(vehicle, FormattableString.Invariant($"Replanning the entry burn with {measuredPreparation:F1} s of stock preparation."));
        PlanEntryBurn(vehicle, request);
        return true;
    }

    private static void MonitorStockDeorbit(Vehicle vehicle, Orbit orbit, IParentBody parent, DeorbitPlan plan, bool nodeLoaded)
    {
        FlightComputer fc = vehicle.FlightComputer;
        if (StockDeorbitComplete && fc.BurnMode == FlightComputerBurnMode.Manual)
        {
            // Completion requires the stock residual reversal, which the kept BurnTarget still shows after FlightComputer.EndAutoBurn or AutoRemove has removed the node.
            // An empty burn plan alone also occurs after a player deletion and cannot prove completion.
            GuidanceLog.Info(vehicle, $"stock deorbit complete: residual {_s.DeorbitLastResidual:F3} m/s, altitude {(orbit.StateVectors.PositionCci.Length() - parent.MeanRadius) / 1000:F3} km.");
            if (_s.DeorbitRequest.Settings.EntryPeriapsis.HasValue)
            {
                double residual = _s.DeorbitLastResidual;
                ReleaseStockDeorbit(vehicle);
                ClearDeorbitPlanState();
                _s.DeorbitLastResidual = residual;
                _s.HasCommand = false;
                _s.LandingPhase = LandingPhase.Done;
                _s.LandingStatus = "ENTRY BURN COMPLETE. CONTROL RELEASED.";
                // Orbital entry guidance takes the craft from here when asked to (OrbitalEntryAfterDeorbit), on the next step, ahead of the claim.
                if (_s.OrbitalEntryAfterDeorbit)
                {
                    _s.OrbitalEntry.EngagePending = true;
                    _s.LandingStatus = "ENTRY BURN COMPLETE. ORBITAL ENTRY GUIDANCE TAKES OVER.";
                }
                return;
            }
            ReleaseStockDeorbit(vehicle, keepClaim: true);
            AcquireControl(vehicle);
            vehicle.SetEnum(VehicleEngine.MainShutdown);
            _s.DirectBrakingPlan = null;
            _s.HasCommand = false;
            _s.LandingPhase = LandingPhase.TransferPlanning;
            _s.LandingStatus = "WAITING FOR ENGINES TO STOP BEFORE BRAKING SOLVE";
            return;
        }
        if (!nodeLoaded || fc.BurnMode != FlightComputerBurnMode.Auto)
        { StopStockDeorbit(vehicle, "STOCK AUTO STOPPED BEFORE BURN END. LANDING STOPPED.", keepNode: true); return; }
        if (!CommsGate.MayFly(vehicle, _s.ArmedAtFull))
        { StopStockDeorbit(vehicle, "CONTROL LOST DURING STOCK DEORBIT BURN", keepNode: false, failure: true); return; }
        StepStockDeorbitWarp(vehicle);
        if (SimNow() >= plan.ArrivalTime - PrepLeadTime)
            StopStockDeorbit(vehicle, "STOCK AUTO NOT FINISHED BEFORE BRAKING WINDOW", keepNode: false, failure: true);
    }

    // With keepNode the node, Auto and the engine stay as the player or stock left them.
    private static void StopStockDeorbit(Vehicle vehicle, string reason, bool keepNode, bool failure = false)
    {
        ReleaseStockDeorbit(vehicle, preserve: keepNode);
        RefuseDeorbit(vehicle, reason, failure);
        GuidanceLog.Info(vehicle, reason);
    }

    private static void ReleaseStockDeorbit(Vehicle vehicle, bool keepClaim = false, bool preserve = false)
    {
        if (!_s.DeorbitNodeClaimed) return;
        StopOwnedDeorbitWarp();
        FlightComputer fc = vehicle.FlightComputer;
        RestoreDeorbitPreviewThrottle(vehicle);
        bool current = _s.DeorbitTarget != null && ReferenceEquals(fc.Burn, _s.DeorbitTarget);
        if (!preserve && current && StockDeorbitTargetUnchanged && fc.BurnMode == FlightComputerBurnMode.Auto)
        {
            StockBurnMode.HoldManual(vehicle);
            vehicle.SetEnum(VehicleEngine.MainShutdown);
        }
        // FlightComputer.RemoveBurn reloads the first remaining target even when a different node was removed.
        // Keep our node if another target has control, so cleanup cannot reset that target or its Auto mode.
        if (!preserve && StockDeorbitNodeUnchanged && (current || fc.Burn == null)
            && ReferenceEquals(fc.BurnPlan.FindFirstExecutableBurn(), _s.DeorbitNode))
            fc.RemoveBurn(_s.DeorbitNode);
        ClearStockDeorbitState();
        if (!keepClaim && !_s.ControlAcquired)
            VehicleControlOwnership.Release(vehicle, ControlClaimant.Guidance);
    }

    private static void StopOwnedDeorbitWarp()
    {
        if (double.IsFinite(_s.DeorbitWarpTime) && Universe.IsAutoWarpActive
            && Universe.AutoWarpTime == new UniverseTime(_s.DeorbitWarpTime))
            Universe.AutoWarpStop(true);
    }

    private static void ClearStockDeorbitState()
    {
        _s.DeorbitNode = null;
        _s.DeorbitTarget = null;
        _s.DeorbitAutoArmed = false;
        _s.DeorbitBurnCompleted = false;
        _s.DeorbitWarpRequested = false;
        _s.DeorbitWarpTime = double.NaN;
        _s.DeorbitPowerWarp = ProbeWarpRetry.None;
        _s.DeorbitNodeClaimed = false;
        _s.DeorbitNodeDeltaV = default;
        _s.DeorbitNodeDeltaVCci = default;
        _s.DeorbitNodeTime = double.NaN;
        _s.DeorbitNodePlannedThrottle = null;
        _s.DeorbitPreviewEngineSignature = 0;
        _s.DeorbitThrottleHeld = false;
        _s.DeorbitSavedThrottle = 0;
        _s.DeorbitPreviewThrottle = 0;
    }

    private static void RestoreDeorbitPreviewThrottle(Vehicle vehicle)
    {
        if (!_s.DeorbitThrottleHeld) return;
        ref ManualControlInputs inputs = ref ManualInputs(vehicle);
        if (!inputs.EngineOn && inputs.EngineThrottle == _s.DeorbitPreviewThrottle)
            inputs.EngineThrottle = _s.DeorbitSavedThrottle;
        _s.DeorbitThrottleHeld = false;
    }
}
