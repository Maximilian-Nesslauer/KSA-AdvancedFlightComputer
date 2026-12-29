#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using AdvancedFlightComputer.Core;
using System;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;
using AdvancedFlightComputer.Features.Guidance.Upfg;
using AdvancedFlightComputer.Features.Ui.Logic;

// The CAT-S / UPFG ascent and its guidance: reads the controlled vehicle's live inertial (CCI) state, runs the standalone UPFG guidance toward a target orbit, and (optionally) commands the flight computer through a full ascent profile:
//
// Vertical flight continues straight up from the pad until it is clear of it (1.25 times the vehicle's height, PadHold) and above the turn-start altitude.
// The turn phase pitches down from vertical at a fixed rate in deg/s toward the launch azimuth until the commanded pitch meets UPFG's command or reaches the failsafe altitude.
// The closed-loop phase flies the converged UPFG steering.
// At tgo <= 10 s, the terminal phase latches UPFG's steering law, flies it to the end of the burn and counts down to cutoff.
// UPFG keeps iterating for the readouts.
public static partial class GuidanceWindow
{
    // The target orbit, launch-to-target pick, and gravity-turn shaping are stored in VehicleAutopilotState for the vehicle they describe. LAN is seeded from the vessel's position when the LAUNCH page first draws and can be re-seeded with LAN FROM POSITION.
    private const double TerminalTgo = 10.0;
    // Hand over to UPFG no later than this altitude, even if the pitch profiles never crossed - the failsafe against an open-loop runaway vehicle. Never above three quarters of the target periapsis either (AscentHandover), or a low orbit is reached with no hand-over.
    private const double FailsafeAltKm = 50.0;

    /// <summary>
    /// SIM SECONDS BETWEEN UPFG SOLVES. UPFG is a once-per-guidance-cycle algorithm,
    /// not a per-frame filter: each call is one refinement of a recursive solution,
    /// and rbias (rgo - rthrust) is an integrator across cycles. This port was calling
    /// it from the PrepareWorker prefix, i.e. EVERY SIM STEP (~60 Hz, and far more
    /// under warp), which wound that integrator up sixty times faster than the
    /// algorithm is damped for and fed the resulting wobble straight to the flight
    /// computer as a new attitude target every step. The reference implementation this
    /// The guidance cadence is one call per second, which is the interval used to tune these gains.
    ///
    /// It also makes <see cref="UpfgGuidance.Converged"/> mean something again: the
    /// test is "tgo settled between calls", which at 60 Hz passes on the second step
    /// no matter how far from converged the solution is - and the phase machine
    /// promotes the turn to closed loop on that flag.
    ///
    /// THE CADENCE IS NOT WHAT KEEPS THE ATTITUDE SMOOTH - the steering LAW is
    /// evaluated every step between solves (UpfgGuidance.SteeringAt), so the command
    /// is continuous whatever this is set to. All this decides is how often the
    /// solution behind that law is re-derived.
    /// </summary>
    private const double GuidanceCycle = 1.0;

    /// <summary>
    /// HOW FAR AHEAD OF THE PAD the LAN is seeded, in seconds.
    ///
    /// "The plane overhead right now" is the wrong plane to launch into: the pad is
    /// carried east at the body's rotation rate the whole time the vehicle is still
    /// climbing through the vertical rise and the turn, so by the time the ascent is
    /// actually flying, the site - and the vehicle with it - has moved off the plane
    /// that was overhead at lift-off, and the guidance yaws to chase a node it has
    /// already gone past. Seeding the plane over where the pad WILL be instead puts
    /// the ascent in the plane over the part of the flight that matters.
    /// </summary>
    private const double LanLeadSeconds = AdvancedFlightComputer.Planner.Engine.PlanLaunch.LeadS;

    /// <summary>
    /// Ceiling on how fast the COMMANDED direction may rotate, deg/s.
    ///
    /// A GUARD, NOT THE SMOOTHING. The steering law is evaluated continuously now, and
    /// a launch vehicle pitches at about 1 deg/s, so in normal flight nothing should
    /// come near this. What is left for it is the genuine discontinuities - the
    /// hand-over out of the open-loop turn, and a stage list changing shape mid-burn -
    /// where it turns an instantaneous attitude snap into a maneuver. The number is
    /// chosen to sit well above any rate the trajectory legitimately asks for, so
    /// binding it at all is a signal that something upstream jumped.
    ///
    /// It is the rate cap of the command's tracker (AttitudeCommandShaper), whose
    /// acceleration limit (CommandAccelLimitRadS2) is what shapes those jumps now: a
    /// rate cap alone stepped the rate from nothing to this in one frame.
    /// </summary>
    private const double MaxSlewDegS = 5.0;

    /// <summary>
    /// The most the ascent's command may change its turning rate by, deg/s^2: the acceleration limit of the command's tracker (AttitudeCommandShaper), at the start of a turn and at its end alike, whatever the craft could do.
    ///
    /// WHY THIS NUMBER. The trajectory itself never needs more: a launcher's pitch programme turns at about a degree a second, the gravity turn's ramp at TURN RATE (1 deg/s by default), and the hand-over blend onto UPFG (ConvexBlendWeight's smoothstep) peaks near 0.3 deg/s^2 for a ten-degree difference. So the limit only shapes the steps: the pad hold let go with the plan already some degrees off vertical, the open-loop turn's ramp starting, a staging's new solution. At 1 deg/s^2 a step to the plan's 1-2 deg/s of pitch rate takes one to two seconds to ramp in, and the five-degree-a-second cap is two and a half seconds from rest - a gradual pitch-over, not the one-frame step to 5 deg/s that the slew limit gave, which a high-TWR craft's gimbals could actually follow (2026-12-07).
    /// </summary>
    private const double CommandAccelMaxDegS2 = 1.0;

    /// <summary>
    /// The share of the craft's gimbal turning authority (FlightComputer.TvcTorqueAuthority, the stock flight computer's own measure, rad/s^2 about pitch and yaw) the command may ask for when that is less than <see cref="CommandAccelMaxDegS2"/>: half, so the attitude loop keeps the other half for the air and the thrust's misalignment. A craft that cannot turn at 1 deg/s^2 is not handed a command it would only fall behind and overshoot.
    /// </summary>
    private const double CommandAccelAuthorityShare = 0.5;

    /// <summary>The least the authority share may bring the acceleration limit down to, deg/s^2: a reading low for a moment (the thrust still building at ignition) must not freeze the command.</summary>
    private const double CommandAccelMinDegS2 = 0.25;

    /// <summary>Wall-clock gate on re-deriving an unarmed launch window, ms.</summary>
    private const long LaunchWindowIntervalMs = 250;

    /// <summary>
    /// Wall-clock gate on the insertion search, ms. The search's own interval is sim time, and warp packs several guidance cycles into one frame, so without this a warped frame could run a search every frame. A search is milliseconds of solving (see UpfgInsertionSearch), and it is advisory - the goal it moves slews in over tens of seconds anyway - so under warp it simply runs less often.
    /// </summary>
    private const long InsertionSearchIntervalMs = 1000;

    // Profile is the convex ascent's open-loop programme (see Modes/ConvexAscent.cs), flown in place of Vertical and Turn when there is a plan.
    public enum AscentPhase { Vertical, Turn, ClosedLoop, Terminal, Profile }

    /// <summary>
    /// The single commit point. A TARGET is what decides whether this launches or
    /// arms: with one, there is a launch window to hit and firing now would miss the
    /// plane, so the commit arms and guidance starts when the window arrives. Without a
    /// target - or with a target whose plane the site cannot reach, so there is no
    /// window at all - the commit launches now.
    ///
    /// The auto-warp setting is deliberately NOT part of this decision. It only says
    /// whether the mod offers to warp to the window for you or you warp there
    /// yourself; either way the launch waits for the window.
    ///
    /// THE SOLVED CLIMB IS THE ASCENT. Without a plan that fits this launch, the commit
    /// calculates one - for the window's lift-off when it arms - and launches or arms
    /// once it converges (see RequestConvexLaunch). The vertical rise and deg/s gravity
    /// turn fly only with the convex profile switched off, or as the backup the console
    /// offers when the plan does not converge.
    /// </summary>
    private static void ExecuteAscent(Vehicle vehicle, Orbit orbit, IParentBody parent)
    {
        if (!ControlAvailable(vehicle))
            return;
        bool window = HasLaunchTarget && !double.IsNaN(_s.LaunchTargetTime);
        // A launch for a plan never goes at once: without its window it would end in another plane.
        if (RouteLaunchHeld() is { Length: > 0 } held)
        {
            GuidanceLog.Info(vehicle, $"launch refused: {held}");
            _s.WarnStatus(held);
            return;
        }
        _s.ConvexLaunchFailure = "";
        _s.BackupAscent = false;
        if (_s.FlyConvexAscent && !_s.Running
            && !ConvexPlanFlyable(vehicle, orbit, parent, ExecuteLaunchInstant(), out string why))
        {
            RequestConvexLaunch(vehicle, window, why);
            return;
        }
        LaunchAscent(vehicle, orbit, parent, window);
    }

    /// <summary>The commit itself: arm for the window, or start now.</summary>
    private static void LaunchAscent(Vehicle vehicle, Orbit orbit, IParentBody parent, bool atWindow)
    {
        if (!ControlAvailable(vehicle))
            return;
        if (atWindow && HasLaunchTarget && !double.IsNaN(_s.LaunchTargetTime))
        {
            // ARMING TAKES THE VEHICLE TOO. It is a commit - the craft is now waiting to launch and will fire itself at the window - so leaving another mode running underneath it would have that mode flying right up to the moment StepLaunchWindow claimed it out from under itself.
            ClaimVehicle(GuidanceMode.Ascent, vehicle);
            _s.LaunchArmed = true;
            // 1X answered the offer to warp to another launch.
            if (_warpDeclinedLabel == LaunchWindowWarpLabel)
                _warpDeclinedLabel = "";
            return;
        }
        StartGuidance(vehicle, orbit, parent);
    }

    /// <summary>
    /// LAUNCH NOW, to the target's chase orbit, without waiting for the window - for a window just missed, or one too far off to wait for. Any armed countdown and the warp toward it are dropped, the chase orbit is applied as it stands, and the ascent heads for whichever crossing is nearest in time, the one just missed included.
    ///
    /// Off the window the launch site is out of the target's plane, so the calculated climb flies the plane change on the way up. That costs dV growing with how far off the window the launch is, and far enough off it costs more than the vehicle has. The gravity turn cannot fly it, so it refuses and keeps the countdown (GravityTurnInWindow).
    /// </summary>
    private static void LaunchNowAscent(Vehicle vehicle, Orbit orbit, IParentBody parent, in ChasePlan plan)
    {
        if (!ControlAvailable(vehicle))
            return;
        if (_s.Running)
            return;
        // The gravity turn cannot fly the plane change of a lift-off off the window, so it is refused before the armed countdown and its warp are dropped.
        if ((!_s.FlyConvexAscent || _s.BackupAscent) && !GravityTurnInWindow(vehicle, orbit, parent, out string refusal, out _))
        {
            GuidanceLog.Info(vehicle, $"launch now refused: {refusal}");
            _s.WarnStatus(refusal);
            return;
        }
        if (_s.LaunchArmed && Universe.IsAutoWarpActive)
            Universe.AutoWarpStop(true);
        _s.LaunchArmed = false;
        // The offer to warp to this window is answered by not waiting for it, wherever Launch now was pressed from.
        if (_warpLabel == LaunchWindowWarpLabel)
            _warpPromptActive = false;
        ApplyChaseOrbit(in plan);
        _s.LaunchDescending = plan.NearestDescending;
        GuidanceLog.Info(vehicle, $"launching now, off the window: next {(plan.NextDescending ? "descending" : "ascending")} crossing in {plan.NextWaitSec:F0} s, "
            + $"heading for the nearest, {(plan.NearestDescending ? "descending" : "ascending")}.");
        // A plan solved for the window does not fit a lift-off now, so this one is calculated first too - unless the player has already chosen the backup.
        if (_s.FlyConvexAscent && !_s.BackupAscent
            && !ConvexPlanFlyable(vehicle, orbit, parent, SimNow(), out string why))
        {
            RequestConvexLaunch(vehicle, atWindow: false, why);
            return;
        }
        StartGuidance(vehicle, orbit, parent);
    }

    /// <summary>The crossing a launch to the target goes for: the latched one once armed or flying, the next one otherwise.</summary>
    private static bool LaunchNodeDescending(in ChasePlan plan)
        => _s.LaunchArmed || _s.Running ? _s.LaunchDescending : plan.Descending;

    /// <summary>Stop everything on <paramref name="vehicle"/>, including a pending armed launch. The ambient state must be that craft's.</summary>
    private static void AbortAscent(Vehicle vehicle) => ReleaseAscent("", vehicle);

    /// <summary>
    /// Hand the vehicle back and return the LAUNCH page to a clean slate: guidance off, no
    /// pending launch, and the solver reset so nothing downstream reads a stale
    /// solution as if it were live.
    /// </summary>
    private static void ReleaseAscent(string status, Vehicle vehicle, bool warn = false)
    {
        if (_s.Running || _s.LaunchArmed)
            GuidanceLog.Info(vehicle, $"ascent {(status.Length > 0 ? "ended: " + status : "stopped by the player")}"
                + $" (phase {PhaseName(_s.Phase)}, tgo {_s.Upfg.Tgo:F1} s, vgo {_s.Upfg.VgoMag:F0} m/s).");
        // A launch still waiting on its plan goes too, and its calculation with it; a plan calculated only to look at is left to finish.
        CancelPendingLaunch();
        _s.ConvexLaunchFailure = "";
        _s.BackupAscent = false;
        // The shutdown for this path comes from the release itself, so record the intent. Nothing here queues a one-shot cut that a later takeover could preserve on its own.
        _s.ShutdownRequested = true;
        _s.Running = false;
        _s.LaunchArmed = false;
        _s.HasCommand = false;
        _s.CommandDir = default;
        _s.RollLatched = false;
        _s.Upfg.Reset();
        _s.FlyingPlan = null;
        _s.FlyingPlanLaunchTime = double.NaN;
        _s.ConvexBlendStart = double.NaN;
        _s.Status = status;
        if (warn)
            _s.WarnStatus(status);
    }

    /// <summary>
    /// THE ARMED LAUNCH, STEPPED. Tracks the launch window, keeps the chase orbit
    /// pointed at the target, and fires the commit when the window arrives.
    ///
    /// This runs from the simulation step for the vehicle it controls, so launch-window tracking and the armed launch do not depend on the visible console.
    ///
    /// Runs from the sim step for the vehicle it belongs to, so the only thing the
    /// draw decides now is whether the status TEXT is visible.
    /// </summary>
    private static void StepLaunchWindow(Vehicle vehicle, Orbit orbit, IParentBody parent,
                                         double bodyRadius)
    {
        _s.LanFollowsPad = !_s.Running && !_s.LaunchArmed && !HasLaunchTarget && KeepGravityTurnLanOverPad(orbit, parent);
        if (_s.Running)
            return;
        if (!HasLaunchTarget && _s.RouteLaunch == null && (_s.MoonTransferId.Length == 0 || _s.MoonChain != MoonChainStage.Idle))
        {
            _s.LaunchTargetTime = double.NaN;
            return;
        }

        // ARMED: the launch instant is already latched and absolute, so this needs no geometry at all - and MUST not re-derive it. Checked every step, ahead of everything else here, because a single warp step can cross the window whole.
        if (_s.LaunchArmed && !double.IsNaN(_s.LaunchTargetTime))
        {
            // Ask to warp to just before the window (the warp itself needs the user's confirmation - see DrawWarpPrompt), then make the commit for them. The engage/auto toggles are respected as configured, not forced.
            // The window, or the lift-off the convex plan chose near it (ExecuteLaunchInstant): LaunchTargetTime itself stays the window.
            double fireAt = ExecuteLaunchInstant();
            double waitSec = fireAt - SimNow();

            // <= rather than a window: with an absolute target this goes NEGATIVE on overshoot, so a single large warp step past the window still fires.
            if (waitSec <= 1.0)
            {
                if (Universe.IsAutoWarpActive)
                    Universe.AutoWarpStop(true);
                // The plan was solved for this lift-off when the commit armed. One that no longer fits - the vehicle changed while it waited, or a warp step carried it well past the window - is not quietly swapped for the backup gravity turn: that is the player's call, so the launch holds and the console offers it.
                if (_s.FlyConvexAscent && !_s.BackupAscent
                    && !ConvexPlanFlyable(vehicle, orbit, parent, SimNow(), out string why))
                {
                    ReleaseAscent($"LAUNCH HELD AT WINDOW: SOLVED PLAN NO LONGER FITS ({why}).", vehicle);
                    // The console's failure line says it, with the choice it leaves; the status line would only repeat it. The backup it offers goes now: the window is here.
                    _s.Status = "";
                    _s.ConvexLaunchAtWindow = false;
                    _s.ConvexLaunchFailure = $"LAUNCH HELD AT WINDOW: SOLVED PLAN NO LONGER FITS ({why}).";
                    _s.ConvexBackupChosen = false;
                    return;
                }
                StartGuidance(vehicle, orbit, parent);
                _s.LaunchArmed = false;
            }
            else if (_s.AutoLaunch && waitSec > WarpLeadTime + 5.0 && !Universe.IsAutoWarpActive)
            {
                RequestWarp(fireAt - WarpLeadTime, LaunchWindowWarpLabel);
            }
            return;
        }

        // The climb is being calculated for the window the player pressed LAUNCH for, so that one stays.
        if (_s.ConvexLaunchPending && _s.ConvexLaunchAtWindow)
            return;

        // NOT ARMED: track the target's plane and the next window. Wall-clock gated like the stage model, and for the same two reasons - TryChaseOrbit searches the system for the target vehicle, which is not a per-sim-step cost, and under warp a sim-time gate would not throttle it at all.
        long now = GuidanceClock.NowMs;
        if (now - _s.LaunchWindowTick < LaunchWindowIntervalMs)
            return;
        _s.LaunchWindowTick = now;

        RefreshMoonLaunchPlane(vehicle, parent);
        ChaseStatus status = TryChaseOrbit(vehicle, orbit, parent, bodyRadius, out ChasePlan plan);

        // The chase orbit is an OUTPUT of the target pick, recomputed continuously here and nowhere in the draw, so the launch flies the same plane whether or not the LAUNCH page is on screen. ChaseDriven tells the page which rows the target sets.
        bool driven = status == ChaseStatus.Ok || status == ChaseStatus.PlaneUnreachable;
        _s.ChaseDriven = driven;
        if (driven)
            ApplyChaseOrbit(in plan);

        _s.LaunchTargetTime = status == ChaseStatus.Ok ? SimNow() + plan.WaitSec : double.NaN;
    }

    // Per-frame ascent stepping, run for this vehicle from ApplyAutopilot (the PrepareWorker prefix) whether or not it is the one on screen.
    private static void StepAscent(Vehicle vehicle, Orbit orbit, IParentBody parent,
                                   double mu, double bodyRadius)
    {
        // Ascent guidance does not run forever: shortly after terminal cutoff it releases. Leaving it engaged kept CommandAttitude running on every sim step (thousands/s under warp) and held the flight computer in active attitude tracking - the lag that appeared with warp and lingered after. Released once the engines are actually out, or on the timeout if auto staging was never going to cut them. Releasing has to CLEAR the solver as well as the flag: leaving UPFG's recursive state loaded meant the console went on showing the finished ascent's tgo and vgo, which is what made an abort look mandatory to get back to a clean slate.
        if (_s.Running && _s.Phase == AscentPhase.Terminal
            && (SimNow() > _s.CutoffTime + (_s.CutoffDone ? 2.0 : 15.0)))
        {
            // A run-out in the terminal phase reaches this release before EndAscentOutOfPropellant has held for its time, because the planned cutoff still sets CutoffDone.
            if (!double.IsNaN(_s.OutOfPropellantSince) && NothingLeftToBurn(vehicle))
                ReleaseAscent(OutOfPropellantStatus(orbit, parent, bodyRadius), vehicle, warn: true);
            else
            {
                ReleaseAscent("ASCENT COMPLETE. MANUAL.", vehicle);
                if (_s.CutoffDone)
                    _s.DiagStatus(_s.Status);
                QueueMoonTransfer(vehicle);
            }
        }

        if (!_s.Running)
            return;

        try
        {
            StepGuidance(vehicle, orbit, parent, mu, bodyRadius);
            // StepGuidance can end the ascent (EndAscentOutOfPropellant), and an ended ascent stages nothing.
            if (_s.Running && _s.Engage && _s.AutoStage && !_s.CutoffDone)
                AutoSequence(vehicle);
            _s.FailStreak = 0;
            _s.GuidanceError = "";
        }
        catch (Exception e)
        {
            // Transient failures (staging frames, mid-mutation part trees) skip the step and keep flying the last solution; only a sustained streak means something is actually broken.
            _s.FailStreak++;
            _s.GuidanceError = e.Message;
            if (_s.FailStreak > MaxFailStreak)
            {
                _s.Running = false;
                _s.FailStatus("ASCENT STOPPED: REPEATED FAULTS", "GUIDANCE FAULT (REPEATED): " + e.Message);
                GuidanceLog.Info(vehicle, $"ascent stopped after {_s.FailStreak} failed steps: {e}");
            }
        }
    }

    // The commit of the LAUNCH page - also fired automatically at the launch window.
    /// <summary>
    /// Periapsis is the lower apsis: a pair entered the other way round is swapped rather than flown as given. Called when either field is left after an edit - swapping on every keystroke would swap a value half typed - and again at launch, for a pair that reached the state any other way.
    /// </summary>
    private static void OrderApsides()
    {
        if (_s.ApKm < _s.PeKm)
            (_s.PeKm, _s.ApKm) = (_s.ApKm, _s.PeKm);
    }

    private static void StartGuidance(Vehicle vehicle, Orbit orbit, IParentBody parent)
    {
        if (!ControlAvailable(vehicle))
            return;
        OrderApsides();

        // A target orbit wholly inside the atmosphere has nowhere the insertion floor allows (see UpfgTarget.InsideFloor): refused here rather than flown to a cutoff in the air.
        double atmosphere = parent?.GetAtmosphereRadius() ?? 0.0;
        if (atmosphere > 0.0 && Math.Max(_s.PeKm, _s.ApKm) * 1000.0 + parent.MeanRadius <= atmosphere)
        {
            string refusal = $"REFUSED: TARGET AP INSIDE ATMOSPHERE (TOP AT {(atmosphere - parent.MeanRadius) / 1000.0:F0} km).";
            if (_s.LaunchArmed)
            {
                ReleaseAscent(refusal, vehicle, warn: true);
            }
            else
            {
                GuidanceLog.Info(vehicle, $"ascent refused: {refusal}");
                _s.WarnStatus(refusal);
            }
            return;
        }

        bool flySolvedClimb = _s.FlyConvexAscent && !_s.BackupAscent && ConvexPlanFlyable(vehicle, orbit, parent, SimNow(), out _);
        if (!flySolvedClimb && HasExplicitBoosterEngines())
        {
            const string reason = "THE SELECTED BOOSTER LANDING ENGINES NEED A CALCULATED CLIMB WITH A RETURN RESERVE.";
            if (_s.LaunchArmed)
                ReleaseAscent(reason, vehicle, warn: true);
            else
                _s.WarnStatus(reason);
            return;
        }
        if (!flySolvedClimb && !SetGravityTurnPlane(vehicle, orbit, parent, out string planeRefusal))
        {
            if (_s.LaunchArmed)
            {
                ReleaseAscent(planeRefusal, vehicle, warn: true);
            }
            else
            {
                GuidanceLog.Info(vehicle, $"ascent refused: {planeRefusal}");
                _s.WarnStatus(planeRefusal);
            }
            return;
        }

        // Ascent takes over from every other mode: all four drive the same flight-computer command path, and two of them writing it would fight.
        ClaimVehicle(GuidanceMode.Ascent, vehicle);
        // Ours to reset, not the claim's - the deorbit burn flies this same instance.
        _s.Upfg.Reset();
        _s.GuidanceError = "";
        _s.Status = "";
        _s.FailStreak = 0;
        _s.OutOfPropellantSince = double.NaN;
        _s.Running = true;
        // The convex plan replaces the vertical rise and the gravity turn when there is one this vehicle can still fly; latched here, so a recalculation during the climb cannot swap it.
        _s.FlyingPlan = null;
        _s.FlyingPlanLaunchTime = double.NaN;
        _s.ConvexLastWant = default;
        _s.ConvexPlanTime = 0.0;
        _s.ConvexFastest = 0.0;
        _s.ConvexStage = 0;
        _s.ConvexStageSpeed = 0.0;
        _s.ConvexLastTime = double.NaN;
        _s.ConvexSolidIgnitionTime = double.NaN;
        _s.ConvexBlendStart = double.NaN;
        string convexWhy = "";
        if (_s.FlyConvexAscent && !_s.BackupAscent && ConvexPlanFlyable(vehicle, orbit, parent, SimNow(), out convexWhy))
        {
            _s.FlyingPlan = _s.AscentPlan;
            _s.FlyingPlanLaunchTime = SimNow();
        }
        _s.Phase = _s.FlyingPlan != null ? AscentPhase.Profile : AscentPhase.Vertical;
        _s.HasCommand = false;
        _s.CommandDir = default;   // nothing to be continuous with: the tracker starts fresh
        _s.CommandRate = default;
        _s.LastSolveTime = double.NegativeInfinity;
        _s.LastStepTime = SimNow();
        _s.RollLatched = false;    // re-measure the vehicle's roll at this engagement
        // The pad hold's datum, only for an ascent that engages standing on the pad: see PadHold.
        {
            double3 r0 = vehicle.Orbit.StateVectors.PositionCci;
            double3 v0 = vehicle.Orbit.StateVectors.VelocityCci;
            _s.LiftoffRadius = IsPadAscent(r0, v0, parent) ? r0.Length() : double.NaN;
            _s.PadClearM = PadClearFallbackM;
            _s.RollStartM = RollStartFallbackM;
            if (double.IsFinite(_s.LiftoffRadius))
            {
                _s.PadClearM = PadClearanceM(vehicle, out string how);
                _s.RollStartM = RollStartM(vehicle);
                GuidanceLog.Info(vehicle, FormattableString.Invariant($"pad hold: straight up until {_s.PadClearM:F1} m above lift-off ({how}), no roll until {_s.RollStartM:F1} m."));
            }
        }
        _s.RollProgramStart = double.NaN;
        _s.RollProgramDone = false;
        _s.CutoffDone = false;
        _s.TerminalLaw = null;
        _s.ReserveStagedRoots.Clear();   // a fresh ascent gets its reserve stagings back
        _s.StagingActive = false;
        _s.LastSequenceTime = double.NegativeInfinity;
        _s.LastGuidanceLogTime = double.NegativeInfinity;
        GuidanceLog.Info(vehicle, $"ascent started to {_s.PeKm:F0} x {_s.ApKm:F0} km, inc {_s.IncDeg:F2} deg, LAN {_s.LanDeg:F2} deg"
            + $", arg. Pe {(_s.ArgPeFixed ? _s.ArgPeDeg.ToString("F2") + " deg" : "free")}"
            + $" (engage {_s.Engage}, auto engines and staging {_s.AutoStage}, g-limit {(_s.GLimitEnabled ? _s.GLimitG.ToString("F1") + " g" : "off")}, structural limit {KsaEnginePerf.StructuralAccelerationLimit(vehicle) / StandardGravity:F1} g"
            + $", booster reserve {(BoostbackTarget() == null ? "off (no booster target set)" : _s.ReserveArmed ? (_s.ReserveKg > 0.0 ? $"{_s.ReserveKg:F0} kg, sized by the plan" : $"none ({_s.ReserveNote})") : $"off ({(_s.ReserveNote.Length > 0 ? _s.ReserveNote : "no stage model yet")})")}, "
            + (_s.FlyingPlan != null
                ? $"convex profile to {_s.HandoverAltKm:F0} km, planned {_s.FlyingPlan.Solution.FinalMass / 1000.0:F2} t to orbit"
                : $"turn from {_s.TurnStartAltKm:F1} km at {_s.TurnRateDegS:F2} deg/s"
                  + (_s.BackupAscent ? ", the backup the player chose"
                     : _s.FlyConvexAscent && _s.AscentPlan != null ? $", convex plan not flown: {convexWhy}" : ""))
            + ").");
    }

    /// <summary>
    /// The plane of a gravity turn from the launch site. The open-loop turn flies UPFG's azimuth once UPFG has converged (TurnDir), and for a plane that does not hold the site that azimuth points far out of it while the craft is still low in the air, so the turn cannot fly a plane change. On the site, a plane the player set is therefore moved over the pad for the node the WINDOW row picks, and an inclination the site cannot lie in is refused with the nearest one it can. A plane that a target vessel or a moon drives is not moved, because only its launch window puts it over the site, so the turn starts only in that window (GravityTurnInWindow). Off the site there is no pad to set the plane over, and nothing is changed.
    /// </summary>
    private static bool SetGravityTurnPlane(Vehicle vehicle, Orbit orbit, IParentBody parent, out string refusal)
    {
        refusal = "";
        if (!TryLaunchSiteLatitude(orbit, parent, out double latDeg))
            return true;
        bool targetPlane = HasLaunchTarget && _s.ChaseDriven;
        if (LaunchReach.LeastPlaneChangeDeg(latDeg, _s.IncDeg) >= LaunchReach.PlaneChangeShownDeg)
        {
            refusal = PageText.ReachRefusal(latDeg, _s.IncDeg, targetPlane);
            return false;
        }
        if (targetPlane)
        {
            if (!GravityTurnInWindow(vehicle, orbit, parent, out refusal, out bool? windowDescending))
                return false;
            // The turn heads north-east or south-east by the node it launches at (TurnDir). A launch armed for one node that fires late at the window of the other, as after a long warp step, is at that other node, so it flies that node's heading.
            if (windowDescending is bool node && node != _s.LaunchDescending)
            {
                GuidanceLog.Info(vehicle, $"gravity turn: launch at the {(node ? "descending" : "ascending")} node, not at the armed one.");
                _s.LaunchDescending = node;
            }
            return true;
        }
        double lanDeg = LanOverheadAtNode(orbit.StateVectors.PositionCci, _s.IncDeg, parent, _s.LaunchDescending);
        if (Math.Abs(Math.IEEERemainder(lanDeg - _s.LanDeg, 360.0)) > 0.01)
            GuidanceLog.Info(vehicle, $"gravity turn: LAN set over the pad, {_s.LanDeg:F2} -> {lanDeg:F2} deg ({(_s.LaunchDescending ? "descending" : "ascending")} node).");
        _s.LanDeg = lanDeg;
        return true;
    }

    /// <summary>How long before its launch window a gravity turn into a target's plane may start, s. The armed launch fires 1 s before the window (StepLaunchWindow), and the window is recomputed here from a later instant.</summary>
    private const double GravityTurnWindowToleranceS = 5.0;

    /// <summary>
    /// True when the site is under the target's plane, so a gravity turn can fly into it: at the launch window, or up to <see cref="LanLeadSeconds"/> after it, where TryLaunchWindow also reports a wait of zero. At the window <paramref name="windowDescending"/> gives its node, else it is null. Off the window the refusal gives how far the site is out of the plane and the wait to the next window. A body that does not turn brings no window, and a plane inclined less than the site's latitude never passes over the site, so in both cases only a site that lies within <see cref="LaunchReach.PlaneChangeShownDeg"/> of the plane already can launch. A target that no window serves (another body, no vessel) is not judged here.
    /// </summary>
    private static bool GravityTurnInWindow(Vehicle vehicle, Orbit orbit, IParentBody parent, out string refusal, out bool? windowDescending)
    {
        refusal = "";
        windowDescending = null;
        ChaseStatus status = TryChaseOrbit(vehicle, orbit, parent, parent.MeanRadius, out ChasePlan plan);
        if ((status != ChaseStatus.Ok && status != ChaseStatus.PlaneUnreachable)
            || !TryLaunchSite(orbit, parent, out double3 site))
            return true;
        bool reachesSite = status == ChaseStatus.Ok;
        if (reachesSite && plan.NextWaitSec <= GravityTurnWindowToleranceS)
        {
            windowDescending = plan.NextDescending;
            return true;
        }
        double3 n = UpfgTarget.OrbitNormal(UpfgTarget.DegToRad(plan.IncDeg), UpfgTarget.DegToRad(plan.LanDeg));
        double offDeg = LaunchReach.PlaneChangeDeg(n.X, n.Y, n.Z, site.X, site.Y, site.Z);
        if ((!reachesSite || double.IsNaN(plan.NextWaitSec)) && offDeg < LaunchReach.PlaneChangeShownDeg)
            return true;
        refusal = PageText.WindowRefusal(offDeg, reachesSite ? plan.NextWaitSec : double.NaN, plan.NextDescending, reachesSite);
        return false;
    }

    /// <summary>
    /// With no target the gravity turn flies the plane over the pad, at the node the WINDOW row picks, because LAUNCH sets its LAN there (SetGravityTurnPlane). While it waits on the pad the LAN follows the pad the same way, so the PLANE row and the orbit in the picture show the plane that the press flies. An inclination that LAUNCH refuses keeps the LAN as it is. False when the LAN does not follow the pad, for the calculated climb, off the site, or while a plan is calculated.
    /// </summary>
    private static bool KeepGravityTurnLanOverPad(Orbit orbit, IParentBody parent)
    {
        if (!GravityTurnFlies || AscentPlanBusy || !TryLaunchSiteLatitude(orbit, parent, out double latDeg)
            || LaunchReach.LeastPlaneChangeDeg(latDeg, _s.IncDeg) >= LaunchReach.PlaneChangeShownDeg)
            return false;
        _s.LanDeg = LanOverheadAtNode(orbit.StateVectors.PositionCci, _s.IncDeg, parent, _s.LaunchDescending);
        _s.LanSeeded = true;
        return true;
    }

    /// <summary>
    /// The armed auto-launch's STATUS TEXT. The caller draws it only in the primary tier pass, so it prints once per frame.
    ///
    /// StepLaunchWindow performs the launch action when the window arrives.
    /// </summary>
    private static void DrawAutoLaunchArming()
    {
        // TEXT ONLY. The launch itself is fired by StepLaunchWindow, from the sim step - see there for why it cannot live in a draw.
        double waitSec = _s.LaunchTargetTime - SimNow();
        if (_s.LaunchArmed && !_s.Running && !double.IsNaN(waitSec))
        {
            if (!_s.Engage || !_s.AutoStage)
                AdvancedFlightComputer.Core.ConsoleUi.WarningWrapped(
                    "AFC MAY STEER OR AFC MAY USE ENGINES OFF. LAUNCH STARTS GUIDANCE ONLY.");

            // The launch goes at ExecuteLaunchInstant, which is the window or the lift-off the calculated climb chose near it.
            AdvancedFlightComputer.Core.ConsoleUi.Sentence(PageText.ArmedLaunch(Universe.IsAutoWarpActive, _s.AutoLaunch,
                ExecuteLaunchInstant() - WindowInstant()).AsSpan(), in ConsoleStyle.TextPrimary);
        }
        else if (_s.LaunchArmed && _s.Running)
        {
            AdvancedFlightComputer.Core.ConsoleUi.WarningWrapped(
                "GUIDANCE ACTIVE. LAUNCH WAITS. STOP TO CLEAR.");
        }
    }

    private static void StepGuidance(Vehicle vehicle, Orbit orbit, IParentBody parent,
                                     double mu, double bodyRadius)
    {
        double3 r = orbit.StateVectors.PositionCci;
        double3 v = orbit.StateVectors.VelocityCci;
        double now = SimNow();

        // Sim-time step for the command shaping below. Sim time, not wall clock, so a warp step is treated as the long interval it is; clamped because the first step after the commit (and any warp jump) would otherwise hand it an interval that makes the slew limit meaningless in one direction or the other.
        double stepDt = Math.Clamp(now - _s.LastStepTime, 0.0, GuidanceCycle);
        _s.LastStepTime = now;

        // The STEERING LAW is latched in the terminal phase, not the solver. Re-running UPFG over a near-zero remaining arc makes its steering chase itself, which is why the command flies _s.TerminalLaw below - but the solve itself keeps running, so tgo, vgo and the stage model stay live in the readouts instead of freezing on whatever they happened to be ten seconds before cutoff.
        //
        // ONE SOLVE PER GUIDANCE CYCLE, not one per sim step - see GuidanceCycle. The phase machine and the commanded attitude below still run every step; only the solve is paced.
        if (now - _s.LastSolveTime >= GuidanceCycle)
        {
            // Rebuild from the live part tree every cycle so UPFG always sees current masses and the actual remaining staging sequence. No usable thrust is a normal transient during staging (old engine gone, new one not yet active): hold the last solution and wait rather than stopping. The cycle clock is NOT advanced in that case - the next step retries immediately rather than sitting out a whole cycle on a transient.
            UpfgVehicle live = BuildUpfgVehicle(vehicle);
            // Checked before the null test, because the one-stage fallback of BuildUpfgVehicle sums the static EngineController.VacuumData of every engine part, dry ones too, and so is not null while an empty engine stays attached.
            if (EndAscentOutOfPropellant(vehicle, orbit, parent, bodyRadius, now))
                return;
            if (live == null)
            {
                if (_s.Status != NoThrustStatus)
                    GuidanceLog.Debug(vehicle, "no thrust to plan with, holding the last solution.");
                _s.Status = NoThrustStatus;
            }
            else
            {
                if (_s.Status == NoThrustStatus)
                    GuidanceLog.Debug(vehicle, "thrust is back, solving again.");
                // The reserve BEFORE the g-limit split, so a stage that gets divided is divided at the masses it will actually fly through. Applied to this copy only - the cached model stays the vehicle as it is, which is what the stage table and the staging cue both need it to be.
                if (_s.ReserveArmed)
                    ApplyAscentReserve(live, _s.ReserveKg, _s.ReserveFlowShare);
                double gLimit = EffectiveAccelLimitG(vehicle);
                if (double.IsFinite(gLimit))
                    ApplyGLimit(live, gLimit);
                _s.Status = "";
                _s.UpfgVehicle = live;
                // The first solve of a flight: the insertion search starts again from periapsis.
                bool firstSolve = double.IsNegativeInfinity(_s.LastSolveTime);
                if (firstSolve)
                    _s.InsertionSearch.Reset();
                // Before the target is built from the search's insertion, so a change of apsis is flown from this solve.
                _s.InsertionSearch.SetAnchor(_s.InsertBeforeApoapsis && !_s.ArgPeFixed);
                // The insertion floor is the top of the atmosphere, zero for an airless body: an insertion under it would cut the engines in the air. A free insertion goes where the search has moved it, which is periapsis until it has.
                var target = UpfgTarget.FromOrbit(_s.PeKm, _s.ApKm, _s.IncDeg, _s.LanDeg, bodyRadius, mu,
                    _s.ArgPeFixed ? _s.ArgPeDeg : double.NaN, parent?.GetAtmosphereRadius() ?? 0.0,
                    UpfgTarget.RadToDeg(_s.InsertionSearch.Nu));
                // dt is the interval this solve covers, which is what makes the convergence test rate-independent (see UpfgGuidance.Step).
                double solveDt = firstSolve ? 0.0 : now - _s.LastSolveTime;
#if DEBUG
                using (new AdvancedFlightComputer.Core.PerfTracker.Scope("Guidance.UpfgSolve"))
#endif
                {
                    _s.Upfg.Step(r, v, LaunchClamps.FlyingMass(vehicle), mu, target, _s.UpfgVehicle, 1, solveDt);
                }

                // Straight after the solve, from the same state and model: where a free insertion costs least. Searched only from a converged closed-loop solution, because the open-loop turn is not flying the steering the costs assume, and at most once per InsertionSearchIntervalMs of wall clock.
                double goalBefore = _s.InsertionSearch.GoalNu;
                double searchedBefore = _s.InsertionSearch.LastSearchTime;
                long tick = GuidanceClock.NowMs;
#if DEBUG
                using (new AdvancedFlightComputer.Core.PerfTracker.Scope("Guidance.InsertionSearch"))
#endif
                {
                    _s.InsertionSearch.Step(now, solveDt, _s.OptimiseInsertion && !_s.ArgPeFixed,
                        _s.Phase == AscentPhase.ClosedLoop && _s.Upfg.Converged
                            && tick - _s.InsertionSearchTick >= InsertionSearchIntervalMs,
                        _s.Upfg, target, r, v, LaunchClamps.FlyingMass(vehicle), mu, _s.UpfgVehicle);
                }
                if (_s.InsertionSearch.LastSearchTime != searchedBefore)
                    _s.InsertionSearchTick = tick;
                if (_s.InsertionSearch.GoalNu != goalBefore)
                    GuidanceLog.Debug(vehicle, $"insertion search moved the goal from {UpfgTarget.RadToDeg(goalBefore):F1} to {UpfgTarget.RadToDeg(_s.InsertionSearch.GoalNu):F1} deg past periapsis"
                        + $" ({_s.InsertionSearch.SavingS:F1} s of burn, {_s.InsertionSearch.SavingMs:F0} m/s under inserting {(_s.InsertionSearch.AtApoapsis ? $"{UpfgInsertionSearch.ApoapsisLeadDeg:F0} deg before apoapsis" : "at periapsis")}; {_s.InsertionSearch.LastSearchPriced} of {_s.InsertionSearch.LastSearchPoints} insertions priced in {_s.InsertionSearch.LastSearchSolves} solves).");
                _s.LastSolveTime = now;

                // A sample of the solution every few seconds, so a log shows the steering the craft was given without a line per cycle.
                if (GuidanceLog.Enabled && now - _s.LastGuidanceLogTime >= GuidanceLogIntervalS)
                {
                    _s.LastGuidanceLogTime = now;
                    double3 up = double3.Normalize(r);
                    UpfgTarget.Insertion aim = _s.Upfg.Aim;
                    GuidanceLog.Debug(vehicle, $"UPFG {PhaseName(_s.Phase)}: tgo {_s.Upfg.Tgo:F1} s, vgo {_s.Upfg.VgoMag:F0} m/s, converged {_s.Upfg.Converged}"
                        + (aim.Valid && (target.ArgPeFixed || aim.FloorLimited || aim.TrueAnomaly != 0.0)
                            ? $", insertion {UpfgTarget.RadToDeg(aim.TrueAnomaly):F1} deg from Pe at {(aim.Radius - bodyRadius) / 1000.0:F0} km, FPA {UpfgTarget.RadToDeg(aim.Fpa):F2} deg{(_s.Upfg.AimHeld ? " (held)" : "")}"
                            : "")
                        + $", steer pitch {PitchOf(up, _s.Upfg.Steering):F1} deg, command pitch {PitchOf(up, _s.CommandDir):F1} deg"
                        + $", alt {(r.Length() - bodyRadius) / 1000.0:F1} km, speed {v.Length():F0} m/s, mass {LaunchClamps.FlyingMass(vehicle) / 1000.0:F1} t"
                        + $", model {live.Stages.Count} stage(s), S1 {live.Stages[0].Thrust / 1000.0:F0} kN {(live.Stages[0].MassTotal - live.Stages[0].MassDry) / (live.Stages[0].Thrust / (live.Stages[0].Isp * 9.80665)):F0} s.");
                }
            }
        }

        // Cut engines immediately if a bound-orbit ascent crosses into escape or runaway over-energy.
        if (!_s.CutoffDone && (_s.Phase == AscentPhase.ClosedLoop || _s.Phase == AscentPhase.Terminal))
        {
            if (AscentEscapeGuard.ShouldCutForEscape(bodyRadius, _s.PeKm, _s.ApKm, mu, r.Length(), v.LengthSquared(),
                out double targetE, out double curE))
            {
                GuidanceLog.Info(vehicle, FormattableString.Invariant(
                    $"Orbital escape guard triggered: E={curE:G4} J/kg vs target E={targetE:G4} J/kg (phase {PhaseName(_s.Phase)}). Cutting engine."));
                ReleaseAscent("CUTOFF: ESCAPE SAFETY GUARD.", vehicle, warn: true);
                return;
            }
        }

        UpdatePhase(vehicle, r, v, parent, bodyRadius, stepDt);
    }

    private const string NoThrustStatus = "NO THRUST: HOLDING LAST SOLUTION (STAGING/COAST).";

    // How long the stage list must stay without a burn before the ascent ends: longer than the frames of a separation, and on the wall clock several stage-model refreshes (StageModelIntervalMs), so that one warped step cannot end it on a single refresh.
    private const double OutOfPropellantHoldS = 3.0;
    private const long OutOfPropellantHoldMs = 1000;

    /// <summary>
    /// Ends a running ascent whose craft has no propellant left for any engine before the cutoff, with a status that says so and what the craft flies now. Without it the closed loop holds its last solution for good and the console keeps reading as on plan. The stage model lists every burn the game's drain simulation still finds in PartTree.PerformanceSequences, for lit and unlit engines alike, so an empty one that lasts is no staging gap.
    /// </summary>
    private static bool EndAscentOutOfPropellant(Vehicle vehicle, Orbit orbit, IParentBody parent, double bodyRadius, double now)
    {
        // The command path sets CutoffDone at the planned cutoff time whether the burn got there or not, so a run-out that began before it is kept for the terminal release in StepAscent.
        if (_s.CutoffDone)
            return false;
        if (!NothingLeftToBurn(vehicle))
        {
            _s.OutOfPropellantSince = double.NaN;
            return false;
        }
        long ms = GuidanceClock.NowMs;
        if (double.IsNaN(_s.OutOfPropellantSince))
        {
            _s.OutOfPropellantSince = now;
            _s.OutOfPropellantSinceMs = ms;
            return false;
        }
        if (now - _s.OutOfPropellantSince < OutOfPropellantHoldS || ms - _s.OutOfPropellantSinceMs < OutOfPropellantHoldMs)
            return false;

        _s.OutOfPropellantSince = double.NaN;
        ReleaseAscent(OutOfPropellantStatus(orbit, parent, bodyRadius), vehicle, warn: true);
        return true;
    }

    // An empty stage model alone is not enough, because a single stack with its engines lit and no sequences has none either. An active engine with propellant (EngineControllerState.IsPropellantAvailable, which Rocket.UpdateRockets clears when no core has fuel) still burns.
    private static bool NothingLeftToBurn(Vehicle vehicle)
        => _s.StageModel != null && _s.StageModel.Stages.Count == 0
           && !(KsaEnginePerf.AtPressure(vehicle, 0.0).thrust > 0.0);

    private static string OutOfPropellantStatus(Orbit orbit, IParentBody parent, double bodyRadius)
    {
        double3 h = double3.Cross(orbit.StateVectors.PositionCci, orbit.StateVectors.VelocityCci);
        double incDeg = h.Length() > 0.0 ? UpfgTarget.RadToDeg(Math.Acos(Math.Clamp(h.Z / h.Length(), -1.0, 1.0))) : double.NaN;
        double atmosphere = parent?.GetAtmosphereRadius() ?? 0.0;
        double airTopKm = Math.Max(atmosphere - bodyRadius, 0.0) / 1000.0;
        return PageText.AscentOutOfPropellant(orbit.IsBound(), orbit.PeriapsisAltitude / 1000.0, orbit.ApoapsisAltitude / 1000.0, incDeg, airTopKm);
    }
    private const double GuidanceLogIntervalS = 5.0;

    /// <summary>
    /// THE PAD CLEARANCE: how far above where it engaged the vehicle climbs straight up before the ascent may pitch it over (#171), as a multiple of the vehicle's own height - the whole stack, base to tip along the thrust axis (<see cref="PadClearanceM"/>). The roll starts lower, at <see cref="RollStartHeights"/>.
    ///
    /// WHY THE VEHICLE'S HEIGHT, NOT A FIXED 50 m. What the hold is for is the tower, and a tower stands about as tall as the vehicle it serves: a 50 m hold was more than a small rocket needs and less than a Starship's, and the user asked for the pitch-over at 1.25 times the vehicle's height (2026-12-07). Its base is then a quarter of its height above the top of a tower its own height.
    /// </summary>
    internal const double PadClearHeights = 1.25;

    /// <summary>The pad clearance when the vehicle's height cannot be measured (no collider), m: the old fixed hold.</summary>
    internal const double PadClearFallbackM = 50.0;

    /// <summary>
    /// THE ROLL START: how far above where it engaged the vehicle climbs with its roll left free before a forced roll (FORCE ROLL) is flown, as a multiple of its own height, as the pad clearance is.
    ///
    /// WHY ONE HEIGHT, BELOW THE PITCH-OVER'S 1.25 (the user's call, 2026-12-07). With its base level with the top of a tower its own height the vehicle is past anything it could roll into, and starting the roll a quarter of its height before the pitch-over gets the first of the roll done while it is still vertical, the cheapest roll it will have, without holding the pitch-over for it (WatchRollProgram). Roll and pitch overlap from the clearance on.
    /// </summary>
    internal const double RollStartHeights = 1.0;

    /// <summary>The roll start when the vehicle's height cannot be measured, m: the fallback clearance scaled the same way, 40 m.</summary>
    internal const double RollStartFallbackM = PadClearFallbackM * RollStartHeights / PadClearHeights;

    /// <summary>
    /// The vehicle's height, m: its colliders' extent along the thrust axis with every part where it is now (KsaVehicleHeight: CurrentM below the centre of mass plus TopM above it), which on the pad is the stack as it stands. NaN when it cannot be measured. Main thread: it reads the part tree.
    /// </summary>
    private static double StackHeightM(Vehicle vehicle)
    {
        if (KsaVehicleHeight.TryMeasure(vehicle, out KsaVehicleHeight.Result height))
        {
            double stack = height.CurrentM + height.TopM;
            if (double.IsFinite(stack) && stack > 0.0)
                return stack;
        }
        return double.NaN;
    }

    /// <summary>
    /// <see cref="PadClearHeights"/> times the vehicle's height (<see cref="StackHeightM"/>), m; <see cref="PadClearFallbackM"/> when it cannot be measured. <paramref name="how"/> says which, for the log. Main thread.
    /// </summary>
    internal static double PadClearanceM(Vehicle vehicle, out string how)
    {
        double stack = StackHeightM(vehicle);
        if (double.IsFinite(stack))
        {
            how = FormattableString.Invariant($"{PadClearHeights:F2} x the vehicle's {stack:F1} m");
            return PadClearHeights * stack;
        }
        how = "the vehicle's height not measured";
        return PadClearFallbackM;
    }

    /// <summary><see cref="RollStartHeights"/> times the vehicle's height (<see cref="StackHeightM"/>), m; <see cref="RollStartFallbackM"/> when it cannot be measured. Main thread.</summary>
    internal static double RollStartM(Vehicle vehicle)
    {
        double stack = StackHeightM(vehicle);
        return double.IsFinite(stack) ? RollStartHeights * stack : RollStartFallbackM;
    }

    /// <summary>The surface speed under which an engagement counts as standing on the pad, m/s: a vehicle engaged in flight gets no pad hold.</summary>
    private const double PadHoldMaxSpeedMs = 30.0;

    private static bool IsPadAscent(double3 r, double3 v, IParentBody parent)
        => AirSpeed(r, v, parent) < PadHoldMaxSpeedMs;

    /// <summary>
    /// Whether the ascent is still clearing the pad: engaged on the pad and not yet the pad clearance (VehicleAutopilotState.PadClearM, <see cref="PadClearanceM"/> measured at engagement) above where it engaged. Until then the command is straight up, whatever the solved profile asks for. The roll has its own, lower, gate: <see cref="RollHold"/>.
    /// </summary>
    internal static bool PadHold(double3 r)
        => double.IsFinite(_s.LiftoffRadius) && r.Length() - _s.LiftoffRadius < _s.PadClearM;

    /// <summary>
    /// Whether an ascent engaged on the pad still leaves its roll free: not yet the roll start (VehicleAutopilotState.RollStartM, <see cref="RollStartM"/> measured at engagement, one vehicle height) above where it engaged. Until then the flight computer's roll stays decoupled, whatever the forced roll asks for; after it the forced roll is flown, straight up until the pad clearance and through the pitch-over after it.
    /// </summary>
    internal static bool RollHold(double3 r)
        => double.IsFinite(_s.LiftoffRadius) && r.Length() - _s.LiftoffRadius < _s.RollStartM;

    /// <summary>How close the roll has to come to the forced roll for the roll program to count as done, deg.</summary>
    private const double RollProgramDoneDeg = 3.0;

    /// <summary>How long the roll program is watched before it is called out of time, s.</summary>
    private const double RollProgramMaxS = 10.0;

    /// <summary>
    /// THE ROLL PROGRAM, watched, no longer waited for. Once an ascent engaged on the pad has climbed its roll start (RollHold: one vehicle height, a quarter of one below the pitch-over's pad clearance), a forced roll (ForceRoll) is flown, and this logs when it began and when it came within RollProgramDoneDeg of the roll, or ran out of RollProgramMaxS.
    ///
    /// IT NO LONGER HOLDS THE PITCH-OVER (2026-12-07). From 2026-11-17 the pitch-over waited here for the roll, up to ten seconds: rolling while vertical is the cheapest roll, and the pitch-over then started facing its azimuth. But ten seconds of a climb is hundreds of metres - Test Vehicle 1 (TWR 2.1) rolled for the whole ten and let the pitch go 900 m above the pad (harness, 2026-12-07) - and the plan ran on meanwhile, so the command was let go 8 deg behind it and slewed after it at the full 5 deg/s: the high, sudden pitch-over the user reported, worst on a high-TWR craft, which climbs furthest in those seconds. The user asked for the pitch-over at 1.25 times the vehicle's height. So the roll and the pitch-over now both start when the pad is cleared, and the command's acceleration limit (CommandAccelMaxDegS2) ramps the pitch rate in, so the first degrees of the turn come while the roll is still under way. Later that day the user moved the roll's start down to one vehicle height (RollStartHeights), so it begins vertical and runs on into the pitch-over.
    ///
    /// Nothing to watch without a forced roll (the vehicle keeps the roll it lifted off with), or for an ascent engaged in flight, which has no pad hold.
    /// </summary>
    private static void WatchRollProgram(Vehicle vehicle, double3 r)
    {
        if (_s.RollProgramDone || !_s.ForceRoll || !double.IsFinite(_s.LiftoffRadius) || RollHold(r))
            return;
        double now = SimNow();
        if (double.IsNaN(_s.RollProgramStart))
        {
            _s.RollProgramStart = now;
            GuidanceLog.Debug(vehicle, FormattableString.Invariant($"{r.Length() - _s.LiftoffRadius:F0} m above lift-off: roll program to {_s.ForceRollDeg:F0} deg, the pitch-over from {_s.PadClearM:F0} m."));
        }
        double errorDeg = RollErrorDeg(vehicle);
        double held = now - _s.RollProgramStart;
        bool rolled = double.IsFinite(errorDeg) && errorDeg <= RollProgramDoneDeg;
        if (!rolled && held < RollProgramMaxS)
            return;
        _s.RollProgramDone = true;
        GuidanceLog.Debug(vehicle, rolled
            ? FormattableString.Invariant($"roll program done in {held:F1} s ({errorDeg:F1} deg off).")
            : FormattableString.Invariant($"roll program out of time after {held:F0} s, {errorDeg:F1} deg off the roll."));
    }

    /// <summary>How far the vehicle's roll is from the roll the ascent commands, deg: its body Y against the roll reference, both taken across the thrust axis. NaN where either has no direction across it.</summary>
    private static double RollErrorDeg(Vehicle vehicle)
    {
        double3 x = KsaFrameBridge.ThrustAxisCci(vehicle);
        if (!(x.Length() > 0.5) || !(_s.CommandDir.Length() > 0.5))
            return double.NaN;
        x = double3.Normalize(x);
        double3 want = AscentRollRef(vehicle, _s.CommandDir);
        double3 have = new double3(0, 1, 0).Transform(KsaFrameBridge.BodyToCci(vehicle));
        want -= double3.Dot(want, x) * x;
        have -= double3.Dot(have, x) * x;
        if (!(want.Length() > 1e-6) || !(have.Length() > 1e-6))
            return double.NaN;
        return AngleBetween(want, have) * 180.0 / Math.PI;
    }

    // Ascent phase state machine. Transitions cascade naturally over successive frames, so initializing mid-flight fast-forwards to the right phase. stepDt is the sim time since the previous step, for the command's tracker.
    private static void UpdatePhase(Vehicle vehicle, double3 r, double3 v, IParentBody parent,
                                    double bodyRadius, double stepDt)
    {
        double3 up = double3.Normalize(r);
        double alt = r.Length() - bodyRadius;
        double turnPitch = TurnPitchDeg();
        bool padHold = PadHold(r);
        WatchRollProgram(vehicle, r);

        // THE STEERING LAW EVALUATED ONCE, HERE, and used for everything downstream: the pitch the turn hands over at, the azimuth it flies, the closed-loop command, and the direction the terminal phase freezes. UpfgGuidance.Steering is the tau = 0 sample from the last solve - up to a cycle old - and mixing the two would have the phase machine deciding against one direction while the vehicle flew another.
        //
        // tau is clamped to one cycle: past that the solve is overdue (a staging transient holding the last solution, say) and extrapolating a linearisation nobody has refreshed is how a small rate becomes a large angle.
        double tau = Math.Clamp(SimNow() - _s.LastSolveTime, 0.0, GuidanceCycle);
        double3 steerNow = _s.Upfg.SteeringAt(tau, out double3 steerRate);
        double upfgPitch = PitchOf(up, steerNow);

        switch (_s.Phase)
        {
            case AscentPhase.Vertical:
                // Not before the pad is cleared either: the turn's ramp runs on its own clock from here, and a turn begun while the pad hold still held the command up - TURN START ALTITUDE above the mean radius is under a high pad - was let go partway down its ramp, all at once. TURN START ALTITUDE is 0 by default, so the turn starts at the pad clearance, 1.25 times the vehicle's height (PadClearHeights).
                // 0 MEANS NO ALTITUDE GATE AT ALL, not "at the mean radius": a pad below the datum (a lunar mare, a Martian basin, km under the mean radius) would otherwise climb straight up past its clearance until it got back to the mean radius, hundreds of metres to kilometres up, which is the late pitch-over the clearance is there to end.
                if (!padHold && (!(_s.TurnStartAltKm > 0.0) || alt >= _s.TurnStartAltKm * 1000.0))
                {
                    _s.Phase = AscentPhase.Turn;
                    _s.TurnStartTime = SimNow();
                    GuidanceLog.Debug(vehicle, FormattableString.Invariant($"turn starts at {alt / 1000.0:F2} km")
                        + (double.IsFinite(_s.LiftoffRadius) ? FormattableString.Invariant($", {r.Length() - _s.LiftoffRadius:F0} m above lift-off.") : "."));
                }
                break;

            case AscentPhase.Turn:
                // Pitch ramps down at the fixed rate; hand over to UPFG when it meets the closed-loop solution - or at the failsafe altitude regardless, so an open-loop profile can't run away.
                if ((_s.Upfg.Converged && turnPitch <= upfgPitch)
                    || alt >= AscentHandover.AltitudeKm(FailsafeAltKm, _s.PeKm, _s.ApKm) * 1000.0)
                {
                    _s.Phase = AscentPhase.ClosedLoop;
                    GuidanceLog.Debug(vehicle, $"closed loop from {alt / 1000.0:F1} km, turn pitch {turnPitch:F1} deg, UPFG pitch {upfgPitch:F1} deg, converged {_s.Upfg.Converged}.");
                }
                break;

            case AscentPhase.Profile:
                // The convex programme hands over on altitude alone, not on the pitch profiles meeting as the gravity turn does: the plan was optimised through the air, UPFG takes the vacuum part it is good at. See ConvexProfileDone.
                if (ConvexProfileDone(r, v, parent, bodyRadius, out string doneWhy))
                {
                    _s.Phase = AscentPhase.ClosedLoop;
                    // The command turns onto UPFG's steering over ConvexBlendSeconds rather than slewing onto it: see ConvexBlendWeight.
                    _s.ConvexBlendStart = SimNow();
                    GuidanceLog.Debug(vehicle, $"closed loop from {alt / 1000.0:F1} km ({doneWhy}), air speed {AirSpeed(r, v, parent):F0} m/s, "
                        + $"plan pitch {PitchOf(up, _s.CommandDir):F1} deg, UPFG pitch {upfgPitch:F1} deg, converged {_s.Upfg.Converged}; "
                        + $"blending onto UPFG over {ConvexBlendSeconds:F0} s.");
                }
                break;

            case AscentPhase.ClosedLoop:
                if (_s.Upfg.Converged && _s.Upfg.Tgo <= TerminalTgo)
                {
                    _s.Phase = AscentPhase.Terminal;
                    _s.FrozenDir = steerNow;
                    _s.TerminalLaw = _s.Upfg.Clone();
                    _s.TerminalLawTime = _s.LastSolveTime;
                    _s.ConvexBlendStart = double.NaN;   // a blend still running ends with the burn
                    // tgo is measured from the SOLVE, not from now - the solution can be most of a guidance cycle old by the time this trips, and counting that cycle twice is a whole second of extra burn.
                    _s.CutoffTime = _s.LastSolveTime + _s.Upfg.Tgo;
                    GuidanceLog.Debug(vehicle, $"terminal phase, steering law latched at pitch {upfgPitch:F1} deg, cutoff in {_s.CutoffTime - SimNow():F1} s.");
                }
                break;
        }

        // WHERE TO POINT, AND HOW FAST THAT POINT IS MOVING. Both, every step: the flight computer tracks a target's rate as well as its angle (see KsaAttitudeRate), and handing it only the angle declares a moving target stationary, which is the difference between tracking and chasing.
        double3 want;
        double3 wantRate = default;
        switch (_s.Phase)
        {
            case AscentPhase.Vertical:
                want = up;                       // holds still in inertial terms
                break;

            case AscentPhase.Turn:
                want = TurnDir(up, turnPitch, steerNow);
                // The ramp's own rate: pitching down at TurnRateDegS about the axis the turn plane turns about, and zero once it has bottomed out on the horizon. The axis is up x want - a right-handed rotation about it carries the command AWAY from vertical and toward down-range, which is the direction this ramp goes. (up x down-range, the same axis: with up = Z and down-range = X that is +Y, and +Y turns Z toward X.)
                if (turnPitch > 0.0)
                {
                    double3 axis = double3.Cross(up, want);
                    if (axis.Length() > 1e-9)
                        wantRate = double3.Normalize(axis) * UpfgTarget.DegToRad(_s.TurnRateDegS);
                }
                break;

            case AscentPhase.Profile:
                want = ConvexProfileCommand(vehicle, r, v, parent, stepDt, out wantRate);
                break;

            case AscentPhase.ClosedLoop:
                // The law and the rate it implies, both from the evaluation above. i_f(tau) is continuous between cycles, so the guidance cadence stops being something the attitude has to be protected from.
                want = steerNow;
                wantRate = steerRate;
                // Straight after a convex profile, turned onto that law over ConvexBlendSeconds.
                double blend = ConvexBlendWeight();
                if (blend < 1.0)
                    want = ConvexBlendCommand(vehicle, r, v, parent, steerNow, blend, stepDt, out wantRate);
                break;

            case AscentPhase.Terminal:
                // The law of the last solve before the terminal phase, flown to the cutoff. That solve's tgo and its cutoff time assume the thrust turns along this law over the whole remaining arc. A direction held fixed instead leaves out the turn the law still had to make, which at a steep insertion pitch leaves tens of m/s of velocity error across the thrust at cutoff. Past the cutoff the law holds its last direction.
                if (_s.TerminalLaw != null)
                {
                    double lawEnd = Math.Max(_s.CutoffTime - _s.TerminalLawTime, 0.0);
                    double lawTau = Math.Clamp(SimNow() - _s.TerminalLawTime, 0.0, lawEnd);
                    want = _s.TerminalLaw.SteeringAt(lawTau, out wantRate);
                    if (lawTau >= lawEnd)
                        wantRate = default;
                }
                else
                {
                    want = _s.FrozenDir;
                }
                break;

            default:
                want = default;
                break;
        }

        // The clearance check protects the live craft even when its planned vertical segment ends earlier.
        if (padHold && want.Length() > 0.5)
        {
            want = up;
            wantRate = default;
        }

        // The command TRACKS the solution rather than jumping to it: rate- and acceleration-limited (AttitudeCommandShaper), so the rate ramps in and out at CommandAccelLimitRadS2 at the start and the end of every turn - the pad hold let go, the open-loop turn's ramp, the hand-over out of it, and whatever a stage list changing shape mid-burn does to the solution. Where the wanted direction moves smoothly within the limits the command sits on it, carried by its own rate. The rate published is the tracker's, not the law's: a feedforward the command is not actually following would have the flight computer drive toward one rate while the target moved at another.
        AttitudeCommandShaper.Command shaped = AttitudeCommandShaper.Step(new AttitudeCommandShaper.Command(_s.CommandDir, _s.CommandRate),
            want, wantRate, UpfgTarget.DegToRad(MaxSlewDegS), CommandAccelLimitRadS2(vehicle), stepDt);

        _s.CommandDir = shaped.Dir;
        _s.CommandRate = shaped.Rate;
        _s.HasCommand = _s.CommandDir.Length() > 0.5;
    }

    /// <summary>
    /// The command tracker's acceleration limit, rad/s^2: <see cref="CommandAccelMaxDegS2"/>, or less on a craft whose gimbals cannot turn it that fast - <see cref="CommandAccelAuthorityShare"/> of the weaker of its pitch and yaw authority (FlightComputer.TvcTorqueAuthority, at the thrust it is burning now; at full thrust in a moment with none, a staging), but never under <see cref="CommandAccelMinDegS2"/>. With no gimbal authority known at all, the constant.
    /// </summary>
    private static double CommandAccelLimitRadS2(Vehicle vehicle)
    {
        double limit = UpfgTarget.DegToRad(CommandAccelMaxDegS2);
        FlightComputer fc = vehicle?.FlightComputer;
        if (fc == null)
            return limit;
        double tvc = Math.Min(fc.TvcTorqueAuthority.Y, fc.TvcTorqueAuthority.Z);
        if (!(tvc > 0.0) || !double.IsFinite(tvc))
            tvc = Math.Min(fc.TvcTorqueAuthorityMax.Y, fc.TvcTorqueAuthorityMax.Z);
        if (!(tvc > 0.0) || !double.IsFinite(tvc))
            return limit;
        return Math.Clamp(CommandAccelAuthorityShare * tvc, UpfgTarget.DegToRad(CommandAccelMinDegS2), limit);
    }

    /// <summary>
    /// Rotate <paramref name="current"/> toward <paramref name="target"/> by at most
    /// maxRad, about the axis between them. An uninitialised or degenerate current
    /// direction snaps straight to the target - there is nothing to be continuous
    /// with on the first command of a launch.
    /// </summary>
    private static double3 SlewToward(double3 current, double3 target, double maxRad,
                                      out bool clamped)
    {
        clamped = false;
        if (target.Length() < 0.5)
            return target;                       // nothing commanded
        target = double3.Normalize(target);
        if (current.Length() < 0.5 || maxRad <= 0.0)
            return target;                       // first command, or a zero-length step

        current = double3.Normalize(current);
        double angle = AngleBetween(current, target);
        if (angle <= maxRad)
            return target;

        double3 axis = double3.Cross(current, target);
        if (axis.Length() < 1e-12)
            return target;                       // exactly opposed: no axis to turn about
        clamped = true;
        return RotateAbout(current, double3.Normalize(axis), maxRad);
    }

    // The open-loop turn's commanded pitch: down from vertical at the fixed rate since the turn started, never below the horizon.
    private static double TurnPitchDeg()
    {
        if (_s.Phase != AscentPhase.Turn)
            return 90.0;
        double elapsed = SimNow() - _s.TurnStartTime;
        return Math.Max(90.0 - _s.TurnRateDegS * elapsed, 0.0);
    }

    // The gravity-turn attitude: the given pitch above the horizon, along UPFG's own launch azimuth once it has converged, with the classic inclination/latitude formula as the fallback until then.
    //
    // TAKING THE AZIMUTH FROM THE SOLVER IS THE POINT, not a shortcut. The turn hands over to that same steering vector, so flying its azimuth is what makes the hand-over seamless - the pitch profiles are matched before the switch and the heading already agrees. Deriving the azimuth from the target plane geometry instead looks more principled and is not: UPFG's azimuth includes the yaw that cancels the launch site's own eastward velocity, so a geometric one differs from it by a few degrees, and the whole of that difference then arrives as a heading change at the hand-over.
    private static double3 TurnDir(double3 up, double pitchDeg, double3 steerNow)
    {
        (double3 east, double3 north) = EnuBasis(up);

        double az;
        double3 steerHoriz = steerNow - double3.Dot(steerNow, up) * up;
        if (_s.Upfg.Converged && steerHoriz.Length() > 1e-3)
        {
            az = Math.Atan2(double3.Dot(steerHoriz, east), double3.Dot(steerHoriz, north));
        }
        else
        {
            double lat = Math.Asin(Math.Clamp(up.Z, -1.0, 1.0));
            double inc = UpfgTarget.DegToRad(_s.IncDeg);
            az = Math.Asin(Math.Clamp(Math.Cos(inc) / Math.Max(Math.Cos(lat), 1e-6), -1.0, 1.0));
            if (_s.LaunchDescending)
                az = Math.PI - az; // south-easterly at the descending crossing
        }

        double pitch = UpfgTarget.DegToRad(pitchDeg);
        return Math.Sin(pitch) * up
             + Math.Cos(pitch) * (Math.Cos(az) * north + Math.Sin(az) * east);
    }

    /// <summary>
    /// The target orbit plane's normal in CCI - the roll reference the commanded
    /// attitude is built on (see AscentRollRef).
    /// </summary>
    private static double3 AscentPlaneNormal() => UpfgTarget.OrbitNormal(
        UpfgTarget.DegToRad(_s.IncDeg), UpfgTarget.DegToRad(_s.LanDeg));

    private static string PhaseName(AscentPhase p) => p switch
    {
        AscentPhase.Vertical => "VERTICAL RISE",
        AscentPhase.Turn => "GRAVITY TURN (OPEN LOOP)",
        AscentPhase.ClosedLoop => "UPFG (CLOSED LOOP)",
        AscentPhase.Terminal => "TERMINAL (LATCHED LAW)",
        AscentPhase.Profile => "SOLVED PROFILE (OPEN LOOP)",
        _ => "?",
    };

    /// <summary>
    /// The LAN of the plane with inclination incDeg that passes over the given CCI
    /// position - not now, but <see cref="LanLeadSeconds"/> from now.
    ///
    /// Spherical trig: sin(lat) = sin(inc)*sin(u) on the orbit, so the node sits
    /// asin(tan lat / tan inc) of right ascension behind the site's meridian. The
    /// lead is a straight addition to the answer: turning the site east by an angle
    /// moves its right ascension by that angle and leaves its latitude alone, and the
    /// node offset depends only on the latitude.
    ///
    /// Ascending-node solution, i.e. a north-easterly launch.
    /// </summary>
    private static double LanOverhead(double3 r, double incDeg, IParentBody parent)
        => LanOverheadAtNode(r, incDeg, parent, descending: false);

    /// <summary>
    /// <see cref="LanOverhead"/> for either node. The descending-node solution puts the site on the other half of the orbit, at argument of latitude 180 deg - u, whose node offset is 180 deg - dl: a south-easterly launch.
    /// </summary>
    private static double LanOverheadAtNode(double3 r, double incDeg, IParentBody parent, bool descending)
    {
        double len = r.Length();
        if (len < 1)
            return 0;

        double lat = Math.Asin(Math.Clamp(r.Z / len, -1.0, 1.0));
        double ra = Math.Atan2(r.Y, r.X);

        // Where the pad will be by the time the vehicle is actually flying the plane.
        double omega = parent?.GetAngularVelocity() ?? 0.0;
        if (double.IsFinite(omega))
            ra += omega * LanLeadSeconds;

        double inc = UpfgTarget.DegToRad(incDeg);
        // A plane can only contain the site if |inc| >= |lat|; clamp gives the closest achievable plane (node 90 deg back) otherwise.
        double sinDl = Math.Tan(lat) / Math.Tan(Math.Max(Math.Abs(inc), 1e-6));
        double dl = Math.Asin(Math.Clamp(sinDl, -1.0, 1.0));

        double lanDeg = UpfgTarget.RadToDeg(ra - (descending ? Math.PI - dl : dl)) % 360.0;
        if (lanDeg < 0)
            lanDeg += 360.0;
        return lanDeg;
    }
}
