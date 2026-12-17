#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System;
using AdvancedFlightComputer.Core;
using Brutal.Numerics;
using KSA;
using AdvancedFlightComputer.Guidance.Numerics.Flight;
using AdvancedFlightComputer.Guidance.Numerics;

// The boostback state machine separates, turns, burns back, and prepares for entry.
//
// These phases run in order and end on a condition where possible:
//
// - Separation uses the vehicle's lowest throttle for 2 s to settle propellant while holding its attitude. A booster handed over at separation first coasts engine-off until it is BoostbackClearanceM clear of the stage it left: below that stage its thrust points straight at it (see TryAdoptBooster).
// - Rotation slews the thrust axis to the boostback dV at a limited rate while gimbals turn the booster at minimum throttle.
// - The flight computer receives both the attitude and its rate through KsaAttitudeRate, so it tracks the slew instead of stationary targets.
// - Boostback follows a BoostbackShooter arc at full throttle and resolves it every 2 s.
// - At tgo <= 5 s it uses the 10 Hz impulsive correction, then freezes that command at tgo <= 2 s and cuts off on sensed dV.
// - Glide flies engine-first into the wind and steers the angle of attack with a PID on the coast impact point (see BoostbackGlide.cs) until an abort or another mode takes the vehicle - normally the 3-DOF glide-and-burn landing, once the impact is ThreeDofEngageTgoS away (see ThreeDof.cs).
//
// TWO GUIDANCE LAWS RUN HERE, AND THEY DO DIFFERENT JOBS.
//
// ImpactSteering.Correction answers "what is the smallest impulse, applied NOW, that puts the predicted impact on the site".
// It is cheap (about 3.6 ms) and it is the right question to ask ABOUT A BURN THAT HAS NOT STARTED: is there anything worth lighting an engine for, and is there anything left to correct.
// That is all it is used for here - see the two magnitudes in StepBoostback.
//
// It is the wrong thing to FLY, and measurably so.
// A boostback burn is not an impulse: it lasts tens of seconds and the vehicle falls through all of them.
// Pretending otherwise makes the cheapest-looking correction point at the ground - 33 degrees below the horizon on the reference arc, which is the documented failure of instantaneous impact-point guidance.
// BoostbackShooter integrates the powered arc instead and optimises the burn as a whole; on that same arc it comes out 25 degrees ABOVE the horizon for 18% less propellant, and below the horizon the burn is not merely dear but impossible for the vehicle.
// So the plan flies the burn.
//
// AND THE PLAN IS RE-SOLVED RATHER THAN PLANNED ONCE, on a receding horizon: every solve plans a burn starting NOW, from the live state, and the vehicle flies the head of the freshest one.
// What that absorbs is everything the shot does not model - thrust that differs from the engine table, the attitude lagging the command, drag that is not quite the surrogate.
// Two seconds is the cadence because the plan answers a slow question ("what shape of burn is cheapest from here") whose answer barely moves in two seconds, which is also what makes the warm re-solve cheap enough to run at all.
//
// THE BURN ATTITUDE AND THE PREDICTION'S ASSUMPTION AGREE, which is load-bearing and not a coincidence worth leaving unstated.
// DragCoastSystem holds alpha = 0 for the whole coast - engine into the wind - and the burn lands there: the boostback dV is very nearly anti-parallel to the velocity, so thrusting along it points body +x aft.
// The glide leaves alpha 0 on purpose, and only as far as it takes to walk that alpha-0 impact point onto the site: what it steers on is where the vehicle lands if it straightens up now, so as the miss closes the command returns to alpha 0 and the prediction comes true.
// If the burn ever became a large plane change, that assumption would stop holding and the prediction would need the flown alpha.
//
// AND THE END OF THE BURN IS RE-SOLVED FASTER, NOT DIFFERENTLY.
// Two seconds of stale plan costs little with fifty seconds to run and everything with five, because there is no time left to absorb it - so inside T-5 the cadence goes to 5 Hz.
// Those solves are the warmest the burn produces, which is what makes it affordable.
//
// Two earlier arrangements flew something OTHER than the plan there, and both were worse.
// Freezing it and evaluating its law out to cutoff is five seconds of open-loop tracking.
// Handing over to the impulsive correction closes the loop again - that law is nearly exact over a short burn - but closes it around an APPROXIMATION where the plan is not one.
// Against an engine 3% down on thrust: 875 m frozen, 538 m handed over, 177 m simply re-solving the plan faster.
//
// AND THE LAST SECOND STOPS LISTENING.
// The plan is not re-solved inside T-1; its linear tangent law is simply evaluated out to cutoff, still turning, on the plan's own clock.
//
// THE REASON IS MODEL MISMATCH RATHER THAN NOISE.
// The shot integrates a model - a surrogate aero table, a sampled atmosphere, an engine table, a coast at alpha zero, an attitude assumed to be where it was commanded - and none of that is the game.
// What is left over is a BIAS the solver cannot null, since nulling it would require the model to be right, so re-solving into the last second has the vehicle chasing a miss that moves every time it looks.
// Stopping is what breaks the chase.
//
// --shoot measures it both ways and the sign flips: against a 3% thrust scale, which the solver can null, the tail costs 160 m; against a drag model 25% off, which it cannot, the tail saves 321 m.
// The real vehicle is the second kind.
// Read the thrust-only table alone and it recommends dropping the tail - which was done once, and flew worse.
public static partial class GuidanceWindow
{
    // Public because VehicleAutopilotState holds a vehicle's phase - every craft runs this machine on its own, exactly like AscentPhase and LandingPhase.
    public enum BoostbackPhase { Idle, Separation, Rotation, Boostback, Glide, Done }

    /// <summary>
    /// How often the BURN PLAN is re-solved, seconds of sim time.
    ///
    /// Two orders of magnitude slower than the impulsive correction beside it, and
    /// that asymmetry is the whole reason both exist. A shot is an integrated powered
    /// arc inside a two-variable Newton inside a pattern search, where a Jacobian is
    /// three seeded sweeps. But it is also answering a slower QUESTION: the correction
    /// tracks a miss that shrinks by kilometres a second, while the plan answers "what
    /// shape of burn is cheapest from here", and that shape barely moves in two seconds
    /// - which is precisely what makes the warm re-solve cheap enough to run at all.
    ///
    /// IT RUNS ON THE SIM THREAD, so the cost is one frame in every hundred-odd taking
    /// a warm solve longer. Measured by --shoot at 2.3 ms in Release, which is what the
    /// packaged mod is built as, against 24.6 ms in Debug - a tenfold gap that is worth
    /// knowing about before reading a profile. Either is affordable at this cadence,
    /// and it is deliberately not hidden: BoostbackPlanSolveMs is in the DIAG set of TUNE, and if it
    /// reads in the hundreds on some vehicle this wants moving onto the worker thread
    /// the 6-DOF solver already uses rather than being left to stutter.
    /// </summary>
    private const double BoostbackPlanIntervalS = 2.0;

    /// <summary>
    /// Burn time remaining at which the plan goes to its FAST cadence, s.
    ///
    /// The end of the burn is where the plan is worth the most and is re-solved least,
    /// which is backwards. Two seconds of staleness costs little with fifty seconds to
    /// run and everything with five, because there is no time left to absorb it - so
    /// inside this window the cadence goes to <see cref="BoostbackTerminalIntervalS"/>
    /// instead.
    ///
    /// WHAT THIS REPLACED, AND WHY. Two earlier arrangements both flew something OTHER
    /// than the plan here: one froze it and evaluated its law out to cutoff, the other
    /// handed over to the impulsive correction because that law is nearly exact over a
    /// short burn and cheap to re-solve. Both were worse than simply re-solving the
    /// plan, and --shoot prices the whole ladder against an engine 3% down on thrust:
    ///
    ///   one plan, open loop                     6.91 km   48.1 s
    ///   plan frozen for the last 5 s              886 m   49.4 s
    ///   plan -> impulsive T-5, froze T-2          549 m   49.5 s
    ///   plan at 5 Hz from T-5, open loop T-2      341 m   49.5 s
    ///   plan at 5 Hz from T-5, open loop T-1      182 m   49.6 s
    ///   plan at 5 Hz from T-5, no tail             22 m   49.6 s
    ///
    /// The impulsive handover was closing the loop with an APPROXIMATION where the plan
    /// is not one, and paying 367 m for it. Re-solving the real thing faster is both the
    /// simpler answer and the better one, and the two changes split cleanly: the cadence
    /// is worth 549 -> 341 m on its own, the shorter tail the remaining 341 -> 182.
    /// </summary>
    private const double BoostbackTerminalS = 5.0;

    /// <summary>Plan cadence inside the terminal window, s (2 Hz): matches 5 Hz accuracy while cutting terminal main-thread solves.</summary>
    private const double BoostbackTerminalIntervalS = 0.5;

    /// <summary>
    /// Burn time remaining at which the plan stops being re-solved and the last of it is
    /// flown on the standing linear tangent law, s.
    ///
    /// THIS HEDGES MODEL MISMATCH, NOT NUMERICAL NOISE, and getting that wrong is what
    /// briefly set it to zero. The shot integrates a MODEL of the vehicle: an aero
    /// surrogate fitted to a bounding box, a sampled atmosphere, an engine table, a
    /// coast at alpha zero, and a flight computer assumed to be pointing where it was
    /// told. None of those is the game. The residue is not noise that averages out - it
    /// is a BIAS the solver cannot null, because nulling it would need the model to be
    /// right - so re-solving into the last second has the vehicle chasing a miss that
    /// moves every time it looks.
    ///
    /// Stopping the solves leaves the law standing. Nothing is latched: the last plan's
    /// unit(lambda + lambdadot * tau) goes on being evaluated at the elapsed time, so
    /// the command keeps turning through cutoff exactly as the optimised burn intended,
    /// and the plan's own clock ends the burn. What stops is listening.
    ///
    /// AND THE SIGN OF THIS FLIPS WITH THE KIND OF ERROR, which --shoot now measures
    /// both ways. Against a 3% thrust scale - benign, because the model still has the
    /// right shape and the solver CAN null it - every extra look helps and the tail
    /// costs 160 m (22 m without, 182 m with). Against a drag model 25% off, which the
    /// solver cannot null, the extra looks chase the bias and the tail SAVES 321 m
    /// (410 m without, 91 m with).
    ///
    /// The real vehicle is the second kind. That is why this is not zero however good
    /// the thrust-only table looks - and the thrust-only table is what talked it to zero
    /// once already, before flight said otherwise.
    /// </summary>
    private const double BoostbackLockTgo = 1.0;

    /// <summary>
    /// Coast step sizes for the in-flight solve, s, against the overlay's 1 and 8.
    ///
    /// The coast dominates a shot's cost, and it only has to place a target to tens of
    /// metres for the inner Newton to converge on it - measured at four times cheaper
    /// for no change in the burn that comes out. The overlay keeps the fine steps
    /// because it is DRAWING the trajectory, where a coarse step is visible.
    /// </summary>
    private const double BoostbackPlanCoastStepAir = 3.0;
    private const double BoostbackPlanCoastStepVac = 16.0;

    /// <summary>
    /// How often the correction is re-solved during the boostback, ms.
    ///
    /// Faster than the overlay's 250 ms because this one is flown rather than drawn:
    /// the miss shrinks by kilometres a second under a full-throttle burn, and a
    /// quarter-second-old answer is a quarter second of steering in the wrong place. A
    /// Jacobian is three seeded sweeps, about 3.6 ms, so 100 ms is ~4% of one core.
    /// </summary>
    private const long BoostbackSteerIntervalMs = 100;

    /// <summary>
    /// <summary>Alignment, in degrees, at which the rotation is called complete. Both
    /// the COMMAND and the vehicle have to be inside it - the command reaching the
    /// target only means the slew has finished issuing, not that anything turned.</summary>
    private const double BoostbackAlignDeg = 10.0;

    /// <summary>How long a turn to the burn goes before it says what it waits on, and how often after, s.</summary>
    private const double BoostbackWaitLogS = 5.0;

    /// <summary>
    /// Below this much correction there is nothing worth lighting an engine for, m/s.
    /// A booster whose ballistic impact is already on the site skips straight to the
    /// glide rather than burning a metre per second and calling it guidance.
    /// </summary>

    /// <summary>How long a clear booster waits, engine off, for its first steering solution before it settles anyway, s: the decision between a burn and going straight to the glide needs it.</summary>
    private const double BoostbackDecideTimeoutS = 3.0;

    /// <summary>The correction left, m/s, at which a burn that is flying is done early: the targeting tolerance a boostback burns to. Whether to burn at all is judged on the miss instead (VehicleAutopilotState.BoostbackGlideMissKm).</summary>
    private const double BoostbackCutoffDvMs = 5.0;

    /// <summary>Maximum time in the rotation phase before proceeding to descent, s.</summary>
    private const double BoostbackTurnTimeoutS = 60.0;

    /// <summary>
    /// Time constant for the low-pass on the TARGET's own turning rate, s.
    ///
    /// The rate is obtained by differencing the target direction between steps, and the
    /// boostback target only moves when a new solve lands - so the raw difference is a
    /// train of spikes at the solve rate with zeros between them. Published as a
    /// feedforward that would be a shudder. The entry target moves continuously and
    /// needs no smoothing, but one filter for both is simpler than two paths.
    /// </summary>
    private const double BoostbackRateTau = 0.5;

    /// <summary>How near the burn direction the booster itself must point, degrees, before the flip stops being slewed and is commanded straight to it. Well short of a half turn, so the shortest way round is unambiguously the way it is already turning.</summary>
    private const double BoostbackFlipFreeDeg = 135.0;

    /// <summary>
    /// Burn-duration backstop as a multiple of the burn time predicted at ignition.
    ///
    /// The closed loop has no guarantee of convergence: if the correction grows instead
    /// of shrinking - a bad aero table, a site the vehicle cannot reach, a prediction
    /// that stops hitting the ground - nothing else in the loop ever says stop, and the
    /// booster burns to depletion pointed at whatever the last solve produced. Three
    /// times the initial estimate is far outside anything the real thing needs (the
    /// measured convergence is 21.5 km -> 1.35 km -> 5 m in three re-linearisations)
    /// and comfortably inside "the tanks are empty".
    /// </summary>
    private const double BoostbackBurnLimitFactor = 3.0;

    // ------------------------------------------------------------------ commit

    private static void StepPendingBoostback(Vehicle vehicle, Orbit orbit, IParentBody parent)
    {
        if (!_s.BoostbackEngagePending || KsaAeroSweep.MeshRebuilding(vehicle))
            return;
        _s.BoostbackEngagePending = false;
        ExecuteBoostback(vehicle, orbit, parent);
    }

    /// <summary>
    /// The BOOSTBACK verb on LAND > BOOSTBACK: start the machine at separation, from whatever
    /// attitude and state the vehicle is in right now.
    ///
    /// The aero table must be the booster's, not the stack's: this is pressed within seconds
    /// of the separation, sometimes on the frame the part tree is still settling, and a table
    /// fitted to the stack that included the upper stage would give the prediction several
    /// times the drag area the booster actually has. A table swept before the split is stale
    /// (its mesh and box are the stack's), so the boostback waits while its sweep runs on its
    /// own thread, and engages on the step the new table lands. While the game rebuilds the
    /// aero mesh the sweep refuses, and so does this; the hand-over tries again.
    /// </summary>
    private static void ExecuteBoostback(Vehicle vehicle, Orbit orbit, IParentBody parent)
    {
        if (SelectedLandingEngines != null && (!_s.ThreeDofFromGlide || !HasPhysicalAtmosphere(parent)))
        {
            _s.WarnBoostback("THE LANDING GROUP NEEDS ENTRY GUIDANCE FROM THE GLIDE.");
            _s.HandoverPendingUntil = double.NegativeInfinity;
            return;
        }
        string priorAeroError = _s.AeroError;
        double priorRetryAt = _s.AeroRetryAt;
        ResampleBoostbackAero(vehicle, parent);
        // Clear a prior transient error still waiting out its retry cooldown when a valid table is already loaded.
        if (_s.AeroJob == null && _s.Aero?.Table != null && _s.AeroError.Length > 0
            && _s.AeroError != KsaAeroSweep.RebuildingError
            && _s.AeroError == priorAeroError && _s.AeroRetryAt == priorRetryAt
            && SimNow() < _s.AeroRetryAt)
            _s.AeroError = "";
        if (_s.AeroJob != null)
        {
            _s.WarnBoostback("MEASURING AERO. BOOSTBACK WAITS FOR IT.");
            _s.BoostbackEngagePending = true;
            return;
        }
        if (_s.AeroError == KsaAeroSweep.RebuildingError)
        {
            _s.WarnBoostback("AERO MESH REBUILDING. BOOSTBACK WAITS FOR IT.");
            return;
        }
        if (_s.Aero?.Table == null || (IsStockDeorbitPhase(_s.LandingPhase) && _s.AeroError.Length > 0))
        {
            _s.WarnBoostback(_s.AeroError.Length > 0
                ? "NO AERO SURROGATE: " + _s.AeroError
                : "NO AERO SURROGATE. NO IMPACT PREDICTION.");
            return;
        }

        bool alreadyClaimed = VehicleControlOwnership.Holds(vehicle, ControlClaimant.Guidance);
        if (!TryTakeCraft(vehicle, acquire: false))
        {
            _s.HandoverPendingUntil = double.NegativeInfinity;
            return;
        }

        bool started = false;
        try
        {
            // Keep the claim while giving up the stock burn and publishing the incoming mode.
            ReleaseStockDeorbit(vehicle, keepClaim: true);
            ClaimVehicle(GuidanceMode.Boostback, vehicle);
            StartBoostbackRun(vehicle);
            started = true;

            // A manual start has no departing stage to clear.
            if (!(_s.HandoverPendingUntil > SimNow()))
            {
                _s.BoostbackClearOf = null;
                _s.BoostbackKeepClearOf = null;
            }
        }
        finally
        {
            // A failed start returns its provisional claim. A successful preview commands nothing.
            if ((!started && !alreadyClaimed) || (started && !_s.Engage && !_s.ControlAcquired))
                VehicleControlOwnership.Release(vehicle, ControlClaimant.Guidance);
        }
    }

    /// <summary>
    /// Every boostback starts here, in the Separation phase with nothing left over from a burn before: the commit, the hand-over at separation, and the apex recheck that sends a gliding booster back to burn. The apex once only switched the phase to Rotation and left the first burn's state in place, and the booster turned to the burn and never lit, where a manual BOOSTBACK from the same state flew it (2026-11-17).
    /// </summary>
    private static void StartBoostbackRun(Vehicle vehicle)
    {
        _s.BoostbackPhase = BoostbackPhase.Separation;
        _s.BoostbackSettleFrom = double.NaN;
        _s.BoostbackSmall = false;
        _s.BoostbackApexCheckPending = false;
        _s.BoostbackSmallDeferred = false;
        _s.BoostbackClimbHold = false;
        _s.BoostbackPhaseStart = SimNow();
        _s.BoostbackLastStep = SimNow();
        _s.BoostbackLocked = false;
        _s.BoostbackHasPlan = false;
        _s.BoostbackTerminal = false;
        _s.BoostbackPlanTime = double.NegativeInfinity;
        _s.BoostbackPlanAttemptTime = double.NegativeInfinity;
        _s.BoostbackPlanError = "";
        _s.BoostbackAccumDv = 0.0;
        _s.BoostbackDvGo = 0.0;
        _s.BoostbackTgo = double.NaN;
        _s.BoostbackBurnLimit = double.PositiveInfinity;
        _s.BoostbackWantRate = default;
        _s.BoostbackPrevWantValid = false;
        _s.BoostbackThrottle = 0.0;
        _s.BoostbackEngineOn = false;
        ResetGlide();
        _s.BoostbackEngineOnLast = false;
        ResetBoostbackEngineCount();

        // The attitude separation left us in, latched so the hold is a fixed inertial direction rather than a fresh reading of a vehicle that is drifting.
        // It is also what the rotation slews FROM, so the two phases join continuously.
        _s.BoostbackHoldDir = KsaFrameBridge.ThrustAxisCci(vehicle);
        _s.CommandDir = _s.BoostbackHoldDir;
        _s.CommandRate = default;
        _s.HasCommand = _s.CommandDir.Length() > 0.5;
        _s.BoostbackStatus = "";
    }

    /// <summary>
    /// Whether the boostback's coast predictions fly the climb nose first (DragCoastSystem.ClimbNoseFirst): while the booster is still deciding at separation - the miss that decides is where it falls if it does not burn - and while it climbs nose first in the glide. Not while a burn is coming or flying, nor after one: that booster glides.
    /// </summary>
    internal static bool BoostbackCoastsNoseFirst()
        => BoostbackLive && (_s.BoostbackPhase == BoostbackPhase.Separation || (_s.BoostbackPhase == BoostbackPhase.Glide && _s.BoostbackClimbHold));

    /// <summary>ABORT: stop steering, cut the engine, leave the vehicle where it is.</summary>
    private static void AbortBoostback()
    {
        _s.BoostbackEngagePending = false;
        _s.BoostbackPhase = BoostbackPhase.Done;
        _s.BoostbackHasPlan = false;
        _s.BoostbackTerminal = false;
        _s.BoostbackLocked = false;
        _s.BoostbackThrottle = 0.0;
        _s.BoostbackEngineOn = false;
        _s.LandingCutPending = true;   // the one-shot engine cut in ApplyAutopilot
        _s.HasCommand = false;
        _s.BoostbackClearOf = null;
        _s.BoostbackKeepClearOf = null;
        RestoreBoostbackEngines();
        _s.BoostbackStatus = "BOOSTBACK STOPPED";
    }

    /// <summary>True while the machine is flying the vehicle.</summary>
    private static bool BoostbackLive =>
        _s.BoostbackPhase != BoostbackPhase.Idle && _s.BoostbackPhase != BoostbackPhase.Done;

    // ------------------------------------------------------------------ the step

    /// <summary>
    /// One step of the machine, run for this vehicle from ApplyAutopilot (the
    /// PrepareWorker prefix) whether or not it is the one on screen.
    ///
    /// THE PREDICTION AND THE CORRECTION ARE DRIVEN FROM HERE, not from the overlay
    /// that also uses them. The overlay runs once per frame for the focused craft only,
    /// so a booster flying itself home unwatched would have had its guidance stop the
    /// moment the camera left it - which is the same trap the ascent and landing flows
    /// were pulled out of. Both are throttled on their own wall-clock ticks, so the two
    /// callers share one answer rather than paying for it twice.
    /// </summary>
    private static void StepBoostback(Vehicle vehicle, Orbit orbit, IParentBody parent)
    {
        if (!BoostbackLive)
            return;

        double now = SimNow();
        // Sim time, so a warp step is the long interval it really is; clamped because the first step after the commit (and any warp jump) would otherwise make the slew limit and the dV integration meaningless in one direction or the other.
        double dt = Math.Clamp(now - _s.BoostbackLastStep, 0.0, 1.0);
        _s.BoostbackLastStep = now;

        EnsureBoostbackAero(vehicle, parent);
        UpdateImpactPrediction(vehicle, orbit, parent, force: false);
        // The impulsive correction only judges the burn - whether to light, whether to cut - so the glide does not pay for its Jacobian.
        if (_s.BoostbackPhase != BoostbackPhase.Glide)
            UpdateSteering(vehicle, orbit, parent, BoostbackSteerIntervalMs);

        double3 r = orbit.StateVectors.PositionCci;
        double altAsl = r.Length() - parent.MeanRadius;
        // Vertical speed: the radial part of the velocity, the same in the inertial and the turning frame.
        double vUp = double3.Dot(orbit.StateVectors.VelocityCci, double3.Normalize(r));

        // Neither impulsive figure is flown.
        // The plan below provides the burn direction and duration.
        // - missDv is the targeting correction that starts the burn and can end it early.
        // - missDv excludes shaping, because including it would hold the value above zero after the miss is nulled and the burn would not stop on its own.
        // - VehicleAutopilotState.SteerShape is the reference for the separate shaping command.
        // - dvMag is the full impulsive command including shaping and seeds the first shot.
        double3 dvVec = _s.HasSteer ? _s.SteerCommand : default;
        double dvMag = dvVec.Length();
        double missDv = _s.HasSteer ? _s.SteerDv.Length() : 0.0;

        if (_s.HasSteer)
            _s.BoostbackDvGo = dvMag;
        // else: HOLD the last figure rather than zeroing it.
        // A solve that fails - a prediction that stops reaching the ground inside the horizon, a staging frame with no mass - means "no news", and reporting no news as "no dV left" would put a zero on the readout mid-burn and make the burn-time estimate agree with it.

        _s.BoostbackTgo = BoostbackBurnTime(vehicle, parent, altAsl, _s.BoostbackDvGo);

        // SENSED dV through the open-loop tail, integrated from the thrust the lit engines are ACTUALLY producing at this altitude rather than from any plan.
        // A readout, not a cutoff - the plan clock is that - but it is the one measurement that says whether the engine model the plan was built on matches the engine, which is the first thing that would explain a burn ending off target.
        // Over one second it is small either way, which is the point.
        if (_s.BoostbackLocked)
        {
            double paNow = KsaEnginePerf.AmbientPressureAt(parent, altAsl);
            double thrustNow = KsaEnginePerf.ActiveThrustCapability(vehicle, paNow);
            double massNow = vehicle.TotalMass;
            if (thrustNow > 0.0 && massNow > 0.0)
                _s.BoostbackAccumDv += thrustNow / massNow * dt;
        }

        // --- the plan ---------------------------------------------------------
        //
        // Only in the two phases that fly it.
        // Solving during separation would spend a solve planning a burn from a state the settling thrust is still changing, and the entry phase has no burn to plan.
        //
        // The handover is checked BEFORE the re-solve, so nothing is spent planning a burn the plan is about to stop flying.
        if (_s.BoostbackPhase == BoostbackPhase.Rotation
            || _s.BoostbackPhase == BoostbackPhase.Boostback)
        {
            bool inBurn = _s.BoostbackPhase == BoostbackPhase.Boostback && _s.BoostbackHasPlan;
            double tgoNow = BoostbackPlanTgo(now);

            if (!_s.BoostbackTerminal && inBurn && tgoNow <= BoostbackTerminalS)
                _s.BoostbackTerminal = true;
            if (!_s.BoostbackLocked && inBurn && tgoNow <= BoostbackLockTgo)
                _s.BoostbackLocked = true;

            if (!_s.BoostbackLocked)
                UpdateBoostbackPlan(vehicle, orbit, parent, now,
                                    _s.BoostbackTerminal ? BoostbackTerminalIntervalS
                                                         : BoostbackPlanIntervalS);
        }

        double planTgo = BoostbackPlanTgo(now);
        double3 planDir = BoostbackPlanDirection(now);

        // THE PLAN OWNS THE NUMBERS, all the way to cutoff.
        // Its clock says how much burn is left, not the rocket equation over an impulsive dV - the two disagree by whatever the impulsive model gets wrong about a finite burn, which is the entire reason the shooter is here.
        if (_s.BoostbackHasPlan)
        {
            _s.BoostbackTgo = planTgo;
            _s.BoostbackDvGo = BoostbackPlanDvGo(vehicle, parent, altAsl, planTgo);
        }

        // --- transitions ------------------------------------------------------ Written as a cascade over successive steps, like the ascent's: each one only decides whether to leave the phase it is in, and the command below is built from whatever phase that leaves us in.
        switch (_s.BoostbackPhase)
        {
            case BoostbackPhase.Separation:
                // Engine off until clear of the stage it left.
                if (_s.BoostbackClearOf != null)
                {
                    if (!BoosterClear(vehicle, now))
                        break;
                    _s.BoostbackPhaseStart = now;
                }
                // A DRONE SHIP'S BOOSTER (optimal return) follows the same miss rule as any other. Its point is where the plan's coast comes down, so it usually falls within the glide's reach and flies none; but the flight is never quite the plan, and a core that separated 26 km short of its point rode the whole glide 28 km off with no burn (2026-11-17). Beyond the glide's reach it flies a small boostback on its correction reserve (AscentRecovery.CorrectionDv).
                // NO BOOSTBACK, NO SETTLE. Whether a burn is coming is decided before anything lights, on the predicted MISS alone: a booster falling within BoostbackGlideMissKm of its site goes straight to the glide with its engine off. Settling first, then skipping the burn, spent landing propellant on nothing, on a landing reserve that is tight by design (2026-11-17).
                // The decision waits, engine off, for the first steering solution, but not for ever: past BoostbackDecideTimeoutS it settles as before.
                if (double.IsNaN(_s.BoostbackSettleFrom))
                {
                    // Judged on the predicted MISS at the site: within BoostbackGlideMissKm the glide's lift makes it up, so there is no boostback at all.
                    double missKm = _s.SteerMissM / 1000.0;
                    if (_s.HasSteer && missKm <= _s.BoostbackGlideMissKm)
                    {
                        _s.BoostbackStatus = FormattableString.Invariant($"{(_s.BoostbackGlideOnly ? "DRONE SHIP: " : "")}MISS {missKm:F1} km: GLIDE CORRECTS IT. NO SETTLE, NO BURN.");
                        GuidanceLog.Debug(vehicle, FormattableString.Invariant($"clear, miss {missKm:F1} km ({missDv:F1} m/s): straight to the glide, engine off{(vUp > 0.0 ? ", judged again at the apex" : "")}."));
                        EnterBoostbackPhase(BoostbackPhase.Glide, now);
                        _s.BoostbackApexCheckPending = vUp > 0.0;
                        _s.BoostbackClimbHold = vUp > 0.0;
                        break;
                    }
                    if (!_s.HasSteer && now - _s.BoostbackPhaseStart < BoostbackDecideTimeoutS)
                        break;
                    // SMALL BOOSTBACK (#197): a miss up to BoostbackLargeMissKm - and any correction a drone ship's booster (optimal return) needs - NEVER settles and never turns lit. A settle burn or a lit flip lays down dV of its own, as big as the correction, and moves the miss under the booster as it turns. Climbing, it waits for the apex, where the apex recheck judges the miss again; falling, it turns engine-off and burns once.
                    //  There were fall-backs to a settle and a powered turn when a coast-time estimate said an engine-off turn would not leave time to burn and land (5af10c6, 3eedb84, 2026-11-18). The estimate counted a 45 s descent lead, entry guidance's old hand-over at 45 s from impact, and the conservative flip time; it rarely passed, so small boostbacks settled and turned lit anyway, and the miss moved (2026-11-20). Gone: a small correction's burn is short, and a turn that runs out of time still has the descent skip (SkipBoostbackForDescent).
                    bool smallMiss = _s.HasSteer && missKm <= _s.BoostbackLargeMissKm;
                    bool engineOffTurn = smallMiss || _s.BoostbackGlideOnly;
                    if (engineOffTurn && vUp > 0.0)
                    {
                        _s.BoostbackStatus = FormattableString.Invariant($"{(_s.BoostbackGlideOnly ? "DRONE SHIP: " : "")}MISS {missKm:F1} km: SMALL CORRECTION AT THE APEX.");
                        GuidanceLog.Debug(vehicle, FormattableString.Invariant($"clear, small correction (miss {missKm:F1} km, {missDv:F0} m/s) while climbing: no settle, no burn now, it burns once at the apex."));
                        EnterBoostbackPhase(BoostbackPhase.Glide, now);
                        _s.BoostbackApexCheckPending = true;
                        _s.BoostbackSmallDeferred = true;
                        _s.BoostbackClimbHold = true;
                        break;
                    }
                    if (engineOffTurn)
                    {
                        _s.BoostbackSmall = true;
                        GuidanceLog.Debug(vehicle, FormattableString.Invariant($"clear, {(_s.BoostbackGlideOnly ? "drone ship's " : "")}small boostback (miss {missKm:F1} km, {missDv:F0} m/s): no settle, turning engine-off."));
                        EnterBoostbackPhase(BoostbackPhase.Rotation, now);
                        break;
                    }
                    // A LARGE BOOSTBACK: settle, then a lit flip, as before.
                    _s.BoostbackSettleFrom = now;
                }
                if (now - _s.BoostbackSettleFrom >= Math.Max(_s.BoostbackSeparationS, 0.0))
                    EnterBoostbackPhase(BoostbackPhase.Rotation, now);
                break;

            case BoostbackPhase.Rotation:
            {
                bool turnTimedOut = now - _s.BoostbackPhaseStart > BoostbackTurnTimeoutS;
                bool descentDue = _s.HasImpact && _s.Impact.TimeOfFlight.V <= BoostbackDescentLead();
                if (!_s.HasSteer)
                {
                    if (descentDue || turnTimedOut)
                        SkipBoostbackForDescent(vehicle, now, "STEERING SOLUTION LOST");
                    else
                        _s.WarnBoostback("NO STEERING SOLUTION. HOLDING ATTITUDE.");
                    break;
                }
                if (_s.SteerMissM / 1000.0 <= _s.BoostbackGlideMissKm)
                {
                    // Within the glide's reach of the site (BoostbackGlideMissKm): nothing to burn, so go straight to the glide rather than lighting an engine to prove a point.
                    _s.BoostbackStatus = FormattableString.Invariant($"MISS {_s.SteerMissM / 1000.0:F1} km: GLIDE CORRECTS IT. BURN SKIPPED.");
                    EnterBoostbackPhase(BoostbackPhase.Glide, now);
                    _s.BoostbackApexCheckPending = vUp > 0.0;
                    _s.BoostbackClimbHold = vUp > 0.0;
                    break;
                }
                _s.BoostbackStatus = _s.BoostbackSmall ? "SMALL BOOSTBACK: TURNING ENGINE-OFF, THEN BURN." : "";
                bool canPowerTurn = CanPowerBoostbackTurn(vehicle);
                double cmdErr = planDir.Length() > 0.5 ? AngleBetween(_s.CommandDir, planDir) * 180.0 / Math.PI : double.NaN;
                double craftErr = planDir.Length() > 0.5
                    ? AngleBetween(KsaFrameBridge.ThrustAxisCci(vehicle), planDir) * 180.0 / Math.PI
                    : double.NaN;

                // A turn that takes long says why, every few seconds: the burn waits on a plan and on both the command and the craft lining up with it.
                if (now - _s.BoostbackPhaseStart > BoostbackWaitLogS && now - _s.BoostbackWaitLogAt >= BoostbackWaitLogS)
                {
                    _s.BoostbackWaitLogAt = now;
                    GuidanceLog.Debug(vehicle, FormattableString.Invariant(
                        $"turning for {now - _s.BoostbackPhaseStart:F0} s: plan {(_s.BoostbackHasPlan ? "ready" : "none (" + (_s.BoostbackPlanError.Length > 0 ? _s.BoostbackPlanError : "solving") + ")")}, command {cmdErr:F1} deg and craft {craftErr:F1} deg off (lights within {BoostbackAlignDeg:F0}), {(_s.BoostbackEngineOn ? "engine lit" : "engine off")}, miss {_s.SteerMissM / 1000.0:F1} km."));
                }

                if (!_s.BoostbackHasPlan)
                {
                    if (descentDue || turnTimedOut)
                        SkipBoostbackForDescent(vehicle, now, "NO BURN PLAN");
                    else
                        _s.DiagBoostback(_s.BoostbackPlanError.Length > 0
                            ? "No burn plan: " + _s.BoostbackPlanError
                            : "Solving the burn plan...");
                    break;
                }

                // BOTH the command and the vehicle.
                // The command reaching the target only says the slew has finished issuing; the flight computer is still some way behind it, and lighting the engine there points the thrust at the last of the turn instead of at the target.
                if (cmdErr <= BoostbackAlignDeg && craftErr <= BoostbackAlignDeg)
                {
                    _s.BoostbackPlanTime = now;
                    EnterBoostbackPhase(BoostbackPhase.Boostback, now);

                    // A FRESH PLAN AT THE INSTANT THE ENGINE LIGHTS, off the interval.
                    // The plan in hand is up to two seconds old and its duration is measured from when it was solved, so flying it from here would cut the burn short by however long it has been sitting.
                    // Ignition is precisely the moment worth paying an off-cadence solve for.
                    UpdateBoostbackPlan(vehicle, orbit, parent, now, intervalS: 0.0);
                    planTgo = BoostbackPlanTgo(now);
                    planDir = BoostbackPlanDirection(now);

                    // The backstop, sized off the burn the PLAN says we are about to fly - which is the burn we are about to fly.
                    _s.BoostbackBurnLimit = now + (double.IsFinite(planTgo)
                        ? Math.Max(planTgo * BoostbackBurnLimitFactor, 30.0)
                        : 120.0);
                    break;
                }

                // A small boostback stays engine-off through its turn: no switch to a lit turn on the gimbals (see the Separation phase).
                if (descentDue || turnTimedOut)
                    SkipBoostbackForDescent(vehicle, now, "TURN NOT COMPLETE");
                break;
            }

            case BoostbackPhase.Boostback:
            {
                // The plan runs out.
                // This is the cutoff, and it is a CLOCK rather than a threshold on a shrinking vector: the shot answered "burn for this long" and the burn is over when it has.
                bool done = _s.BoostbackHasPlan && planTgo <= 0.0;
                bool overrun = now >= _s.BoostbackBurnLimit;

                // Propellant, but not for the first second.
                // The engine has only just been commanded on at this point and the master switch does not reach it until ApplyAutopilot runs at the foot of this same step, so the very frames where the burn begins are also the frames most likely to report nothing lit and nothing fed - and cutting on that would end the burn before it started.
                bool dry = now - _s.BoostbackPhaseStart > 1.0
                        && !vehicle.IsAnyEnginePropellantAvailable();

                // The closed-loop cutoff: the ballistic impact is already ON the site, so continuing would take it back off.
                // Targeting only, not the commanded total - shaping would hold this number up after the miss was nulled and the burn would never end on its own.
                // Disabled once locked, where the whole point is that nothing new is listened to.
                // ONCE BURNING, AIM TO HIT: the burn runs until the correction is nulled to BoostbackCutoffDvMs, not merely until the miss is within the glide's reach. The glide-only distance (BoostbackGlideMissKm) only decides whether to burn at all.
                bool nulled = !_s.BoostbackLocked && _s.HasSteer
                           && missDv < BoostbackCutoffDvMs;

                if (done || nulled || dry || overrun)
                {
                    if (dry || overrun)
                        _s.WarnBoostback(dry ? "CUTOFF: PROPELLANT EXHAUSTED" : "CUTOFF: BURN TIME LIMIT");
                    else
                        _s.BoostbackStatus = FormattableString.Invariant($"CUTOFF: MISS {_s.SteerMissM / 1000.0:F1} km");
                    EnterBoostbackPhase(BoostbackPhase.Glide, now);
                    // Judged again at the apex too, whatever ended the burn: a 0.24 s burn at 38 km cut off 0.3 km from the site, and turning round in the air moved the impact 10 km short (2026-11-17). A booster that ran dry has nothing to burn or land with either way.
                    _s.BoostbackApexCheckPending = vUp > 0.0;
                }
                break;
            }

            case BoostbackPhase.Glide:
            {
                // THE APEX RECHECK. A booster that went to the glide while still climbing, with or without a burn, is judged again once it starts to fall: separated in the air, it drifts while it turns round, and a miss inside BoostbackGlideMissKm at separation grew past it by the top of the arc (2026-11-17). The miss is predicted afresh and the separation's rules applied again: still within BoostbackGlideMissKm, glide on; up to BoostbackLargeMissKm, a small boostback (engine-off turn, then burn); beyond, a large one (settle, lit flip). Once only: a booster sent back to burn here is falling when that burn ends, so it is not judged again.
                if (!_s.BoostbackApexCheckPending || vUp >= 0.0)
                    break;
                _s.BoostbackApexCheckPending = false;
                UpdateSteering(vehicle, orbit, parent, intervalMs: 0);
                if (!_s.HasSteer)
                {
                    GuidanceLog.Debug(vehicle, "apex: no steering solution to judge the miss, gliding on.");
                    break;
                }
                double apexKm = _s.SteerMissM / 1000.0;
                double apexDv = _s.SteerDv.Length();
                if (apexKm <= _s.BoostbackGlideMissKm)
                {
                    GuidanceLog.Debug(vehicle, FormattableString.Invariant($"apex: miss {apexKm:F1} km ({apexDv:F1} m/s), within the glide's reach{(_s.BoostbackSmallDeferred ? ", so the deferred correction needs no burn" : "")}, gliding on."));
                    break;
                }
                // Past the glide's reach: start the boostback again from the top, as a manual BOOSTBACK would, and let the Separation phase choose small or large on the miss it predicts now. It needs no clearance: the stage it left is long gone.
                GuidanceLog.Info(vehicle, FormattableString.Invariant($"apex: miss {apexKm:F1} km ({apexDv:F0} m/s){(_s.BoostbackSmallDeferred ? ", the small correction deferred from separation" : ", grew on the way up")}: boostback now."));
                StartBoostbackRun(vehicle);
                _s.BoostbackClearOf = null;
                _s.BoostbackStatus = FormattableString.Invariant($"APEX: MISS {apexKm:F1} km. BOOSTBACK AGAIN.");
                return;
            }
        }

        // --- where to point, and how fast that point is moving ----------------
        //
        // Both, every step.
        // The flight computer tracks a target's RATE as well as its angle (see KsaAttitudeRate), and handing it only the angle declares a moving target stationary - the difference between tracking and chasing, and the whole reason the rotation and the entry slew read as manoeuvres rather than as a series of settling steps.
        double3 want;
        switch (_s.BoostbackPhase)
        {
            case BoostbackPhase.Separation:
                want = _s.BoostbackHoldDir;
                break;

            case BoostbackPhase.Rotation:
                // Where the optimised burn STARTS - the plan is re-solved through the turn, so this tracks a burn that begins whenever the turn finishes.
                // Not where the impulsive correction points, which on the reference arc is most of sixty degrees away and would leave the vehicle having to turn again as soon as the engine lit.
                want = planDir.Length() > 0.5 ? planDir : _s.BoostbackHoldDir;
                break;

            case BoostbackPhase.Boostback:
                // ONE SOURCE, throughout: the plan's steering law evaluated at the time elapsed since it was solved.
                // What changes across the burn is how often the plan behind it is re-solved - every 2 s, then every 0.2 s inside T-5, then not at all inside T-1 - and not what is being flown.
                // The law goes on turning even in the last second, which is the whole reason nothing is latched.
                want = planDir.Length() > 0.5 ? planDir : _s.CommandDir;
                break;

            case BoostbackPhase.Glide:
                // NOSE FIRST TO THE APEX (BoostbackClimbHold): along the airflow, engine off, until the booster starts to fall; then the glide, from a fresh start, turned to where the air is thin.
                if (_s.BoostbackClimbHold)
                {
                    if (vUp > 0.0)
                    {
                        double3 vAir = orbit.StateVectors.VelocityCci - double3.Cross(new double3(0, 0, parent.GetAngularVelocity()), r);
                        want = vAir.Length() > 1.0 ? double3.Normalize(vAir) : _s.CommandDir;
                        break;
                    }
                    _s.BoostbackClimbHold = false;
                    ResetGlide();
                    GuidanceLog.Debug(vehicle, FormattableString.Invariant($"apex at {altAsl / 1000.0:F1} km: turning from nose first to the glide."));
                }
                want = GlideDirection(vehicle, orbit, parent, now, dt);
                // THE ENTRY BURN (BoostbackEntryBurn.cs): over its limits, the booster turns to the burn and lights before the air builds, and the landing waits for it.
                if (StepEntryBurn(vehicle, orbit, parent, now, vUp, out double3 entryDir))
                {
                    want = entryDir;
                    break;
                }
                // Close enough to impact for the air to be worth planning in: the 3-DOF glide-and-burn landing takes the craft from here (Modes/ThreeDof.cs). It flies the PID glide itself until its first plan, from the same glide state, so the hand-over does not move the command.
                // ON DYNAMIC PRESSURE, falling past the apex. Entry guidance engages on standby at ThreeDofStandbyQkPa: it solves and re-solves its plan while the craft goes on holding the planned glide, and takes the glide at ThreeDofEngageQkPa with a plan already in hand (ThreeDofStandby). The boostback's glide only holds its planned angle above that. Its time to impact, ThreeDofEngageTgoS, is kept as a backstop for an atmosphere too thin to reach the pressure.
                double standbyQ = Math.Min(_s.ThreeDofStandbyQkPa > 0.0 ? _s.ThreeDofStandbyQkPa : _s.ThreeDofEngageQkPa, _s.ThreeDofEngageQkPa) * 1000.0;
                bool airMatters = _s.ThreeDofEngageQkPa > 0.0 && _s.GlideQ >= standbyQ && vUp < 0.0;
                bool lastChance = double.IsFinite(_s.GlideTgo) && _s.GlideTgo <= _s.ThreeDofEngageTgoS;
                if (_s.ThreeDofFromGlide && (airMatters || lastChance))
                {
                    // A chosen landing engine set is switched on first, in this unpowered glide (EngageEntryForPhase).
                    if (EngageEntryForPhase(vehicle, now, fromGlide: true))
                    {
                        _s.ThreeDofStandby = !lastChance && _s.GlideQ < _s.ThreeDofEngageQkPa * 1000.0;
                        if (_s.ThreeDofStandby)
                            GuidanceLog.Info(vehicle, FormattableString.Invariant($"Entry guidance on standby at {_s.GlideQ / 1000.0:F2} kPa: planning, holding the planned glide until {_s.ThreeDofEngageQkPa:0.##} kPa."));
                        return;
                    }
                    if (_s.LandingGroupRefusal.Length > 0)
                    {
                        string reason = _s.LandingGroupRefusal;
                        _s.ReleaseWithoutEngineCut = true;
                        HandBackVehicle(vehicle);
                        _s.WarnBoostback(reason + " TAKE CONTROL.");
                        return;
                    }
                }
                break;

            default:
                want = _s.CommandDir;
                break;
        }

        if (want.Length() < 0.5)
        {
            // Nothing usable to point at: hold, rather than commanding a zero vector that CommandAttitude would normalise into whatever the last frame's rounding produced.
            _s.CommandRate = default;
            ApplyBoostbackActuation(vehicle, now);
            return;
        }
        want = double3.Normalize(want);

        double3 wantRate = BoostbackTargetRate(want, dt);

        // The command SLEWS toward the target rather than jumping to it, and the slew is the manoeuvre in the rotation and entry phases rather than a guard on one: BoostbackSlewDegS is the rate the booster actually turns at.
        // When the slew binds, the published rate is the SLEW's, not the target's - a feedforward the command is not following would have the FC drive toward one rate while the target it can see moved at another.
        double maxRad = _s.BoostbackSlewDegS * Math.PI / 180.0 * dt;
        // THE FLIP, ONCE IT IS GOING THE RIGHT WAY, AS FAST AS THE BOOSTER CAN TURN. The slew sets the direction of a turn that can start near a half turn away, where the shortest way round is no answer at all; once the booster itself is within BoostbackFlipFreeDeg of the burn direction, the shortest way is the way it is already turning, and the command goes straight there. The flight computer then turns it at whatever the gimbals give it, rather than at BoostbackSlewDegS. Every second of the flip is kilometres further from the site.
        if (_s.BoostbackPhase == BoostbackPhase.Rotation
            && AngleBetween(KsaFrameBridge.ThrustAxisCci(vehicle), want) <= BoostbackFlipFreeDeg * Math.PI / 180.0)
            maxRad = double.PositiveInfinity;
        double3 slewed = SlewToward(_s.CommandDir, want, maxRad, out bool clamped);
        if (clamped && dt > 1e-9)
        {
            double3 axis = double3.Cross(_s.CommandDir, slewed);
            wantRate = axis.Length() > 1e-12
                ? double3.Normalize(axis) * (maxRad / dt)
                : default;
        }

        _s.CommandDir = slewed;
        _s.CommandRate = wantRate;
        _s.HasCommand = _s.CommandDir.Length() > 0.5;

        ApplyBoostbackActuation(vehicle, now);
    }

    private static void SkipBoostbackForDescent(Vehicle vehicle, double now, string reason)
    {
        EnterBoostbackPhase(BoostbackPhase.Glide, now);
        _s.BoostbackApexCheckPending = false;
        _s.BoostbackClimbHold = false;
        string status = $"BOOSTBACK SKIPPED: {reason}. STARTING DESCENT.";
        _s.WarnBoostback(status);
        GuidanceLog.Info(vehicle, status);
    }

    private static double BoostbackDescentLead() => _s.ThreeDofFromGlide ? _s.ThreeDofEngageTgoS : 0.0;

    private static bool CanPowerBoostbackTurn(Vehicle vehicle)
        => double.IsFinite(_s.BoostbackTgo) && _s.BoostbackTgo > 0.0
            && HasBoostbackTurnAuthority(vehicle.FlightComputer.TvcTorqueAuthorityMax);

    // KSA reports angular acceleration in the control frame. Both lateral axes must be available because the target changes through the turn.
    internal static bool HasBoostbackTurnAuthority(float3 authority)
        => float.IsFinite(authority.Y) && authority.Y > 0f
            && float.IsFinite(authority.Z) && authority.Z > 0f;


    // ------------------------------------------------------------------ the plan

    /// <summary>
    /// Re-solve the burn plan, throttled to <see cref="BoostbackPlanIntervalS"/>.
    ///
    /// RECEDING HORIZON. Every solve plans a burn that starts NOW, from the live state,
    /// and the vehicle flies the head of the freshest one. So the plan is never flown
    /// to completion while the loop is closed - it is replaced two seconds in, by a
    /// shorter plan built on where the burn has actually got to. That is what absorbs
    /// everything the shot does not model: thrust that differs from the engine table,
    /// the attitude lagging the command, drag that is not quite the surrogate's.
    ///
    /// WARM WHENEVER POSSIBLE. Two seconds on, the answer has barely moved, so the
    /// previous plan seeds the search and the pattern step starts at two degrees rather
    /// than eight. That, plus BurnNodes and the coarse coast, is most of the
    /// difference between the first version of this at ~100 ms and the 2.3 ms one that
    /// ships, and it is why the cold solve at ignition is allowed to be the slow one.
    /// </summary>
    private static void UpdateBoostbackPlan(Vehicle vehicle, Orbit orbit,
                                            IParentBody parent, double now, double intervalS)
    {
        if (now - _s.BoostbackPlanAttemptTime < intervalS)
            return;
        _s.BoostbackPlanAttemptTime = now;

        KsaAeroSweep.Result aero = _s.Aero;
        double mass = vehicle.TotalMass;
        if (aero?.Table == null || !(mass > 0.0))
        {
            _s.BoostbackPlanError = "NO AERO SURROGATE";
            return;
        }

        double altAsl = orbit.StateVectors.PositionCci.Length() - parent.MeanRadius;
        double pa = KsaEnginePerf.AmbientPressureAt(parent, altAsl);
        (double thrust, double massFlow) = KsaEnginePerf.AtPressure(vehicle, pa);
        if (!(thrust > 0.0) || !(massFlow > 0.0))
        {
            _s.BoostbackPlanError = "NO ENGINE MODEL";
            return;
        }
        double thrustVac = thrust;
        double thrustPressureSlope = 0.0;
        if (aero.Atmosphere != null && aero.Atmosphere.SeaLevelPressure > 0.0)
        {
            double pSl = aero.Atmosphere.SeaLevelPressure;
            (double tVac, _) = KsaEnginePerf.AtPressure(vehicle, 0.0);
            (double tSl, _) = KsaEnginePerf.AtPressure(vehicle, pSl);
            if (tVac > 0.0 && tSl >= 0.0 && tVac >= tSl)
            {
                thrustVac = tVac;
                thrustPressureSlope = (tVac - tSl) / pSl;
            }
        }

        var sys = new PoweredBurnSystem
        {
            Mu = parent.Mu,
            OmegaZ = parent.GetAngularVelocity(),
            MeanRadius = parent.MeanRadius,
            ReferenceArea = aero.ReferenceArea,
            Thrust = thrustVac,
            ThrustPressureSlope = thrustPressureSlope,
            MassFlow = massFlow,
            Table = aero.Table,
            Atmosphere = aero.Atmosphere,
            GlideAlpha = GlideNominalAlpha(aero),
            LiftTable = aero.Lift,
        };
        if (HeldRollAero(vehicle, parent, aero, out BodyAeroTable heldTable, out double3 heldRef))
        {
            sys.BodyAero = heldTable;
            sys.RollRefX = heldRef.X;
            sys.RollRefY = heldRef.Y;
            sys.RollRefZ = heldRef.Z;
        }

        double3 r0 = orbit.StateVectors.PositionCci;
        double3 v0 = orbit.StateVectors.VelocityCci;
        Span<double> x0 = stackalloc double[6] { r0.X, r0.Y, r0.Z, v0.X, v0.Y, v0.Z };

        // The site in the frame the shot reports its impact in - the co-rotating one, which is the current body-fixed frame turned back into CCI axes.
        // Exactly the conversion UpdateSteering makes, for the same reason: the site is body-fixed, and getting this backwards aims the whole burn off by the body's rotation.
        // THE SITE'S SURFACE, ON BOTH SIDES OF THE MISS.
        //
        // The prediction that DRAWS the impact marker terminates on the terrain under the impact point, which is right for drawing: that is where the vehicle would actually touch.
        // It is wrong for TARGETING, twice over.
        // It puts the hit and the target on two different spheres, so the miss carries a radial component that is a difference of terrain heights rather than a distance to fly; and that height MOVES as the impact point walks across the terrain, so the surface the solution is converging onto wanders under it - a low-passed wander, at that, which is worse than a noisy one because it lags.
        //
        // Aiming both at the site's own radius makes the miss purely tangential and makes it mean what it says: how far along the ground the impact is from the pad.
        // The site's terrain is cached per lat/lon, so it is also a constant, and the burn converges onto a surface that is standing still.
        //
        // It matters more than it looks.
        // At a steep impact the downrange error from a wrong landing radius is dh/tan(gamma) - a couple of hundred metres of terrain is over a hundred metres of miss, which is the same size as the miss itself.
        double siteRadius = parent.MeanRadius + SiteTerrainHeight(parent);

        // A catch is aimed out on its open side (ReturnAimCcf).
        double3 siteCcf = ReturnAimCcf(parent, siteRadius);
        double3 siteF = siteCcf.Transform(parent.GetCcf2Cci());
        Span<double> target = stackalloc double[3] { siteF.X, siteF.Y, siteF.Z };

        var opt = ImpactOptions.Default(parent.MeanRadius);
        opt.MaxTime = ImpactHorizonMinutes * 60.0;
        opt.PathStride = 0;
        opt.StepAir = BoostbackPlanCoastStepAir;
        opt.StepVacuum = BoostbackPlanCoastStepVac;
        opt.TargetRadius = siteRadius;

        // The burn cannot outlast the tanks.
        // Given to the solve as a BOUND rather than checked afterwards, so a site the vehicle cannot reach comes back as "not enough propellant" instead of as a converged plan that runs dry mid-flight.
        double usable = vehicle.PropellantMass;
        double maxBurn = usable > 0.0 ? usable / massFlow : double.PositiveInfinity;

        _s.BoostbackPlanScratch ??= new Dual[BoostbackShooter.ScratchLength];

        // Warm from the last plan; cold, guess a burn as long as the impulsive correction says it needs, which is the only estimate available before any shot has been flown.
        bool warm = _s.BoostbackHasPlan;
        var guess = warm
            ? _s.BoostbackPlan
            : new BurnParameters
            {
                PitchDeg = Math.Max(_s.BoostbackPitchDeg, 10.0),
                Duration = double.IsFinite(_s.BoostbackTgo)
                    ? Math.Clamp(_s.BoostbackTgo, 5.0, 300.0) : 30.0,
            };
        if (warm)
        {
            // Advance the seed by the time already flown on this burn plan.
            double elapsed = BoostbackPlanElapsed(now);
            guess.Duration = Math.Max(guess.Duration - elapsed, 0.1);
            guess.PitchDeg += guess.PitchRateDegS * elapsed;
            guess.YawDeg += guess.YawRateDegS * elapsed;
        }

        long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
        BoostbackShooter.SolveResult sol = BoostbackShooter.Solve(
            in sys, x0, mass, target, in guess, in opt, _s.BoostbackPlanScratch,
            // The user knob, entering as a hard BOUND on the optimisation rather than as the null-space nudge ShapeFlightPathAngle buys it with.
            // Same knob, but here it constrains the burn that is actually flown - and if the unconstrained optimum already clears it, which it usually does (the measured optimum is +25 deg), it never binds and costs nothing.
            minPitchDeg: _s.BoostbackPitchDeg,
            maxDuration: maxBurn,
            // Rates left at zero.
            // A warm re-solve every two seconds re-datums the whole law against the live state, which is the same correction a turn rate would make and a more honest one; searching them as well would triple the shots per solve to refine something about to be thrown away.
            searchRates: false,
            maxSweeps: warm ? 4 : 10,
            initialPitchStepDeg: warm ? 2.0 : 8.0,
            // The previous frame's orbit normal, so the new frame cannot flip its zero out from under the angles we just seeded.
            // A boostback exists to reverse the horizontal velocity, and r x v reverses with it - see Frame.FromState.
            hintX: warm ? _s.BoostbackPlanFrame.Sx : 0.0,
            hintY: warm ? _s.BoostbackPlanFrame.Sy : 0.0,
            hintZ: warm ? _s.BoostbackPlanFrame.Sz : 0.0);
        _s.BoostbackPlanSolveMs =
            (System.Diagnostics.Stopwatch.GetTimestamp() - t0) * 1000.0
            / System.Diagnostics.Stopwatch.Frequency;

        if (!sol.Converged)
        {
            // The PREVIOUS plan is kept and goes on being flown.
            // A burn already under way is better served by a two-second-old plan than by none, the usual failure is the coast momentarily not reaching the ground, and the next attempt is two seconds off.
            // What must not happen is silence, so the reason goes on the page either way.
            _s.BoostbackPlanError = sol.Shot.OutOfPropellant ? "NOT ENOUGH PROPELLANT"
                : sol.Shot.FlewIntoGround ? "BURN HITS GROUND"
                : sol.Shot.Infeasible ? "NO BURN REACHES SITE"
                : "NO SOLUTION";
            return;
        }

        _s.BoostbackPlanError = "";
        _s.BoostbackPlan = sol.Parameters;
        _s.BoostbackPlanTime = now;
        _s.BoostbackPlanFrame = BoostbackShooter.Frame.FromState(x0,
            warm ? _s.BoostbackPlanFrame.Sx : 0.0,
            warm ? _s.BoostbackPlanFrame.Sy : 0.0,
            warm ? _s.BoostbackPlanFrame.Sz : 0.0);
        _s.BoostbackPlanMissM = sol.MissM;
        _s.BoostbackPlanPropellantKg = sol.PropellantKg;
        _s.BoostbackHasPlan = true;
    }

    /// <summary>
    /// The first direction while turning, then the steering law evaluated at the
    /// elapsed burn time. Zero when there is no plan.
    /// </summary>
    private static double3 BoostbackPlanDirection(double now)
    {
        if (!_s.BoostbackHasPlan)
            return default;
        BoostbackShooter.SteeringAt(in _s.BoostbackPlanFrame, in _s.BoostbackPlan,
                                    BoostbackPlanElapsed(now),
                                    out double dx, out double dy, out double dz);
        return new double3(dx, dy, dz);
    }

    /// <summary>Seconds of burn the plan has left; NaN when there is no plan.</summary>
    private static double BoostbackPlanTgo(double now)
        => _s.BoostbackHasPlan
            ? Math.Max(_s.BoostbackPlan.Duration - BoostbackPlanElapsed(now), 0.0)
            : double.NaN;

    private static double BoostbackPlanElapsed(double now)
        => _s.BoostbackPhase == BoostbackPhase.Boostback ? Math.Max(now - _s.BoostbackPlanTime, 0.0) : 0.0;

    /// <summary>
    /// The dV the plan has left to impart, m/s - the rocket equation over its remaining
    /// burn time, at the current ambient thrust.
    ///
    /// Derived from the plan rather than from the impulsive correction, because with
    /// the shot flying the burn it is the plan duration that decides when the engine
    /// stops. A readout, not a cutoff: nothing is tested against it.
    /// </summary>
    private static double BoostbackPlanDvGo(Vehicle vehicle, IParentBody parent,
                                            double altAsl, double tgo)
    {
        if (!(tgo > 0.0))
            return 0.0;

        double pa = KsaEnginePerf.AmbientPressureAt(parent, altAsl);
        (double thrust, double massFlow) = KsaEnginePerf.AtPressure(vehicle, pa);
        double mass = vehicle.TotalMass;
        if (!(thrust > 0.0) || !(massFlow > 0.0) || !(mass > 0.0))
            return double.NaN;

        double burned = Math.Min(massFlow * tgo, mass * 0.99);
        return thrust / massFlow * Math.Log(mass / (mass - burned));
    }

    /// <summary>
    /// What the engine should be doing in the current phase. Recorded on the state and
    /// applied in ApplyAutopilot, which is where writes to _manualControlInputs reach
    /// the sim - the same split every other mode here uses.
    /// </summary>
    private static void ApplyBoostbackActuation(Vehicle vehicle, double now)
    {
        switch (_s.BoostbackPhase)
        {
            case BoostbackPhase.Separation:
                // Still alongside the stage it left, or not yet decided whether a burn is coming: coasting, see TryAdoptBooster and the Separation transition.
                if (_s.BoostbackClearOf != null || double.IsNaN(_s.BoostbackSettleFrom)
                    || !CanPowerBoostbackTurn(vehicle))
                {
                    _s.BoostbackThrottle = 0.0;
                    _s.BoostbackEngineOn = false;
                    break;
                }
                _s.BoostbackThrottle = SettleThrottle(vehicle);
                _s.BoostbackEngineOn = true;
                break;

            case BoostbackPhase.Rotation:
                // A small boostback turns with the engine off (VehicleAutopilotState.BoostbackSmall, #197): its correction is too small to spend a lit flip on.
                if (_s.BoostbackSmall || !_s.HasSteer || !_s.BoostbackHasPlan || !CanPowerBoostbackTurn(vehicle))
                {
                    _s.BoostbackThrottle = 0.0;
                    _s.BoostbackEngineOn = false;
                    break;
                }
                // LIT THROUGH THE TURN, AND THAT IS THE POINT.
                // A booster's RCS is sized for attitude hold, not for throwing a half-empty first stage through 180 degrees; the gimbals are what turn it, and a gimbal produces torque in proportion to the thrust it is deflecting.
                // Shut the engine down for the flip and the only authority left is the one that cannot do it.
                //
                // At the same minimum throttle the settling burn uses, which is the trade: gimbal torque scales with it, and so does the dV the sweeping thrust axis lays down.
                // That dV is NOT a targeting error - the correction is re-derived from the live state at 10 Hz and the burn does not start until the turn is finished, so what the flip does to the trajectory is simply part of the state the first solve sees.
                // It costs propellant, not accuracy.
                _s.BoostbackThrottle = SettleThrottle(vehicle);
                _s.BoostbackEngineOn = true;
                break;

            case BoostbackPhase.Boostback:
                _s.BoostbackThrottle = 1.0;
                _s.BoostbackEngineOn = true;
                break;

            case BoostbackPhase.Glide when EntryBurnLit:
                // The entry burn, at full throttle on the engines the count leaves lit, held to the structural limit below.
                _s.BoostbackThrottle = 1.0;
                _s.BoostbackEngineOn = true;
                break;

            default:
                _s.BoostbackThrottle = 0.0;
                _s.BoostbackEngineOn = false;
                break;
        }

        // AUTO ENGINE COUNT: lit, it runs only the engines that keep it under its structural limit (BoostbackEngineCount); out of the lit phases, they are all on again.
        UpdateBoostbackEngines(vehicle, now);

        // KEEP CLEAR OF THE STAGE IT LEFT: whatever the phase wants, it lights only when, lit, it cannot reach that stage (BoosterKeepClear).
        if (!BoosterKeepClearAllows(vehicle, now, _s.BoostbackEngineOn ? _s.BoostbackThrottle : 0.0))
        {
            _s.BoostbackThrottle = 0.0;
            _s.BoostbackEngineOn = false;
        }
        _s.BoostbackEngineOnLast = _s.BoostbackEngineOn;
    }

    /// <summary>How long an unlit booster waits for the engines it sent off to go before it lights anyway, s.</summary>
    private const double BoostbackEngineOffWaitS = 1.0;

    /// <summary>
    /// THE ENGINE COUNT (BoostbackEngineCount, 2026-12-06). While a lit phase wants the engine on, shut down balanced sets of engines to keep the ones left at about 80 % at the structural
    /// limit, and never let their minimum pass it: Super Heavy's 33 Raptors at their 40 % floor were the load that destroyed it. Progressive, as the propellant burns, and never the innermost
    /// gimballed ring. In the burn, the throttle is held to the limit on the engines left, so the cap is the boostback's own and not only stock's. Out of the lit phases every engine it shut
    /// down is switched back on, so the glide and the landing see the craft as it was.
    /// </summary>
    private static void UpdateBoostbackEngines(Vehicle vehicle, double now)
    {
        if (_s.BoostbackPhase is not (BoostbackPhase.Separation or BoostbackPhase.Rotation or BoostbackPhase.Boostback) && !EntryBurnLit)
        {
            RestoreBoostbackEngines();
            return;
        }
        if (!_s.BoostbackEngineOn || vehicle.Orbit?.Parent is not { } parent)
            return;
        double altAsl = vehicle.Orbit.StateVectors.PositionCci.Length() - parent.MeanRadius;
        double pa = KsaEnginePerf.AmbientPressureAt(parent, altAsl);
        if (_s.BoostbackEngineUnits == null)
            MeasureBoostbackEngines(vehicle, pa, now);
        int[][] units = _s.BoostbackEngineUnits;
        BoostbackEngineCount.Spot[] spots = _s.BoostbackEngineSpots;
        if (units == null || spots == null || units.Length == 0)
        {
            // Nothing may go on this craft: any an earlier run left off are on again.
            if (_s.BoostbackEnginesOff.Count > 0)
                RestoreBoostbackEngines(keepCount: true);
            return;
        }
        if (now - _s.BoostbackEngineSpotsTime >= 1.0)
            RefreshBoostbackEngineThrust(pa, now);

        double limit = KsaEnginePerf.StructuralAccelerationLimit(vehicle);
        double mass = vehicle.TotalMass;
        double force = limit * mass;
        bool burn = _s.BoostbackPhase == BoostbackPhase.Boostback || EntryBurnLit;
        int dropped = BoostbackEngineCount.Dropped(spots, units, _s.BoostbackEnginesDropped, force, burn);
        (double thrust, double floor) = BoostbackEngineCount.Remaining(spots, units, dropped);
        if (dropped > _s.BoostbackEnginesDropped || !_s.BoostbackEnginesSynced)
        {
            var off = new HashSet<EngineController>();
            for (int u = 0; u < dropped; u++)
                foreach (int i in units[u])
                    off.Add(_s.BoostbackEngines[i]);
            int sent = 0;
            foreach (EngineController engine in off)
            {
                if (engine.IsActive)
                {
                    engine.SetIsActive(vehicle, false);
                    sent++;
                }
                if (!_s.BoostbackEnginesOff.Contains(engine))
                    _s.BoostbackEnginesOff.Add(engine);
            }
            // Left off by an earlier run and not in this one's set: on again.
            for (int i = _s.BoostbackEnginesOff.Count - 1; i >= 0; i--)
                if (!off.Contains(_s.BoostbackEnginesOff[i]))
                {
                    if (!_s.BoostbackEnginesOff[i].IsActive)
                        _s.BoostbackEnginesOff[i].SetIsActive(vehicle, true);
                    _s.BoostbackEnginesOff.RemoveAt(i);
                }
            _s.BoostbackEnginesVehicle = vehicle;
            if (dropped > _s.BoostbackEnginesDropped)
            {
                if (sent > 0)
                    _s.BoostbackEnginesOffSent = now;
                int left = spots.Length - off.Count;
                GuidanceLog.Info(vehicle, FormattableString.Invariant(
                    $"Boostback engines: {left} of {spots.Length} lit in {BoostbackPhaseName(_s.BoostbackPhase)} at {mass / 1000.0:F0} t ({sent} shut down now): the structural limit {limit:F1} m/s2 takes {BoostbackEngineCount.BurnThrottle(thrust, force):P0} of them, their minimum {floor / mass:F1} m/s2{(floor > force ? ", PAST THE LIMIT with every engine that may go already off" : "")}."));
            }
            _s.BoostbackEnginesDropped = dropped;
            _s.BoostbackEnginesSynced = true;
        }

        // SetIsActive reaches the sim a frame or more later, through the input events. Not yet lit, the booster waits for the engines to go rather than light on them all at the floor that breaks
        // it; lit, stock's g-load cap holds the thrust meanwhile.
        if (!_s.BoostbackEngineOnLast && now - _s.BoostbackEnginesOffSent < BoostbackEngineOffWaitS
            && _s.BoostbackEnginesOff.Exists(engine => engine.IsActive))
        {
            _s.BoostbackThrottle = 0.0;
            _s.BoostbackEngineOn = false;
            return;
        }

        if (burn)
            _s.BoostbackThrottle = Math.Min(_s.BoostbackThrottle, BoostbackEngineCount.BurnThrottle(thrust, force));
    }

    /// <summary>
    /// The engines the count judges: the active ones, and any an earlier run left off. Laid out across the thrust axis as the landing engine picker lays them out (LandingEngineLayout). An engine
    /// that shares a gimbal with another engine, or sits off the aft plane, is never shut down (a gimbal half lit is the landing group's refusal too, LandingEngineSelection.SplitsLandingGimbal).
    /// </summary>
    private static void MeasureBoostbackEngines(Vehicle vehicle, double pa, double now)
    {
        _s.BoostbackEngineUnits = [];
        _s.BoostbackEngineSpots = [];
        _s.BoostbackEngines = [];
        _s.BoostbackEngineSpotsTime = now;
        if (vehicle.Parts?.Root is not { } root)
            return;
        var candidates = new Dictionary<string, EngineController?>(StringComparer.Ordinal);
        foreach ((string key, EngineController? engine) in LandingEngineGroups.Controllers(vehicle, root))
            if (engine != null && engine.Rockets.Length > 0 && (engine.IsActive || _s.BoostbackEnginesOff.Contains(engine)))
                candidates[key] = engine;

        var shared = new HashSet<EngineController>();
        foreach (GimbalController gimbal in vehicle.Parts.Modules.Get<GimbalController>())
        {
            EngineController? first = null;
            bool many = false;
            foreach (RocketNozzle nozzle in gimbal.Data.Nozzles)
                if (nozzle.Rocket?.Controller is EngineController owner)
                {
                    first ??= owner;
                    many |= !ReferenceEquals(first, owner);
                }
            if (many)
                foreach (RocketNozzle nozzle in gimbal.Data.Nozzles)
                    if (nozzle.Rocket?.Controller is EngineController owner)
                        shared.Add(owner);
        }

        LandingEngineLayout layout = LandingEngineLayout.Build(vehicle, candidates, pa, 0.0, 0.0, double.NaN);
        _s.BoostbackEngines = layout.Dots.Select(dot => dot.Engine).ToArray();
        _s.BoostbackEngineSpots = layout.Dots.Select(dot => new BoostbackEngineCount.Spot(
            dot.X, dot.Y, dot.ThrustMaxN, dot.ThrustMinN, dot.Gimballed, dot.AftPlane && !shared.Contains(dot.Engine))).ToArray();
        _s.BoostbackEngineUnits = BoostbackEngineCount.Units(_s.BoostbackEngineSpots);
        int may = _s.BoostbackEngineUnits.Sum(unit => unit.Length);
        GuidanceLog.Debug(vehicle, FormattableString.Invariant(
            $"Boostback engines: {_s.BoostbackEngines.Length} judged, {may} may shut down in {_s.BoostbackEngineUnits.Length} balanced sets, limit {KsaEnginePerf.StructuralAccelerationLimit(vehicle):F1} m/s2."));
    }

    /// <summary>The engines' full and least thrust at this air pressure.</summary>
    private static void RefreshBoostbackEngineThrust(double pa, double now)
    {
        _s.BoostbackEngineSpotsTime = now;
        float pressure = (float)Math.Max(pa, 0.0);
        for (int i = 0; i < _s.BoostbackEngineSpots.Length; i++)
        {
            EngineController engine = _s.BoostbackEngines[i];
            RocketControllerData full = RocketControllerData.ComputeFromRockets(engine.Rockets, pressure, 1f);
            RocketControllerData least = RocketControllerData.ComputeFromRockets(engine.Rockets, pressure, 0f);
            double thrust = full.ThrustMax.Length(), floor = least.ThrustMax.Length();
            if (double.IsFinite(thrust) && double.IsFinite(floor))
                _s.BoostbackEngineSpots[i] = _s.BoostbackEngineSpots[i] with { ThrustN = thrust, FloorN = floor };
        }
    }

    /// <summary>Every engine the boostback shut down, on again; the count starts over at the next lit phase unless <paramref name="keepCount"/>.</summary>
    private static void RestoreBoostbackEngines(bool keepCount = false)
    {
        Vehicle vehicle = _s.BoostbackEnginesVehicle;
        if (_s.BoostbackEnginesOff.Count > 0 && vehicle != null && !vehicle.IsDisposed && vehicle.Parts != null)
        {
            int lit = 0;
            foreach (EngineController engine in vehicle.Parts.Modules.Get<EngineController>())
                if (_s.BoostbackEnginesOff.Contains(engine) && !engine.IsActive)
                {
                    engine.SetIsActive(vehicle, true);
                    lit++;
                }
            GuidanceLog.Info(vehicle, $"Boostback engines: the {lit} shut down for the boostback switched back on.");
        }
        _s.BoostbackEnginesOff.Clear();
        _s.BoostbackEnginesVehicle = null;
        if (!keepCount)
            ResetBoostbackEngineCount();
    }

    private static void ResetBoostbackEngineCount()
    {
        _s.BoostbackEngines = null;
        _s.BoostbackEngineSpots = null;
        _s.BoostbackEngineUnits = null;
        _s.BoostbackEnginesDropped = 0;
        _s.BoostbackEnginesSynced = false;
        _s.BoostbackEngineSpotsTime = double.NegativeInfinity;
        _s.BoostbackEnginesOffSent = double.NegativeInfinity;
    }

    /// <summary>
    /// Whether a booster handed over at separation may light at this throttle with the stage it left still near (BoosterKeepClear), measuring the opening as it goes: its speed along the line between them, and while the booster coasts, the
    /// stage's own opening acceleration. A phase passed once stays lit through it, so the engine never blinks; the next lit phase is judged again at its own throttle. Past BoosterKeepClear.ReleaseGapM, or with the stage gone, the stage is
    /// let go for good. True with no stage kept.
    /// </summary>
    private static bool BoosterKeepClearAllows(Vehicle vehicle, double now, double throttle)
    {
        Vehicle stage = _s.BoostbackKeepClearOf;
        if (stage == null)
            return true;
        if (stage.IsDisposed)
        {
            ReleaseKeepClear(vehicle, "the stage it separated from is gone");
            return true;
        }

        double3 line = stage.Orbit.StateVectors.PositionCci - vehicle.Orbit.StateVectors.PositionCci;
        double dist = line.Length();
        double gap = dist - _s.BoostbackClearFromM;
        double3 unit = dist > 1e-6 ? line / dist : default;
        double opening = double3.Dot(stage.Orbit.StateVectors.VelocityCci - vehicle.Orbit.StateVectors.VelocityCci, unit);
        double dt = now - _s.BoostbackKeepClearPrevT;
        // The stage's opening acceleration, measured only while the booster coasts (lit, the booster's own thrust is in it), low-passed over about a second.
        if (!_s.BoostbackKeepClearLitLast && double.IsFinite(_s.BoostbackKeepClearPrevV) && dt > 1e-3 && dt < 1.0)
        {
            double a = (opening - _s.BoostbackKeepClearPrevV) / dt;
            _s.BoostbackKeepClearCoastAccel = double.IsFinite(_s.BoostbackKeepClearCoastAccel)
                ? _s.BoostbackKeepClearCoastAccel + dt * (a - _s.BoostbackKeepClearCoastAccel)
                : a;
        }
        _s.BoostbackKeepClearPrevV = opening;
        _s.BoostbackKeepClearPrevT = now;

        if (gap >= BoosterKeepClear.ReleaseGapM)
        {
            ReleaseKeepClear(vehicle, FormattableString.Invariant($"{gap:F0} m clear of '{stage.Id}'"));
            return true;
        }
        if (!(throttle > 0.0))
        {
            _s.BoostbackKeepClearLitLast = false;
            return true;
        }
        if (_s.BoostbackKeepClearPassed == _s.BoostbackPhase)
        {
            _s.BoostbackKeepClearLitLast = true;
            return true;
        }

        IParentBody parent = vehicle.Orbit.Parent;
        double altAsl = vehicle.Orbit.StateVectors.PositionCci.Length() - parent.MeanRadius;
        double mass = vehicle.TotalMass;
        // The thrust stock delivers at this throttle: held to the engines' minimum, and to stock's g-load cap (itself never below the minimum). Not throttle times ActiveThrustCapability, which is already capped: at a 40 % floor that
        // read a Super Heavy's 61 m/s2 as 24.5 (2026-12-06).
        double pa = KsaEnginePerf.AmbientPressureAt(parent, altAsl);
        double litAccel = mass > 0.0
            ? KsaEnginePerf.UncappedAtThrottle(vehicle, Math.Min(throttle, KsaEnginePerf.StructuralThrottleCap(vehicle, pa)), pa).thrust / mass
            : double.NaN;
        double angle = dist > 1e-6 ? AngleBetween(KsaFrameBridge.ThrustAxisCci(vehicle), unit) : 0.0;
        double stageAccel = double.IsFinite(_s.BoostbackKeepClearCoastAccel) ? _s.BoostbackKeepClearCoastAccel : 0.0;
        double margin = Math.Max(_s.BoostbackClearanceM, 0.0);
        if (BoosterKeepClear.MayLight(gap, opening, litAccel, stageAccel, angle, margin))
        {
            GuidanceLog.Debug(vehicle, FormattableString.Invariant(
                $"keep-clear: lights in {BoostbackPhaseName(_s.BoostbackPhase)} {gap:F0} m from '{stage.Id}', opening {opening:F1} m/s (the stage {stageAccel:F1} m/s2), thrust {angle * 180.0 / Math.PI:F0} deg off it at {litAccel:F1} m/s2."));
            _s.BoostbackKeepClearPassed = _s.BoostbackPhase;
            _s.BoostbackKeepClearHeldLogged = false;
            _s.BoostbackKeepClearLitLast = true;
            return true;
        }
        if (!_s.BoostbackKeepClearHeldLogged)
        {
            _s.BoostbackKeepClearHeldLogged = true;
            double least = BoosterKeepClear.LeastGapLit(gap, opening, litAccel, stageAccel, angle, BoosterKeepClear.AssumedTurnDegS * Math.PI / 180.0);
            GuidanceLog.Debug(vehicle, FormattableString.Invariant(
                $"keep-clear: engine held off in {BoostbackPhaseName(_s.BoostbackPhase)}, {gap:F0} m from '{stage.Id}', opening {opening:F1} m/s (the stage {stageAccel:F1} m/s2), thrust {angle * 180.0 / Math.PI:F0} deg off it: lit at {litAccel:F1} m/s2 it would come within {least:F0} m (keeps {margin:F0})."));
        }
        _s.BoostbackStatus = FormattableString.Invariant($"KEEPING CLEAR OF THE STAGE: {gap:F0} M. ENGINE OFF UNTIL IT CANNOT REACH IT.");
        _s.BoostbackKeepClearLitLast = false;
        return false;
    }

    private static void ReleaseKeepClear(Vehicle vehicle, string why)
    {
        GuidanceLog.Debug(vehicle, $"keep-clear released: {why}.");
        _s.BoostbackKeepClearOf = null;
        _s.BoostbackKeepClearLitLast = false;
    }

    private static void EnterBoostbackPhase(BoostbackPhase phase, double now)
    {
        _s.BoostbackPhase = phase;
        _s.BoostbackPhaseStart = now;
        // The target changes discontinuously across a phase boundary (the dV direction to surface retrograde is most of a half turn), so the differencing filter has to be re-seeded or the first step of the new phase publishes that whole jump as a turning rate.
        _s.BoostbackPrevWantValid = false;
        _s.BoostbackWantRate = default;

        // The plan belongs to the burn.
        // Past it there is nothing to fly and nothing to warm-start from, and leaving it set would put a stale burn on the page beside a vehicle that is coasting.
        if (phase != BoostbackPhase.Rotation && phase != BoostbackPhase.Boostback)
        {
            _s.BoostbackHasPlan = false;
            _s.BoostbackTerminal = false;
            _s.BoostbackLocked = false;
            _s.BoostbackPlanTime = double.NegativeInfinity;
            _s.BoostbackPlanAttemptTime = double.NegativeInfinity;
        }

        // The glide starts from alpha 0 with nothing integrated.
        if (phase == BoostbackPhase.Glide)
            ResetGlide();

        // The engines the count shut down are on again once the lit phases are over.
        if (phase is not (BoostbackPhase.Separation or BoostbackPhase.Rotation or BoostbackPhase.Boostback))
            RestoreBoostbackEngines();
    }

    // ------------------------------------------------------------------ helpers

    /// <summary>How long a booster coasts waiting to clear the stage it left before it settles anyway, s. Long enough for any upper stage that lights at all to be well away.</summary>
    private const double BoostbackClearTimeoutS = 30.0;

    /// <summary>
    /// True once a booster handed over at separation is far enough from the stage it left to light its engine: the distance between the two has opened by BoostbackClearanceM since the split, the stage is gone, or the wait has run out. Clears <see cref="VehicleAutopilotState.BoostbackClearOf"/> when it says so.
    /// The opening is measured rather than the gap itself because the two centres of mass start a half-length or so apart, which depends on the vehicles.
    /// </summary>
    private static bool BoosterClear(Vehicle vehicle, double now)
    {
        Vehicle stage = _s.BoostbackClearOf;
        bool gone = stage == null || stage.IsDisposed;
        _s.BoostbackClearGapM = gone ? double.NaN : SeparationDistance(vehicle, stage) - _s.BoostbackClearFromM;
        double waited = now - _s.BoostbackPhaseStart;
        bool timedOut = waited >= BoostbackClearTimeoutS;
        if (!gone && !timedOut && _s.BoostbackClearGapM < _s.BoostbackClearanceM)
            return false;

        GuidanceLog.Debug(vehicle, gone
            ? $"the stage it separated from is gone after {waited:F1} s."
            : $"{_s.BoostbackClearGapM:F0} m clear of '{stage.Id}' after {waited:F1} s{(timedOut ? " (waited the limit)" : "")}.");
        _s.BoostbackClearOf = null;
        return true;
    }

    /// <summary>Token throttle for a vehicle whose minimum is not usable. See
    /// <see cref="SettleThrottle"/>.</summary>
    private const double BoostbackSettleFallback = 0.05;

    /// <summary>
    /// The throttle the settling burn commands: the lowest this vehicle will honour,
    /// from KSA's own aggregate (PartTree.EngineThrottleMin, the minimum of
    /// MinimumThrottle over every engine).
    ///
    /// DELIBERATELY NOT Ksa6DofSetup.VehicleThrottleFloor, which reports 1.0 for
    /// anything outside (0, 1] - including an engine whose MinimumThrottle is zero.
    /// That is the right conservative direction for a descent solver sizing its
    /// authority, and exactly the wrong one here, where it would read "settle the
    /// propellant at full thrust" and lay down a large unplanned dV two seconds before
    /// the correction is solved for. Erring small costs nothing in the other
    /// direction: a vehicle that genuinely cannot throttle clamps this up to its own
    /// minimum anyway.
    /// </summary>
    private static double SettleThrottle(Vehicle vehicle)
    {
        double floor = vehicle?.Parts?.EngineThrottleMin ?? 0.0;
        return floor > 0.0 && floor < 1.0 ? floor : BoostbackSettleFallback;
    }

    /// <summary>
    /// The angular velocity of the TARGET direction, rad/s in CCI, low-passed.
    ///
    /// For a unit direction u, the rotation that carries it is omega = u x u_dot, and
    /// u_dot is differenced between steps. The filter is not cosmetic: the boostback
    /// target only moves when a solve lands, so the raw difference is a spike train at
    /// the solve rate. See BoostbackRateTau.
    /// </summary>
    private static double3 BoostbackTargetRate(double3 want, double dt)
    {
        double3 raw = default;
        if (_s.BoostbackPrevWantValid && dt > 1e-6)
        {
            double3 udot = (want - _s.BoostbackPrevWant) / dt;
            raw = double3.Cross(want, udot);
        }
        _s.BoostbackPrevWant = want;
        _s.BoostbackPrevWantValid = true;

        double a = Blend(BoostbackRateTau, dt);
        _s.BoostbackWantRate += (raw - _s.BoostbackWantRate) * a;
        return _s.BoostbackWantRate;
    }

    /// <summary>
    /// Burn time for a given dV at full throttle, from the rocket equation:
    /// t = (m / mdot) * (1 - exp(-dv / ve)), with ve = thrust / mdot.
    ///
    /// AT THE CURRENT AMBIENT PRESSURE, not in vacuum. A booster's sea-level thrust is
    /// typically ~80% of its vacuum figure, so a vacuum ve and mdot overstate how fast
    /// the dV is flown off - which would trip the steering lock early and cut the burn
    /// short by the same ratio. NaN when the vehicle has nothing to burn with, which
    /// the caller treats as "no estimate" rather than as zero.
    /// </summary>
    private static double BoostbackBurnTime(Vehicle vehicle, IParentBody parent,
                                            double altAsl, double dv)
    {
        if (!(dv > 0.0))
            return 0.0;

        double pa = KsaEnginePerf.AmbientPressureAt(parent, altAsl);
        (double thrust, double massFlow) = KsaEnginePerf.AtPressure(vehicle, pa);
        double mass = vehicle.TotalMass;
        if (!(thrust > 0.0) || !(massFlow > 0.0) || !(mass > 0.0))
            return double.NaN;

        double ve = thrust / massFlow;
        return mass * (1.0 - Math.Exp(-dv / ve)) / massFlow;
    }

    /// <summary>
    /// Surface retrograde in CCI: the direction the THRUST AXIS points to fly the
    /// vehicle engine-first into the relative wind.
    ///
    /// Surface-relative, not inertial, because KSA's atmosphere co-rotates rigidly with
    /// the body - the game subtracts omega x r itself before computing drag, so an
    /// inertial retrograde is wrong by a full equatorial rotation speed near the ground
    /// and by the cosine of that higher up.
    ///
    /// The sign is the one that puts the vehicle at alpha = 0 in the surrogate's
    /// retrograde-first convention: KSA's body +x is the nose and thrust acts along it
    /// (BurnTarget.ComputeBurnBody2Cci points body x at the steering vector), so
    /// commanding -v_air puts the nose aft, the engine into the airflow, and any burn
    /// from that attitude decelerates.
    /// </summary>
    private static double3 SurfaceRetrogradeCci(Orbit orbit, IParentBody parent)
    {
        double3 r = orbit.StateVectors.PositionCci;
        double3 vAir = orbit.StateVectors.VelocityCci
                     - double3.Cross(parent.GetAngularVelocityCci(), r);
        return -vAir.NormalizeOrZero();
    }

    /// <summary>
    /// Make sure this vehicle has an aero surrogate, resampling only when its aero mesh
    /// or bounding box says the old one describes a different stack.
    ///
    /// Shared by the page (which needs it to draw) and the guidance step (which needs it
    /// to predict), so a boostback flown with the console shut is fitted to the same
    /// table a watched one is. A sweep refused while the game rebuilds the mesh keeps the
    /// old table, and the next frame asks again.
    /// </summary>
    private static void EnsureBoostbackAero(Vehicle vehicle, IParentBody parent)
        => ResampleBoostbackAero(vehicle, parent);

    internal static string BoostbackPhaseName(BoostbackPhase p) => p switch
    {
        BoostbackPhase.Idle => "IDLE",
        BoostbackPhase.Separation => "SETTLE",
        BoostbackPhase.Rotation => "SLEW",
        BoostbackPhase.Boostback => "BURN",
        BoostbackPhase.Glide => "GLIDE",
        BoostbackPhase.Done => "ENDED",
        _ => "?",
    };
}
