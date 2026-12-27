#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System.Collections.Generic;
using System.Runtime.CompilerServices;
using Brutal.Numerics;
using AdvancedFlightComputer.Guidance.Conic;
using AdvancedFlightComputer.Guidance.Gfold;
using AdvancedFlightComputer.Features.Guidance.Upfg;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;
using AdvancedFlightComputer.Features.Ui.Logic;
using KSA;

/// <summary>
/// Guidance settings and runtime state for one vehicle, independent of which craft the console shows.
/// </summary>
public sealed class VehicleAutopilotState
{
    internal readonly Dictionary<string, LandingEngineGroups> EngineGroups = new(System.StringComparer.Ordinal);
    internal ManualEngineChange ManualEngineChange;
    internal GuidanceModeId? LandingEngineCommitPending;
    internal LandingEngineActivation EngineActivation;

    /// <summary>A landing burn parks the gimbals of the engines it leaves off away from the lit ones (KsaIdleEngineParking), for looks.</summary>
    public bool ParkIdleEngines = true;
    // The plan for the engines as they were at IdleParkingKey (KsaIdleEngineParking.Signature), so it is built again only when an engine is switched.
    internal KsaIdleEngineParking.Plan IdleParkingPlan;
    internal int IdleParkingKey;
    internal bool IdleParkingBuilt;
    internal bool LandingGroupWaiting;
    internal string LandingGroupRefusal = "";
    internal bool LandingGroupReplanPending;

    internal LandingEngineGroups GetEngineGroups(string scope)
        => EngineGroups.TryGetValue(scope, out LandingEngineGroups groups) ? groups : LandingEngineGroups.Empty;

    // Engagement state.
    public Ksa6DofGuidance Guidance;
    public Ksa6DofSolveWorker Worker;
    public bool Active;
    public bool EngagePending;          // set by the draw, consumed by the step

    // MPC loop state.
    public double LastReplan;
    public bool DidSolve, SolveOk;      // did THIS cycle re-solve, and did it work
    public int RefusalRun;              // consecutive refused re-solves

    // Cold solve state.
    public bool Converging;             // cold solve in progress, not yet flyable
    public int ColdFrames;

    // Node ladder state.
    public int GateIndex = -1;          // -1 = above every gate
    public int RungFloor = int.MaxValue;
    public double RungFloorSpeed;
    public int BackedOffTo = -1;
    internal bool GateRungsClarabel = true;

    /// <summary>When a touchdown build last planned from a flip (Ksa6DofSetup.FlipStart), sim s: the angle-of-attack limit is held off for a while after (SixDof's AoaLimitDegNow).</summary>
    public double SixDofAoaFlipSeenAt = double.NegativeInfinity;

    // Actuation values used by the telemetry and bias estimator.
    public double LastThrottle;
    public double CapabilityN;
    public bool ThrustSaturated;

    /// <summary>6-DOF touchdown arming. The landing machine has its own - see
    /// <see cref="LandingTouchdownArmed"/>; they arm on different events.</summary>
    public bool TouchdownArmed;

    // Offset-free MPC residual acceleration estimate.
    public double[] PrevV;
    public double PrevT;
    public double3 Bias;

    /// <summary>
    /// Vehicle mass at the previous step, for spotting a staging event. Zero until the
    /// first step after engaging.
    ///
    /// Mass is the signal because it needs no part-tree API and cannot be fooled: over
    /// one sim step a burn removes a fraction of a percent even at full flow, while a
    /// separation removes a large slice at once. Anything past StagingMassDropFraction
    /// is a part tree change, not propellant.
    /// </summary>
    public double LastMass;

    // Shared state.
    //
    // The engage toggles are per vehicle because they gate whether that craft's commands reach its flight computer.

    /// <summary>Commands reach the flight computer.</summary>
    public bool Engage = true;

    /// <summary>Fire sequences and drive the engine master switch automatically.</summary>
    public bool AutoStage = true;

    /// <summary>Vehicle-wide acceleration limit - an airframe/payload constraint.</summary>
    public bool GLimitEnabled;
    public double GLimitG = 4.0;

    /// <summary>
    /// This craft's UPFG solver, used by ascent (mode 1) and the deorbit burn (mode 3).
    ///
    /// ONE INSTANCE PER VEHICLE IS A CORRECTNESS REQUIREMENT, not tidiness. UPFG is a
    /// recursive filter: every call refines vgo, rd, rgrav and a warm-started conic
    /// state carried from the previous call, and it measures sensed acceleration as
    /// (v - vprev) against the velocity IT saw last. Shared between craft, the first
    /// step after a focus switch subtracted one vehicle's inertial velocity from
    /// another's - kilometres per second of phantom sensed dv straight into vgo - and
    /// the steering swung until it re-converged. That was the attitude twitch on every
    /// vehicle switch. Converged latches too, so the newly focused craft inherited the
    /// other's "converged" and could promote its own ascent phase on it.
    /// </summary>
    public readonly UpfgGuidance Upfg = new UpfgGuidance();

    /// <summary>True while guidance armed the AutoStage feature for this craft itself, so the
    /// hand-back disarms only what guidance switched on.</summary>
    public bool ArmedStaging;

    /// <summary>True once this flight has looked at the AutoStage switch. From then on the switch is the player's, so guidance does not arm it again until the release.</summary>
    public bool StagingArmChecked;

    /// <summary>The count of rows the AutoStage feature activated on this craft, as last seen.</summary>
    public int SeenStagings;

    // UPFG and ascent state.
    //
    // The flight-computer path is shared by every non-6-DOF mode, but its state belongs to each vehicle.

    /// <summary>Guidance is driving the flight computer for this vehicle.</summary>
    public bool Running;

    /// <summary>
    /// The commit was pressed while <see cref="AutoLaunch"/> was set: warp to the launch
    /// window and start guidance there. Separate from AutoLaunch because that is a
    /// MODE the user selects ahead of time, while this is the commit. Arming occurs
    /// only after the LAUNCH commit, so the console cannot start warping before a launch request.
    /// </summary>
    public bool LaunchArmed;

    /// <summary>
    /// The program that flies the craft was started by a command at full control (CommsGate.MayCommand). Its chain steps then fly below full control, as a stock Auto burn does. The guidance step sets it while any program is live at full control and clears it when nothing stays live. A save load drops the guidance state, so it is not saved.
    /// </summary>
    public bool ArmedAtFull;

    public bool WasEngaged;
    public string GuidanceError = "";
    public int FailStreak;

    /// <summary>The weighted count of driver steps that threw, which each good step lowers again, see GuidanceWindow.CountFailedStep.</summary>
    public int FailedSteps;

    /// <summary>Stage model refreshes in a row that threw. The first retries on the next step, and later ones wait for the normal interval.</summary>
    public int StageModelFailures;

    /// <summary>Wall-clock tick before which housekeeping that threw is not tried again.</summary>
    public long HousekeepingRetryTick;

    /// <summary>The staged vehicle model UPFG plans against, rebuilt as the stack changes.</summary>
    public UpfgVehicle UpfgVehicle;

    /// <summary>Last commanded inertial direction, and whether there is one.</summary>
    public double3 CommandDir;
    public bool HasCommand;

    /// <summary>
    /// The TURNING RATE that command is moving at, rad/s in CCI - the "turning rate
    /// implied" by the steering law, published to the flight computer as the target's
    /// own rate (see KsaAttitudeRate). Without it the FC is told every guidance update
    /// is a stationary target and nulls the error instead of tracking the motion.
    /// </summary>
    public double3 CommandRate;

    /// <summary>
    /// Sim time of the last UPFG solve, and of the last ascent step. UPFG runs on a
    /// fixed GUIDANCE CYCLE rather than once per sim step (see
    /// GuidanceWindow.GuidanceCycle): it is a recursive once-per-cycle
    /// algorithm, and calling it every step wound its internal corrections up sixty
    /// times faster than they are damped for. NegativeInfinity means "never solved",
    /// which forces a solve on the first step after the launch commit.
    ///
    /// The step time is separate because the phase machine and the commanded attitude
    /// still update every step; it supplies the interval the command slew limit
    /// integrates over.
    /// </summary>
    public double LastSolveTime = double.NegativeInfinity;
    public double LastStepTime;

    /// <summary>
    /// The roll the vehicle had when ascent guidance engaged, as an angle about the
    /// thrust axis from the target plane's normal, and whether it has been measured
    /// yet. Held for the whole ascent so the mod commands a thrust DIRECTION and
    /// nothing else - see GuidanceWindow.AscentRollRef.
    /// </summary>
    public double RollOffset;
    public bool RollLatched;

    /// <summary>
    /// The radius the ascent engaged at, CCI m, when it engaged on the pad; NaN when it engaged already moving (see GuidanceWindow.PadHold). Until the vehicle has climbed PadClearM above it, the ascent commands straight up, and until RollStartM, no roll.
    /// </summary>
    public double LiftoffRadius = double.NaN;

    /// <summary>The pad clearance of this ascent, m: 1.25 times the vehicle's height, measured when it engaged on the pad (GuidanceWindow.PadClearanceM).</summary>
    public double PadClearM = GuidanceWindow.PadClearFallbackM;

    /// <summary>The roll start of this ascent, m: one times the vehicle's height, measured when it engaged on the pad (GuidanceWindow.RollStartM). A forced roll is flown from here (GuidanceWindow.RollHold), below the pitch-over's PadClearM.</summary>
    public double RollStartM = GuidanceWindow.RollStartFallbackM;

    /// <summary>
    /// The roll program (GuidanceWindow.WatchRollProgram): from its roll start, an ascent with a forced roll rolls, on into the pitch-over. When the roll began, sim time, NaN until it has; and whether it is over, by reaching the roll or by running out of time.
    /// </summary>
    public double RollProgramStart = double.NaN;
    public bool RollProgramDone;

    /// <summary>
    /// FORCE A SPECIFIC ROLL instead of holding the one the vehicle lifted off with.
    /// The angle is about the thrust axis, measured in the same plane-referenced frame
    /// RollOffset uses: 0 puts the vehicle's body Y along the target plane's normal
    /// (wings level with the orbital plane) and positive turns right-handed about the
    /// thrust direction.
    ///
    /// Forcing it takes MORE than writing the angle into the commanded quaternion.
    /// KSA's UpdateAttitudeTrackError branches on RollMode.IsDecoupled(), and the
    /// default IS decoupled - in that branch the roll term is never computed and the
    /// target's roll is discarded, so the vehicle would keep whatever roll it had and
    /// the box would do nothing. Ticking this therefore also puts the flight computer
    /// into a roll-tracking mode; see GuidanceWindow.CommandAttitude.
    /// </summary>
    public bool ForceRoll = true;
    public double ForceRollDeg = 180.0;

    /// <summary>
    /// Steer the ascent with AFC's own attitude controller (AttitudeController), not the stock flight computer: the engines' gimbals take the torque first (KsaGimbalControl.SetLsq), the RCS the rest - roll, and what the gimbals' travel cannot reach - against the air's moment, which the feedforward reads off the ascent's nose-first aero tables (AscentFlightAero). The roll is held where the stock flight computer would track it (FORCE ROLL, clear of the pad) and left free, its rate damped, where stock decoupled it. On by default; off points through the stock flight computer as before.
    /// </summary>
    public bool AscentOwnAttitude = true;

    /// <summary>
    /// Let the ascent's attitude controller use the craft's control surfaces too (KsaAeroTorqueControl, from their nose-first tables). OFF by default: the plan models the bare airframe, and fins turned to steer push the climb with forces it never planned for; off, they are held at rest and the gimbals and RCS steer.
    /// </summary>
    public bool AscentAeroControl = false;

    /// <summary>The ascent's attitude controller gains (AttitudeController.Settings): natural frequency, rad/s, damping, and the rate error's filter, s. Stiffer than the glide's (Autopilot.FlyOwnAttitude says why).</summary>
    public double AscentAttitudeBandwidthRadS = 2.0;
    public double AscentAttitudeDamping = 1.0;
    public double AscentRateFilterS = 0.0;

    /// <summary>The fastest the ascent's controller turns the roll onto its target, deg/s (AttitudeController.Settings.RollCaptureRateDegS): the roll program's heads-down roll, up to 180 deg, inside its 10 s. The glide's 5 deg/s took 23 s for 111 deg (harness, 2026-11-21).</summary>
    public double AscentRollRateDegS = 30.0;

    /// <summary>The ascent's roll gain, rad/s (AttitudeController.Settings.RollBandwidthRadS): softer than its pointing's, since the roll is the axis the gimbals give least of and slew to give.</summary>
    public double AscentRollBandwidthRadS = 1.0;

    /// <summary>The craft's nose-first aero sweep the ascent's controller reads its feedforward from (KsaAeroSweep.Result.NoseBodyMoment): the plan's, then one swept again whenever the craft's aero mesh changes (staging), on its own thread (AscentFlightAeroJob). Used only while its mesh hash is the craft's.</summary>
    internal KsaAeroSweep.Result AscentFlightAero { get => KsaAeroSweep.Latest(_ascentFlightAero); set => _ascentFlightAero = value; }
    private KsaAeroSweep.Result _ascentFlightAero; // Read through KsaAeroSweep.Latest: a sweep hands its coarse table over first and the fine one after (KsaAeroSweepPasses), so what was set from the coarse one reads the fine one as soon as it is fitted.
    internal KsaAeroSweep.Job AscentFlightAeroJob;
    internal double AscentFlightAeroRetryAt = double.NegativeInfinity;
    internal double AscentAttitudeLogAt = double.NegativeInfinity;

    public bool CutoffDone;
    public bool StagingActive;
    public double LastSequenceTime = double.NegativeInfinity;

    // Ascent propellant reserve for a returning booster.

    // There is no reserve to set. A booster with a landing target (its SITE in LAUNCH > BOOSTERS) arms it, and the convex plan sizes it from nothing, for the boostback to that target and the landing burn (#84) - see GuidanceWindow.RefreshReserve.

    /// <summary>The propellant the booster keeps for its return, kg: what the convex plan sized for it. Zero while armed with no usable plan yet, and when the reserve is not armed.</summary>
    public double ReserveKg;

    /// <summary>The booster's own dry mass, kg - the mass the next separation drops.
    /// Shown because it is the number the reserve is sized against and a wrong-looking
    /// reserve is nearly always a wrong-looking booster.</summary>
    public double ReserveBoosterDryKg;

    /// <summary>
    /// True when the targeted booster is the next to separate and it takes burning engines with it, so the reserve has a booster to stay in.
    ///
    /// A core under strap-ons is not next: the strap-ons are, so the reserve arms once they are gone. Side boosters are, and they leave beside a core that burns on (#176); see <see cref="ReserveFlowShare"/>.
    /// </summary>
    public bool ReserveArmed;

    /// <summary>The separating engines' share of the burning engines' propellant flow: one when the booster is all that burns, below one for side boosters beside a core, whose share of a shortened burn stays aboard (AscentRecovery.FlowShare).</summary>
    public double ReserveFlowShare = 1.0;

    /// <summary>For side boosters, the tanks in them that feed their own engines: what the reserve is counted in, since the vehicle's mass against the stage model's mixes in the core's propellant. Empty otherwise.</summary>
    public readonly System.Collections.Generic.List<Tank> ReserveTanks = new();

    /// <summary>Why the reserve is not armed, empty when it is.</summary>
    public string ReserveNote = "";

    /// <summary>The root part of each booster whose reserve has fired its staging, so each fires once (#130: a heavy's side boosters, then its core).</summary>
    public readonly HashSet<uint> ReserveStagedRoots = new();

    /// <summary>The booster the armed reserve belongs to: the targeted booster next to separate, its root part's InstanceId; 0 when there is none.</summary>
    public uint ReserveRootId;

    /// <summary>The armed reserve's booster has staged on it already.</summary>
    public bool ReserveStaged => ReserveRootId != 0 && ReserveStagedRoots.Contains(ReserveRootId);

    /// <summary>
    /// Sim time until which this vehicle is a booster waiting for boostback to engage.
    ///
    /// Set when the sweep adopts a craft that separated under an ascent reserve, cleared
    /// when boostback takes or the window runs out. It exists because the engage cannot
    /// happen on the frame the adoption does - the part tree is still settling and the
    /// aero sweep has nothing to fit - so the attempt is retried, and something has to
    /// keep the sweep interested in a vehicle that is not yet flying anything.
    /// </summary>
    public double HandoverPendingUntil = double.NegativeInfinity;

    /// <summary>Sim time of the next hand-over engage attempt after a refused one.</summary>
    public double HandoverNextAttempt = double.NegativeInfinity;

    // Returnable stage state.

    /// <summary>
    /// The separable stages with usable control, in staging order, with what it
    /// would cost each to come home from here. Rebuilt with the stage model; see
    /// Guidance/ReturnableStages.cs.
    /// </summary>
    public readonly System.Collections.Generic.List<GuidanceWindow.ReturnableStage>
        ReturnableStages = new();

    internal readonly List<(uint RootId, string Name, int Sequence, VehicleControl Reason)> ReturnControlRefusals = new();

    /// <summary>
    /// Each stage's own landing site, keyed by the detached subtree root's InstanceId
    /// and holding (lat, lon) in degrees.
    ///
    /// SEPARATE FROM THE LIST because the list is rebuilt whenever the part tree
    /// changes and a target set before launch has to survive that. The InstanceId is
    /// the identity that does: it is stable for the life of the craft, where a
    /// sequence index shifts as sequences are activated.
    /// </summary>
    public readonly System.Collections.Generic.Dictionary<uint, double2> StageTargets = new();

    /// <summary>
    /// The stages sent to a catch (RETURN TO > TOWERS), by the same root InstanceId as <see cref="StageTargets"/>, which holds the catch point's lat/lon for the
    /// reserve and the plan. Armed on the booster once it has separated (StepBoosterHandover), as SET on a TARGETS catch arms it.
    /// </summary>
    internal readonly Dictionary<uint, StageCatch> StageCatches = new();

    /// <summary>The catch an adopted booster takes before its boostback engages (StepBoosterHandover), or null.</summary>
    internal StageCatch PendingStageCatch;

    /// <summary>
    /// The stages set to OPTIMAL RETURN (a drone ship), by the same root InstanceId as <see cref="StageTargets"/>: no boostback, a landing where the booster's coast from the plan's separation comes down, and only the landing burn kept back. A stage is either here or in StageTargets, or in neither and expendable.
    /// </summary>
    public readonly HashSet<uint> StageOptimalReturn = new();

    /// <summary>
    /// Each optimal-return stage's landing point, lat/lon deg: where the plan's coast comes down. Taken from each plan adopted on the ground, and FROZEN FROM LIFT-OFF, so a ship placed there before launch is where the booster is sent (BoosterReturn, OnDecouplerActivating).
    /// </summary>
    public readonly Dictionary<uint, double2> OptimalReturnSites = new();

    /// <summary>Live stage objects by root id, so the 4 Hz rebuild reuses them and the
    /// 1 Hz costs written into them survive it.</summary>
    public readonly System.Collections.Generic.Dictionary<uint, GuidanceWindow.ReturnableStage>
        ReturnableStageCache = new();

    /// <summary>Wall-clock tick for the return-cost solve, and why the last one
    /// produced nothing.</summary>
    public long ReturnDvTick;
    public string ReturnDvNote = "";

    /// <summary>Scratch for the return-cost Jacobian, per vehicle so the solve
    /// allocates nothing - same arrangement as ImpactScratch.</summary>
    public AdvancedFlightComputer.Guidance.Numerics.Dual[] ReturnScratch;

    // The stage model cache belongs to the vehicle it describes.
    public UpfgVehicle StageModel;
    public bool StageModelDirty = true;
    public long StageModelTick;

    /// <summary>
    /// KSA's own total dV for the recompute the snapshot above was taken from - the
    /// figure behind the in-game stage menu. Kept alongside so the staging bar can show the
    /// two side by side when they disagree.
    /// </summary>
    public double StageModelKsaDv;

    /// <summary>The first stage's thrust-to-weight ratio for the TWR row, measured with the stage model while the craft sits on a launch site and no ascent runs.</summary>
    internal LaunchTwrFacts PadTwr = LaunchTwr.Unknown;

    /// <summary>Sim time and wall clock, ms, since which a running ascent has found no stage with propellant left; NaN and 0 while it has one.</summary>
    public double OutOfPropellantSince = double.NaN;
    public long OutOfPropellantSinceMs;

    /// <summary>The fingerprint of the stage list the last stage-model log line described, see <see cref="GuidanceLog.StageSignature"/>.</summary>
    public string StageModelSignature = "";

    /// <summary>Sim time of the last periodic UPFG log line.</summary>
    public double LastGuidanceLogTime = double.NegativeInfinity;

    // The mode phases the last log line reported, so a change is logged once whichever path made it.
    public GuidanceWindow.LandingPhase LoggedLandingPhase = GuidanceWindow.LandingPhase.Idle;
    public GuidanceWindow.BoostbackPhase LoggedBoostbackPhase = GuidanceWindow.BoostbackPhase.Idle;
    public bool LoggedSixDofActive;

    /// <summary>A flight-computer reset the draw asked for, applied on the sim thread.</summary>
    public bool FcResetPending;

    /// <summary>Guidance acquired control and still needs to release it.</summary>
    public bool ControlAcquired;

    /// <summary>Cleanup error shown until release succeeds.</summary>
    public string ReleaseError = "";

    // The failed release kept a waiting coast, so its retry keeps it too; a release the player or a save load asks for clears this.
    public bool ReleaseRetryKeepsCoast;

    internal readonly AttitudeOwnership AttitudeOwnership = new();

    /// <summary>
    /// Which ascent the LAUNCH page shows and its commit starts: the CAT-S / UPFG ascent, or the separate gravity-turn one. Per vehicle, like the landing solver, because it decides what this craft's launch does.
    /// </summary>
    public GuidanceWindow.AscentMethod AscentMethod = GuidanceWindow.AscentMethod.CatsUpfg;

    // Ascent state.
    public GuidanceWindow.AscentPhase Phase = GuidanceWindow.AscentPhase.Vertical;
    public double TurnStartTime;
    public double3 FrozenDir;
    /// <summary>A copy of the UPFG solution the terminal phase flies its steering law from, and the sim time of that solve. Null before the terminal phase.</summary>
    public UpfgGuidance TerminalLaw;
    public double TerminalLawTime;
    public double CutoffTime;
    public bool LanSeeded;

    /// <summary>
    /// THIS VEHICLE'S TARGET ORBIT (altitudes km, angles deg). Defaults are an ISS
    /// launch: the 51.6 deg plane, inserting at a 200 km perigee with apogee at ISS
    /// altitude for the rendezvous transfer. LAN is seeded from the vehicle's own
    /// position the first time its LAUNCH page is drawn.
    ///
    /// The seed flag was already per vehicle while these were not, so focusing a craft
    /// that had never been seeded rewrote the LAN out from under whichever vehicle was
    /// already flying to it.
    /// </summary>
    public double PeKm = 200.0;
    public double ApKm = 420.0;
    public double IncDeg = 51.6;
    public double LanDeg = 250.0;

    /// <summary>
    /// ARGUMENT OF PERIAPSIS, deg, and whether the ascent holds it. Free by default: the
    /// ascent inserts at periapsis wherever its burn ends, so the orbit's shape and plane
    /// are hit and its periapsis falls where the cutoff does. Fixed pins the ellipse in its
    /// plane and slides the insertion point along it instead - see UpfgTarget.
    ///
    /// With a target picked this is an output of the pick like the four above: fixed at the
    /// target's own argument of periapsis while <see cref="MatchTargetArgPe"/> is set.
    /// Clearing the target returns it to free.
    /// </summary>
    public bool ArgPeFixed;
    public double ArgPeDeg;

    /// <summary>Launch-to-target: the vehicle to chase, and the chase orbit's offset.</summary>
    public string TargetId = "";

    /// <summary>Whether the chase of <see cref="TargetId"/> wrote the target orbit at the last launch window step (StepLaunchWindow), so the page marks only the values the target really sets. A target that is not found or orbits another body leaves them to the player. Display state only.</summary>
    public bool ChaseDriven;

    /// <summary>Whether the last launch window step set the LAN over the pad for the gravity turn with no target (GuidanceWindow.KeepGravityTurnLanOverPad), so the PLANE row shows it as set by LAUNCH. Display state only.</summary>
    public bool LanFollowsPad;
    public double ChaseOffsetKm = 20.0;

    /// <summary>
    /// Launch-to-plane: a plane chased like a target vessel's while <see cref="TargetId"/> is empty - a launch window to arm for, and the plane inputs driven. Null for none. The launch window step sets it from the moon of <see cref="MoonTransferId"/> or from <see cref="RouteLaunch"/>.
    /// </summary>
    public AscentPlaneTarget PlaneTarget;

    /// <summary>The departure of a route from TRANSFER that the launch plane has to hold. Null for none. A picked target or moon replaces it, and a save does not keep it.</summary>
    public RouteLaunchAim RouteLaunch;

    /// <summary>THEN on the LAUNCH page: the moon the craft goes on to after a completed ascent, empty to stay in the parking orbit. The ascent itself does not read it: the chain starts once the ascent has handed the craft back (StepMoonTransfer), and it clears this when it ends or stops.</summary>
    public string MoonTransferId = "";
    /// <summary>THEN also asks for the capture burn into an orbit of the moon at the flyby periapsis.</summary>
    public bool MoonTransferCapture;
    /// <summary>The periapsis the injection and the corrections aim for, km above the moon's mean radius.</summary>
    public double MoonTransferPeKm = 100.0;

    /// <summary>Where the chain to the moon stands. Idle when no chain runs.</summary>
    public MoonChainStage MoonChain;
    /// <summary>The moon, the periapsis and the capture choice the running chain was started with, latched at the end of the ascent.</summary>
    public string MoonChainMoonId = "";
    public double MoonChainPeKm;
    public bool MoonChainCapture;
    /// <summary>Sim time from which the current stage may plan its next burn, s.</summary>
    public double MoonChainAfter = double.NaN;
    /// <summary>Remaining frame steps to wait after a burn or SOI change so vehicle workers publish the updated flight plan.</summary>
    public int MoonChainSettleSteps;
    /// <summary>The node the chain made for the current burn, with the burn target stock loaded for it and the time and delta v the node had then. A node that differs from these was changed by the player.</summary>
    public Burn MoonChainNode;
    public BurnTarget MoonChainTarget;
    public double MoonChainNodeTime = double.NaN;
    public double3 MoonChainNodeDv;
    /// <summary>Sim time since which the chain's armed burn reads Manual without being complete, s, or NaN while it reads Auto.</summary>
    public double MoonChainManualSince = double.NaN;
    /// <summary>Stock reported the chain's node complete (FlightComputer.AutoBurnCompleted), which counts even when AutoRemove took the node out of the plan in the same frame.</summary>
    public bool MoonChainCompleted;
    /// <summary>The chain asked for the warp of the current stage. It asks once, so a warp the player stops stays stopped.</summary>
    public bool MoonChainWarpAsked;
    /// <summary>The sim time the chain's own warp runs to, s, or NaN.</summary>
    public double MoonChainWarpTime = double.NaN;
    internal ProbeWarpRetry MoonChainPowerWarp;
    internal double MoonChainCoastEnd = double.NaN;
    /// <summary>Correction burns the chain has flown since the injection.</summary>
    public int MoonChainCorrections;
    /// <summary>The player picked "Stay in orbit" while the chain ran. The step stops the chain.</summary>
    public bool MoonChainStopRequested;
    public bool LaunchDescending;
    public bool AutoLaunch = true;

    /// <summary>Launch-to-target: fly the chase orbit at the target's argument of periapsis
    /// (the default) rather than leaving it free.</summary>
    public bool MatchTargetArgPe = true;

    /// <summary>
    /// With the argument of periapsis free, insert wherever UPFG prices the burn cheapest
    /// instead of always at periapsis - see UpfgInsertionSearch. On by default: it only moves
    /// the insertion when that saves dV, and it stands aside while the argument of periapsis
    /// is fixed, which decides the insertion point by itself.
    /// </summary>
    public bool OptimiseInsertion = true;

    /// <summary>
    /// With the argument of periapsis free, insert short of apoapsis instead of at periapsis:
    /// 5 degrees before it, or with Optimise insertion on wherever is cheapest from 45 to 5
    /// degrees before it (see UpfgInsertionSearch). Never at or past apoapsis, so the vehicle
    /// cuts off still climbing and coasts up to apoapsis to circularise. Off by default - for
    /// most vehicles a burn that ends high costs more than one that ends near periapsis.
    /// </summary>
    public bool InsertBeforeApoapsis;

    /// <summary>This craft's search for the cheapest free insertion. Per vehicle, like the
    /// solver it copies.</summary>
    public readonly UpfgInsertionSearch InsertionSearch = new UpfgInsertionSearch();

    /// <summary>Wall-clock tick of the last insertion search that ran, bounding how often
    /// one can under warp - see the gate in Ascent.StepGuidance.</summary>
    public long InsertionSearchTick = long.MinValue / 2;

    /// <summary>
    /// Absolute sim time of the launch window, LATCHED when the launch commit arms the launch.
    /// An absolute instant rather than a countdown because the countdown is derived
    /// from a wrapped angle: overshoot the window under time warp and it does not go
    /// negative, it jumps to a full rotation away. Comparing sim times survives a warp
    /// step of any size.
    /// </summary>
    public double LaunchTargetTime = double.NaN;

    /// <summary>
    /// Wall-clock tick of the last unarmed launch-window derivation, throttling the
    /// target search behind it. Not used once armed - the instant above is absolute by
    /// then, and re-deriving it is what would let a warp step skip the window.
    /// </summary>
    public long LaunchWindowTick;

    /// <summary>Gravity-turn shaping: when the pitchover starts and how fast it ramps. The turn starts at the pad clearance at the earliest (GuidanceWindow.PadHold), and not below TurnStartAltKm above the mean radius: 0 by default, which is no altitude gate at all, so at the pad clearance even from a pad below the datum.</summary>
    public double TurnStartAltKm = 0.0;
    public double TurnRateDegS = 1.0;

    // Convex ascent: the minimum-propellant ascent solved offline by SCvx and flown open loop to the UPFG hand-over. See Modes/ConvexAscent.cs.

    /// <summary>The last finished plan, or null. Replaced whole by a recalculation, never edited.</summary>
    public AscentPlan AscentPlan;

    /// <summary>The solve in progress, or null.</summary>
    public AscentPlanJob AscentPlanJob;

    /// <summary>A node-count rebuild of touchdown guidance running on its solve worker, or null (GuidanceWindow.NodeRebuild, #226).</summary>
    internal GuidanceWindow.NodeRebuild PendingNodeRebuild;

    /// <summary>The aero sweeps a requested convex plan waits on, running on their own threads, or null (GuidanceWindow.AscentAeroSweeps).</summary>
    internal GuidanceWindow.AscentAeroSweeps AscentAero;

    /// <summary>Set by the Calculate button; the sim step builds the problem, since only it may read the part tree.</summary>
    public bool AscentPlanRequested;

    public string AscentPlanStatus = "";

    /// <summary>The lift-off instant the requested plan is for, sim time: the launch window's, when the launch commit arms for one. NaN plans a lift-off now.</summary>
    public double AscentPlanLaunchAt = double.NaN;

    /// <summary>The launch commit flies the plan in place of the vertical rise and gravity turn. Without one that fits, it calculates one first.</summary>
    public bool FlyConvexAscent = true;

    /// <summary>The commit was pressed and the launch waits on the plan being calculated for it: it starts, or arms for the window when <see cref="ConvexLaunchAtWindow"/>, once the plan converges. See GuidanceWindow.ContinueConvexLaunch.</summary>
    public bool ConvexLaunchPending;
    public bool ConvexLaunchAtWindow;

    /// <summary>The plan came back stalled, or converged but not flyable (solved under time warp, say), and was asked for once more. A second miss fails the launch.</summary>
    public bool ConvexLaunchRetried;

    /// <summary>Why the launch commit's plan could not be calculated or did not converge, so nothing launched; empty otherwise. The console shows it and offers the backup gravity turn until the next launch commit or ABORT.</summary>
    public string ConvexLaunchFailure = "";

    /// <summary>The player answered <see cref="ConvexLaunchFailure"/> with the backup gravity turn on the LAUNCH picture, so the footer verb is LAUNCH (BACKUP). Only a choice: nothing launches until that verb is clicked. A new failure clears it.</summary>
    public bool ConvexBackupChosen;

    /// <summary>The player chose the backup gravity turn (deg/s) for this launch, so no convex plan is flown even if one fits. Cleared by the next launch commit or by ABORT.</summary>
    public bool BackupAscent;

    /// <summary>Max-q 195 kPa, just under the 200 kPa KSA itself holds a vehicle to, so the plan uses all the dynamic pressure the game allows and keeps a margin from its limit. A KSA stack lifting off at three to five g cannot hold the script's Saturn V 35 kPa at full throttle, and at 140 the planner often had to retry looser anyway. Q-alpha is the script's 3500 Pa rad. A plan is solved to 98 % of the break-up dynamic pressure at most, rounded down to 5 kPa, and a relaxed retry goes no higher.</summary>
    public double ConvexQMaxKpa = 195.0;
    public double ConvexQAlphaMax = 3500.0;
    public double FairingAltitudeKm = 30.0;
    public double FairingQKpa = 3.0;

    /// <summary>Above this altitude the open-loop profile hands over to UPFG, unless the target periapsis is low enough to bring the hand-over lower: see <see cref="HandoverAltKm"/>.</summary>
    public double ConvexHandoverAltKm = 80.0;

    /// <summary>The altitude the solved climb actually hands over to UPFG at: UPFG FROM, but never above three quarters of the target periapsis, on any body. Every readout of the hand-over shows this one.</summary>
    public double HandoverAltKm => AscentHandover.AltitudeKm(ConvexHandoverAltKm, PeKm, ApKm);

    /// <summary>The body whose defaults the settings of this craft follow, the one whose sphere of influence it was last seen in. Empty until then, which is the defaults of every body. See BodySettings.Follow.</summary>
    public string DefaultsBody = "";

    /// <summary>The plan's throttle floor, percent of full thrust. The script's 99 % keeps the plan at full throttle; lower lets it throttle a liquid stage, through max-q say. 80 % by default. A stage burning a solid motor is held at 99 % whatever this says, and no stage goes below its engines' own minimum.</summary>
    public double ConvexThrottleMinPct = 80.0;

    /// <summary>
    /// Let the convex plan choose its own launch timing. With a target it chooses when, within ConvexTimingFreedomS of the launch window: the window's fixed lead (LanLeadSeconds) is only where it starts. Without one it chooses the LAN, starting from the plane over the pad, and the LAN of the LAUNCH page is set to it.
    /// </summary>
    public bool ConvexOptimiseTiming = true;

    public bool ShowConvexPlan = true;

    /// <summary>The plan this flight is flying, latched at the launch commit so a recalculation cannot swap it mid-climb; and when the climb began, which fixes where the drawn plan sits.</summary>
    public AscentPlan FlyingPlan;
    public double FlyingPlanLaunchTime = double.NaN;

    /// <summary>The profile's previous command, which its turning rate is differenced against.</summary>
    public double3 ConvexLastWant;

    /// <summary>Where the flight is on the plan, as plan time; the planned stage it is burning, and the air speed it lit it at; the most speed it has gained in that stage; and the sim time of the last profile step. See ConvexAscentProfile.Advance.</summary>
    public double ConvexPlanTime;
    public int ConvexStage;
    public double ConvexStageSpeed;
    public double ConvexFastest;
    public double ConvexLastTime = double.NaN;
    public double ConvexSolidIgnitionTime = double.NaN;

    /// <summary>Sim time the profile handed over to UPFG, while the command is still blending from the one to the other; NaN otherwise.</summary>
    public double ConvexBlendStart = double.NaN;

    // Landing state.
    public GuidanceWindow.LandingPhase LandingPhase = GuidanceWindow.LandingPhase.Idle;

    public double BrakingAltitudeKm = 11;

    /// <summary>The gimbal alone steers a landing burn: RCS is switched off while an engine on a gimbal burns under a landing mode. See GuidanceWindow.SteerLandingBurnWithGimbal.</summary>
    public bool LandingGimbalSteers = true;

    /// <summary>Guidance switched RCS off for the landing burn and has not given it back yet.</summary>
    internal bool RcsHeldOff;

    /// <summary>The player switched RCS back on during the landing burn, so guidance leaves it alone until it lets go of the craft.</summary>
    internal bool RcsYielded;

    /// <summary>The gimbal lost its authority on pitch or yaw while guidance held RCS off, so RCS stays on until the engine is off.</summary>
    internal bool RcsGimbalLostAxis;
    public bool DeorbitArrivalAngleEnabled;
    public double DeorbitArrivalDescentDeg = 5;
    /// <summary>The deorbit ends in the entry burn, and orbital entry guidance takes the craft from there. The LAND page sets it from the body: an orbital entry where there is air, the braking burn where there is none.</summary>
    public bool DeorbitOnly;
    /// <summary>The braking burn only, from where the craft flies now, with no deorbit burn before it (LAND > ENTRY/BRAKING on a body with no air): the deorbit planner takes only a direct approach and refuses otherwise.</summary>
    public bool DeorbitBrakingOnly;
    public double DeorbitEntryPeriapsisKm = 30.0;
    internal DeorbitRequest DeorbitRequest;
    internal DeorbitPlanner DeorbitPlanner;
    internal DeorbitPlan DeorbitPlan;
    internal DirectBrakingPlan DirectBrakingPlan;
    internal int DeorbitEngineSignature;
    internal double DeorbitRequestHeightM;
    internal double DeorbitEntryMeasuredPreparation;
    internal float? DeorbitNodePlannedThrottle;
    internal int DeorbitPreviewEngineSignature;
    internal double DeorbitLastResidual = double.PositiveInfinity;
    internal long DeorbitNextValidationTick;
    internal Burn DeorbitNode;
    internal BurnTarget DeorbitTarget;
    internal double3 DeorbitNodeDeltaV;
    internal double3 DeorbitNodeDeltaVCci;
    internal double DeorbitNodeTime = double.NaN;
    internal bool DeorbitNodeClaimed;
    internal bool DeorbitAutoArmed;
    internal bool DeorbitBurnCompleted;
    internal bool DeorbitWarpRequested;
    internal double DeorbitWarpTime = double.NaN;
    internal ProbeWarpRetry DeorbitPowerWarp;
    internal float DeorbitSavedThrottle;
    internal float DeorbitPreviewThrottle;
    internal bool DeorbitThrottleHeld;
    internal string DirectBrakingRefusal = "";

    /// <summary>
    /// This vehicle's landing site. Defaults to the Apollo 11 landmark as KSA itself
    /// defines it (Content/Core/Astronomicals.xml, Landmark Id="Apollo11" on the Moon).
    /// </summary>
    public double SiteLatDeg = 0.67408;
    public double SiteLonDeg = 23.47297;

    /// <summary>The catch point the landing is aimed at (TARGETS > CATCHES), or null for a landing on the ground; see GuidanceWindow.StepCatchAim.</summary>
    internal CatchAim Catch;

    /// <summary>A waved-off catch's legs, after its aim has ended (GuidanceWindow.BeginWaveOff), or null.</summary>
    internal CatchWaveOff CatchWaveOff;

    /// <summary>A catch standby's restarts of a stalled cold solve since its last cold solve converged (GuidanceWindow.RestartCatchStandbyIfStalled; CatchApproachRules.CatchIterateSeedFromRestart).</summary>
    internal int CatchColdRestarts;

    /// <summary>A catch standby's plans' ignitions, for whether the hand-over may take its plan on its own rules (CatchIgnitionCommit; GuidanceWindow.StepBellyflopTouchdown).</summary>
    internal AdvancedFlightComputer.Features.LandingSites.CatchIgnitionCommit CatchStandbyIgnitions = new();

    /// <summary>What last held a catch's hand-over by its standby plan's rules (CatchApproachRules.CatchPlanHoldWhy), so each change is said once; None when nothing did.</summary>
    internal AdvancedFlightComputer.Features.LandingSites.CatchPlanHold CatchHandoverHeldWhy;

    /// <summary>When the catch hand-over's hold was last said, sim s (GuidanceWindow.SayCatchHandoverHeld: once a second at most).</summary>
    internal double CatchHandoverHeldSaidAt = double.NegativeInfinity;

    /// <summary>
    /// Sim time a catch was waved off for want of a touchdown plan (GuidanceWindow.StepBellyflopNoPlanBackstop), NaN for none: its divert's cold solves keep the
    /// catch's rules (GuidanceWindow.CatchColdSolveRules) for CatchWaveOffMaxS though a divert with no open side leaves neither a catch nor a wave-off record.
    /// </summary>
    internal double CatchNoPlanDivertAt = double.NaN;

    /// <summary>Sim time touchdown guidance last said a catch's cold solve runs on (GuidanceWindow.CatchColdRunsOn), for its once-a-second events line.</summary>
    internal double CatchRunOnLogTime = double.NegativeInfinity;

    /// <summary>
    /// Whether the catch standby's cold solve in <see cref="CatchColdWaitOf"/> was worth waiting for at its last iteration (CatchApproachRules.ColdSolveWorthWaiting),
    /// judged where the worker is idle (GuidanceWindow.StepSixDofStandbyCore) for the no-plan backstop, which reads it only for that same guidance.
    /// </summary>
    internal bool CatchColdWait;
    internal Ksa6DofGuidance CatchColdWaitOf;

    public double DownrangeFactor = 1.2;   // light the burn this x predicted distance out
    public double AimAltKm = 0.1;          // high-gate altitude above the site
    public double DescentRate = 20.0;      // sink rate at the gate
    public double GateUprangeKm = 0.0;     // gate offset against the approach direction
    public double BurnDownrangeKm;         // predicted braking distance
    public double BurnStartTime;           // sim time of ignition
    public bool LandingCutPending;         // one-shot engine cut when the flow ends

    // Preserve the engine command during handover, including cleanup retries. A finished release or the next claim clears the request.
    public bool ReleaseWithoutEngineCut;

    // Guidance asked for the engine to stop as part of this release, on a path that queues no one-shot cut of its own. A takeover does not undo it, because it decides the engine channel and a takeover only moves the attitude.
    public bool ShutdownRequested;

    // A stop another writer caused. It survives a failed cleanup, so the retry that finishes the release can still say why guidance let the craft go.
    public bool TakeoverStop;
    public string TakeoverReason = "";

    // Acquisition found stock's burn mode at Auto and replaced it with Manual, so the release owes the player that Auto back, on the burn target that was loaded at the time.
    public bool ForcedBurnManual;
    public BurnTarget ForcedBurnTarget;

    /// <summary>Touchdown arming for the landing state machine (6-DOF has its own).</summary>
    public bool LandingTouchdownArmed;
    public GuidanceWindow.LandingPhase TouchdownPrevPhase = GuidanceWindow.LandingPhase.Idle;

    /// <summary>Upcoming site passes (time from now, closest ground distance).</summary>
    /// <summary>
    /// Upcoming site passes: time from now, closest ground distance, and that distance
    /// SIGNED by which side of the ground track the site falls on. The sign is what
    /// lets the pass strip put a pass left or right of the site instead of piling
    /// every one of them on the same side.
    /// </summary>
    public readonly List<(double tSec, double minKm, double crossKm)> Passes = new();

    /// <summary>Ask the console to cue the LAND NOW way of the LAND page for this vehicle, because its powered descent started.</summary>
    public bool GfoldCuePending;

    /// <summary>
    /// Which solver flies the powered descent: the 6-DOF successive-convexification one
    /// by default, or G-FOLD. Per vehicle rather than a console-wide setting, because the
    /// deorbit handoff READS it to decide what to start - so it describes how this craft
    /// lands, not what the player last clicked. The player cannot turn it off: the
    /// braking-burn handoff and a failed 6-DOF engage turn it off for a craft 6-DOF
    /// cannot plan for and hand that craft to G-FOLD, and the next landing commit or
    /// 6-DOF engage turns it on again.
    /// </summary>
    public bool UseSixDofLanding = true;

    /// <summary>Ask the console to cue the HOVER way of the LAND page for this vehicle, because its terminal hover started.</summary>
    public bool TermCuePending;

    /// <summary>The console shows entry guidance (3-DOF) as the first step of this craft's landing on LAND > LAND NOW. The page sets it from the situation of the craft (LandSolvers.EntryApplies) while no landing mode flies, and the mode that flies sets it after that. The braking-burn handoff does not read it; the 3-DOF engages from a boostback glide or from the commit of that page.</summary>
    public bool UseThreeDofLanding;

    /// <summary>
    /// Terrain height of the site above the mean-radius sphere, cached against the
    /// inputs that produce it. Per vehicle because the site is.
    /// </summary>
    public double SiteTerrainCacheLat = double.NaN;
    public double SiteTerrainCacheLon = double.NaN;
    public object SiteTerrainCacheBody;
    public double SiteTerrainHeightM;

    // G-FOLD state.
    public double GfoldGlideSlopeDeg = 1.0;
    public double GfoldPointingDeg = 90.0;
    public double GfoldVMaxMs = 500.0;
    public double GfoldIntervalS = 0.25;   // re-solve cadence
    public int GfoldNodes = 50;

    /// <summary>Wall-clock budget for one native solve on the descent worker, in seconds.</summary>
    public double GfoldSolveTimeLimitS = 0.040;

    /// <summary>Wall-clock cost of the last descent solve on the worker, in milliseconds.</summary>
    public double GfoldSolveMs;

    /// <summary>Sim time before which a re-plan skips the flight-time searches, set when a plan was refused for propellant.</summary>
    public double GfoldSearchRetryTime = double.NegativeInfinity;
    public double GfoldHoverHandoffAltM = 10.0;

    // The hover refused this G-FOLD descent at the handoff height, so the plan flies on and the hover is not asked again. Reset where G-FOLD starts.
    public bool GfoldHoverRefused;

    // The hover has compared the thrust at minimum throttle with the weight, at the engage or on the first step with a lit engine.
    public bool TermMinThrustChecked;

    // The hover has cut the engine for a craft rising on its minimum thrust: held off until contact. See StepTerminalHover.
    public bool TermEngineCut;
    public double GfoldThrottleMin = 0.05;
    public double GfoldThrottleMax = 0.90;
    public double GfoldSlewReg = 0.05;

    /// <summary>
    /// Distance from this vehicle's CoM down to its landing legs - an airframe
    /// dimension, so emphatically per vehicle. Applied as an offset on the TARGET
    /// altitude (the CoM is planned to arrive this high above the pad), NOT by shifting
    /// the vehicle reference point.
    /// Measured from the colliders, legs deployed, while VehicleHeightAuto is set (see
    /// KsaVehicleHeight); the field is then a readout, and typing in it switches auto off.
    /// </summary>
    public double VehicleHeightM = 15.0;
    public bool VehicleHeightAuto = true;
    public string VehicleHeightStatus = "";

    internal bool VehicleHeightStowed;

    /// <summary>The colliders the touchdown height was measured from (KsaVehicleHeight.Footprint), as columns, for the contact height at any attitude (ContactDepth, LandingLegs.LegsHeightM); empty when the height is typed in.</summary>
    internal double[] FootX = [], FootY = [], FootHalfX = [], FootHalfY = [], FootDepthM = [];
    internal string VehicleHeightCard = "";
    internal long VehicleHeightNextMs;

    /// <summary>A landing that guidance flies deploys the landing legs once, when its time to the touchdown comes down to the deploy time of the legs plus LegsDeployBufferS (StepLandingLegs).</summary>
    public bool LegsAutoDeploy = true;
    public double LegsDeployBufferS = 1.0;

    // The landing that flies has deployed the legs, or found them down, at LegsFiredToGoS before the touchdown and LegsFiredAtM of leg height, commanding LegsCommanded of them. Cleared when no landing holds the craft any more.
    internal bool LegsFired;
    internal double LegsFiredToGoS = double.NaN;
    internal double LegsFiredAtM = double.NaN;
    internal int LegsCommanded;

    // How far above VehicleHeightM the centre of mass is when the craft first meets the ground at the site, because the ground under its footprint is not level (TouchdownContact). Zero on level ground and with a manual vehicle height.
    internal double SiteEarlyContactM;
    internal double SiteGroundCacheLat = double.NaN;
    internal double SiteGroundCacheLon = double.NaN;
    internal double SiteGroundCacheReachM;
    internal object SiteGroundCacheBody;
    internal TouchdownContact.GroundRise SiteGround;

    // The slope of the ground over the footprint at the site, and the slopes above which this craft goes over after an upright touchdown and above which it cannot stand, in degrees (SiteSlope). NaN while the craft or the site gives no answer.
    internal double SiteSlopeDeg = double.NaN;
    internal double SiteTipDeg = double.NaN;
    internal double SiteStandDeg = double.NaN;
    internal double SiteFootprintM;
    internal double SiteSlopeCacheLat = double.NaN;
    internal double SiteSlopeCacheLon = double.NaN;
    internal double SiteSlopeCacheReachM;
    internal object SiteSlopeCacheBody;

    // The search for flatter ground around the site that the LAND page started, the site and footprint it searches for, and its answer measured as the site readout measures.
    internal SiteSlope.FlatSearch FlatSearch;
    internal double FlatSearchLat = double.NaN;
    internal double FlatSearchLon = double.NaN;
    internal double FlatSearchReachM;
    internal object FlatSearchBody;
    internal double FlatSiteLat = double.NaN;
    internal double FlatSiteLon = double.NaN;
    internal double FlatSiteSlopeDeg = double.NaN;
    internal double FlatSiteDistanceM = double.NaN;
    internal double FlatSiteBearingDeg = double.NaN;

    /// <summary>
    /// Largest thrust acceleration a landing burn may PLAN, in g, or 0 for none - a soft constraint in both the 3-DOF and the 6-DOF solvers, read when they build their problem; the glide plan times the ignition under it with headroom (Guidance3Dof.Settings.AccelHeadroom). A min-fuel burn otherwise lights as late as it can, or coasts on minimum thrust once lit, and brakes at full throttle at the end: 5-6 g over two seconds on the 2026-10-08 boosters, up to 13.7 g in the last second on the 2026-10-09 7 t one, where a tenth of a second of lag is metres per second and no node count the solver keeps up with resolves the burn. The trackers may still go past it to correct; see StartThreeDofCold.
    /// </summary>
    public double LandingAccelLimitG = 3.0;

    /// <summary>
    /// Thrust the landing plans keep in hand below them, as a share of the thrust range above the engines' minimum at the site's pressure: the 3-DOF and the 6-DOF both plan from that floor (KsaEnginePerf.LandingPlanFloorThrottle), and their feedback (BurnTracker3Dof, Tracker6Dof) may use the rest, down to the real minimum. A min-fuel burn otherwise rides the minimum, and a craft that cannot throttle below its weight, slowed a little more than planned, has no thrust to take off and stops short above the pad (headless, 2026-10-08: 33 m up at a minimum TWR of 1.09). A craft whose minimum is under its weight keeps its plan's floor under the hover line too. 0 plans on the minimum itself.
    ///  A share of the thrust range, not throttle points, since 2026-11-21: under back pressure the thrust is steepest at the bottom of the range, and five points at the stock booster's 10 % floor were 67 % more thrust, a planned minimum of 1.24 of the weight against the engines' 0.85.
    /// </summary>
    public double LandingPlanFloorMargin = 0.05;

    public double GfoldHandoffTgo = 40.0;  // hand UPFG braking over this long before the gate
    public double LandingVerticalGateM = 500.0;
    internal GuidanceWindow.GfoldApproach GfoldApproach;
    internal double TerminalBurnLastTime;
    internal double TerminalBurnSeconds;
    public double GfoldThrottle;

    /// <summary>Why the last thrust command could not be met, empty when it could.</summary>
    public string GfoldThrustStatus = "";

    // A landing mode waits here while automatic staging supplies the next engine.
    public double LandingEngineWaitStart = double.NaN;
    public double LandingEngineWaitProgressTime;
    public Sequence LandingEngineWaitNextSequence;
    public double GfoldHandoffTime;
    public double GfoldLastSolveTime = double.NegativeInfinity;
    public double GfoldAltM, GfoldSpeedMs;
    public ConicStatus GfoldStatus = ConicStatus.Optimal;
    public int GfoldFailStreak;
    public bool GfoldForceSearch;

    /// <summary>The committed descent plan and the tracker flying it.</summary>
    public GfoldTrajectory GfoldPlan;
    internal GfoldSolveJob GfoldJob;
    internal double3 GfoldPlanSiteCcf;
    internal double3 GfoldJobSiteCcf;

    internal void CancelGfoldSolve()
    {
        GfoldJob?.Dispose();
        GfoldJob = null;
    }

    public double GfoldPlanStart;          // sim time of plan node 0
    public double GfoldArrivalTime;        // sim time of planned touchdown
    public double GfoldThrustMax = 1.0;    // engine vac thrust at plan time, N
    public double GfoldKp = 0.08;          // position feedback gain
    public double GfoldKd = 0.30;          // velocity feedback gain
    public double GfoldSmoothTau = 0.15;   // command low-pass time constant
    public double GfoldLastTrackTime;
    public bool GfoldTrackInit;
    public bool GfoldEngineOn;             // hysteretic engine state
    public double GfoldRelightRequestTime = double.NaN;   // sim time the plan first asked for a burn while the engine was off

    // The G-FOLD trace stores the flown path in the pad frame as horizontal range to the pad and height above touchdown in metres.
    public float2[] GfoldTrace;
    public int GfoldTraceCount;
    public double GfoldTraceLastTime = double.NegativeInfinity;

    /// <summary>
    /// The plot's latched axis extents, in metres. LATCHED rather than fitted every
    /// frame: a descent shrinks continuously, so a fitted plot zooms the whole way
    /// down and nothing on it holds still long enough to read.
    /// </summary>
    public double GfoldAxisRangeM, GfoldAxisAltM;
    public double GfoldAxisLockedAt = double.NegativeInfinity;

    /// <summary>
    /// How many times the plot's axes have been latched: 0 none, then start, half the
    /// flight remaining, a quarter remaining, and the final approach. Each stage fires
    /// once, in order.
    /// </summary>
    public int GfoldAxisStage;
    public double GfoldFlightTime0;

    // Terminal hover state.
    public double TermTouchdownRate = 0.5; // m/s, constant final descent
    public double TermConstAltM = 0.25;    // constant-rate zone height
    public double TermQuadK = 0.2;         // m^-1 s^-1: v = touch + k*(h-h0)^2
    public double TermMaxDescRate = 15.0;  // profile cap
    public double TermMaxTiltDeg = 20.0;   // thrust tilt limit off vertical
    public double TermKpV = 1.5, TermKiV = 0.0, TermKdV = 0.0;
    public double TermKpL = 0.10, TermKiL = 0.0, TermKdL = 0.0;
    public double TermNudgeStep = 0.5;     // m/s per key press / click

    /// <summary>Velocity setpoint offsets (m/s) the player nudges while hovering.</summary>
    public double TermSetE, TermSetN, TermSetUp;

    public GuidanceWindow.Pid TermPidUp, TermPidE, TermPidN;
    public double TermLastTime;
    public bool TermInit;

    // 6-DOF SCvx state.
    public int SixDofNodes = 25;
    public double SixDofTiltDeg = 120.0;
    /// <summary>The share of the RCS's torque and the control surfaces' travel touchdown's plans may use (PLAN RCS AND FLAPS; Ksa6DofSetup.TryBuild's surfaceShare).</summary>
    public double SixDofSurfaceShare = 0.75;
    public double SixDofThrottleFloor = 0.40;
    public bool SixDofFloorAuto = true;    // track the vehicle's real minimum throttle
    public double SixDofSigmaSeed = 20.0;
    // ZERO/ZERO: the plan ends with the legs on the pad and the craft at rest, so it lands the craft itself rather than stopping above the pad for something else to finish. The plan flies the CoM, which sits VehicleHeightM above the legs, and on a slope the first leg meets the ground SiteEarlyContactM before the height of the site centre.
    public double SixDofTargetComAltM => VehicleHeightM + SiteEarlyContactM;
    public double SixDofGlideSlopeDeg = 10.0;
    /// <summary>
    /// The progressive glideslope's half-angles from vertical seen from the target, deg (Scvx6DofConfig.GlideFunnelHeightsM, Ksa6DofSetup.GlideFunnelKnots): at one craft length over the target, at 300 m and at 1000 m, so the offset allowed there is the height times tan(half-angle); between them it changes linearly. The user's, 2026-11-27: 20 (0.36 m of offset per metre of height), 30 (173 m at 300 m) and 60 (1732 m at 1000 m). The near one at 0 switches the funnel off, leaving the plain GLIDE SLOPE cone.
    /// </summary>
    public double SixDofFunnelNearDeg = 20.0;
    public double SixDofFunnel300Deg = 30.0;
    public double SixDofFunnel1000Deg = 60.0;
    /// <summary>Touchdown's sideways-speed cone, 1/s (Scvx6DofConfig.SideSpeedPerM): the plan's sideways speed at most this times its height over the target, plus 0.3 m/s. 0.3: 3.3 m/s at 10 m, 0.9 m/s at 2 m, where the 2026-11-27 Starships carried 3.4-3.9 m/s. Offline, 0.2 cost the boosters that light low and sideways far more accuracy (14-28 m off against 1-13) and 0.5 barely touched the Starship's speeds. 0 for none.</summary>
    /// <summary>The last seconds priced for smoothness (Scvx6DofConfig.TerminalPhaseS): 0 off, 1 the tuned weights (two degrees of tilt or 4 deg/s held through the last second about a metre of miss), more is smoother. 0.3 by default (2026-11-27 campaign): headless the booster then landed upright in 4 of 4 (0.1-0.2 deg), where its plans otherwise leaned to the very end and the legs touched first at 3-7 deg; offline it had cost the low-authority boosters 3-29 m of miss even at 0.1, which the flights did not show.</summary>
    public double SixDofLastSecondsSmooth = 0.3;
    // The sideways-speed cone, 1/s per metre of height (0 = off). OFF BY DEFAULT since 2026-11-27 evening: at the ground it allows only its 0.3 m/s floor, so a plan with a metre still to go hovered at the contact height to creep it (a lunar lander, 17:16, landed 6 deg over leaning in that pretend hover), and the tip-over line (Scvx6DofConfig.TipLimit) now says how much sideways speed a touchdown can carry.
    public double SixDofSideSpeedPerM = 0.0;
    /// <summary>Touchdown's angle-of-attack limit, deg (Scvx6DofConfig.AoaMaxDeg, Ksa6DofSetup.AoaLimitApplies and FlipStart): soft, the thrust axis at most this off the air the craft meets, priced in full from 60 m/s; in air only, never for a belly-flopper. Built 2026-12-07 after a Super Heavy on three engines flew its hull as an airbrake at 50-60 deg, overshot the pad by 100 m and spiralled in on its throttle floor. 15 BY DEFAULT (2026-12-07 review): headless, the same Super Heavy taken over by touchdown from entry guidance at 2.6 km and 208 m/s turned its course 735 deg round the pad without the limit (tilt to 120 deg, angle of attack to 144 deg, 37 m/s sideways under 300 m, landed 1.3 m/s sideways: FAIL) and 276 deg with it (tilt at most 35 deg, 14 deg off the air over 60 m/s, 21 m/s sideways under 300 m, landed 0.1 m off at 0.14 m/s sideways: PASS); from 2.4 km at 227 m/s both flew straight in. That is the flight's spiral: fast, on the hull. What it does not cure is a craft engaged slow and high on a floor it cannot hover on (thrust-to-weight over 1 at minimum throttle): it must throw thrust away below 30 m/s, where the limit is not priced, and a smaller circle is all any price buys there; an earlier ignition is the cure. An earlier harness campaign (lit at engage at 2.6 km, 164 m/s) circled 190-540 deg with and without it and had it off by default; that scenario is the slow one. 0 for none.</summary>
    public double SixDofAoaLimitDeg = 15.0;
    public bool SixDofVzEnabled = true;
    public double SixDofVzMaxMs;

    /// <summary>
    /// Set once touchdown guidance has had the craft descending, so a craft that stops is known to have stopped SHORT, not to have been engaged while climbing.
    /// And set once it has stopped planning and flies the rest of the way to contact (StepSixDofToContact): at the plan end with no contact, or after a climb cut the engine.
    /// And whether it took a burn over from another mode - the 3-DOF or the braking burn - rather than being engaged directly: such a craft has no plan of its own until the first solve lands, and near the ground the burn's last command it is still flying is as stale as an expired plan.
    /// </summary>
    public bool SixDofSeenDescending, SixDofToContact, SixDofTookBurn;

    /// <summary>A catch wave-off came while the craft was flying the rest of the way to contact: the next 6-DOF step leaves that and solves again for the new site (GuidanceWindow.DivertFromCatch).</summary>
    public bool SixDofDivertPending;

    /// <summary>The cycle log has faulted once this touchdown and gone to the fault log (SixDof.LogCycle); later faults drop their rows quietly.</summary>
    public bool SixDofLogFaulted;

    /// <summary>The torque the plan-end attitude hold asked for this step, model body axes, N m; default under the stock hold (SixDof.HoldPlanEndAttitude). For the contact cycle row.</summary>
    public double3 SixDofContactHoldTorque;

    // DELAY COMPENSATION (SixDof.SolveLeadS, NoteSolveLatency): the last warm dispatch's time and lead, the plan last seen published, the last few latencies and the predicted start state's buffer.
    public double SolveDispatchAt = double.NaN, SolveDispatchLeadS, SolveLatencyLastS = double.NaN;
    public Ksa6DofPlan SolveLatencyPlan;
    public readonly double[] SolveLatencies = new double[4];
    public int SolveLatencyNext;
    public readonly double[] SolveLeadState = new double[Dynamics6Dof.NX];

    /// <summary>How many times the engine has been relit while flying to contact after the plan (GuidanceWindow.LimitContactRelights), and whether it was lit on the last step.</summary>
    internal int SixDofContactRelights;
    internal bool SixDofContactEngineLit;

    /// <summary>LimitContactRelights has said, this flight to contact, that it held off a light the post-plan rules asked for (the log line once; the status every step).</summary>
    internal bool SixDofContactRelightRefusedSaid;

    /// <summary>Since when a catch has sat stopped just above the rails with its engine lit and no hold, sim s; NaN otherwise (GuidanceWindow.StopIfStalledOnCatch).</summary>
    internal double CatchStalledSince = double.NaN;

    /// <summary>The pins' height over the catch point when CatchStalledSince started, m: pins that leave CatchStallMoveM of it restart the clock (GuidanceModeGuards.CatchStallState).</summary>
    internal double CatchStalledFromM = double.NaN;

    /// <summary>What the stall rule made of the last step (GuidanceWindow.StopIfStalledOnCatch), so a cut held by its gates is said once, not every step.</summary>
    internal AdvancedFlightComputer.Features.Ui.Logic.GuidanceModeGuards.CatchStall CatchStallLast;

    /// <summary>When the stall rule last said a cut was held by its gates, sim s (GuidanceWindow.StopIfStalledOnCatch).</summary>
    internal double CatchStallGateSaidAt = double.NegativeInfinity;

    /// <summary>A catch's post-plan cut was held by the arms' gate and touchdown guidance is solving again toward the axis, the engine kept lit, until a plan lands
    /// (GuidanceWindow.CatchOffTheArms, GuidanceModeGuards.CatchOffArmsAction).</summary>
    internal bool CatchOffArmsSolving;

    /// <summary>That re-solve's plan has landed and is being flown to its end, where the post-plan rules judge it (GuidanceWindow.NoPlanNearGround).</summary>
    internal bool CatchOffArmsFlying;

    /// <summary>The end of that re-solve's first plan, sim s (its SolveTime plus Duration): the flight ends there whatever the warm re-solves after it publish.</summary>
    internal double CatchOffArmsFlyEndAt = double.NaN;

    /// <summary>That re-solve's cold solve is held back until the worker is idle (GuidanceWindow.StepCatchOffArmsColdPending): BeginCold would reinitialise the solver under it.</summary>
    internal bool CatchOffArmsColdPending;

    /// <summary>
    /// Set while a COLD restart converges: the last plan is flown open loop, without the tracker, until the new plan lands. A cold restart means the plan was abandoned - the vehicle drifted off it, or the target moved, which moves the frame so the plan reads as hundreds of metres off - and tracking an abandoned plan pushes the vehicle around for an error that is not one (throttle 0.01 then 1.0 after a 250 m move, 2026-10-13 08:40). A warm restart keeps the plan it is refining, and keeps tracking it.
    /// </summary>
    public bool SixDofRestartOpenLoop;

    /// <summary>The sim time since which the flying touchdown guidance solves without a result, NaN while it is not converging. A new solve that starts before the one before it gave a plan keeps the time.</summary>
    public double SixDofConvergingSince = double.NaN;
    public double SixDofReplanSec = 0.1;
    public double SixDofRateDampShare = 0.002;
    public double SixDofControlSmooth = 0.2;
    public double SixDofChangeWeight = 0.05;
    /// <summary>LIT AGGRESSION, 0 to 1 (Ksa6DofGuidance.LitAggression, LitTimePrice): once lit, each second of burn priced this many seconds of hover.</summary>
    public double SixDofAggression = 0.5;
    public double SixDofProximal = 0.0;
    public bool SixDofFixedTime;
    public int SixDofSigmaSamples = 5;
    public double SixDofNodeDtTarget = 0.60;
    public bool SixDofNodeGates = true;
    public bool SixDofGfoldSeed;
    public bool SixDofSpreadCold = true;
    public double SixDofColdIntervalS = 0.25;
    public bool SixDofBiasEnabled = true;

    /// <summary>Correct the plan's thrust through Tracker6Dof's feedback between re-solves, and its position gain (1/s^2) and velocity gain (1/s). On by default; off flies the plan's thrust open loop between re-solves, as before. The torques are the plan's either way.</summary>
    public bool SixDofTrack = true;
    public double SixDofTrackKp = SixDofTrackDefaults.Kp;
    public double SixDofTrackKd = SixDofTrackDefaults.Kd;
    private static readonly Tracker6Dof SixDofTrackDefaults = new();

    /// <summary>
    /// Hold the plan's attitude and body rates between re-solves with a torque from the share of the gimbals and RCS the plans leave unused (AttitudeFeedback6Dof), and the loop's natural frequency, rad/s. Off flies the plan's torques open loop, as before 2026-11-20, and the plans use the whole of the craft's torque.
    /// </summary>
    public bool SixDofAttitudeFeedback = true;
    public double SixDofAttitudeBandwidth = 1.5;

    /// <summary>The attitude feedback's integral (AttitudeFeedback6Dof.Integral), which takes out a steady moment the plan does not know, and its state for the current touchdown engagement.</summary>
    internal bool SixDofAttitudeIntegralOn = true;
    internal readonly AttitudeFeedback6Dof.Integrator SixDofAttitudeIntegral = new();

    /// <summary>
    /// The share of the gimbals' torque, their roll and the RCS's the touchdown plans keep back for the attitude feedback (Scvx6DofConfig.PlanTorqueShare), as LandingPlanFloorMargin keeps throttle back for the thrust tracker. Only with the feedback on.
    /// </summary>
    public double SixDofTorqueMargin = 0.2;

    /// <summary>
    /// Solve this craft's re-plan on a worker thread. Per vehicle because the worker
    /// is: toggling it off disposes THIS vehicle's worker, and as one global flag it
    /// left every other craft's worker running while claiming threading was off.
    /// </summary>
    public bool SixDofThreaded = true;

    /// <summary>The 6-DOF and 3-DOF SCvx plans solve with Clarabel; off, with SCS. Process-wide in effect: the focused craft writes Conic.ScvxConic.Backend each frame.</summary>
    public bool ScvxClarabel = true;

    // Per engagement: the first cold solve's seed, raised to the braking burn's time to go on a handoff, and the last plan published, whose expiry is the craft losing its plan.
    public double SixDofEntrySigmaSeed = 20.0;
    public Ksa6DofPlan SixDofLastPublishedPlan;
    public bool SixDofFromBrakingBurn;

    /// <summary>
    /// 6-DOF is solving on standby through the 3-DOF's landing burn: Guidance, Worker and Converging are its, and nothing it plans is flown until the hand-over sets Active (see SixDofStandby.cs).
    /// </summary>
    public bool SixDofStandby;

    /// <summary>Touchdown guidance kept the craft after it found no plan in the air, and flies the no-plan law at any height until a plan lands (GuidanceWindow.KeepFlyingWithoutPlan). Cleared by the next engage request.</summary>
    public bool SixDofNoPlanLaw;

    /// <summary>When touchdown guidance last started again after a fault in the air, in sim seconds.</summary>
    public double SixDofFaultRestartTime = double.NegativeInfinity;

    /// <summary>Sim time the standby's current cold solve started, the earliest it may be set up again after a refusal, and the last refusal's reason.</summary>
    public double SixDofStandbyStart, SixDofStandbyRetryAt = double.NegativeInfinity;
    public string SixDofStandbyRefusal = "";

    /// <summary>Standby re-solves refused since its last published plan, and when the standby last logged that it was not publishing.</summary>
    public int SixDofStandbyRefusals;
    public double SixDofStandbyLogTime = double.NegativeInfinity;

    /// <summary>
    /// This craft asks to be recorded when it engages, or at once when switched on in flight. The log itself is a single
    /// global sink and grants the first claimant - see SixDofLog.Start, which refuses
    /// a second owner rather than interleaving two craft into one CSV.
    /// On by default: per vehicle, so a booster separated in flight never had the box ticked, and the landings that needed diagnosing on 2026-10-08 all flew without a record.
    /// </summary>
    public bool SixDofLogging = true;

    /// <summary>
    /// Touchdown guidance plans with the body-axis force and moment for its full attitude (BodyAero6Dof) when on; off, with the roll-averaged drag and lift on the thrust axis it had before 2026-11-18. On: the game's air pitches, yaws and rolls the booster through its landing burn, and a plan that leaves that out asks the gimbals for torque the air is already supplying or fighting.
    /// </summary>
    public bool SixDofBodyAero = true;

    /// <summary>RCS TORQUE: touchdown guidance plans with the craft's RCS as well as its gimbals, with the side force each newton metre brings, and AFC fires the thrusters for the plan's torque (KsaRcsTorqueControl). Off plans and flies with the gimbals alone, as before. Issue #222.</summary>
    public bool SixDofRcs = true;

    /// <summary>Price on touchdown guidance's RCS torque, Scvx6DofConfig.RcsWeight: how much the plan leans on the gimbals, which cost no propellant, before the thrusters.</summary>
    public double SixDofRcsWeight = 0.1;

    /// <summary>
    /// Touchdown guidance's turn-rate limit, deg/s, roll included, or 0 for none (Scvx6DofConfig.RateMaxRadS).
    ///  40 (was 15, 2026-11-20, set against a booster's plan thrashing on its RCS): 15 paced a Starship's 90 deg powered flip at 12-13 deg/s for 7.5 s, its thrust tilted 40-90 deg the while, and the craft went from 17.5 to 39 m/s sideways and was planned 250 m past the site (2026-11-27, 10:06). Its gimbal alone gives about 8 deg/s^2 at the landing burn's throttle and 20 at full, so a flip is limited by the gimbal near 40 deg/s rather than by this.
    /// </summary>
    public double SixDofRateMaxDegS = 40.0;

    /// <summary>
    /// THE CUT SUPERVISOR (#335, CutSupervisor in Ui/Logic, StepCutSupervisor): a watchdog beside touchdown guidance that cuts the engine when the landing has stopped coming down with the legs within CUT HEIGHT of the ground. It integrates the shortfall below CUT SINK and cuts at CUT SHORTFALL; the engine then stays off to contact. On by default.
    /// </summary>
    public bool CutSupervisorOn = true;
    /// <summary>The sink the supervisor expects near the ground, m/s: slower, a hover or a climb builds the shortfall.</summary>
    public double CutSupervisorSinkMs = 0.5;
    /// <summary>The shortfall the supervisor cuts at with the legs at CUT HEIGHT, m (the height not descended at CUT SINK); less in proportion lower down, never under 0.1 m.</summary>
    public double CutSupervisorShortfallM = 0.3;
    /// <summary>The highest the legs may be above the ground under the craft for a cut, m. From 2 m a free fall lands at about 6.3 m/s (the user's choice, 2026-11-27).</summary>
    public double CutSupervisorMaxHeightM = 2.0;
    /// <summary>The height of the legs above the ground below which the supervisor counts the shortfall, m: above CUT HEIGHT, so a stall just over it is owed by the time the craft sinks into it (2026-11-27, 10:50: a hover 2.4-2.6 m up counted nothing).</summary>
    public double CutSupervisorWatchHeightM = 5.0;
    /// <summary>The supervisor's memory (armed, cut, shortfall) and its last step's time, s; cleared whenever touchdown guidance is not flying.</summary>
    public CutSupervisorState CutSup;
    public double CutSupLastT = double.NaN;
    /// <summary>What the supervisor did on its last step, for the cycle log.</summary>
    public CutSupervisorAction CutSupAction;

    /// <summary>Touchdown guidance's plan holds its lateral thrust to the gimbal's slew rate (Scvx6DofConfig.GimbalSlewPerS). On; off flies the plan as before 2026-11-18, free to jump between nodes.</summary>
    public bool SixDofGimbalRateLimit = true;

    /// <summary>
    /// Entry guidance's burn plan may lean no more than 2 deg plus this many degrees per second of burn left (Scvx3DofConfig.BurnTiltPerS): 12 deg with 5 s left, 6 with 2. It bounds the sideways speed the burn can take off, so the glide has to bend towards vertical before ignition. 0 for no limit.
    /// </summary>
    public double ThreeDofBurnTiltPerSDeg = 0.0;

    /// <summary>
    /// Touchdown guidance's standby starts in entry guidance's lock window, on the state predicted at the committed ignition, so its plan is converged when the engine lights (GuidanceWindow.StepEntryTouchdownPrepare). On. Off, it starts at ignition, as it did while a landing burn ran two seconds longer than the hand-over time.
    /// </summary>
    public bool ThreeDofTouchdownPrepare = true;

    /// <summary>How long before entry guidance's planned ignition touchdown guidance's standby starts, s, on the state forecast at ignition along the glide plan (GuidanceWindow.StepEntryTouchdownPrepare); the lock window takes over from there. 0 starts it at the lock, as before.</summary>
    public double ThreeDofTouchdownPrepareS = 15.0;

    /// <summary>
    /// TOUCHDOWN GUIDANCE OWNS IGNITION: it takes the craft in the glide, before the engine lights, with a coast ahead of the burn whose length - the ignition time - it chooses (Scvx6DofConfig.CoastIntervals). Its standby plans from the measured state, not a forecast. Entry guidance flies only the glide. Off, it takes the burn after ignition as before.
    /// </summary>
    public bool SixDofOwnsIgnition = true;

    /// <summary>With SixDofOwnsIgnition: the hand-over comes this long before entry guidance's planned ignition, s, or ThreeDofTakeoverBeforeImpactS before its touchdown, whichever is earlier.</summary>
    public double ThreeDofTakeoverBeforeIgnitionS = 5.0;

    /// <summary>See ThreeDofTakeoverBeforeIgnitionS: s before entry guidance's planned touchdown.</summary>
    public double ThreeDofTakeoverBeforeImpactS = 12.0;

    /// <summary>Touchdown guidance's plans open with a coast: set when its standby starts before ignition, cleared once it lights the engine or entry guidance does.</summary>
    internal bool SixDofCoastPending;


    /// <summary>What each of the running catch probe's seeds found, written by the solve worker, for the log when it lands.</summary>
    internal string[] CatchProbeNotes;

    /// <summary>The standby guidance whose plan a catch probe on the standby put in (GuidanceWindow.FinishStandbyCatchProbe), or null: the hand-over's probe is then not armed.</summary>
    internal Ksa6DofGuidance CatchStandbyProbeAdoptedOf;

    /// <summary>The standby guidance a catch probe on the standby ran against last (GuidanceWindow.TryDispatchStandbyCatchProbe), or null: it runs once on each.</summary>
    internal Ksa6DofGuidance CatchStandbyProbeRanOn;

    /// <summary>A catch probe on the standby is on the worker (GuidanceWindow.TryDispatchStandbyCatchProbe), dispatched at CatchStandbyProbeAt, sim s.</summary>
    internal bool CatchStandbyProbeRunning;

    /// <inheritdoc cref="CatchStandbyProbeRunning"/>
    internal double CatchStandbyProbeAt = double.NaN;

    /// <summary>The running catch probe on the standby's deadline, which the hand-over cancels (GuidanceWindow.CancelStandbyCatchProbe); null with none running.</summary>
    internal AdvancedFlightComputer.Features.LandingSites.CatchProbeDeadline CatchStandbyProbeDeadline;

    /// <summary>The seed (index into GuidanceWindow.CatchProbeBurnsS) the next catch probe on the standby tries: one a dispatch, in turn.</summary>
    internal int CatchStandbyProbeSeedNext;

    /// <summary>When the last catch probe on the standby landed, sim s, and how long it took, sim s: the standby's plan is not stale for the time it held the worker, and the next waits as long.</summary>
    internal double CatchStandbyProbeDoneAt = double.NegativeInfinity;

    /// <inheritdoc cref="CatchStandbyProbeDoneAt"/>
    internal double CatchStandbyProbeTookS;

    /// <summary>The wall time per SCvx iteration the last catch probe measured, ms (NaN before one ran): its next is sized on it.</summary>
    internal double CatchProbeMsPerIteration = double.NaN;

    /// <summary>Iterations the running catch probe has run, written by the solve worker: with its wall time, CatchProbeMsPerIteration.</summary>
    internal int CatchProbeIterationsRun;

    /// <summary>Touchdown guidance holds a catch's ignition as of its last flying step, its plan not physical over the whole of it (GuidanceWindow.StepCatchIgnitionHold); each change is said once.</summary>
    internal bool CatchIgnitionHolding;

    // ---------------------------------------------------------------- THE FEASIBILITY-FIRST IGNITION (GuidanceWindow.StepIgnitionSearch)

    /// <summary>The catch's ignition search's own worker, its thread below the plan flown's (never in place of a re-solve); null until a search is dispatched.</summary>
    internal Ksa6DofSolveWorker IgnitionSearchWorker;

    /// <summary>The search on the worker, or landed and waiting for the worker of the plan flown to be idle before its answer is put in; null with none.</summary>
    internal GuidanceWindow.IgnitionSearchJob IgnitionSearchOut;

    /// <summary>The ignition the searches have locked, sim s, NaN while none has found one: pushed into the guidance flying (Ksa6DofGuidance.SetSearchedIgnition).</summary>
    internal double IgnitionSearchLockedAt = double.NaN;

    /// <summary>When a search's plan was last put in (GuidanceWindow.ApplyIgnitionSearch, adopted), sim s, NaN for none since the lock was last dropped: AFC_X_ADOPT_AGE's restart age (IgnitionSearchRules.RestartAge).</summary>
    internal double IgnitionSearchAdoptedAt = double.NaN;

    /// <summary>The adoption AFC_X_ADOPT_AGE last said it held a stale restart off for (GuidanceWindow.StandbyRestartAge), sim s: said once an adoption.</summary>
    internal double IgnitionSearchAdoptAgeSaidFor = double.NaN;

    /// <summary>
    /// The last search's lock move, s (later positive; NaN for the first lock or none), when it was made, sim s, and IgnitionSearchesAnswered as it was then:
    /// AFC_X_LOCK_SETTLE's unsettled lock (IgnitionSearchRules.LockSettleHolds), settled by the next search's answer, whatever it is. Recorded whatever the switch; read only with it.
    /// </summary>
    internal double IgnitionLockMovedS = double.NaN, IgnitionLockMovedAt = double.NaN;

    /// <inheritdoc cref="IgnitionLockMovedS"/>
    internal int IgnitionLockMovedSearch = -1;

    /// <summary>The lock move AFC_X_LOCK_SETTLE last said it held the hand-over for (IgnitionLockMovedAt), sim s: said once a move.</summary>
    internal double IgnitionLockSettleSaidFor = double.NaN;

    /// <summary>
    /// Counts the touchdown plans given up for a fresh solve: a standby started or restarted, a flying warm or cold restart, a cold solve after no plan, an engage.
    /// A search dispatched before one is not put in after it, neither its plan nor its lock (GuidanceWindow.ApplyIgnitionSearch).
    /// </summary>
    internal int SixDofRestartGeneration;

    /// <summary>The generation whose thrust ceilings have been said (GuidanceWindow.DispatchIgnitionSearch), -1 for none.</summary>
    internal int IgnitionSearchCeilingsSaidFor = -1;

    /// <summary>When the last search was dispatched, sim s; a search due at once (the hand-over).</summary>
    internal double IgnitionSearchDispatchedAt = double.NaN;
    internal bool IgnitionSearchDueNow;

    /// <summary>Measured: the wall time an SCvx iteration of a search took, ms, and the tests a search took (IgnitionSearchRules.Average); NaN before the first.</summary>
    internal double IgnitionSearchMsPerIteration = double.NaN;
    internal double IgnitionSearchTests = double.NaN;

    /// <summary>Searches landed this approach, those that found an ignition, and the last one's answer, for the log and the hand-over's hold.</summary>
    internal int IgnitionSearches, IgnitionSearchesFound;

    /// <summary>
    /// Searches whose answer was taken this approach (GuidanceWindow.ApplyIgnitionSearch: locked, put in or not), not merely collected: AFC_X_LOCK_SETTLE's next
    /// search counts once its answer has moved the lock or left it, so the hold never lapses in the frames between a search landing and its answer being put in.
    /// </summary>
    internal int IgnitionSearchesAnswered;
    internal string IgnitionSearchLast = "";

    /// <summary>The last reason a search was not dispatched, said once a change.</summary>
    internal AdvancedFlightComputer.Features.LandingSites.IgnitionSearchRules.Skip IgnitionSearchSkip;

    /// <summary>The time to ignition the coast's cold solve starts from, s: entry guidance's, as of the last standby step.</summary>
    internal double SixDofCoastSeedS;

    /// <summary>The state at ignition entry guidance forecasts: what a plan with a coast is scaled on (Ksa6DofSetup.TryBuild scaleFrom).</summary>
    internal double[] SixDofCoastScaleState;

    /// <summary>The roll rate about the thrust axis at the last entry log row, rad/s, and when, for the roll monitor's acceleration (EntryLog.EntryRow.RollNetNm).</summary>
    internal double RollMonitorPrevRate = double.NaN, RollMonitorPrevT = double.NegativeInfinity;

    /// <summary>The game's air moment limiter on this craft: instantaneous per-Pa value, two-term closed-form coefficients, last divisor, and last sample time.</summary>
    internal double MomentLimiterPerPa, MomentLimiterStiffnessPerPa, MomentLimiterDampingPerPaMs, MomentLimiterDivisor = double.NaN, MomentLimiterAt = double.NegativeInfinity;
    /// <summary>The limiter per Pa orbital entry and bellyflop's attitude controller measures on the entry's aero result, and when it was polled (GuidanceWindow.ControllerMomentLimiter); kept apart from the touchdown model's above.</summary>
    internal double ControllerMomentLimiterPerPa = double.NaN, ControllerMomentLimiterAt = double.NegativeInfinity;
    /// <summary>When the AERO CHECK was last logged (SixDof.LogAeroCheck).</summary>
    internal double AeroCheckAt = double.NegativeInfinity;
    /// <summary>The air moment's measured error per pascal, model body axes, N m/Pa, and when it was last updated (SixDof.UpdateMomentBias).</summary>
    internal double3 MomentBiasPerPa;
    internal double MomentBiasAt = double.NegativeInfinity;

    /// <summary>The body rates at the last entry log row, assembly axes, rad/s, for the three-axis balance.</summary>
    internal Brutal.Numerics.double3? RollMonitorPrevW;

    /// <summary>A hand-over in the glide, waiting for the next step's claim (CheckPendingEntryTouchdownHandoff), or null.</summary>
    internal string ThreeDofGlideHandoff;

    /// <summary>The glide's hand-over is the no-plan backstop's, for a catch (StepRetroCatchNoPlanBackstop): taken with the standby's cold solve still running, as bellyflop's forced one.</summary>
    internal bool ThreeDofGlideHandoffForced;

    /// <summary>A catch from a retro glide: when touchdown guidance's standby started in the glide, and when it last had a plan the hand-over could take, for the no-plan backstop (CatchApproachRules.NoPlanBackstop); NaN for none.</summary>
    internal double RetroCatchStandbyAt = double.NaN, RetroCatchReadyAt = double.NaN;

    /// <summary>When the standby's forecast was last renewed in the glide.</summary>
    internal double ThreeDofPrepareForecastAt = double.NegativeInfinity;

    /// <summary>The standby is running on the predicted ignition state and the ignition time, not on the craft as it is: set through the lock window, cleared at the first burn step.</summary>
    internal bool SixDofStandbyPredicted;

    /// <summary>
    /// THE HAND-OVER START (BellyflopForecastOrigin): the state bellyflop's plan says the craft will be in at SixDofForecastAt, which the standby solves from in place
    /// of the craft as it is, and the sim time of the step that set it (SixDofForecastSetAt: honoured on that step alone). NaN while there is none.
    /// </summary>
    internal double[] SixDofForecastX;
    internal double SixDofForecastAt = double.NaN, SixDofForecastSetAt = double.NaN;

    /// <summary>Sim time from which the hand-over to touchdown guidance is due, set on the first step of entry guidance's burn (StepEntryTouchdownHandoff); NaN before.</summary>
    internal double ThreeDofHandoverDueAt = double.NaN;

    // Flown track state.
    //
    // The overlay's trace. Per vehicle so switching craft shows that craft's own flown path rather than blanking a track the player was watching.
    //
    // Allocated lazily by RecordTrace, not here: at TraceCapacity samples this buffer is ~57 kB, and state is created for any craft the console merely draws. Every other field on this class is a handful of bytes; this one is worth deferring until the vehicle is actually being flown or watched.
    public double3[] Trace;
    public int TraceCount;
    public int TraceHead;                  // next write slot
    public double TraceLastTime = double.NegativeInfinity;
    public IParentBody TraceParent;

    /// <summary>
    /// True when the sim thread may touch this vehicle's guidance: solve on it, rebuild
    /// it, or replace it. While a job is in flight the worker owns it outright - only
    /// Published and Inputs may be crossed, and both are immutable.
    /// </summary>
    public bool Idle => Worker == null || Worker.IsIdle;

    // Boostback state.

    /// <summary>
    /// This vehicle's aero surrogate: the Cd(Mach, alpha) table sampled off KSA's own
    /// aerodynamics, and the atmosphere that goes with it. Null until LAND > BOOSTBACK, a stage site
    /// or the boostback diagnostics have sampled it.
    ///
    /// PER VEHICLE, not global, for the same reason everything else here is: the table
    /// is a property of one craft's bounding box, so sharing it would silently hand a
    /// booster's drag model to an upper stage. It is also why the sweep survives a page
    /// switch - resampling on every draw would re-fit a spline sixty times a second
    /// to answer a question whose inputs only change when the part tree does.
    /// </summary>
    public KsaAeroSweep.Result Aero { get => KsaAeroSweep.Latest(_aero); set => _aero = value; }
    // Read through KsaAeroSweep.Latest: a sweep hands its coarse table over first and the fine one after (KsaAeroSweepPasses), so what was set from the coarse one reads the fine one as soon as it is fitted.
    private KsaAeroSweep.Result _aero;
    /// <summary>The craft's belly side for its sweep (KsaAeroSweep.BellyAxes index), or -1 for none yet: kept between modes, so a belly-flopper's table is always swept with its belly-first and whole-sphere tables (BoostbackGauge.ResampleBoostbackAero).</summary>
    public int AeroBellySide = -1;

    /// <summary>The sweep running for <see cref="Aero"/> on its own thread (KsaAeroSweep.Job), or null; and when a failed one may be tried again, sim time.</summary>
    public KsaAeroSweep.Job AeroJob;
    public double AeroRetryAt = double.NegativeInfinity;

    /// <summary>Why the last sweep failed, empty if it did not.</summary>
    public string AeroError = "";

    /// <summary>
    /// Resample when the vehicle's geometry changes, not merely when it is looked at.
    ///
    /// The game rebuilds the aero mesh when the hash of its source changes, so a live
    /// mesh hash other than the one the sweep measured means a stale table. While a
    /// rebuild runs there is no live hash, and the bounding box the sweep was taken from
    /// against the live one still catches a staging without hooking anything. A table
    /// taken over another body is stale too, because its atmosphere is that body's.
    /// </summary>
    public bool AeroStale(double3 liveExtents, ulong liveMeshHash, IParentBody parent)
    {
        if (Aero == null) return true;
        if (!ReferenceEquals(Aero.Parent, parent)) return true;
        // A published live mesh hash decides even against a hashless fallback table; a flap out can change part bounds when nothing else has.
        if (liveMeshHash != 0) return liveMeshHash != Aero.MeshHash;
        double3 was = Aero.SampledExtents;
        double tol = 1e-3;
        return System.Math.Abs(was.X - liveExtents.X) > tol
            || System.Math.Abs(was.Y - liveExtents.Y) > tol
            || System.Math.Abs(was.Z - liveExtents.Z) > tol;
    }

    // Impact prediction state.
    //
    // The prediction belongs to one vehicle's state and drag model. It is cached because prediction takes milliseconds.

    /// <summary>Last impact prediction, or default if there is none yet.</summary>
    public AdvancedFlightComputer.Guidance.Numerics.Flight.ImpactPrediction Impact;

    /// <summary>Whether <see cref="Impact"/> holds anything at all.</summary>
    public bool HasImpact;

    /// <summary>The predictor's raw output buffer: four doubles per sample, x,y,z in
    /// CCI and the time from now at which the vehicle is there. Allocated once and
    /// reused - a per-frame array here would be several MB a second of garbage.</summary>
    public double[] ImpactPath;

    /// <summary>
    /// The same path converted to BODY-FIXED coordinates, once, at prediction time.
    ///
    /// Stored in CCF rather than CCI so the drawn track is glued to the ground. In CCI
    /// the correct de-rotation angle for each sample depends on how long ago the
    /// prediction was made, so a cached inertial path slides across the terrain
    /// between recalculations - about 90 m per 200 ms at Earth's equator - and then
    /// snaps back on the next one. In CCF nothing moves until the prediction actually
    /// changes.
    /// </summary>
    public double3[] ImpactPathCcf;

    /// <summary>Samples actually written to <see cref="ImpactPathCcf"/>.</summary>
    public int ImpactPathCount;

    /// <summary>Predicted impact point, body-fixed: the raw latest answer, and the
    /// smoothed one that is actually drawn. See the note on the smoothing in
    /// BoostbackOverlay - the raw point steps at the recalculation rate.</summary>
    public double3 ImpactCcfRaw, ImpactCcfShown;

    /// <summary>True once <see cref="ImpactCcfShown"/> holds something to blend from.</summary>
    public bool ImpactShownValid;

    /// <summary>Wall-clock tick of the last display blend, for a frame-rate
    /// independent smoothing factor.</summary>
    public long ImpactSmoothTick;

    /// <summary>
    /// Low-passed terrain height under the predicted impact, m.
    ///
    /// Low-passed because it is sampled at a point that MOVES: each recalculation
    /// looks up the height wherever the first pass landed, and over rough ground a
    /// few hundred metres of lateral movement can change it by hundreds of metres.
    /// Fed straight back into the target radius that produces a shallow-angle impact
    /// point, that is a multiplier - at a 20 degree descent a 500 m height change
    /// moves the impact 1.4 km sideways - and it was the largest single source of the
    /// marker jumping about.
    /// </summary>
    public double ImpactTerrainH;
    public bool ImpactTerrainValid;

    /// <summary>Scratch for the integrator, so a prediction allocates nothing.</summary>
    public AdvancedFlightComputer.Guidance.Numerics.Dual[] ImpactScratch;

    /// <summary>Wall-clock tick of the last prediction, throttling it. Wall clock and
    /// not sim time, for the same reason the launch-window scan uses it: under warp a
    /// sim-time gate would not throttle at all.</summary>
    public long ImpactTick;

    /// <summary>Impact latitude and longitude in degrees, body-fixed AT THE IMPACT
    /// TIME - not at the time of the prediction. The body turns under a coasting
    /// booster by roughly a degree per two minutes of flight, so the difference is
    /// tens of kilometres and it is the whole point of storing them separately.</summary>
    public double ImpactLatDeg, ImpactLonDeg;

    /// <summary>Downrange from the vehicle to the predicted impact, m.</summary>
    public double ImpactDownrangeM;

    // Boostback plan state.

    /// <summary>
    /// The optimised burn - pitch, yaw, turn rates and duration - from
    /// <see cref="AdvancedFlightComputer.Guidance.Numerics.Flight.BoostbackShooter"/>. This is what the boostback phase
    /// FLIES, in place of the impulsive correction.
    ///
    /// WHY A PLAN RATHER THAN A DIRECTION. <see cref="SteerDv"/> answers "what is the
    /// smallest push, applied NOW". Over a real burn that answer points at the ground -
    /// measured 33 degrees below the horizon on the reference arc - because treating a
    /// fifty-second burn as an impulse hides the falling that happens during it. The
    /// shot integrates the powered arc instead, and comes out 25 degrees ABOVE the
    /// horizon for 18% less propellant; below the horizon the burn is not merely dear
    /// but impossible for this vehicle. Scvx.Console --shoot measures both.
    ///
    /// The impulsive correction is still computed, because it is what says whether
    /// there is any targeting work left at all - see SteerShape for that split.
    /// </summary>
    public AdvancedFlightComputer.Guidance.Numerics.Flight.BurnParameters BoostbackPlan;

    /// <summary>
    /// The frame the plan's angles are measured in, captured at the solve.
    ///
    /// Stored rather than rebuilt, because rebuilding it from the current state would
    /// silently re-datum the angles: the frame's axes are local vertical and
    /// retrograde-horizontal, both of which turn through a burn, so the same pitch
    /// number means a different direction a few seconds later. That drift is exactly
    /// what the re-solve is for.
    /// </summary>
    public AdvancedFlightComputer.Guidance.Numerics.Flight.BoostbackShooter.Frame BoostbackPlanFrame;

    /// <summary>
    /// Sim time the plan was SOLVED at. The steering law is a function of time since
    /// this and the duration is measured from it, so it is half of what the plan means
    /// - which is why it moves only when a solve succeeds. Advancing it on a failed
    /// attempt would silently rewind the burn clock by the interval and hand the law a
    /// tau that had already been flown.
    /// </summary>
    public double BoostbackPlanTime = double.NegativeInfinity;

    /// <summary>Sim time the last solve was ATTEMPTED at, successful or not. Separate
    /// from BoostbackPlanTime purely so a failing solve is still rate-limited.</summary>
    public double BoostbackPlanAttemptTime = double.NegativeInfinity;

    /// <summary>True once a plan has been solved and not invalidated.</summary>
    public bool BoostbackHasPlan;

    /// <summary>
    /// Set once the plan has HANDED OVER to the impulsive correction for the last few
    /// seconds of the burn - see GuidanceWindow.BoostbackTerminalS. Past this the
    /// plan is neither re-solved nor flown, and the plan clock is stale.
    /// </summary>
    public bool BoostbackTerminal;

    /// <summary>Why the last plan attempt failed, empty if it did not. The previous
    /// plan is kept when one fails, so this can be set while a good plan flies.</summary>
    public string BoostbackPlanError = "";

    /// <summary>Miss the plan converged to, m, and what it costs in propellant.</summary>
    public double BoostbackPlanMissM, BoostbackPlanPropellantKg;

    /// <summary>How long the last plan solve took, ms. Surfaced on the page because the
    /// solve runs on the sim thread: this is the number that says whether the cadence
    /// is still affordable on the vehicle actually being flown. The reference arc
    /// measures 2.3 ms warm in Release and 24.6 in Debug, so read it against the build
    /// rather than against a remembered figure.</summary>
    public double BoostbackPlanSolveMs;

    /// <summary>Scratch for the shooter, kept per vehicle so the solve allocates
    /// nothing - same arrangement as ImpactScratch.</summary>
    public AdvancedFlightComputer.Guidance.Numerics.Dual[] BoostbackPlanScratch;

    // Impact-point steering state.

    /// <summary>
    /// The velocity correction that moves the predicted impact onto the landing site,
    /// in CCI, m/s. This is the damped Gauss-Newton step -J^+ m: the direction that
    /// NULLS the miss, which is not the same as the direction that reduces it
    /// fastest. See <see cref="SteerGreedy"/>.
    /// </summary>
    public double3 SteerDv;

    /// <summary>
    /// The greedy direction, -J^T m, normalised. Kept alongside the real correction
    /// because the two are easy to confuse and genuinely differ: they coincide only
    /// when the miss happens to lie along one of J's singular directions, and part
    /// company by ten degrees or so otherwise - which costs about a factor of two in
    /// residual per unit of dv. Drawn as the second arrow so the difference is
    /// visible rather than asserted.
    /// </summary>
    public double3 SteerGreedy;

    /// <summary>
    /// The FLIGHT-PATH-ANGLE shaping nudge, in CCI, m/s: a push along the free
    /// direction that changes the trajectory's shape without moving the impact point.
    ///
    /// Separate from <see cref="SteerDv"/> and not folded into it, because the two are
    /// used for different things and conflating them breaks the burn's termination.
    /// SteerDv is the TARGETING correction and its magnitude is what says how much
    /// targeting work is left - Boostback ends the burn when it drops below a floor. A
    /// shaping term added into that number would hold the magnitude up after the miss
    /// was nulled and the burn would never end on its own.
    ///
    /// So: <see cref="SteerCommand"/> is what to point along and how long to burn for,
    /// SteerDv alone is what says whether there is anything left to correct.
    /// </summary>
    public double3 SteerShape;

    /// <summary>What the vehicle should actually fly: the targeting correction plus
    /// the shaping nudge. Both have to be imparted, so this is also what sizes the
    /// burn.</summary>
    public double3 SteerCommand => SteerDv + SteerShape;

    /// <summary>How much vertical authority the free direction has, as the cosine
    /// between it and the local vertical. Near zero means shaping is not available on
    /// this geometry however much dv is spent - see ImpactSteering.FreeDirection.</summary>
    public double SteerFreeVertical;

    /// <summary>
    /// Pitch of the COMMANDED burn relative to the local horizon, degrees. Positive is
    /// above the horizon, negative is into the ground.
    ///
    /// Deliberately about the command and not the vehicle's flight path angle: a
    /// booster past apogee is descending regardless, and cancelling that is not the
    /// boostback's job. Thrusting further into it is what shaping prevents.
    /// </summary>
    public double SteerCmdPitchDeg;

    /// <summary>True when the requested pitch is above what the geometry can reach,
    /// so the command is short of <see cref="BoostbackPitchDeg"/>. Surfaced because a
    /// knob that silently fails to do what it says is worse than one that does
    /// nothing. See <see cref="SteerMaxPitchDeg"/>.</summary>
    public bool SteerPitchUnreachable;

    /// <summary>
    /// The highest pitch the free direction can reach, degrees - the pitch of the free
    /// direction itself.
    ///
    /// The commanded burn is (targeting dv + t * free direction), so as t grows the
    /// direction asymptotes to the free direction and the pitch asymptotes to ITS
    /// pitch. Everything below that is reachable and the cost runs to infinity at it.
    /// This is the real limit on the knob, and it is geometry rather than policy.
    /// </summary>
    public double SteerMaxPitchDeg;

    /// <summary>
    /// MINIMUM PITCH ABOVE THE HORIZON for the boostback burn, degrees. The one knob
    /// for flight-path-angle shaping, and it is honoured whatever it costs.
    ///
    /// Zero means "never thrust below the horizon". Positive lofts the burn, which is
    /// what buys flight time for a low-thrust vehicle. Set it very negative to switch
    /// shaping off entirely.
    ///
    /// THERE IS NO dV CAP, deliberately. The commanded burn is the targeting
    /// correction plus some multiple of the free direction, and moving along that
    /// direction does not change where the vehicle lands - so any pitch is reachable
    /// by simply moving further along it. The only limit is geometric: the command
    /// asymptotes to the free direction, so pitches at or above
    /// <see cref="SteerMaxPitchDeg"/> cost unbounded dV and are refused. An earlier
    /// version capped the spend at 60 m/s, which silently pinned the achievable pitch
    /// near -15 degrees whatever this was set to.
    ///
    /// It does still fade out with the burn without a cap, because the dv needed for a
    /// given pitch is PROPORTIONAL to the targeting correction - the ratio depends only
    /// on the angle and the geometry. So as the miss is nulled the shaping goes with it.
    ///
    /// A FLOOR, not a setpoint: shaping only ever raises the command, never pushes a
    /// burn that is already pointing high enough back down. There is no correct value
    /// to derive - the paper this follows (Jo, Han and Ahn) likewise picks its
    /// equivalent threshold by offline trajectory optimisation and says so. Tune it
    /// against flight results, watching total dV rather than the angle.
    /// </summary>
    public double BoostbackPitchDeg;

    /// <summary>Miss distance the correction was computed against, m.</summary>
    public double SteerMissM;

    /// <summary>True when the two above hold a usable answer.</summary>
    public bool HasSteer;

    /// <summary>Wall-clock tick of the last Jacobian, throttling it separately from
    /// the prediction: three seeded sweeps cost about four times one prediction.</summary>
    public long SteerTick;

    // Boostback state machine.
    //
    // Separation -> Rotation -> Boostback -> EntryOrient, per vehicle like every other phase machine here. See Guidance/Boostback.cs for what each phase does.

    public GuidanceWindow.BoostbackPhase BoostbackPhase =
        GuidanceWindow.BoostbackPhase.Idle;

    /// <summary>Sim time the current phase began, and of the previous step. The step
    /// time supplies the interval the slew limit and the sensed-dV integration run
    /// over; sim time rather than wall clock, so a warp step is the interval it
    /// really is.</summary>
    public double BoostbackPhaseStart;
    public double BoostbackLastStep;

    // Per-vehicle tuning for the booster's airframe and mission.

    /// <summary>Settling burn at minimum throttle after separation, s. Short: every second of it is a second further from the site, which at staging speed is kilometres (BoostbackOracle.BurnDelayS).</summary>
    public double BoostbackSeparationS = 0.2;

    /// <summary>How far a booster handed over at separation coasts engine-off away from the stage it left before the settling burn lights, m: the distance between the two must have opened this much since the split.</summary>
    public double BoostbackClearanceM = 30.0;

    /// <summary>
    /// How far off its site a booster's predicted impact may be, km, for it to fly no boostback at all: the glide's lift makes up a miss this size. Judged once it is clear of its stage.
    /// </summary>
    public double BoostbackGlideMissKm = 3.0;

    /// <summary>
    /// The miss, km, beyond which a boostback is a large one: it settles and turns on the lit engine's gimbal. Between <see cref="BoostbackGlideMissKm"/> and this it is a small one, flown without the settling burn and turned with the engine off, then burned (#197). The lit flip lays down dV of its own as it sweeps through every direction on the way round; for a small correction that is as big as the correction, which moves while the booster turns, and the short burn after it chases its own tail. A small correction leaves time to turn.
    /// </summary>
    public double BoostbackLargeMissKm = 20.0;

    /// <summary>The reserve every returning booster keeps for small corrections, m/s, on top of its boostback and landing burn (AscentRecovery.CorrectionDv): sized into the calculated climb.</summary>
    public double BoosterCorrectionDvMs = 100.0;

    /// <summary>This boostback is a small one (BoostbackLargeMissKm): no settle, and the turn to the burn is flown with the engine off. Decided once the booster is clear.</summary>
    public bool BoostbackSmall;

    /// <summary>
    /// The stage a booster handed over at separation was dropped from, while the booster is still too close to light its engine; null otherwise. Set when the sweep adopts the booster, cleared once it is clear (see BoosterClear).
    /// </summary>
    public Vehicle BoostbackClearOf;

    /// <summary>
    /// The same stage, kept while the booster's thrust could still reach it (BoosterKeepClear, GuidanceWindow.BoosterKeepClearAllows): the settle, the lit flip and the burn each light only once, lit, the booster cannot come within
    /// BoostbackClearanceM of it. Set with BoostbackClearOf, let go past BoosterKeepClear.ReleaseGapM or once the stage is gone.
    /// </summary>
    public Vehicle BoostbackKeepClearOf;
    /// <summary>BoostbackKeepClearOf's last opening speed, m/s, and when, sim time; the stage's opening acceleration measured while the booster coasts, m/s2, low-passed.</summary>
    public double BoostbackKeepClearPrevV = double.NaN, BoostbackKeepClearPrevT = double.NaN, BoostbackKeepClearCoastAccel = double.NaN;
    /// <summary>The phase the keep-clear rule has let light, held lit through it; the booster was lit on the last check; the hold has been logged.</summary>
    public GuidanceWindow.BoostbackPhase BoostbackKeepClearPassed = GuidanceWindow.BoostbackPhase.Idle;
    public bool BoostbackKeepClearLitLast, BoostbackKeepClearHeldLogged;

    /// <summary>
    /// The boostback's automatic engine count (BoostbackEngineCount, GuidanceWindow.UpdateBoostbackEngines): the engines it judges, as the rule's spots and their controllers, the removal units, how many
    /// it has shut down, and when the thrusts were last read. Null units until the run first lights; an empty array when nothing may be shut down.
    /// </summary>
    internal EngineController[] BoostbackEngines;
    internal BoostbackEngineCount.Spot[] BoostbackEngineSpots;
    public int[][] BoostbackEngineUnits;
    public int BoostbackEnginesDropped;
    /// <summary>The engines on the craft match the count since the run began (any an earlier run left off and this one keeps are on again).</summary>
    public bool BoostbackEnginesSynced;
    public double BoostbackEngineSpotsTime = double.NegativeInfinity;
    /// <summary>The engines the boostback has shut down, and the craft, so that they are lit again when its burn ends (the glide, an abort, a release). When the last were sent off, sim time.</summary>
    public readonly List<EngineController> BoostbackEnginesOff = [];
    public Vehicle BoostbackEnginesVehicle;
    public double BoostbackEnginesOffSent = double.NegativeInfinity;
    /// <summary>The boostback commanded its engine on at the last step.</summary>
    public bool BoostbackEngineOnLast;

    /// <summary>When the settling burn lit, sim time; NaN until it has. It lights only once the booster is clear AND a burn is coming (Boostback's Separation phase): one whose predicted miss is within BoostbackGlideMissKm goes straight to the glide with its engine off, keeping its propellant for the landing.</summary>
    public double BoostbackSettleFrom = double.NaN;

    /// <summary>A drone-ship booster (optimal return), handed over at separation to its frozen point. It follows the same miss rule as any booster (BoostbackGlideMissKm, BoostbackLargeMissKm); the flag only labels its status.</summary>
    public bool BoostbackGlideOnly;

    /// <summary>
    /// The booster went into the glide while still climbing, with or without a burn, so its miss is judged again at the apex (Boostback, Glide): once its vertical speed turns negative, the miss is re-predicted and the same rules applied as at separation. A booster separated in the air drifts while it turns round, and a miss inside BoostbackGlideMissKm at separation can be well outside it by the top of the arc (2026-11-17). Once per boostback.
    /// </summary>
    public bool BoostbackApexCheckPending;

    /// <summary>The apex recheck is the one burn of a small correction deferred at separation (Boostback, Separation): the booster was still climbing, so it glided to the top of its arc to burn once there rather than twice.</summary>
    public bool BoostbackSmallDeferred;

    /// <summary>
    /// The booster glides with no burn while still climbing, so it flies NOSE FIRST to its apex - the attitude it separated in, the least drag it has - and turns to its glide attitude there, where the air is thin (Boostback, Glide). Turning round low down, side-on to thick air, threw a booster 7 to 10 km short and cost it its landing (2026-11-17). Every prediction of its coast models the same (DragCoastSystem.ClimbNoseFirst). Not after a boostback burn: that booster glides as before.
    /// </summary>
    public bool BoostbackClimbHold;

    /// <summary>When a long turn to the burn last said what it waits on, sim time (Boostback, Rotation).</summary>
    public double BoostbackWaitLogAt = double.NegativeInfinity;

    // Separating a drone-ship booster on its live impact (DroneShipSeparation).
    /// <summary>The drone-ship booster next to separate, by root InstanceId, and its own aero, swept once when its reserve arms.</summary>
    public uint DroneShipAeroRoot;
    public AdvancedFlightComputer.Features.Guidance.KsaAeroSweep.Result DroneShipAero { get => KsaAeroSweep.Latest(_droneShipAero); set => _droneShipAero = value; }
    private KsaAeroSweep.Result _droneShipAero; // Read through KsaAeroSweep.Latest, as Aero.
    /// <summary>The drone-ship booster's sweep while it runs on its own thread, or null; and whether one was started for DroneShipAeroRoot, so a failed one is not started again every step.</summary>
    public bool DroneShipAeroTried;
    public AdvancedFlightComputer.Features.Guidance.KsaAeroSweep.Job DroneShipAeroJob;
    /// <summary>When the live impact was last predicted, sim time; how far the ship lay beyond it along the ground track then, m, and when; and how far off the ship it was, m.</summary>
    public double DroneShipCueAt = double.NegativeInfinity;
    public double DroneShipLastD = double.NaN;
    public double DroneShipLastT = double.NaN;
    public double DroneShipMissM = double.NaN;
    /// <summary>How fast the impact closes on the ship, m/s along the ground track, smoothed for the countdown: negative while it closes.</summary>
    public double DroneShipRate = double.NaN;

    // The countdown to the next separation (SeparationCountdown): seconds when last taken, sim time it was taken, and the drain it is measured on.
    public double SeparationInS = double.NaN;
    public double SeparationTakenAt = double.NegativeInfinity;
    internal AdvancedFlightComputer.Features.Ui.Logic.DrainRate SeparationDrain = new();
    public AdvancedFlightComputer.Guidance.Numerics.Dual[] DroneShipScratch;

    /// <summary>Distance to BoostbackClearOf at the split, m, and how far it has opened since, the gauge's readout.</summary>
    public double BoostbackClearFromM, BoostbackClearGapM;

    /// <summary>
    /// How fast the commanded attitude turns during the rotation and entry slews,
    /// deg/s. Unlike the ascent's MaxSlewDegS this is not a guard against a
    /// discontinuity - it IS the manoeuvre, and it is the rate the vehicle will
    /// actually fly the flip at, so it wants to be inside what the RCS and gimbals can
    /// hold rather than merely above what guidance asks for.
    /// </summary>
    public double BoostbackSlewDegS = 30.0;

    // Live boostback state.

    /// <summary>Attitude held through the settling burn, latched at the BOOSTBACK verb. A fixed
    /// inertial direction rather than a live reading, so the hold is a hold and the
    /// rotation has something continuous to slew from.</summary>
    public double3 BoostbackHoldDir;

    /// <summary>Correction still to fly, m/s, and the rocket-equation burn time that
    /// buys it at full throttle and the current ambient pressure. Tgo is NaN when the
    /// vehicle has no usable engine model.</summary>
    public double BoostbackDvGo;
    public double BoostbackTgo;

    /// <summary>
    /// The plan has stopped being re-solved and the last second runs open loop. See
    /// Guidance/Boostback.cs (BoostbackLockTgo) for why there is a tail at all.
    ///
    /// NOTHING IS LATCHED WITH IT. The last plan's steering law is still evaluated at
    /// the elapsed time, so the command keeps turning through cutoff, and the plan's own
    /// clock ends the burn. BoostbackAccumDv beside it is the dV actually SENSED over
    /// the tail, integrated from the thrust the lit engines are producing at this
    /// altitude - a measurement of whether the engine matches the model the plan was
    /// built on, which is the first thing that would explain a burn ending off target.
    /// </summary>
    public bool BoostbackLocked;
    public double BoostbackAccumDv;

    /// <summary>Sim time the burn is abandoned at regardless, sized off the burn time
    /// predicted at ignition. The closed loop has no convergence guarantee, and nothing
    /// else in it ever says stop.</summary>
    public double BoostbackBurnLimit = double.PositiveInfinity;

    /// <summary>Previous step's target direction and the low-passed rate differenced
    /// from it - the feedforward published to the flight computer.</summary>
    public double3 BoostbackPrevWant;
    public bool BoostbackPrevWantValid;
    public double3 BoostbackWantRate;

    /// <summary>What the step wants the engine at. Applied in ApplyAutopilot, which is
    /// where writes to _manualControlInputs reach the sim.</summary>
    public double BoostbackThrottle;
    public bool BoostbackEngineOn;

    // Boostback glide: a PID on the coast impact point, steering the angle of attack. See Guidance/BoostbackGlide.cs.
    //
    // The PID asks for the impact to move back towards the site at (Kp miss + Ki integral + Kd rate) / tgo; the impact Jacobian turns that into lift, and the measured lift curve turns the lift into an angle. The defaults are the ones flat-earth closed-loop runs through a lifting aero model settled on.

    /// <summary>Proportional gain, dimensionless: Kp * miss / tgo^2 is the lateral acceleration asked for. 3 is the textbook zero-effort-miss law; 5 holds up better when the attitude lags the command.</summary>
    public double GlideKp = 15.0;

    /// <summary>Integral gain, 1/s. Off by default - over a long glide the integral of a shrinking miss becomes a stale bias.</summary>
    public double GlideKi = 0.0;

    /// <summary>Derivative gain, s, on the low-passed rate the miss is changing at.</summary>
    public double GlideKd = 0.0;

    /// <summary>Largest angle of attack the glide commands, degrees off engine-first into the wind.</summary>
    public double GlideMaxAoaDeg = 7.5;

    /// <summary>
    /// The angle of attack the boostback plans the glide at, degrees: every impact prediction - the burn's shot, its cutoff correction, the overlay and the glide PID's own - assumes the vehicle glides at this angle with its lift pointed up the trajectory, which stretches the range so the burn can stop short and save propellant. The PID flies it as its nominal and trims about it. It sits below the maximum so the PID keeps room to trim, and both are small because the aero moment of KSA 5901 can turn a booster at a larger angle of attack. 0 plans the engine-first ballistic coast.
    /// </summary>
    public double GlideNominalAoaDeg = 2.5;

    /// <summary>Miss of the coast impact point from the site, m: along the ground track (positive long) and across it (positive left).</summary>
    public double GlideMissDownM, GlideMissCrossM;

    /// <summary>The miss as a vector on the ground at the site, body-fixed frame, m; its integral, m-s; and its low-passed rate, m/s.</summary>
    public double3 GlidePrevMissCcf, GlideIntCcf, GlideRateCcf;
    public bool GlidePrevValid;

    /// <summary>The commanded tilt of the engine end off the airflow, degrees, as components along the lift-up and lift-left directions, and its size.</summary>
    public double GlideTiltUpDeg, GlideTiltLeftDeg, GlideAoaDeg;

    /// <summary>The attitude trim wound in on top of the commanded tilt so the vehicle flies it despite the attitude loop's lag, degrees, and the tilt actually being flown.</summary>
    public double GlideTrimUpDeg, GlideTrimLeftDeg, GlideFlownAoaDeg;

    /// <summary>Which way the active aero model lifts at the glide's AoA: +1 towards the engine tilt, -1 away from it, 0 not enough to steer with.</summary>
    public int GlideLiftSign;

    /// <summary>Dynamic pressure, Pa, the lateral acceleration asked for, m/s^2, and the time to impact it was sized on, s, at the last update.</summary>
    public double GlideQ, GlideAccelCmd, GlideTgo = double.NaN;

    /// <summary>
    /// The glide's coast prediction as last made (UpdateGlidePid), for the entry burn (#170): the system and options it ran on, its loads (EntryLoads: peaks and the entry interface, times from <see cref="GlideCoastTime"/>), and its
    /// velocity Jacobian, whose null direction the burn thrusts along. Valid only with <see cref="GlideCoastValid"/>.
    /// </summary>
    public AdvancedFlightComputer.Guidance.Numerics.Flight.DragCoastSystem GlideCoastSys;
    public AdvancedFlightComputer.Guidance.Numerics.Flight.ImpactOptions GlideCoastOpt;
    public AdvancedFlightComputer.Guidance.Numerics.Flight.EntryLoads GlideCoastLoads;
    public readonly double[] GlideCoastDG = new double[9];
    public readonly double[] GlideCoastX0 = new double[6];
    public double GlideCoastTime = double.NaN;
    public bool GlideCoastValid;

    /// <summary>Where the entry burn is (BoostbackEntryBurn.cs): none needed or not yet judged, waiting for its time, turning to its direction, lit, or over for this glide.</summary>
    public enum EntryBurnStage { None, Waiting, Pointing, Burning, Done }
    public EntryBurnStage EntryBurn;
    /// <summary>The last sizing: its dv, m/s, and when, s; the thrust direction, CCI; the burn's time and when it lit; the propellant the landing keeps, kg.</summary>
    public double EntryBurnDv = double.NaN, EntryBurnSizedAt = double.NegativeInfinity, EntryBurnTime = double.NaN, EntryBurnLitAt = double.NaN, EntryBurnReserveKg = double.NaN;
    public double3 EntryBurnDir;
    /// <summary>The loads' share of their limits on the last prediction (EntryLimits.Ratio), and what bound.</summary>
    public double EntryBurnRatio = double.NaN;
    public string EntryBurnBinding = "";

    /// <summary>The ground track in CCI, carried through a near-vertical fall from the last step that had one.</summary>
    public double3 GlideHeadingCci;
    public bool GlideHeadingValid;

    /// <summary>Sim time of the last PID update, and the wall-clock tick that throttles it.</summary>
    public double GlideLastUpdate = double.NaN;
    public long GlideTick;

    /// <summary>Sim time of the last glide line written to the game log.</summary>
    public double GlideLogTime = double.NaN;

    // ---- 3-DOF glide-and-burn landing (Modes/ThreeDof.cs; its console page is Ui/Gauges/ThreeDofGauge.cs) ----

    /// <summary>Where this craft's 3-DOF landing is: idle, gliding on the plan (or the PID glide while it has none), burning, or ended.</summary>
    public GuidanceWindow.ThreeDofPhase ThreeDofPhase;

    /// <summary>The page's Engage, consumed by the next step (draw-time writes do not reach the sim), and the sim time of the last step.</summary>
    public bool ThreeDofEngagePending;
    /// <summary>The last engage of entry guidance waits for the aero sweep it started, so the request stays pending (a reloaded craft has no sweep yet).</summary>
    public bool ThreeDofAeroWaiting;

    /// <summary>The console's BOOSTBACK commit, taken by the next guidance step, because the aero sweep it forces must run where no worker steps the vehicle.</summary>
    public bool BoostbackEngagePending;
    public double ThreeDofLastStep;
    public double ThreeDofLogTime = double.NaN;

    /// <summary>Take a boostback glide over automatically once the air's dynamic pressure reaches <see cref="ThreeDofEngageQkPa"/>, or its predicted time to impact falls under <see cref="ThreeDofEngageTgoS"/>.</summary>
    public bool ThreeDofFromGlide = true;

    /// <summary>
    /// The glide's predicted time to impact, s, at which the 3-DOF takes it over. The PID glide flies on until the first plan.
    /// 45 s rather than the 90 it started at, which engaged 90-115 km up: the PID glide holds the entry well enough, and the cold solve from up there is the fragile one - offline (--3dof-far) it gives up from 4 of 15 starts at 69-107 km and from none below 50 km.
    /// </summary>
    public double ThreeDofEngageTgoS = 45.0;

    /// <summary>
    /// The dynamic pressure, kPa, at which entry guidance takes over a falling boostback glide (past its apex): where the air begins to matter, so entry guidance flies all of the descent where it does and the boostback's glide only holds its planned angle above. 1 kPa is about 37 km on the 2026-11-20 return. Offline (--3dof-far) entry's cold solve converges from every start at 50 km and below. 0 for the time to impact alone (ThreeDofEngageTgoS, also the backstop).
    /// </summary>
    public double ThreeDofEngageQkPa = 1.0;

    /// <summary>The dynamic pressure, kPa, at which entry guidance engages on standby ahead of taking the glide at ThreeDofEngageQkPa: it plans from here, so the take-over finds a plan ready, while the craft holds the planned glide. 0, or above ThreeDofEngageQkPa, for none.</summary>
    public double ThreeDofStandbyQkPa = 0.5;

    /// <summary>Entry guidance is on standby (ThreeDofStandbyQkPa): planning, the craft holding the planned glide, until the air reaches ThreeDofEngageQkPa.</summary>
    internal bool ThreeDofStandby;

    /// <summary>Steer the boostback glide on its impact prediction's miss (the PID). Off by default: above where entry guidance takes over the air is too thin for it to matter, and the prediction, which knows nothing of what the fins push, made the glide swing (2026-11-20). Off holds the glide the boostback planned.</summary>
    public bool GlideSteerMiss = false;

    /// <summary>Hand the landing burn to 6-DOF for its last seconds, for its rotational model of the final flare: the 3-DOF's horizon collapses there and its re-solves start being refused. On by default.</summary>
    public bool ThreeDofSixDofHandover = true;

    /// <summary>Set once the burn is inside the hand-over time with 6-DOF not ready yet, so that is logged once.</summary>
    public bool ThreeDofSixDofWaiting;
    public bool ThreeDofBurnSolveFault;
    public bool ThreeDofEmergencyBrake;
    public (string Status, bool Warning) ThreeDofTouchdownHandoff;
    public double SixDofEntryBlendStart = double.NaN;
    public double SixDofEntryBlendThrottle;

    /// <summary>Hand over with this much of the 3-DOF burn plan left, s. By time rather than speed: a light booster falls slower than any useful hand-over speed, and 6-DOF, with no coast and no drag model, cannot fly a long burn (see ThreeDof.cs).</summary>
    public double ThreeDofSixDofTimeS = 30.0;

    /// <summary>The live guidance, its solver thread, its model corrections and its nominal model, or null before the first solve.</summary>
    public AdvancedFlightComputer.Guidance.Scvx.ThreeDof.Guidance3Dof ThreeDofGuidance;
    public Ksa3DofWorker ThreeDofWorker;

    internal void CancelEntrySolve()
    {
        ThreeDofWorker?.Dispose();
        ThreeDofWorker = null;
    }
    public AdvancedFlightComputer.Guidance.Scvx.ThreeDof.AeroScaleEstimator ThreeDofEstimator;
    public AdvancedFlightComputer.Guidance.Scvx.ThreeDof.KsaPointMassModel ThreeDofNominal;

    /// <summary>Sim time of the last re-solve dispatched, of the last cold-solve attempt, and of the velocity sample the acceleration is differenced from.</summary>
    public double ThreeDofLastUpdate = double.NegativeInfinity, ThreeDofColdTime = double.NegativeInfinity;
    public double ThreeDofAccelTime = double.NaN;
    public double3 ThreeDofAccelVelocity;

    /// <summary>The last non-gravitational acceleration entry guidance measured, site frame, m/s^2 - what its estimator compares with the model - for the per-step log. Zero before the first.</summary>
    public double3 ThreeDofMeasuredAccel;

    /// <summary>
    /// A returning booster's roll reference, body-fixed (CCF): the wing direction up x d, level to the local horizon and square to the track to its site from where the booster is now, turned to follow that at a limited rate and held still near the site (GuidanceWindow.ReturnRollRefCci and UpdateReturnRollRef say why). The body's +y is held along its part square to the axis, wings level to the local vertical (KsaPointMassModel.RollRef). Zero until set; and the sim time it was last moved.
    /// </summary>
    public double3 ReturnRollRefCcf;
    internal double ReturnRollRefAt = double.NegativeInfinity;

    /// <summary>
    /// Roll entry guidance's glide to the nearest roll at which the air's rolling moment is zero and restoring (GuidanceWindow.UpdateGlideRoll), under AFC's own attitude controller. OFF by default since 2026-11-20: on 2stage_KSAero no roll trims (the rolling moment is a near-constant bias), and the search only wandered; the glide flies wings level to the local vertical, as before. The offset it has turned the held wing direction by, rad, about the engine-first axis (ReturnRollRefCci); when it last chose; and the air's rolling moment at the held roll and at the one it heads for then, N m.
    /// </summary>
    public bool ThreeDofLeastRollMoment = false;

    /// <summary>Fly the boostback's glide with AFC's own attitude controller too, while the engine is off (ThreeDofOwnAttitude switches both). On by default.</summary>
    public bool BoostbackGlideOwnAttitude = true;

    /// <summary>The glide's held wing direction, site frame, at its last roll choice (UpdateGlideRoll): touchdown guidance lands with its wings there (TerminalAttitude). Zero for none; a later glide of the same craft replaces it.</summary>
    internal double3 GlideWingSite;
    internal double ReturnRollOffsetRad;
    /// <summary>Whether the glide's held wing is the catch's this cycle (Autopilot.CatchGlideWing).</summary>
    internal bool CatchWingHeld;
    /// <summary>The glide's banked wing as last steered, CCF, and when (Autopilot.BankedGlideWing).</summary>
    internal double3 GlideBankWingCcf;
    internal double GlideBankAt = double.NegativeInfinity;
    internal double GlideRollAt = double.NegativeInfinity;
    internal double GlideRollMomentNm = double.NaN, GlideRollBestNm = double.NaN;

    /// <summary>Hold a returning booster at the fixed roll (ReturnRollRefCcf) through the boostback and entry guidance, so the body-axis aero table applies. On by default.</summary>
    public bool BoosterRollHold = true;

    /// <summary>Fly a returning booster on the flight computer's Strict attitude profile (30 deg/s, 0.2 deg deadband) from the boostback on; the player's profile comes back on release unless they changed it meanwhile. On by default.</summary>
    public bool BoosterStrictProfile = true;

    /// <summary>The fastest turn entry guidance's plan uses, rad/s (Ksa3DofSetup.PlanRateMax), read when a cold solve starts: also the turn to the burn's opening attitude.</summary>
    public double ThreeDofRateInUse = 10.0 * Math.PI / 180.0;

    /// <summary>Write entry guidance's per-step log (EntryLog) to navbox-logs. On while the lift offset is investigated; touchdown guidance's log has its own switch, SixDofLogging, on by default too.</summary>
    public bool EntryLogging = true;

    /// <summary>The cross-flow bias entry guidance has learned, as an acceleration at the craft's last measured state, m/s^2: a readout.</summary>
    public double ThreeDofBiasAccel;

    /// <summary>
    /// The command as last sent, site frame, which the guidance anchors each new plan's opening attitude on, and the plan being flown.
    /// </summary>
    public double3 ThreeDofCommandLocal;
    public AdvancedFlightComputer.Guidance.Scvx.ThreeDof.Plan3Dof ThreeDofPlan;

    /// <summary>
    /// The glide plan of a guidance entry guidance dropped (GuidanceWindow.Drop3Dof), flown open loop while the cold solve that replaces it runs, until this sim time: its ignition lock, which a plan from a dropped guidance must not reach. NaN while ThreeDofPlan is the live guidance's own.
    /// </summary>
    internal double ThreeDofKeptPlanUntil = double.NaN;

    /// <summary>The same command in CCI, before the attitude trim: what the low-pass and the slew guard step from. CommandDir is this plus the trim, which is what the flight computer points. Zero until entry guidance has sent one.</summary>
    public double3 ThreeDofPlanCommandCci;

    /// <summary>
    /// Wind the difference between the attitude entry guidance asks for and the one flown into the command it sends, as the boostback glide does (GlideTrackGain). The plan assumes the angle of attack it asks for is the one flown; a craft that holds a steady offset - the stock attitude controller leaves one inside its deadband, and an unstable airframe pushes it to one side of it - flies lift the plan did not count. On by default.
    /// </summary>
    public bool ThreeDofTrim = true;

    /// <summary>
    /// Fly entry guidance's glide with AFC's own attitude controller (AttitudeController): a feedforward of the air's moment from the sweep's tables plus filtered PD feedback and a slow integral, shared between the control surfaces and the RCS in one programme that spends the RCS only on what the fins cannot give, with an optional deadband (0, off, by default) inside which only the feedforward and integral fly. Off points the craft through the stock flight computer, as before 2026-11-20, which fired the RCS every way against the air it knows nothing of. The controller's natural frequency, rad/s, and its deadband, degrees.
    /// </summary>
    public bool ThreeDofOwnAttitude = true;
    /// <summary>RETRO BURN's glide flies orbital entry's attitude control: the authority-aware capture, each axis owned by the flaps or the RCS, and the RCS on the stock flight computer's phase plane (AttitudeController). Off flies the joint flap and RCS programme as before.</summary>
    public bool ThreeDofNewAttitude = true;
    /// <summary>The band the RCS holds an axis in under NEW ATTITUDE CONTROL, deg (stock's Balanced 1 deg).</summary>
    public double ThreeDofRcsDeadbandDeg = 1.0;
    public double AttitudeBandwidthRadS = 1.0;
    public double AttitudeDeadbandDeg = 0.0;

    /// <summary>Whether AFC's own attitude controller flew the last step (Autopilot.FlyOwnAttitude), so its actuators are let go when it stops.</summary>
    internal bool OwnAttitudeFlying;

    /// <summary>Whether touchdown guidance flew the craft's fins (SixDof.FlyPlanFins), so they are sent home when it stops.</summary>
    internal bool TouchdownFinsFlown;
    internal Vehicle OwnAttitudeVehicle;

    /// <summary>The trim added to the command, CCI, radians across the airflow: a small rotation off the planned attitude. Zero outside the glide on a plan, and faded out once the engine lights.</summary>
    public double3 ThreeDofTrimCci;

    /// <summary>Time constant of the low-pass the plan's attitude and throttle reach the vehicle through, s; 0 switches it off. 0.05 s rather than the 0.2 s it started at: a landing burn of two seconds at 5-6 g turned 0.2 s of throttle lag into a 13 m/s climb off the pad (2026-10-08, 16:19).</summary>
    public double ThreeDofSmoothTau = 0.05;

    /// <summary>
    /// Largest turn acceleration the entry guidance plans to, deg/s^2: 0 for the vehicle's own (Ksa3DofSetup.TurnAccelLimit, three quarters of its engine-off RCS authority), negative for no limit. Read when a cold solve starts. A plan held to a turn rate alone changes it instantly: on the 2026-10-09 booster it swung 24 deg at ignition and flicked upright in the last second, at several times the 3-4.6 deg/s^2 the booster has.
    /// </summary>
    public double ThreeDofTurnAccelDegS2 = 0.0;

    /// <summary>The turn acceleration the running entry guidance plans to, deg/s^2, 0 for none: a readout.</summary>
    public double ThreeDofTurnAccelInUse;

    /// <summary>
    /// Highest throttle the plan may use before ignition is committed, and after; the burn tracker may use the rest up to full. Read when a cold solve starts, so a change applies from the next engage. See Guidance3Dof.Settings.GlideThrottleCeiling.
    /// </summary>
    public double ThreeDofGlideCeiling = ThreeDofDefaults.GlideThrottleCeiling;
    public double ThreeDofBurnCeiling = ThreeDofDefaults.BurnThrottleCeiling;

    /// <summary>The burn tracker's position gain (1/s^2), velocity gain (1/s) and largest tilt off the plan's axis (deg). See BurnTracker3Dof.</summary>
    public double ThreeDofTrackKp = ThreeDofTrackDefaults.Kp;
    public double ThreeDofTrackKd = ThreeDofTrackDefaults.Kd;
    public double ThreeDofTrackTiltDeg = ThreeDofTrackDefaults.MaxTiltRad * 180.0 / Math.PI;

    private static readonly AdvancedFlightComputer.Guidance.Scvx.ThreeDof.Guidance3Dof.Settings ThreeDofDefaults = new();
    private static readonly AdvancedFlightComputer.Guidance.Scvx.ThreeDof.BurnTracker3Dof ThreeDofTrackDefaults = new();

    /// <summary>The engine command the burn writes, and what the console shows, with the plan's own throttle beside it: the difference is the tracker's.</summary>
    public bool ThreeDofEngineOn;
    public double ThreeDofThrottle, ThreeDofPlanThrottle;

    /// <summary>The last solve's figures for the page, cached by the step while the solver is idle.</summary>
    public string ThreeDofSolveText = "";
    public bool ThreeDofRefusing;

    public string GlideStatus = "";

    // ---- Orbital entry (Modes/OrbitalEntry.cs; its window is Ui/Gauges/EntryTrajWindow.cs) ----

    /// <summary>The craft's orbital entry: phase, plan, tracker and the ENTRY TRAJ window's history.</summary>
    internal OrbitalEntryState OrbitalEntry = new();

    /// <summary>AEROPASS: orbital entry flies through the air to an orbit with this apoapsis, km, instead of to the site.</summary>
    public bool AeroPass;
    public double AeroPassApKm = 1000.0;
    /// <summary>The planner's pass: the velocity far from the body to come out with, m/s, in place of the apoapsis, and the normal of its plane. Parent CCI axes, zero without one. AEROPASS off drops both.</summary>
    public double3 AeroPassOut, AeroPassNormal;
    /// <summary>Dynamic pressure limit of the entry plan, kPa. 0 is off.</summary>
    public double OrbitalEntryQMaxKPa = 16.0;
    /// <summary>Aerodynamic load limit of the entry plan, g. 0 is off.</summary>
    public double OrbitalEntryGMax = 2.5;
    /// <summary>Stagnation heating limit of the entry plan, kW/m^2 (Sutton-Graves on OrbitalEntryNoseRadiusM). 0 is off.</summary>
    public double OrbitalEntryHeatMaxKWm2 = 440.0;

    /// <summary>How far short of the site, along the bearing to it, bellyflop aims its fall, m: the ground the flip and landing burn will cover after it. For a catch with an open side, how far out on the tower's side (CatchApproachRules.BellyflopAimOffset).</summary>
    public double OrbitalEntryBellyflopAimUprangeM = 50.0;
    /// <summary>BELLYFLOP FOLLOWS TOUCHDOWN: a ground landing's bellyflop moves its aim toward where touchdown guidance's standby plan lights (HandoverAimRules); off, it keeps BELLYFLOP AIM SHORT.</summary>
    public bool BellyflopFollowsTouchdown = true;
    /// <summary>How far short of the site the entry aims its hand-over when RETRO BURN follows it, km (RETRO AIM SHORT).</summary>
    public double OrbitalEntryRetroAimShortKm = 30.0;
    /// <summary>Nose radius for the heating estimate, m.</summary>
    public double OrbitalEntryNoseRadiusM = 1.0;
    /// <summary>Smallest bank the plan uses, deg: side lift kept for the roll reversals.</summary>
    public double OrbitalEntryBankMinDeg = 15.0;
    /// <summary>The crossrange the bank floor is sized for, as a multiple of the site's (EntryConfig.CrossrangeMargin); 0 for no floor.</summary>
    public double OrbitalEntryCrossMargin = 1.0;
    /// <summary>Largest bank the plan uses, deg.</summary>
    public double OrbitalEntryBankMaxDeg = 100.0;
    /// <summary>Largest bank the tracker may command, deg: further than the plan's, with nothing else of its own.</summary>
    public double OrbitalEntryOverbankDeg = 120.0;
    /// <summary>Roll rate the tracker slews at and the plan leaves room for, deg/s.</summary>
    public double OrbitalEntryRollRateDegS = 5.0;
    /// <summary>Hand-over altitude, km, and Mach (airspeed over the sea-level speed of sound, as the aero tables use).</summary>
    public double OrbitalEntryHandoverAltKm = 38.0;
    public double OrbitalEntryHandoverMach = 5.0;
    /// <summary>Fly the terminal descent from the hand-over with bellyflop (docs/guidance/bellyflop-design.md): the entry aims at the ground through its predicted fall.</summary>
    public bool OrbitalEntryBellyflop = true;
    /// <summary>Bellyflop hands the craft to touchdown guidance for the flip and the landing burn (BELLYFLOP TO TOUCHDOWN): its standby solves from OrbitalEntryBellyflopTouchdownS before bellyflop's plan reaches the ground, and takes the craft a second before its plan turns away from bellyflop's attitude (SixDofTurnAwayDue).</summary>
    public bool OrbitalEntryBellyflopTouchdown = true;
    public double OrbitalEntryBellyflopTouchdownS = 45.0;
    /// <summary>The Mach bellyflop starts solving from, in the background.</summary>
    public double OrbitalEntryBellyflopArmMach = 10.0;
    /// <summary>Bellyflop's largest pitch from belly-first, deg.</summary>
    public double OrbitalEntryBellyflopAngleMaxDeg = 20.0;
    /// <summary>Bellyflop's largest pitch nose up from belly-first, deg: the entry's own attitude and a little more, so it can take over from the entry and glide on.</summary>
    public double OrbitalEntryBellyflopPitchUpDeg = 55.0;
    /// <summary>Bellyflop's largest bank from belly-first, deg.</summary>
    public double OrbitalEntryBellyflopBankMaxDeg = 45.0;
    /// <summary>Seconds between bellyflop's re-solves.</summary>
    public double OrbitalEntryBellyflopResolveS = 1.0;
    /// <summary>Drag at which the tracker takes hold, m/s^2. Above it the craft holds its entry attitude lift-up.</summary>
    public double OrbitalEntryStartDragMs2 = 0.02;
    /// <summary>Take hold as soon as the craft is below the top of the air.</summary>
    public bool OrbitalEntryEngageInAir = true;
    /// <summary>Time constant of the low-pass on the commanded vertical L/D, s.</summary>
    public double OrbitalEntrySmoothS = 0.0;
    /// <summary>Fly the pitch-trim angle of attack at each Mach (from the belly-first sweep); off flies OrbitalEntryAoaDeg throughout. Off by default, flying 55 deg for every craft, for now (2026-11-25, the user's call); the flap re-trim (RetrimWithFlaps) is skipped with it.</summary>
    public bool OrbitalEntryTrimAoa = false;
    /// <summary>Preferred (and fallback) angle of attack from nose-first, deg, and the band a trim must lie in.</summary>
    public double OrbitalEntryAoaDeg = 55.0;
    public double OrbitalEntryAoaMinDeg = 40.0;
    public double OrbitalEntryAoaMaxDeg = 70.0;
    /// <summary>Which body axis is the belly: 0 the craft's own (+Z), then -Z, +Z, -Y, +Y, and 5 the best of the four by the sweep.</summary>
    public double OrbitalEntryBellyAxis = 0.0;

    /// <summary>HAND FLYING (HandFlying): the PILOT panel's choice, AFC flying the pitch, yaw and roll keys through its own attitude controller, and the share of the craft's turning authority the keys ask for (RATE 30 / 50 / 95 %). For this game session.</summary>
    public bool HandFlyAfc;
    public double HandFlyShare = 0.5;

    /// <summary>
    /// The craft's belly side (KsaAeroSweep.BellyAxes index) from BELLY AXIS: orbital entry's once it has chosen one; else 0 is the craft's own belly, +Z (index 1) - -Z had it upside down, and every flight set 2 by hand (2026-11-21); 1 to 4 name a side; 5 lets the sweep choose: -1 with <paramref name="chooseAny"/>, else the side chosen before, if any. Every whole-craft sweep is taken on this side (KsaAeroSweep.TryStart), never on one guessed from the air.
    /// </summary>
    public int BellySideWanted(bool chooseAny = false)
    {
        if (!chooseAny && OrbitalEntry?.BellyIndex >= 0)
            return OrbitalEntry.BellyIndex;
        int choice = (int)System.Math.Round(OrbitalEntryBellyAxis);
        if (choice is >= 1 and <= 4)
            return choice - 1;
        if (choice == 5)
            return chooseAny ? -1 : AeroBellySide;
        return 1;
    }
    /// <summary>Seconds between re-solves.</summary>
    public double OrbitalEntryResolveS = 2.0;
    /// <summary>Natural frequency of the drag-tracking loop, rad/s: higher pulls the drag onto the plan's faster.</summary>
    public double OrbitalEntryTrackOmega = 0.03;
    /// <summary>The least drag the tracker's gains are taken at, m/s^2 (EntryConfig.GainDragFloor).</summary>
    public double OrbitalEntryGainDragFloor = 10.0;
    /// <summary>The tracker's measurement filter on drag and sink rate, s (EntryConfig.MeasureSmoothS).</summary>
    public double OrbitalEntryMeasureSmoothS = 4.0;
    /// <summary>The tracker's bank slew while tracking, deg/s; reversals use OrbitalEntryRollRateDegS.</summary>
    public double OrbitalEntryTrackRollRateDegS = 5.0;
    /// <summary>Weight keeping the plan in the middle of the corridor, against the heat load that pushes it to the high-energy edge.</summary>
    public double OrbitalEntryCorridorWeight = 1.0;
    /// <summary>The heading error to the site at which the bank reverses, deg, narrowing below 2 km/s.</summary>
    public double OrbitalEntryReversalBandDeg = 5.0;
    /// <summary>Take orbital entry guidance at the end of a DEORBIT ONLY burn.</summary>
    public bool OrbitalEntryAfterDeorbit = true;
    /// <summary>Time that DEORBIT ONLY burn so the site sits at OrbitalEntryAimFraction of the corridor at the start of the air (OrbitalEntryAim).</summary>
    public bool OrbitalEntryAimDeorbit = true;
    /// <summary>LAND NOW's GLIDE row: FLIP LANDING (orbital entry's bellyflop, then touchdown guidance) instead of RETRO BURN (the 3-DOF glide and landing burn, then touchdown guidance).</summary>
    public bool LandFlip;
    /// <summary>The GLIDE row after an orbital entry (DEORBIT, ENTRY/BRAKING): FLIP LANDING, else RETRO BURN.</summary>
    public bool EntryFlip = true;
    /// <summary>What the orbital entry that flies or is next hands to, set by the LAND page from the way it engages: LAND NOW's FLIP LANDING, or the entry's own GLIDE row. Not kept.</summary>
    public bool OrbitalEntryFlip = true;
    /// <summary>Where in the corridor the site is aimed: 0 at its short end (most drag), 1 at its long end (the glide).</summary>
    public double OrbitalEntryAimFraction = 0.5;
    /// <summary>The farthest the site may sit off the pass's ground track, km.</summary>
    public double OrbitalEntryAimCrossMargin = 1.1;
    /// <summary>How far ahead the aimed burn is searched for, h.</summary>
    public double OrbitalEntryAimHorizonH = 24.0;
    /// <summary>Fly the entry attitude with AFC's own attitude controller; off steers through the stock flight computer.</summary>
    public bool OrbitalEntryOwnAttitude = true;
    /// <summary>Let AFC's own attitude controller fire the RCS during orbital entry; off flies on the surfaces alone.</summary>
    public bool OrbitalEntryUseRcs = true;
    /// <summary>The phase-plane RCS's angle band in orbital entry, deg, whole width (the stock flight computer's Balanced is 1): on the RCS's own axes; three times it on the flaps' as their backup.</summary>
    public double OrbitalEntryRcsDeadbandDeg = 4.0;

    #region Status texts and their marks

    private string _error = "", _status = "", _landingStatus = "", _boostbackStatus = "", _threeDofStatus = "";

    public string Error { get => _error; set { _error = value; ErrorSeverity = Severity.Info; } }
    public string Status { get => _status; set { _status = value; StatusSeverity = Severity.Info; } }
    public string LandingStatus { get => _landingStatus; set { _landingStatus = value; LandingSeverity = Severity.Info; } }
    public string BoostbackStatus { get => _boostbackStatus; set { _boostbackStatus = value; BoostbackSeverity = Severity.Info; } }
    public string ThreeDofStatus { get => _threeDofStatus; set { _threeDofStatus = value; ThreeDofSeverity = Severity.Info; } }

    internal Severity ErrorSeverity { get; private set; }
    internal Severity StatusSeverity { get; private set; }
    internal Severity LandingSeverity { get; private set; }
    internal Severity BoostbackSeverity { get; private set; }
    internal Severity ThreeDofSeverity { get; private set; }

    internal void WarnError(string text) { Error = text; ErrorSeverity = Severity.Warning; }
    internal void DiagError(string text) { Error = text; ErrorSeverity = Severity.Diag; }
    internal void FailError(string what, string text) { MarkFailure(what, text); Error = text; ErrorSeverity = Severity.Error; }

    internal void WarnStatus(string text) { Status = text; StatusSeverity = Severity.Warning; }
    internal void DiagStatus(string text) { Status = text; StatusSeverity = Severity.Diag; }
    internal void FailStatus(string what, string text) { MarkFailure(what, text); Status = text; StatusSeverity = Severity.Error; }

    internal void WarnLanding(string text) { LandingStatus = text; LandingSeverity = Severity.Warning; }
    internal void DiagLanding(string text) { LandingStatus = text; LandingSeverity = Severity.Diag; }
    internal void FailLanding(string what, string text) { MarkFailure(what, text); LandingStatus = text; LandingSeverity = Severity.Error; }

    internal void WarnBoostback(string text) { BoostbackStatus = text; BoostbackSeverity = Severity.Warning; }
    internal void DiagBoostback(string text) { BoostbackStatus = text; BoostbackSeverity = Severity.Diag; }
    internal void FailBoostback(string what, string text) { MarkFailure(what, text); BoostbackStatus = text; BoostbackSeverity = Severity.Error; }

    internal void WarnEntry(string text) { ThreeDofStatus = text; ThreeDofSeverity = Severity.Warning; }
    internal string ThreeDofHandoffRefusal = "";
    internal EngineController[] SixDofStandbyEngines;

    internal void DiagEntry(string text)
    {
        if (ThreeDofHandoffRefusal.Length == 0)
        {
            ThreeDofStatus = text;
            ThreeDofSeverity = Severity.Diag;
        }
    }

    internal string FailureWhat { get; private set; } = "";

    internal string FailureDetail { get; private set; } = "";

    /// <summary>Tells a failure from an earlier one with the same words. A later step of the same failure keeps its serial.</summary>
    internal int FailureSerial { get; private set; }

    // One marked failure stands at a time, so an older one fades to a warning. The Fail methods set their own mark after this call.
    private void MarkFailure(string what, string detail)
    {
        if (what != FailureWhat)
            FailureSerial++;
        FailureWhat = what;
        FailureDetail = detail;
        if (ErrorSeverity == Severity.Error) ErrorSeverity = Severity.Warning;
        if (StatusSeverity == Severity.Error) StatusSeverity = Severity.Warning;
        if (LandingSeverity == Severity.Error) LandingSeverity = Severity.Warning;
        if (BoostbackSeverity == Severity.Error) BoostbackSeverity = Severity.Warning;
    }

    internal void ClearStatusLines()
    {
        Error = Status = LandingStatus = BoostbackStatus = ThreeDofStatus = "";
        FailureWhat = FailureDetail = "";
    }

    #endregion

    // Weak keys keep this table from retaining vehicles after they are unloaded.
    private static readonly ConditionalWeakTable<Vehicle, VehicleAutopilotState> Table = new();

    /// <summary>State for this vehicle, created on first use.</summary>
    public static VehicleAutopilotState For(Vehicle vehicle) => Table.GetOrCreateValue(vehicle);

    /// <summary>Looks up existing state without creating it for an untouched vehicle.</summary>
    public static bool TryGet(Vehicle vehicle, out VehicleAutopilotState state)
    {
        state = null;
        return vehicle != null && Table.TryGetValue(vehicle, out state);
    }

    // Lifecycle cleanup needs a stable list while it releases resources and removes entries.
    internal static KeyValuePair<Vehicle, VehicleAutopilotState>[] Snapshot()
    {
        var states = new List<KeyValuePair<Vehicle, VehicleAutopilotState>>();
        foreach (var entry in Table)
            states.Add(entry);
        return states.ToArray();
    }

    internal static void Remove(Vehicle vehicle) => Table.Remove(vehicle);
}
