#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System.Collections.Generic;
using AdvancedFlightComputer.Guidance.Scvx.Bellyflop;
using AdvancedFlightComputer.Guidance.Scvx.OrbitalEntry;
using Brutal.Numerics;

/// <summary>
/// One craft's orbital entry: what the mode (Modes/OrbitalEntry.cs) keeps between steps and what the ENTRY TRAJ window reads. The settings themselves are fields on <see cref="VehicleAutopilotState"/> (OrbitalEntry*), so the console's setting rows and the craft's saved settings find them.
///
/// The planner runs on <see cref="Worker"/>; the step reads only the plan the worker published (<see cref="Plan"/>), which is immutable once set.
/// </summary>
public sealed class OrbitalEntryState
{
    public GuidanceWindow.OrbitalEntryPhase Phase;
    public bool EngagePending;
    public bool StopPending;

    /// <summary>The roll reference the attitude command flies with: body +y in CCI, from the bank and the belly axis.</summary>
    public double3 RollRefCci;

    /// <summary>Last step's attitude target (nose, roll reference) and the target's turning rate, CCI rad/s, filtered: the attitude controller's rate feedforward.</summary>
    public double3 PrevNoseCci, PrevRollRefCci, TargetRateCci;

    // ---- aero ----
    public KsaAeroSweep.Job AeroJob;
    /// <summary>The second sweep: the belly-first body and surface tables on the side the trim chose (KsaAeroSweep.TryStart's bellySide). Until it lands the attitude flies on the first sweep's tables, with no surfaces belly first.</summary>
    public KsaAeroSweep.Job TablesJob;
    public bool TablesReady;
    /// <summary>The first sweep's belly-first rows on the side flown: the drag, lift and moment the schedule reads, kept when the belly tables replace that sweep.</summary>
    public KsaAeroSweep.BellySweep TrimRows;
    /// <summary>The schedule has been redone with the flaps' reach (RetrimWithFlaps).</summary>
    public bool FlapTrimDone;
    public KsaAeroSweep.Result Aero { get => KsaAeroSweep.Latest(_aero); set => _aero = value; }
    private KsaAeroSweep.Result _aero; // Read through KsaAeroSweep.Latest: a sweep hands its coarse table over first and the fine one after (KsaAeroSweepPasses), so what was set from the coarse one reads the fine one as soon as it is fitted.
    public EntryTrim Trim;
    public string BellyAxisName = "";
    public int BellyIndex = -1;

    // ---- bellyflop: the terminal descent from the hand-over (docs/guidance/bellyflop-design.md) ----
    public readonly BellyflopState Bellyflop = new();

    // ---- planning ----
    public Ksa3DofWorker Worker;
    public volatile EntryPlan Plan;
    public volatile EntryPlanner.Result Pending;
    public double NextSolveAt = double.NegativeInfinity;
    public int Solves, Refusals;
    /// <summary>
    /// BELLYFLOP DIRECT: engaged already past the hand-over (a save in the bellyflop, or a fall through the low air), so the entry is skipped and bellyflop takes the craft at its first plan; until then the attitude the craft had is held (HoldNoseCci, HoldBellyCci), not the entry's angle of attack.
    /// </summary>
    public bool BellyflopDirect;
    /// <summary>The hold after the hand-over asked RETRO BURN for the craft, once: a refusal is not asked again, and the entry holds its attitude.</summary>
    public bool RetroAsked;
    /// <summary>The parachutes were armed at the hand-over (a craft with no engine to land on): they open by themselves at their deploy altitude, and the entry lets go once one does.</summary>
    public bool ChutesArmed;
    public bool HoldLatched;
    public Brutal.Numerics.double3 HoldNoseCci, HoldBellyCci;
    // ---- above orbital speed, and passes through the air (FastEntryStep) ----
    public FastEntry Fast;
    public volatile FastEntry.Command FastCommand;
    public volatile FastEntry.Command FastPending;
    /// <summary>Below orbital speed, with the planner at work. And the planner has taken over.</summary>
    public bool FastBelow, FastDone;
    /// <summary>How far the aim moved along the track for a site out of reach at orbital speed, rad: positive for one too close.</summary>
    public double FastShiftRad;
    /// <summary>AEROPASS: the apoapsis radius to come out with, m, or 0 for a landing. And one of many passes. Set when it engages.</summary>
    public double PassApoapsisM;
    /// <summary>The velocity far from the body and the plane of a pass that the planner set, parent CCI, or zero.</summary>
    public double3 PassOut, PassNormal;
    public bool Passing => PassApoapsisM > 0.0 || PassOut.Length() > 0.0;
    public bool PassMany;

    public string LastRefusal = "";
    public double LastSolveMs;
    public double PredictedStartS = double.NaN;

    /// <summary>The least peak heating this craft can fly on this entry, kW/m^2, and the speed it peaks at (EntryDynamics.LeastPeakHeating), refreshed at each re-plan; NaN until the trim is built. A MAX HEATING under it cannot be held.</summary>
    public double HeatFloorKWm2 = double.NaN, HeatFloorSpeedMs = double.NaN;

    // ---- tracking ----
    public EntryTracker Tracker;
    public EntryTracker.Output Last;
    public double LastStep = double.NaN;
    public double DensityScale = 1.0, LiftToDragScale = 1.0;
    /// <summary>The model's L/D at the angle of attack flown, which <see cref="LiftToDragScale"/> is measured against (EntryTrim.StepLiftToDragScale).</summary>
    public double LiftToDragModelFlown = double.NaN;
    public double DragMs2, LiftToDrag, HdotMs, SpeedMs, AltitudeM, RangeM, CrossrangeM, Mach, AlphaDeg, Energy;
    /// <summary>The game's aero acceleration on the craft this step, CCI, m/s^2, for bellyflop's own force scale; <see cref="AeroAccelKnown"/> false where it could not be read.</summary>
    public double3 AeroAccelCci;
    public bool AeroAccelKnown;
    public int Reversals;

    /// <summary>The site against the corridor at this energy (EntryPlan's short and long ranges): 0 inside, +1 too close (high energy), -1 too far (low energy).</summary>
    public int Reach;
    public double RangeShortM = double.NaN, RangeLongM = double.NaN, GreatCircleM, BankFlownDeg, AlphaFlownDeg, DragModelMs2;
    public double PlanAt = double.NaN;
    public double HeadingErrorDeg;

    /// <summary>Measured drag less the reference, m/s^2, smoothed for the display (the tracker filters its own).</summary>
    public double DragErrorF = double.NaN;

    /// <summary>The ENTRY TRAJ window's fixed axes for this entry, built from its first plan; cleared by a reset so the next entry builds its own.</summary>
    public object TrajLayout;

    /// <summary>Whether the user closed the ENTRY TRAJ pop-out window for this craft's current entry.</summary>
    public bool TrajWindowClosed;

    /// <summary>AFC's attitude controller's last report while it flew the entry (FlyOwnAttitude), for the log.</summary>
    internal AttitudeController.Report Attitude;
    internal bool AttitudeOwn;

    // ---- the TRAJ window's history: one sample a second ----
    public readonly List<TrajSample> Trace = new();
    public double NextTraceAt = double.NegativeInfinity;

    // ---- aiming the deorbit burn (OrbitalEntryAim), kept across the entry's own resets ----
    public sealed class AimCheckSlot { public EntryPlanner.Result Result; }
    public enum AimSteps { None, Search, Check, Ready }
    public AimSteps AimStage;
    public KsaAeroSweep.Job AimJob;
    public KsaAeroSweep.Result AimAero { get => KsaAeroSweep.Latest(_aimAero); set => _aimAero = value; }
    private KsaAeroSweep.Result _aimAero; // Read through KsaAeroSweep.Latest, as Aero.
    public EntryTrim AimTrim;
    public string AimTrimKey = "";
    public EntryModel AimModel;
    public Ksa3DofWorker AimWorker;
    public AimCheckSlot AimCheck;
    public double AimDeparture, AimStartE, AimStartRangeM, AimCrossM, AimShortM, AimLongM, AimTargetM, AimShiftM;
    /// <summary>The least bank the aimed pass's crossrange needs, deg (EntryCrossrange): the aim's corridor's long edge is flown at it, and the check plans with it.</summary>
    public double AimBankFloorDeg;
    public double[] AimStartX;
    /// <summary>The velocity after the aimed burn when the Lambert transfer to the entry point was taken (AimLambert), else null for the horizontal burn.</summary>
    public Brutal.Numerics.double3? AimVelocity;
    /// <summary>The coast from the top of the air to the start of the air, from the search: its range, m, and its time, s.</summary>
    public double AimCoastRangeM, AimCoastS;
    public int AimTries;

    // ---- status ----
    public string Status = "";
    public bool StatusWarn;

    public readonly record struct TrajSample(double SpeedMs, double RangeM, double DragMs2, double DragRefMs2, double BankDeg, double AltitudeM, double Mach);

    public void SetStatus(string text, bool warn = false)
    {
        Status = text;
        StatusWarn = warn;
    }

    public void Reset()
    {
        Bellyflop.Reset();
        Worker?.Dispose();
        Worker = null;
        Plan = null;
        Pending = null;
        Trim = null;
        AeroJob = null;
        TablesJob = null;
        TablesReady = false;
        TrimRows = null;
        FlapTrimDone = false;
        Aero = null;
        BellyAxisName = "";
        BellyIndex = -1;
        NextSolveAt = double.NegativeInfinity;
        Solves = Refusals = 0;
        BellyflopDirect = HoldLatched = RetroAsked = ChutesArmed = false;
        Fast = null;
        FastCommand = FastPending = null;
        FastBelow = FastDone = PassMany = false;
        FastShiftRad = PassApoapsisM = 0.0;
        PassOut = PassNormal = default;
        LastRefusal = "";
        LastSolveMs = 0;
        PredictedStartS = double.NaN;
        HeatFloorKWm2 = HeatFloorSpeedMs = double.NaN;
        Tracker = null;
        Last = default;
        LastStep = double.NaN;
        DensityScale = LiftToDragScale = 1.0;
        LiftToDragModelFlown = double.NaN;
        Reversals = 0;
        Reach = 0;
        RangeShortM = RangeLongM = double.NaN;
        PlanAt = double.NaN;
        Attitude = default;
        AttitudeOwn = false;
        Trace.Clear();
        StopPending = false;
        RollRefCci = default;
        NextTraceAt = double.NegativeInfinity;
        TrajLayout = null;
        TrajWindowClosed = false;
        DragErrorF = double.NaN;
        PrevNoseCci = PrevRollRefCci = TargetRateCci = default;
    }

    public void DisposeAim()
    {
        AimWorker?.Dispose();
        AimWorker = null;
        AimJob = null;
        AimAero = null;
        AimTrim = null;
        AimTrimKey = "";
        AimModel = null;
        AimCheck = null;
        AimVelocity = null;
        AimStage = AimSteps.None;
        AimShiftM = 0;
        AimTries = 0;
    }
}

/// <summary>
/// Bellyflop's part of an orbital entry: solved in the background from BELLYFLOP FROM MACH on its own worker, flown from the hand-over. The step reads only what the worker published.
/// </summary>
public sealed class BellyflopState
{
    public Ksa3DofWorker Worker;
    public readonly BellyflopPlanner Planner = new();
    public volatile BellyflopPlan Plan;
    public volatile BellyflopPlanner.Result Pending;
    /// <summary>The model the published plan was solved with, for the attitude: it carries the bearing yaw is referenced to.</summary>
    public volatile BellyflopModel Model;
    /// <summary>The last plan whose dynamics closed, converged or not: the warm start of the next solve, so a plan refused only because the site is not yet in reach does not leave the next one to start cold.</summary>
    public volatile BellyflopPlan Warm;
    /// <summary>The measured aero force over bellyflop's own model of it at the angles flown, low-passed: the model's force scale. 1 until measured.</summary>
    public double ForceScale = 1.0;
    public bool ForceScaleKnown;
    public double NextSolveAt = double.NegativeInfinity;
    public int Solves, Refusals;
    /// <summary>Refusals since the last plan that converged: past BellyflopColdAfterRefusals the next solve starts cold, not from a plan it cannot follow.</summary>
    public int RefusedInRow;
    public string LastRefusal = "";
    /// <summary>The yaw reference, horizontal in the site frame: the bearing to the site, followed until bellyflop takes over and held from then; a catch's comes round with its nose (CatchFallRules.BearingHeld).</summary>
    public double3 BearingLocal;
    /// <summary>The offset the planner's state takes from the craft's, site frame (GuidanceWindow.BellyflopAimOffset): its aim point's, BELLYFLOP AIM SHORT along the bearing, or on the tower's side of a catch point. Set with each solve, read by touchdown's seed (BellyflopSeedPath).</summary>
    public double3 AimOffsetLocal;
    /// <summary>
    /// The aim offset <see cref="Plan"/> was solved for (BellyflopPlanner.Result.AimOffsetX/Y), site frame; X NaN when not known. AimOffsetLocal moves with each dispatch,
    /// one solve ahead of the plan; touchdown's coast reference (AFC_X_COAST_ON_PATH) takes this one off.
    /// </summary>
    public double3 PlanAimOffset = new(double.NaN, double.NaN, 0.0);
    /// <summary>
    /// BELLYFLOP FOLLOWS TOUCHDOWN (HandoverAimRules): the offset as touchdown's standby plans have moved it, site frame, X NaN until a standby plan first takes it
    /// over from the rule's (GuidanceWindow.BellyflopAimOffsetNow); the sim time of its last step; the next time its progress is logged.
    /// </summary>
    public double3 TouchdownAim = new(double.NaN, double.NaN, 0.0);
    public double TouchdownAimAt = double.NaN;
    public double TouchdownAimLogAt = double.NegativeInfinity;
    /// <summary>The gap between where touchdown's standby plans light and bellyflop's path, smoothed (HandoverAimRules.FilterGap), site frame; X NaN until the first.</summary>
    public double3 TouchdownGap = new(double.NaN, double.NaN, 0.0);
    /// <summary>A catch: the nose turns to the catch's line from here on (CatchDescent.NoseTurnDue); until then it stays on the bearing.</summary>
    public bool CatchNoseTurned;
    /// <summary>The range to go the entry leaves for bellyflop at the hand-over, m: the predicted belly-first fall (EntryConfig.TerminalRangeM).</summary>
    public double TerminalRangeM;
    /// <summary>Bellyflop's reach from the entry plan's hand-over, m of range to go there: its fall held at the reserve's share of the pitch limits nose down and nose up (EntryConfig's reach band). NaN until predicted.</summary>
    public double TerminalShortM = double.NaN, TerminalLongM = double.NaN;
    /// <summary>The falls behind the reach band and the range aimed for, range to go (m) against Mach from the hand-over down: ENTRY TRAJ draws its energy lines and the plan on along them to the site. Null until predicted.</summary>
    public FallCurves Falls;
    public sealed record FallCurves((double RangeM, double Mach)[] Short, (double RangeM, double Mach)[] Long, (double RangeM, double Mach)[] Aim);
    /// <summary>Pitch, bank and yaw flown now, deg (the airflow on the belly), for the log and the status.</summary>
    public double PitchDeg = double.NaN, BankDeg = double.NaN, YawDeg = double.NaN;
    /// <summary>The hand-over to touchdown guidance asked for this step (its log line), taken on the next step ahead of the claim (CheckPendingBellyflopTouchdownHandoff); null for none.</summary>
    public string TouchdownHandoff;
    /// <summary>The pitch, bank and yaw commanded, rad, low-passed off the plans (BellyflopAttitude), and when last stepped; NaN until bellyflop flies.</summary>
    public double CmdAlpha = double.NaN, CmdBeta = double.NaN, CmdPsi = double.NaN, CmdAt = double.NaN;
    /// <summary>The bank limit the flaps' roll trim allowed the last plan, deg (Bellyflop.LimitBellyflopBankToRollTrim); NaN until worked out.</summary>
    public double BankHoldDeg = double.NaN;
    /// <summary>Touchdown's wait for the flaps' tables has been logged (Bellyflop.StepBellyflopTouchdown).</summary>
    public bool SurfaceWaitLogged;
    /// <summary>The landing group chosen on LAND has been switched on, or refused, before touchdown's standby (Bellyflop.StepBellyflopTouchdown).</summary>
    public bool LandingGroupSettled;
    /// <summary>Their rates, rad/s, the filter's second state.</summary>
    public double CmdAlphaRate, CmdBetaRate, CmdPsiRate;
    /// <summary>Touchdown's standby is solving for the flip (StepBellyflopTouchdown).</summary>
    public bool TouchdownStandby;
    /// <summary>Sim time before which a touchdown that refused the flip is not started again.</summary>
    public double TouchdownHandoffRetryAt = double.NegativeInfinity;
    /// <summary>When touchdown's standby last started for the flip, and when it last had a plan the hand-over could take, sim time; NaN for never (the no-plan backstop, Bellyflop.StepBellyflopNoPlanBackstop).</summary>
    public double TouchdownStandbyAt = double.NaN, StandbyReadyAt = double.NaN;
    /// <summary>The catch was waved off for want of a touchdown plan (Bellyflop.StepBellyflopNoPlanBackstop): the forced hand-over stays armed for the divert.</summary>
    public bool NoPlanWavedOff;
    /// <summary>The hand-over asked for is the no-plan backstop's: taken without a ready plan, touchdown guidance carrying on with its cold solve (CheckPendingBellyflopTouchdownHandoff).</summary>
    public bool TouchdownHandoffForced;
    /// <summary>THE HAND-OVER START (GuidanceWindow.BellyflopForecastOrigin): the forecast time touchdown's standby solves from, sim time, NaN for none; and whether
    /// the forecasts have ended for this approach (once ended, never again: from then on every solve is from the craft as measured).</summary>
    public double ForecastAt = double.NaN;
    public bool ForecastEnded;

    public void Reset()
    {
        Worker?.Dispose();
        Worker = null;
        Plan = null;
        PlanAimOffset = new double3(double.NaN, double.NaN, 0.0);
        Pending = null;
        Model = null;
        Warm = null;
        ForceScale = 1.0;
        ForceScaleKnown = false;
        NextSolveAt = double.NegativeInfinity;
        Solves = Refusals = RefusedInRow = 0;
        LastRefusal = "";
        BearingLocal = default;
        TerminalRangeM = 0;
        TerminalShortM = TerminalLongM = double.NaN;
        Falls = null;
        CatchNoseTurned = false;
        TouchdownAim = new double3(double.NaN, double.NaN, 0.0);
        TouchdownAimAt = double.NaN;
        TouchdownAimLogAt = double.NegativeInfinity;
        TouchdownGap = new double3(double.NaN, double.NaN, 0.0);
        PitchDeg = BankDeg = YawDeg = double.NaN;
        TouchdownHandoff = null;
        CmdAlpha = CmdBeta = CmdPsi = CmdAt = double.NaN;
        CmdAlphaRate = CmdBetaRate = CmdPsiRate = 0.0;
        BankHoldDeg = double.NaN;
        SurfaceWaitLogged = false;
        LandingGroupSettled = false;
        TouchdownStandby = false;
        TouchdownHandoffRetryAt = double.NegativeInfinity;
        TouchdownStandbyAt = StandbyReadyAt = double.NaN;
        NoPlanWavedOff = false;
        TouchdownHandoffForced = false;
        ForecastAt = double.NaN;
        ForecastEnded = false;
    }
}
