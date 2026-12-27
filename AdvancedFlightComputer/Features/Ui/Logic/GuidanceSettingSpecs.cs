using System;
using System.Collections.Generic;

namespace AdvancedFlightComputer.Features.Ui.Logic;

/// <summary>
/// The metadata of every guidance input: who it is for, its unit, range, default and help text.
/// Defaults are the field initializers of VehicleAutopilotState, which a harness test checks.
/// The tier arrays let a page count and reset the values it shows.
/// </summary>
internal static class GuidanceSettingSpecs
{
    private const UiTier P = UiTier.Player;
    private const UiTier E = UiTier.Expert;
    private const UiTier T = UiTier.Tuning;

    #region Ascent

    public static readonly SettingSpec PeKm = new("PeKm", "PERIAPSIS", "km", P, 200.0, 0.0, 1e7, "%.1f",
        "Periapsis altitude of the target orbit. A value above APOAPSIS swaps the two.");
    public static readonly SettingSpec ApKm = new("ApKm", "APOAPSIS", "km", P, 420.0, 0.0, 1e7, "%.1f",
        "Apoapsis altitude of the target orbit.");
    public static readonly SettingSpec IncDeg = new("IncDeg", "INCLINATION", "deg", P, 51.6, 0.0, 180.0, "%.1f",
        "Orbit inclination to the equator. A new value resets LAN over the launch site.");
    public static readonly SettingSpec LanDeg = new("LanDeg", "LAN", "deg", P, 250.0, -360.0, 360.0, "%.1f",
        "Longitude of the ascending node. Starts over the launch site, and no reset changes it.");
    public static readonly SettingSpec ArgPeDeg = new("ArgPeDeg", "ARG. OF PE", "deg", E, 0.0, -360.0, 360.0, "%.1f",
        "Argument of periapsis. Used only with FIX ARG. OF PE on.");
    public static readonly SettingSpec ChaseOffsetKm = new("ChaseOffsetKm", "SMA OFFSET", "km", E, 20.0, -1e5, 1e5, "%.1f",
        "Semi-major axis of the chase orbit below the target's.");
    public static readonly SettingSpec MoonTransferPeKm = new("MoonTransferPeKm", "PERIAPSIS AT MOON", "km", P, 100.0, 10.0, 1e6, "%.1f",
        "THEN: the periapsis altitude at the moon that the injection and its corrections aim for. The capture burn makes its orbit there.");
    public static readonly SettingSpec GLimitG = new("GLimitG", "MAX ACCELERATION", "g", P, 4.0, 0.11, 100.0, "%.2f",
        "Acceleration limit of the whole flight with G-LIMIT on. A landing refuses to start at 0.1 g or less.");
    public static readonly SettingSpec TurnStartAltKm = new("TurnStartAltKm", "TURN START ALTITUDE", "km", E, 0.0, 0.0, 1000.0, "%.1f",
        "GRAVITY TURN: lowest altitude the turn starts at. From a pad it never starts before 1.25 times the vehicle's height above it; 0 starts it there.");
    public static readonly SettingSpec TurnRateDegS = new("TurnRateDegS", "TURN RATE", "deg/s", E, 1.0, 0.0, 90.0, "%.2f",
        "GRAVITY TURN: pitch rate of the turn.");
    public static readonly SettingSpec ForceRollDeg = new("ForceRollDeg", "ROLL ANGLE", "deg", E, 180.0, -360.0, 360.0, "%.1f",
        "Roll angle held with FORCE ROLL on.");
    public static readonly SettingSpec ConvexQMaxKpa = new("ConvexQMaxKpa", "MAX Q", "kPa", P, 195.0, 0.0, 1e4, "%.1f",
        "Dynamic pressure limit of the solved climb.");
    public static readonly SettingSpec FairingAltitudeKm = new("FairingAltitudeKm", "FAIRING CLEARANCE", "km", P, 30.0, 0.0, 250.0, "%.1f",
        "Minimum whole-vehicle terrain clearance for automatic fairing release in air.");
    public static readonly SettingSpec FairingQKpa = new("FairingQKpa", "FAIRING RELEASE Q", "kPa", P, 3.0, 0.0, 50.0, "%.1f",
        "Fairing release requires this dynamic pressure or less on the falling side of max Q.");
    public static readonly SettingSpec ConvexThrottleMinPct = new("ConvexThrottleMinPct", "MIN THROTTLE", "%", E, 80.0, 0.0, 100.0, "%.0f",
        "Lowest throttle of the solved climb on a liquid stage. Solid stages stay at full thrust.");
    public static readonly SettingSpec ConvexQAlphaMax = new("ConvexQAlphaMax", "MAX Q-ALPHA", "Pa rad", T, 3500.0, 0.0, 1e7, "%.1f",
        "Limit of dynamic pressure times angle of attack for the solved climb.");
    public static readonly SettingSpec ConvexHandoverAltKm = new("ConvexHandoverAltKm", "UPFG FROM", "km", T, 80.0, 0.0, 1e4, "%.1f",
        "Altitude of the handover from the solved climb to UPFG. The ascent never waits above 75 % of the target periapsis, on any body, so a low orbit still hands over.");

    public static readonly BoolSpec GLimitEnabled = new("GLimitEnabled", "G-LIMIT", P, false,
        "Caps acceleration of the whole ascent at MAX ACCELERATION.");
    public static readonly BoolSpec AutoLaunch = new("AutoLaunch", "AUTO WARP TO WINDOW", P, true,
        "Offers a time warp to the launch window when the launch is armed.");
    public static readonly BoolSpec MatchTargetArgPe = new("MatchTargetArgPe", "COPY TARGET ARG. PE", E, true,
        "Copies the target's argument of periapsis into the chase orbit.");
    public static readonly BoolSpec ArgPeFixed = new("ArgPeFixed", "FIX ARG. OF PE", E, false,
        "Holds periapsis at ARG. OF PE. The insertion moves along the ellipse.");
    public static readonly BoolSpec OptimiseInsertion = new("OptimiseInsertion", "OPTIMIZE INSERTION", E, true,
        "Moves the insertion away from periapsis where that saves delta-v.");
    public static readonly BoolSpec InsertBeforeApoapsis = new("InsertBeforeApoapsis", "INSERT BEFORE APOAPSIS", E, false,
        "Searches for the insertion before apoapsis, not after periapsis.");
    public static readonly BoolSpec FlyConvexAscent = new("FlyConvexAscent", "SOLVED CLIMB", P, true,
        "Flies the solved climb. Off flies the vertical rise and the gravity turn.");
    public static readonly BoolSpec ConvexOptimiseTiming = new("ConvexOptimiseTiming", "SOLVE LIFTOFF", E, true,
        "Sets the liftoff time (with a target, up to 10 minutes from the launch window) or the LAN (no target) for the most mass to orbit. LAUNCH arms for that time and LAN is set to it. Off launches at the window, or now, into the LAN on the page.");
    public static readonly BoolSpec ShowConvexPlan = new("ShowConvexPlan", "PLAN ON MAP", E, true,
        "Draws the solved plan in the map view with SHOW IN MAP on. The FLIGHT PROFILE picture always shows it.");
    public static readonly BoolSpec ForceRoll = new("ForceRoll", "FORCE ROLL", E, true,
        "Holds the ROLL ANGLE during the ascent.");
    public static readonly BoolSpec AscentOwnAttitude = new("AscentOwnAttitude", "AFC ATTITUDE CONTROL", E, true,
        "Steers the ascent with AFC's attitude controller: the gimbals first, RCS for the rest, against the air's moment from the aero tables. Off steers through the stock flight computer.");
    public static readonly BoolSpec AscentAeroControl = new("AscentAeroControl", "STEER WITH FINS", E, false,
        "Lets AFC's attitude controller use the control surfaces on the ascent. Off holds them at rest.");
    public static readonly BoolSpec LaunchDescending = new("LaunchDescending", "DESC NODE", P, false,
        "Launches at the descending node with no target.");

    #endregion

    #region Craft switches

    public static readonly BoolSpec Engage = new("Engage", "AFC MAY STEER", P, true,
        "Lets AFC command attitude. Off ends a mode that holds it.");
    public static readonly BoolSpec AutoStage = new("AutoStage", "AFC MAY USE ENGINES", P, true,
        "Sets whether AFC lights the engines, throttles and stages.");

    #endregion

    #region Boostback

    public static readonly SettingSpec BoostbackSeparationS = new("BoostbackSeparationS", "SETTLING BURN", "s", E, 0.2, 0.0, 60.0, "%.1f",
        "Duration of the settling burn after separation, before the turn.");
    public static readonly SettingSpec BoostbackPitchDeg = new("BoostbackPitchDeg", "MIN PITCH", "deg", E, 0.0, -180.0, 90.0, "%.1f",
        "Lowest pitch of the burn against the horizon. A very negative value switches the shaping off.");
    public static readonly SettingSpec GlideMaxAoaDeg = new("GlideMaxAoaDeg", "GLIDE MAX AoA", "deg", E, 7.5, 0.0, 60.0, "%.1f",
        "Largest angle of attack (AoA) the glide may fly to steer the impact point.");
    public static readonly SettingSpec GlideNominalAoaDeg = new("GlideNominalAoaDeg", "GLIDE PLAN AoA", "deg", E, 2.5, 0.0, 60.0, "%.1f",
        "Angle of attack that every impact prediction assumes for the glide, with the lift pointed up the trajectory. 0 plans an engine-first ballistic coast.");
    public static readonly SettingSpec BoostbackGlideMissKm = new("BoostbackGlideMissKm", "GLIDE ONLY WITHIN", "km", E, 3.0, 0.0, 1e4, "%.1f",
        "A booster whose predicted impact misses its site by no more than this flies no boostback: the glide's lift corrects it. A booster that is still climbing is judged again once it starts to fall, and burns then if its miss has grown past this.");
    public static readonly SettingSpec BoosterCorrectionDvMs = new("BoosterCorrectionDvMs", "BOOSTER CORRECTION", "m/s", E, 100.0, 0.0, 1000.0, "%.0f",
        "Reserve every returning booster keeps for small corrections, on top of its boostback and landing burn, sized into the calculated climb.");
    public static readonly SettingSpec BoostbackLargeMissKm = new("BoostbackLargeMissKm", "LARGE BOOSTBACK FROM", "km", E, 20.0, 0.0, 1e5, "%.0f",
        "A miss beyond this is a large boostback: it settles and turns on the lit engine's gimbal. Between the two it is a small one: no settle, a turn with the engine off, then the burn.");
    public static readonly SettingSpec BoostbackClearanceM = new("BoostbackClearanceM", "CLEARANCE AT SEPARATION", "m", E, 30.0, 0.0, 1e4, "%.1f",
        "Distance the booster coasts, engine off, away from the stage before the settling burn lights.");
    public static readonly SettingSpec BoostbackSlewDegS = new("BoostbackSlewDegS", "SLEW RATE", "deg/s", T, 30.0, 0.0, 360.0, "%.2f",
        "Rotation rate of the turn after separation.");
    public static readonly SettingSpec GlideKp = new("GlideKp", "GLIDE KP", "", T, 15.0, 0.0, 1000.0, "%.3f",
        "Proportional gain of the glide on the miss distance.");
    public static readonly SettingSpec GlideKi = new("GlideKi", "GLIDE KI", "1/s", T, 0.0, 0.0, 1000.0, "%.3f",
        "Integral gain of the glide on the miss distance.");
    public static readonly SettingSpec GlideKd = new("GlideKd", "GLIDE KD", "s", T, 0.0, 0.0, 1000.0, "%.3f",
        "Derivative gain of the glide on the miss distance.");

    #endregion

    #region Landing

    public static readonly SettingSpec SiteLatDeg = new("SiteLatDeg", "LATITUDE", "deg", P, 0.67408, -90.0, 90.0, "%.6f",
        "Latitude of the landing site.");
    public static readonly SettingSpec SiteLonDeg = new("SiteLonDeg", "LONGITUDE", "deg", P, 23.47297, -360.0, 360.0, "%.6f",
        "Longitude of the landing site.");
    public static readonly SettingSpec BrakingAltitudeKm = new("BrakingAltitudeKm", "BRAKING START ALTITUDE", "km", E, 11.0, 0.0, 1e4, "%.1f",
        "Height above the landing site where the braking burn starts.");
    public static readonly SettingSpec DeorbitArrivalDescentDeg = new("DeorbitArrivalDescentDeg", "ARRIVAL ANGLE DOWN", "deg", E, 5.0, 0.0, 30.0, "%.1f",
        "Flight path angle at the braking point while SET DEORBIT ARRIVAL ANGLE is on.");
    public static readonly SettingSpec DescentRate = new("DescentRate", "DESCENT RATE", "m/s", E, 20.0, 0.0, 1e4, "%.1f",
        "Sink rate at the gate.");
    public static readonly SettingSpec LandingVerticalGateM = new("LandingVerticalGateM", "VERTICAL GATE", "m", E, 500.0, 0.0, 1e6, "%.1f",
        "Height above the site where the final vertical approach starts. DEORBIT + LAND with G-FOLD needs 100 m or more.");
    public static readonly SettingSpec DownrangeFactor = new("DownrangeFactor", "DOWNRANGE FACTOR", "", T, 1.2, 0.0, 100.0, "%.3f",
        "The braking burn lights at this multiple of the predicted braking distance.");
    public static readonly SettingSpec AimAltKm = new("AimAltKm", "AIM ALTITUDE", "km", T, 0.1, 0.0, 1e4, "%.2f",
        "Altitude of the high gate above the site.");
    public static readonly SettingSpec GateUprangeKm = new("GateUprangeKm", "GATE UPRANGE", "km", T, 0.0, -1e4, 1e4, "%.1f",
        "Offset of the gate against the approach direction.");
    public static readonly SettingSpec GfoldHandoffTgo = new("GfoldHandoffTgo", "DESCENT FROM", "s", T, 40.0, 0.0, 1e4, "%.1f",
        "Time to the gate at which the braking burn hands over to the powered descent.");
    public static readonly SettingSpec VehicleHeightM = new("VehicleHeightM", "COM ABOVE LEGS", "m", P, 15.0, 0.0, 1e4, "%.1f",
        "Height of the center of mass (COM) above the legs, the reference for on the ground in every landing. Measured while MEASURE COM ABOVE LEGS is on, switch it off to type a value.");
    public static readonly SettingSpec GfoldHoverHandoffAltM = new("GfoldHoverHandoffAltM", "HOVER FROM", "m", P, 10.0, 0.0, 1e5, "%.1f",
        "Height where G-FOLD hands the descent to the hover.");
    public static readonly SettingSpec LandingAccelLimitG = new("LandingAccelLimitG", "MAX BURN ACCEL", "g", E, 3.0, 0.0, 100.0, "%.2f",
        "Largest thrust acceleration in the RETRO BURN and TOUCHDOWN plans, one value for both. 0 switches the limit off.");
    public static readonly SettingSpec LegsDeployBufferS = new("LegsDeployBufferS", "BUFFER", "s", P, 1.0, 0.0, 60.0, "%.1f",
        "Time the legs are fully down before the touchdown. A landing deploys them when its time to the touchdown is DEPLOY TIME plus this: the time of the plan that flies the landing, or without a plan the fall time of the legs to the ground.");
    public static readonly SettingSpec LandingPlanFloorMargin = new("LandingPlanFloorMargin", "PLAN MIN THROTTLE MARGIN", "frac", T, 0.05, 0.0, 0.5, "%.2f",
        "Throttle margin above the real engine minimum in the RETRO BURN and TOUCHDOWN plans, kept for thrust feedback. One value for both, 0 plans on the minimum itself.");

    public static readonly BoolSpec DeorbitArrivalAngleEnabled = new("DeorbitArrivalAngleEnabled", "SET DEORBIT ARRIVAL ANGLE", E, false,
        "Plans the deorbit for a given flight path angle at the braking point.");
    public static readonly BoolSpec LandingGimbalSteers = new("LandingGimbalSteers", "STEER BURN WITH GIMBAL", E, true,
        "Switches RCS off while an engine on a gimbal burns under a landing mode, so that the gimbal alone points the craft. Off leaves RCS as it is. A craft whose gimbals cannot hold both pitch and yaw keeps RCS either way.");
    public static readonly BoolSpec VehicleHeightAuto = new("VehicleHeightAuto", "MEASURE COM ABOVE LEGS", P, true,
        "Measures the COM above the legs from the colliders of the craft, with the legs deployed, and keeps it current.");
    public static readonly BoolSpec ParkIdleEngines = new("ParkIdleEngines", "PARK IDLE ENGINES", P, true,
        "In a landing burn, tilts the gimbals of the engines that are off away from the lit ones, clear of each other. For looks: an engine that is off makes no thrust, and the lit engines steer as before.");
    public static readonly BoolSpec LegsAutoDeploy = new("LegsAutoDeploy", "DEPLOY LEGS IN A LANDING", P, true,
        "A landing that AFC flies deploys every landing leg once, DEPLOY TIME plus BUFFER before the touchdown. A retract or a deploy by hand stands.");

    #endregion

    #region G-FOLD

    public static readonly SettingSpec GfoldGlideSlopeDeg = new("GfoldGlideSlopeDeg", "GLIDE SLOPE", "deg", T, 1.0, 0.0, 90.0, "%.1f",
        "Smallest angle above the horizon the descent may approach the site from.");
    public static readonly SettingSpec GfoldPointingDeg = new("GfoldPointingDeg", "MAX TILT", "deg", T, 90.0, 0.0, 180.0, "%.1f",
        "Largest angle of the thrust from vertical.");
    public static readonly SettingSpec GfoldVMaxMs = new("GfoldVMaxMs", "MAX SPEED", "m/s", T, 500.0, 0.0, 1e5, "%.1f",
        "Speed limit of the planned descent.");
    public static readonly SettingSpec GfoldThrottleMin = new("GfoldThrottleMin", "PLAN MIN THROTTLE", "frac", T, 0.05, 0.0, 1.0, "%.2f",
        "Lowest thrust the solver may plan, as a share of full thrust.");
    public static readonly SettingSpec GfoldThrottleMax = new("GfoldThrottleMax", "PLAN MAX THROTTLE", "frac", T, 0.90, 0.0, 1.0, "%.2f",
        "Highest thrust the solver may plan, as a share of full thrust.");
    public static readonly SettingSpec GfoldSlewReg = new("GfoldSlewReg", "CONTROL SMOOTHING", "weight", T, 0.05, 0.0, 100.0, "%.3f",
        "Weight on thrust changes in the plan. 0 switches it off.");
    public static readonly SettingSpec GfoldIntervalS = new("GfoldIntervalS", "RE-SOLVE EVERY", "s", T, 0.25, 0.0, 60.0, "%.2f",
        "Time between two solves during the descent.");
    public static readonly SettingSpec GfoldNodes = new("GfoldNodes", "SOLVER POINTS", "", T, 50.0, 2.0, 1000.0, "%.0f",
        "Number of points of the planned descent.");
    public static readonly SettingSpec GfoldKp = new("GfoldKp", "TRACK KP", "1/s^2", T, 0.08, 0.0, 100.0, "%.3f",
        "Position feedback gain on the plan.");
    public static readonly SettingSpec GfoldKd = new("GfoldKd", "TRACK KD", "1/s", T, 0.30, 0.0, 100.0, "%.3f",
        "Velocity feedback gain on the plan.");
    public static readonly SettingSpec GfoldSmoothTau = new("GfoldSmoothTau", "COMMAND SMOOTHING", "s", T, 0.15, 0.0, 60.0, "%.2f",
        "Time constant of the command low-pass filter.");
    public static readonly SettingSpec GfoldSolveTimeLimitS = new("GfoldSolveTimeLimitS", "SOLVE TIME LIMIT", "s", T, 0.040, 0.0, 60.0, "%.3f",
        "Time limit of one solve. 0 means no limit.");

    #endregion

    #region Touchdown guidance (6-DOF)

    public static readonly SettingSpec SixDofNodes = new("SixDofNodes", "SOLVER POINTS", "", T, 25.0, 5.0, 50.0, "%.0f",
        "Number of points of the touchdown guidance plan.");
    public static readonly SettingSpec SixDofSurfaceShare = new("SixDofSurfaceShare", "PLAN RCS AND FLAPS", "frac", T, 0.75, 0.1, 1.0, "%.2f",
        "The share of the RCS's torque and of the control surfaces' travel touchdown's plans may use; the rest is left for flying the plan. Lower plans more gently and leaves turns the air, the flaps and the thrusters cannot do with room to spare to the gimbals, with the engine lit. Never above the gimbals' share.");
    public static readonly SettingSpec SixDofTiltDeg = new("SixDofTiltDeg", "MAX TILT", "deg", T, 120.0, 0.0, 180.0, "%.1f",
        "Largest tilt of the craft from vertical.");
    public static readonly SettingSpec SixDofThrottleFloor = new("SixDofThrottleFloor", "THROTTLE FLOOR", "frac", T, 0.40, 0.0, 1.0, "%.3f",
        "Lowest throttle of the plan while THROTTLE FLOOR FROM CRAFT is off.");
    public static readonly SettingSpec SixDofSigmaSeed = new("SixDofSigmaSeed", "FIRST BURN TIME GUESS", "s", T, 20.0, 0.0, 1e4, "%.1f",
        "First guess of the burn time of the first plan.");
    public static readonly SettingSpec SixDofSigmaSamples = new("SixDofSigmaSamples", "BURN-TIME SAMPLES", "", T, 5.0, 1.0, 12.0, "%.0f",
        "Burn times tried while FIXED BURN TIME is on.");
    public static readonly SettingSpec SixDofGlideSlopeDeg = new("SixDofGlideSlopeDeg", "GLIDE SLOPE", "deg", T, 10.0, 0.0, 90.0, "%.1f",
        "Smallest angle above the horizon of the approach. 0 switches it off.");
    public static readonly SettingSpec SixDofFunnelNearDeg = new("SixDofFunnelNearDeg", "FUNNEL AT CRAFT LENGTH", "deg", T, 20.0, 0.0, 89.0, "%.1f",
        "The landing funnel's half-angle from vertical, seen from the target, one craft length over it and below. The funnel narrows the approach so the last stretch comes down nearly straight; it shapes the plan rather than holding it to a corridor. 0 switches it off.");
    public static readonly SettingSpec SixDofFunnel300Deg = new("SixDofFunnel300Deg", "FUNNEL AT 300 M", "deg", T, 30.0, 0.0, 89.0, "%.1f",
        "The landing funnel's half-angle from vertical, seen from the target, 300 m over it. Between heights the offset allowed changes linearly. 0 leaves this height out.");
    public static readonly SettingSpec SixDofFunnel1000Deg = new("SixDofFunnel1000Deg", "FUNNEL AT 1000 M", "deg", T, 60.0, 0.0, 89.0, "%.1f",
        "The landing funnel's half-angle from vertical, seen from the target, 1000 m over it; above, it widens at least as fast, inside the GLIDE SLOPE cone. 0 leaves this height out.");
    public static readonly SettingSpec SixDofSideSpeedPerM = new("SixDofSideSpeedPerM", "SIDE SPEED PER M", "1/s", T, 0.0, 0.0, 5.0, "%.2f",
        "The most sideways speed the plan may carry per metre of height over the target, plus 0.3 m/s: 0.3 allows 3.3 m/s at 10 m and 0.9 m/s at 2 m, so the craft comes down the last metres straight. Lower is straighter but costs accuracy when the burn starts low and moving sideways; at the ground only the 0.3 m/s floor is left, so a plan with a metre to go creeps it in a hover. Off (0) by default: the tip-over line limits the touchdown's sideways speed instead.");
    public static readonly SettingSpec SixDofAoaLimitDeg = new("SixDofAoaLimitDeg", "AOA LIMIT", "deg", T, 15.0, 0.0, 90.0, "%.0f",
        "The most the plan may point the thrust axis off the air the craft meets while it is fast (in full from 60 m/s, none under 30): each degree over it for a second costs a quarter of a metre of miss, so the plan brakes on its engines and does not fly the hull as an airbrake or a wing. In air only, never for a belly-flopper. 15 by default: built for a Super Heavy on three engines that braked at 50-60 deg and spiralled in on its throttle floor; headless (2026-12-07) it cut that booster's course turn from 735 to 276 deg and its tilt from 120 to 35 deg, and it landed. It cannot stop a craft engaged slow and high on a floor it cannot hover on from circling: that is planned under 30 m/s, where it is not priced. 0 switches it off.");
    public static readonly SettingSpec SixDofLastSecondsSmooth = new("SixDofLastSecondsSmooth", "LAST SECONDS SMOOTH", "x", T, 0.3, 0.0, 20.0, "%.2f",
        "How much the plan pays for tilt and turning over the last 3 s, ramping up to touchdown, so it kills the sideways speed early or lands with a little drift instead of leaning late and swinging back through upright. 1: two degrees of tilt or 4 deg/s held through the last second cost about a metre of miss. 0 switches it off. 0.3 by default: headless on 2026-11-27 it stood a booster upright at contact in 4 of 4 landings (0.1-0.2 deg, against 3-7 deg tilts without it, the plan leaning to the end and the legs touching first).");
    public static readonly SettingSpec SixDofVzMaxMs = new("SixDofVzMaxMs", "MAX CLIMB RATE", "m/s", T, 0.0, -1e4, 1e4, "%.1f",
        "Largest climb rate while LIMIT CLIMB RATE is on.");
    public static readonly SettingSpec SixDofNodeDtTarget = new("SixDofNodeDtTarget", "POINT SPACING", "s", T, 0.60, 0.0, 60.0, "%.2f",
        "Time between plan points the plan aims for while FEWER POINTS ON APPROACH is on.");
    public static readonly SettingSpec SixDofColdIntervalS = new("SixDofColdIntervalS", "ITERATION GAP", "s", T, 0.25, 0.0, 1.0, "%.2f",
        "Time between two iterations of a first plan spread over frames.");
    public static readonly SettingSpec SixDofReplanSec = new("SixDofReplanSec", "RE-SOLVE EVERY", "s", T, 0.1, 0.0, 60.0, "%.2f",
        "Time between two solves while touchdown guidance flies.");
    public static readonly SettingSpec SixDofRateDampShare = new("SixDofRateDampShare", "RATE DAMPING", "fuel share", T, 0.002, 0.0, 10.0, "%.3f",
        "Weight of the rotation rate against the fuel use.");
    public static readonly SettingSpec SixDofControlSmooth = new("SixDofControlSmooth", "CONTROL SMOOTHING", "weight", T, 0.2, 0.0, 100.0, "%.3f",
        "Weight on control changes between points.");
    public static readonly SettingSpec SixDofChangeWeight = new("SixDofChangeWeight", "PLAN CHANGE PRICE", "weight", T, 0.05, 0.0, 100.0, "%.3f",
        "Weight on a re-solve moving the thrust away from the plan it started from.");
    public static readonly SettingSpec SixDofAggression = new("SixDofAggression", "LIT AGGRESSION", "", P, 0.5, 0.0, 1.0, "%.2f",
        "Once the engine is lit, the price of each second of burn, in seconds of hover: 0 lets the burn stretch freely, 1 makes it end sooner and harder on less propellant.");
    public static readonly SettingSpec SixDofProximal = new("SixDofProximal", "PROXIMAL CONDITIONING", "", T, 0.0, 0.0, 100.0, "%.3f",
        "Proximal weight that holds each iteration near the last.");
    public static readonly SettingSpec SixDofTrackKp = new("SixDofTrackKp", "TRACK KP", "1/s^2", T, 0.25, 0.0, 100.0, "%.3f",
        "Position gain of the thrust feedback between re-solves.");
    public static readonly SettingSpec SixDofTrackKd = new("SixDofTrackKd", "TRACK KD", "1/s", T, 0.8, 0.0, 100.0, "%.3f",
        "Velocity gain of the thrust feedback between re-solves.");

    public static readonly BoolSpec CutSupervisorOn = new("CutSupervisorOn", "CUT SUPERVISOR", T, true,
        "Watches touchdown from outside the plan and cuts the engine when the craft stops coming down with its legs within CUT HEIGHT of the ground. The engine then stays off to contact.");
    public static readonly SettingSpec CutSupervisorSinkMs = new("CutSupervisorSinkMs", "CUT SINK", "m/s", T, 0.5, 0.05, 5.0, "%.2f",
        "The sink the supervisor expects near the ground. Slower, a hover or a climb builds the shortfall.");
    public static readonly SettingSpec CutSupervisorShortfallM = new("CutSupervisorShortfallM", "CUT SHORTFALL", "m", T, 0.3, 0.05, 5.0, "%.2f",
        "The height not descended at CUT SINK that cuts the engine with the legs at CUT HEIGHT, while the craft is still short of CUT SINK: 0.3 m is a 0.6 s hover there. Lower down it takes less, in proportion, never under 0.1 m.");
    public static readonly SettingSpec CutSupervisorMaxHeightM = new("CutSupervisorMaxHeightM", "CUT HEIGHT", "m", T, 2.0, 0.0, 10.0, "%.1f",
        "The highest the legs may be above the ground for a cut. From 2 m the drop lands at about 6.3 m/s.");
    public static readonly SettingSpec CutSupervisorWatchHeightM = new("CutSupervisorWatchHeightM", "CUT WATCH HEIGHT", "m", T, 5.0, 0.0, 50.0, "%.1f",
        "The height of the legs below which the supervisor counts the shortfall. Above CUT HEIGHT, so a stall just over it is cut as soon as the craft sinks into CUT HEIGHT.");

    public static readonly BoolSpec SixDofTrack = new("SixDofTrack", "TRACK PLAN THRUST", T, true,
        "Corrects the plan thrust by feedback between re-solves. Off flies it open loop, with the torques from the plan either way.");
    public static readonly BoolSpec SixDofFloorAuto = new("SixDofFloorAuto", "THROTTLE FLOOR FROM CRAFT", T, true,
        "Uses the real minimum throttle of the engine as the floor.");
    public static readonly BoolSpec SixDofGfoldSeed = new("SixDofGfoldSeed", "FIRST PLAN FROM G-FOLD", T, false,
        "Starts the first plan from a G-FOLD solution instead of a straight line.");
    public static readonly BoolSpec SixDofFixedTime = new("SixDofFixedTime", "FIXED BURN TIME", T, false,
        "Holds the burn time fixed and samples it instead of solving for it.");
    public static readonly BoolSpec SixDofVzEnabled = new("SixDofVzEnabled", "LIMIT CLIMB RATE", T, true,
        "Limits the climb rate of the plan.");
    public static readonly BoolSpec SixDofNodeGates = new("SixDofNodeGates", "FEWER POINTS ON APPROACH", T, true,
        "Uses fewer points as the burn gets shorter.");
    public static readonly BoolSpec SixDofThreaded = new("SixDofThreaded", "SOLVE ON WORKER THREAD", T, true,
        "Solves on a worker thread. A solve does not stop the simulation.");
    public static readonly BoolSpec ScvxClarabel = new("ScvxClarabel", "CLARABEL SOLVER", T, true,
        "Solves the 6-DOF and 3-DOF plans with Clarabel. Off solves them with SCS. One switch for every craft, the focused craft's; the same problem either way.");
    public static readonly BoolSpec SixDofSpreadCold = new("SixDofSpreadCold", "SPREAD FIRST PLAN", T, true,
        "Spreads the iterations of a first plan over several frames.");
    public static readonly BoolSpec SixDofBiasEnabled = new("SixDofBiasEnabled", "ESTIMATE UNMODELED ACCEL", T, true,
        "Estimates the acceleration the model does not include and corrects for it.");

    #endregion

    #region Entry guidance (3-DOF)

    public static readonly SettingSpec ThreeDofEngageTgoS = new("ThreeDofEngageTgoS", "AT IMPACT T-", "s", P, 45.0, 0.0, 1e4, "%.1f",
        "Predicted time to impact at which RETRO BURN takes over a boostback glide if the air has not reached AT DYNAMIC PRESSURE first.");
    public static readonly SettingSpec ThreeDofEngageQkPa = new("ThreeDofEngageQkPa", "AT DYNAMIC PRESSURE", "kPa", P, 1.0, 0.0, 100.0, "%.2f",
        "Dynamic pressure at which RETRO BURN takes over a falling boostback glide: from there it flies the whole descent. 0 for the time to impact alone.");
    public static readonly SettingSpec ThreeDofSixDofTimeS = new("ThreeDofSixDofTimeS", "AT BURN LEFT", "s", P, 30.0, 0.0, 1e3, "%.1f",
        "Burn left in the plan at which TOUCHDOWN takes over the burn, once its standby plan is ready.");
    public static readonly SettingSpec ThreeDofSmoothTau = new("ThreeDofSmoothTau", "COMMAND SMOOTHING", "s", T, 0.05, 0.0, 60.0, "%.2f",
        "Time constant of the low-pass filter on the plan attitude and throttle. 0 switches it off.");
    public static readonly SettingSpec ThreeDofTurnAccelDegS2 = new("ThreeDofTurnAccelDegS2", "PLAN TURN ACCEL", "deg/s^2", T, 0.0, -1.0, 1e3, "%.2f",
        "Largest turn acceleration of the plan. 0 uses the RCS turn acceleration of the craft, read when a first plan starts. A negative value sets no limit.");
    public static readonly SettingSpec ThreeDofGlideCeiling = new("ThreeDofGlideCeiling", "PLAN MAX THROTTLE, GLIDE", "frac", T, 0.88, 0.1, 1.0, "%.2f",
        "Highest throttle the plan uses before the ignition is committed. The burn feedback can use the rest. Read when a first plan starts.");
    public static readonly SettingSpec ThreeDofBurnCeiling = new("ThreeDofBurnCeiling", "PLAN MAX THROTTLE, BURN", "frac", T, 0.95, 0.1, 1.0, "%.2f",
        "Highest throttle the plan uses after the ignition is committed. The burn feedback can use the rest. Read when a first plan starts.");
    public static readonly SettingSpec ThreeDofTrackKp = new("ThreeDofTrackKp", "TRACK KP", "1/s^2", T, 0.25, 0.0, 100.0, "%.3f",
        "Position gain of the burn plan feedback.");
    public static readonly SettingSpec ThreeDofTrackKd = new("ThreeDofTrackKd", "TRACK KD", "1/s", T, 0.8, 0.0, 100.0, "%.3f",
        "Velocity gain of the burn plan feedback.");
    public static readonly SettingSpec ThreeDofTrackTiltDeg = new("ThreeDofTrackTiltDeg", "TRACK MAX TILT", "deg", T, 10.0, 0.0, 30.0, "%.1f",
        "Largest tilt off the axis of the plan the burn feedback may command.");

    // ---- Orbital entry (LAND > ENTRY > ORBITAL ENTRY): its limits on the page, its hand-over and bellyflop in HAND-OVERS, its attitude and bank in the GNC fold, its tracking and re-plans on TUNE > LANDING, and the aim of DEORBIT ONLY's entry burn on DEORBIT ----
    public static readonly SettingSpec OrbitalEntryQMaxKPa = new("OrbitalEntryQMaxKPa", "MAX DYNAMIC PRESSURE", "kPa", P, 16.0, 0.0, 1e3, "%.1f",
        "The orbital entry plan stays above the altitude at which the air's dynamic pressure would pass this. 0 switches the limit off.");
    public static readonly SettingSpec OrbitalEntryGMax = new("OrbitalEntryGMax", "MAX LOAD", "g", P, 2.5, 0.0, 50.0, "%.2f",
        "The orbital entry plan stays above the altitude at which drag and lift together would pass this load. 0 switches the limit off.");
    public static readonly SettingSpec OrbitalEntryHeatMaxKWm2 = new("OrbitalEntryHeatMaxKWm2", "MAX HEATING", "kW/m^2", P, 440.0, 0.0, 1e5, "%.0f",
        "Stagnation heating limit for the orbital entry plan, from the Sutton-Graves estimate on NOSE RADIUS: the game does not heat the craft yet, so this is an estimate of what a heat shield would see, and it keeps the plan higher where the heating peaks. 440 is the Space Shuttle's: STS-2's reference heating, 63.8 Btu/ft^2-s on a 1 ft sphere (NASA TM-84580), in this estimate at a 1 m nose. A craft that cannot loft that high flies as near it as it can. 0 switches the limit off.");
    public static readonly SettingSpec OrbitalEntryNoseRadiusM = new("OrbitalEntryNoseRadiusM", "NOSE RADIUS", "m", E, 1.0, 0.05, 100.0, "%.2f",
        "Nose radius for the heating estimate: a blunter nose heats less.");
    public static readonly SettingSpec OrbitalEntryBankMinDeg = new("OrbitalEntryBankMinDeg", "PLAN MIN BANK", "deg", E, 15.0, 0.0, 89.0, "%.0f",
        "The smallest bank the plan uses, so some lift always points sideways for the roll reversals to turn with.");
    public static readonly SettingSpec OrbitalEntryCrossMargin = new("OrbitalEntryCrossMargin", "CROSSRANGE MARGIN", "x", E, 1.0, 0.0, 5.0, "%.2f",
        "The crossrange sets the bank, and the bank the range: every plan keeps at least the bank whose turning one way all the way covers the site's crossrange this many times over, the tracker keeps it too, and the deorbit aim puts the site in the middle of the corridor flown at it. Short of energy, the craft then misses along the track, which the deorbit's timing sets, not across it. 0 switches the floor off (PLAN MIN BANK alone, the tracker down to lift-up).");
    public static readonly SettingSpec OrbitalEntryBankMaxDeg = new("OrbitalEntryBankMaxDeg", "PLAN MAX BANK", "deg", E, 100.0, 1.0, 180.0, "%.0f",
        "The largest bank the plan uses.");
    public static readonly SettingSpec OrbitalEntryOverbankDeg = new("OrbitalEntryOverbankDeg", "TRACKER MAX BANK", "deg", E, 120.0, 1.0, 180.0, "%.0f",
        "The largest bank the tracker may command: further than PLAN MAX BANK, so it has room to absorb a spike in lift or a climb the plan did not foresee.");
    public static readonly SettingSpec OrbitalEntryRollRateDegS = new("OrbitalEntryRollRateDegS", "ROLL RATE", "deg/s", E, 5.0, 0.5, 90.0, "%.1f",
        "The roll rate of a reversal, and the fastest the attitude controller closes a roll error at during entry (never under 10 deg/s); the plan uses half of it. Tracking slews at TRACKING ROLL RATE.");
    public static readonly SettingSpec OrbitalEntryTrackRollRateDegS = new("OrbitalEntryTrackRollRateDegS", "TRACKING ROLL RATE", "deg/s", E, 5.0, 0.5, 90.0, "%.1f",
        "The roll rate the tracker slews the bank at while it tracks the drag; reversals use ROLL RATE.");
    public static readonly SettingSpec OrbitalEntryHandoverAltKm = new("OrbitalEntryHandoverAltKm", "HAND-OVER ALTITUDE", "km", P, 38.0, 1.0, 200.0, "%.1f",
        "Where orbital entry guidance ends, with HAND-OVER MACH: FLIP LANDING hands over to bellyflop, RETRO BURN hands over to the 3-DOF glide, and craft without usable engines arm parachutes or hold entry attitude.");
    public static readonly SettingSpec OrbitalEntryHandoverMach = new("OrbitalEntryHandoverMach", "HAND-OVER MACH", "", P, 5.0, 0.2, 20.0, "%.2f",
        "Airspeed over the sea-level speed of sound at the hand-over, as the aero tables measure Mach: where orbital entry guidance's plan ends. BELLYFLOP takes over at its first plan that reaches the site, from BELLYFLOP FROM MACH on, and the entry holds its attitude here until one comes.");
    public static readonly SettingSpec OrbitalEntryBellyflopArmMach = new("OrbitalEntryBellyflopArmMach", "BELLYFLOP FROM MACH", "", P, 10.0, 0.5, 20.0, "%.1f",
        "Bellyflop starts solving in the background from this Mach and takes over at its first plan that reaches the site. Its belly-first tables reach Mach 8; above it, it plans with their Mach 8 values.");
    public static readonly SettingSpec OrbitalEntryBellyflopAimUprangeM = new("OrbitalEntryBellyflopAimUprangeM", "BELLYFLOP AIM SHORT", "m", P, 50.0, 0.0, 5000.0, "%.0f",
        "How far short of the site, along the bearing to it, bellyflop aims its fall: the ground the flip and landing burn cover after it, so they end on the site rather than past it. A fixed distance for now; the entry's aim takes it into account. For a tower catch it is measured on the tower's side of the catch point instead, whatever direction the craft comes from: it falls there with its nose toward the catch and flips over the tower. Taken over below about 5 km, the nose may not be round in time.");
    public static readonly SettingSpec OrbitalEntryRetroAimShortKm = new("OrbitalEntryRetroAimShortKm", "RETRO AIM SHORT", "km", P, 30.0, 0.0, 300.0, "%.0f",
        "How far short of the site the entry aims its hand-over when RETRO BURN follows it: the ground the retro burn's glide covers from the hand-over, engine first, to its landing burn. A fixed distance, an estimate not yet flown; the retro burn's own plan takes the rest.");
    public static readonly SettingSpec OrbitalEntryBellyflopTouchdownS = new("OrbitalEntryBellyflopTouchdownS", "TOUCHDOWN FROM", "s", P, 45.0, 5.0, 300.0, "%.0f",
        "How long before bellyflop's plan reaches the ground touchdown guidance starts solving on standby for the flip and the landing burn. It takes the craft a second before touchdown's plan turns 5 deg away from the attitude bellyflop flies, or 5 s before touchdown's ignition at the latest.");
    public static readonly SettingSpec OrbitalEntryBellyflopAngleMaxDeg = new("OrbitalEntryBellyflopAngleMaxDeg", "BELLYFLOP PITCH DOWN", "deg", E, 20.0, 2.0, 45.0, "%.0f",
        "Bellyflop's largest pitch nose down past belly-first: the airflow's angle on the belly towards the tail.");
    public static readonly SettingSpec OrbitalEntryBellyflopPitchUpDeg = new("OrbitalEntryBellyflopPitchUpDeg", "BELLYFLOP PITCH UP", "deg", E, 55.0, 2.0, 80.0, "%.0f",
        "Bellyflop's largest pitch nose up from belly-first, the airflow's angle on the belly towards the nose: 90 deg less the angle of attack from nose-first. Above the entry's own (40 deg of angle of attack is 50 here), bellyflop can take over from the entry and glide on as it does, easing to belly-first as the range allows.");
    public static readonly SettingSpec OrbitalEntryBellyflopBankMaxDeg = new("OrbitalEntryBellyflopBankMaxDeg", "BELLYFLOP BANK", "deg", E, 45.0, 2.0, 45.0, "%.0f",
        "Bellyflop's largest bank from belly-first, its sideways reach. Yaw is held to the bearing to the site at the take-over, and turned only once bank is at this limit. The belly-first tables reach 45 deg.");
    public static readonly SettingSpec OrbitalEntryBellyflopResolveS = new("OrbitalEntryBellyflopResolveS", "BELLYFLOP RE-SOLVE", "s", T, 1.0, 0.25, 10.0, "%.2f",
        "Seconds between bellyflop's re-solves, each warm from the plan before.");
    public static readonly SettingSpec OrbitalEntryStartDragMs2 = new("OrbitalEntryStartDragMs2", "START DRAG", "m/s^2", E, 0.02, 0.01, 20.0, "%.2f",
        "Drag at which the tracker takes hold, latched once reached. Above the air the craft holds its entry attitude lift-up.");
    public static readonly SettingSpec OrbitalEntryAoaDeg = new("OrbitalEntryAoaDeg", "ENTRY AoA", "deg", E, 55.0, 0.0, 180.0, "%.0f",
        "Angle of attack from nose-first: flown fixed throughout while TRIM AoA is off (default); with TRIM AoA on, the preferred angle when a Mach row has several trim zeros.");
    public static readonly SettingSpec OrbitalEntryAoaMinDeg = new("OrbitalEntryAoaMinDeg", "TRIM AoA MIN", "deg", E, 40.0, 0.0, 180.0, "%.0f",
        "Lowest pitch-trim angle of attack the schedule accepts.");
    public static readonly SettingSpec OrbitalEntryAoaMaxDeg = new("OrbitalEntryAoaMaxDeg", "TRIM AoA MAX", "deg", E, 70.0, 0.0, 180.0, "%.0f",
        "Highest angle of attack the schedule flies: towards 90 deg a belly-flop has almost no lift left, and so no crossrange.");
    public static readonly SettingSpec OrbitalEntryBellyAxis = new("OrbitalEntryBellyAxis", "BELLY AXIS", "", E, 0.0, 0.0, 5.0, "%.0f",
        "Which body axis faces the air belly first: 0 the craft's own belly (+Z), 1 -Z, 2 +Z, 3 -Y, 4 +Y, 5 the best of the four by the sweep.");
    public static readonly SettingSpec OrbitalEntryResolveS = new("OrbitalEntryResolveS", "RE-SOLVE EVERY", "s", T, 2.0, 0.25, 60.0, "%.2f",
        "Seconds between orbital entry re-solves, each warm from the plan before.");
    public static readonly BoolSpec OrbitalEntryTrimAoa = new("OrbitalEntryTrimAoa", "TRIM AoA", E, false,
        "Fly the pitch-trim angle of attack at each Mach, from the belly-first sweep. Off flies ENTRY AoA throughout.");
    public static readonly BoolSpec OrbitalEntryOwnAttitude = new("OrbitalEntryOwnAttitude", "OWN ATTITUDE", E, true,
        "Fly the entry attitude with AFC's own attitude controller (surfaces and RCS). Off steers through the stock flight computer.");
    public static readonly BoolSpec OrbitalEntryUseRcs = new("OrbitalEntryUseRcs", "ENTRY RCS", E, true,
        "Let OWN ATTITUDE fire the RCS during orbital entry. Off steers on the flaps alone, which give nothing in air too thin for them (under 50 Pa).");

    public static readonly SettingSpec OrbitalEntryRcsDeadbandDeg = new("OrbitalEntryRcsDeadbandDeg", "RCS DEAD BAND", "deg", E, 4.0, 0.0, 20.0, "%.1f",
        "The width of the band the RCS holds an axis in, for orbital entry and bellyflop: it coasts across it, firing one small pulse at each edge, as the stock flight computer's attitude dead band (Balanced 1 deg). On axes the flaps fly, the RCS watches a band three times wider and fires only when the flaps are losing. 4 deg by default, to leave the flaps the work: at 1 deg a Starship entry burned 5 t of RCS propellant, 2.3 t of it above Mach 20 where the flaps can do nothing. Wider saves propellant and lets the attitude wander more.");
    public static readonly SettingSpec OrbitalEntryTrackOmega = new("OrbitalEntryTrackOmega", "DRAG TRACKING", "rad/s", T, 0.03, 0.01, 2.0, "%.3f",
        "Natural frequency of the drag and sink-rate loop that holds the plan's drag: higher pulls the drag onto the plan's faster, at the cost of more bank activity.");
    public static readonly SettingSpec OrbitalEntryMeasureSmoothS = new("OrbitalEntryMeasureSmoothS", "DRAG FILTER", "s", T, 4.0, 0.0, 30.0, "%.1f",
        "The time the tracker smooths the measured drag and sink rate over before it feeds back on them: longer passes less of the drag's flutter to the bank, but too long with a stiff DRAG TRACKING makes the loop swing.");
    public static readonly SettingSpec OrbitalEntryGainDragFloor = new("OrbitalEntryGainDragFloor", "GAIN DRAG FLOOR", "m/s^2", T, 10.0, 0.1, 50.0, "%.1f",
        "The least drag the tracking gains are worked out at. Below it, in thin air where the bank buys little, the loop slows in proportion to the drag instead of banging the bank about; the re-plans take up the rest.");
    public static readonly SettingSpec OrbitalEntryReversalBandDeg = new("OrbitalEntryReversalBandDeg", "REVERSAL BAND", "deg", E, 5.0, 0.5, 45.0, "%.1f",
        "The heading error to the site, the angle between the ground track and the way to the site, at which the bank reverses. It narrows below 2 km/s, to half at 1 km/s, so the craft lines up on the site at the end. Wider means fewer reversals.");
    public static readonly SettingSpec OrbitalEntryCorridorWeight = new("OrbitalEntryCorridorWeight", "CORRIDOR MARGIN", "", T, 1.0, 0.0, 100.0, "%.2f",
        "How hard the plan keeps its range to go near the middle of the corridor, against the heat load that pushes it to the high-energy edge. 0 plans for heat alone, with no margin left at the end.");
    public static readonly SettingSpec OrbitalEntrySmoothS = new("OrbitalEntrySmoothS", "COMMAND SMOOTHING", "s", T, 0.0, 0.0, 60.0, "%.1f",
        "Time constant of the low-pass on the vertical lift over drag the tracker asks for: a new plan, or a reference that changes faster than the craft can follow, is eased in rather than flipping the bank between its limits. 0 switches it off.");
    public static readonly BoolSpec OrbitalEntryEngageInAir = new("OrbitalEntryEngageInAir", "ENGAGE IN AIR", E, true,
        "The tracker takes hold as soon as the craft is below the top of the atmosphere, whatever the drag; off, it waits for START DRAG.");
    public static readonly SettingSpec OrbitalEntryAimFraction = new("OrbitalEntryAimFraction", "AIM IN CORRIDOR", "", E, 0.5, 0.0, 1.0, "%.2f",
        "Where the deorbit burn aims the site in the corridor at the start of the air: 0 the short end (most drag), 1 the long end (the glide), 0.5 the middle, the most margin both ways.");
    public static readonly SettingSpec OrbitalEntryAimCrossMargin = new("OrbitalEntryAimCrossMargin", "AIM CROSSRANGE MARGIN", "x", E, 1.1, 1.0, 3.0, "%.2f",
        "The aimed burn takes a pass only if the site's crossrange where the plan takes hold, this many times over, is inside what this craft can turn out banking one way all the way, worked out from that pass's start of the air (the planet's turn helps one side and costs the other). 1.1: the craft may use up to 90 % of its reach (the 2026-12-10 17:45 entry met the air 385 km off and closed it). Within 25 % extra delta-v, a Lambert burn can still trim crossrange to the entry point.");
    public static readonly SettingSpec OrbitalEntryAimHorizonH = new("OrbitalEntryAimHorizonH", "AIM HORIZON", "h", E, 24.0, 0.1, 240.0, "%.1f",
        "How far ahead the aimed entry burn is searched for.");
    public static readonly BoolSpec BellyflopFollowsTouchdown = new("BellyflopFollowsTouchdown", "FOLLOW TOUCHDOWN", P, true,
        "Once touchdown guidance has a plan for the flip, bellyflop moves its aim toward where that plan lights the engines, at most 100 m from the site; a catch's stays on the tower's side. Off, it keeps BELLYFLOP AIM SHORT (a catch, 50 m out on the tower's side).");
    public static readonly BoolSpec AeroPass = new("AeroPass", "AEROPASS", P, false,
        "Flies through the air and out again instead of to the site. An arrival comes out at EXIT AP in one pass. From an orbit it takes the drag of one pass, and holds the craft up only when it would come out under EXIT AP. The entry's limits on heating and load count here too.");
    public static readonly SettingSpec AeroPassApKm = new("AeroPassApKm", "EXIT AP", "km", P, 1000.0, 10.0, 1000000.0, "%.0f",
        "The apoapsis AEROPASS comes out of the air with. The periapsis is still in the air then, so raise it at the apoapsis.");
    public static readonly BoolSpec OrbitalEntryAimDeorbit = new("OrbitalEntryAimDeorbit", "AIM AT SITE", P, true,
        "The deorbit burn before an orbital entry is timed so the site sits at AIM IN CORRIDOR of the entry's corridor when the craft reaches the air. Off, it burns at the next chance.");
    /// <summary>The GLIDE row of LAND NOW: FLIP LANDING (bellyflop, then touchdown guidance for the flip and the burn) or RETRO BURN (the engine-first glide and landing burn, then touchdown guidance).</summary>
    public static readonly BoolSpec LandFlip = new("LandFlip", "FLIP LANDING", P, false,
        "How LAND NOW falls through the air to the landing burn: RETRO BURN (the default) glides engine first and lights the engine for the landing burn; FLIP LANDING falls belly first with bellyflop and flips under power in touchdown guidance's plan. Touchdown guidance flies the end of either.");
    /// <summary>The GLIDE row after an orbital entry, on DEORBIT and ENTRY/BRAKING: FLIP LANDING (bellyflop) by default, as the entry has flown, or RETRO BURN.</summary>
    public static readonly BoolSpec EntryFlip = new("EntryFlip", "FLIP AFTER ENTRY", P, true,
        "How the craft falls to its landing burn after an orbital entry: FLIP LANDING (the default) falls belly first with bellyflop and flips under power in touchdown guidance's plan; RETRO BURN turns engine first at the hand-over and glides to the landing burn. Touchdown guidance flies the end of either.");

    /// <summary>The limits of the orbital entry plan, on LAND > ENTRY > ORBITAL ENTRY.</summary>
    public static readonly SettingSpec[] LandOrbitalEntryPlayer = { AeroPassApKm, OrbitalEntryQMaxKPa, OrbitalEntryGMax, OrbitalEntryHeatMaxKWm2 };
    /// <summary>The HAND-OVERS of orbital entry: where it ends, and bellyflop after it.</summary>
    public static readonly SettingSpec[] LandOrbitalHandOvers = { OrbitalEntryHandoverAltKm, OrbitalEntryHandoverMach, OrbitalEntryBellyflopArmMach, OrbitalEntryBellyflopAimUprangeM, OrbitalEntryBellyflopTouchdownS };
    /// <summary>The GNC fold of ORBITAL ENTRY: the attitude it flies and the bank it may use.</summary>
    public static readonly SettingSpec[] LandOrbitalEntryExpert =
    {
        OrbitalEntryAoaDeg, OrbitalEntryAoaMinDeg, OrbitalEntryAoaMaxDeg, OrbitalEntryBellyAxis, OrbitalEntryNoseRadiusM,
        OrbitalEntryBankMinDeg, OrbitalEntryCrossMargin, OrbitalEntryBankMaxDeg, OrbitalEntryOverbankDeg, OrbitalEntryReversalBandDeg, OrbitalEntryRollRateDegS, OrbitalEntryTrackRollRateDegS,
        OrbitalEntryStartDragMs2, OrbitalEntryRcsDeadbandDeg, OrbitalEntryBellyflopAngleMaxDeg, OrbitalEntryBellyflopPitchUpDeg, OrbitalEntryBellyflopBankMaxDeg,
    };
    public static readonly BoolSpec[] LandOrbitalEntryExpertBools = { OrbitalEntryTrimAoa, OrbitalEntryEngageInAir, OrbitalEntryOwnAttitude, OrbitalEntryUseRcs };

    public static readonly BoolSpec ThreeDofNewAttitude = new("ThreeDofNewAttitude", "NEW ATTITUDE CONTROL", E, true,
        "Fly RETRO BURN's glide with orbital entry's attitude control: each axis flown by the flaps or by the RCS, whichever has the authority, the RCS coasting across GLIDE RCS DEAD BAND as the stock flight computer does, and turns planned on what the craft can do. Off flies the flaps and RCS together as before. The landing burn is not affected.");
    public static readonly SettingSpec ThreeDofRcsDeadbandDeg = new("ThreeDofRcsDeadbandDeg", "GLIDE RCS DEAD BAND", "deg", E, 1.0, 0.0, 20.0, "%.1f",
        "Under NEW ATTITUDE CONTROL, the band the RCS holds an axis in during the glide (stock's Balanced is 1 deg): it coasts across it and fires one small pulse at each edge. Wider saves propellant and lets the attitude wander more.");

    #endregion

    #region Hover

    public static readonly SettingSpec TermTouchdownRate = new("TermTouchdownRate", "TOUCHDOWN RATE", "m/s", E, 0.5, 0.0, 100.0, "%.1f",
        "Constant sink rate of the final meters.");
    public static readonly SettingSpec TermConstAltM = new("TermConstAltM", "CONSTANT-RATE ZONE", "m", E, 0.25, 0.0, 1e4, "%.2f",
        "Height of the zone flown at the touchdown rate.");
    public static readonly SettingSpec TermQuadK = new("TermQuadK", "SINK CURVE", "1/(m s)", T, 0.2, 0.0, 100.0, "%.3f",
        "Shape of the sink rate profile above the constant-rate zone.");
    public static readonly SettingSpec TermMaxDescRate = new("TermMaxDescRate", "MAX DESCENT RATE", "m/s", E, 15.0, 0.0, 1e4, "%.1f",
        "Cap of the sink rate profile.");
    public static readonly SettingSpec TermMaxTiltDeg = new("TermMaxTiltDeg", "MAX TILT", "deg", E, 20.0, 0.0, 90.0, "%.1f",
        "Largest tilt of the thrust from vertical during the hover.");
    public static readonly SettingSpec TermNudgeStep = new("TermNudgeStep", "NUDGE STEP", "m/s", E, 0.5, 0.0, 100.0, "%.1f",
        "Change of the aim per nudge.");
    public static readonly SettingSpec TermKpV = new("TermKpV", "VERTICAL KP", "", T, 1.5, 0.0, 1000.0, "%.3f", "Vertical proportional gain.");
    public static readonly SettingSpec TermKiV = new("TermKiV", "VERTICAL KI", "", T, 0.0, 0.0, 1000.0, "%.3f", "Vertical integral gain.");
    public static readonly SettingSpec TermKdV = new("TermKdV", "VERTICAL KD", "", T, 0.0, 0.0, 1000.0, "%.3f", "Vertical derivative gain.");
    public static readonly SettingSpec TermKpL = new("TermKpL", "LATERAL KP", "", T, 0.10, 0.0, 1000.0, "%.3f", "Lateral proportional gain.");
    public static readonly SettingSpec TermKiL = new("TermKiL", "LATERAL KI", "", T, 0.0, 0.0, 1000.0, "%.3f", "Lateral integral gain.");
    public static readonly SettingSpec TermKdL = new("TermKdL", "LATERAL KD", "", T, 0.0, 0.0, 1000.0, "%.3f", "Lateral derivative gain.");

    #endregion

    #region Tier arrays

    // LanDeg is left out of every count: it is seeded from the launch site, so the fixed default would mark it changed on every flight. The values a picked target writes stay in the arrays, and SettingAccess.SetBy keeps them out of the count while the chase writes them.
    public static readonly SettingSpec[] LaunchPlayer = { ConvexQMaxKpa, MoonTransferPeKm, FairingAltitudeKm, FairingQKpa };
    public static readonly BoolSpec[] LaunchPlayerBools = { FlyConvexAscent, LaunchDescending };
    public static readonly SettingSpec[] LaunchExpert =
        { ChaseOffsetKm, ArgPeDeg, ConvexThrottleMinPct, TurnStartAltKm, TurnRateDegS, ForceRollDeg };
    public static readonly BoolSpec[] LaunchExpertBools =
        { MatchTargetArgPe, ArgPeFixed, OptimiseInsertion, InsertBeforeApoapsis, ConvexOptimiseTiming, ShowConvexPlan, ForceRoll, AscentOwnAttitude, AscentAeroControl };

    public static readonly SettingSpec[] LandBoostbackExpert =
        { BoostbackClearanceM, BoostbackSeparationS, BoostbackGlideMissKm, BoostbackLargeMissKm, BoosterCorrectionDvMs, BoostbackPitchDeg, GlideMaxAoaDeg, GlideNominalAoaDeg };

    /// <summary>The HANDOVER settings of a boostback glide and of entry guidance: who takes the glide and who takes the end of the burn.</summary>
    public static readonly SettingSpec ThreeDofStandbyQkPa = new("ThreeDofStandbyQkPa", "PLANS FROM", "kPa", P, 0.5, 0.0, 100.0, "%.2f",
        "Dynamic pressure at which RETRO BURN starts planning on standby, the craft holding the planned glide, so it has a plan ready when it takes over at AT DYNAMIC PRESSURE.");
    public static readonly SettingSpec[] LandHandOvers = { ThreeDofStandbyQkPa, ThreeDofEngageQkPa, ThreeDofEngageTgoS, ThreeDofSixDofTimeS };

    public static readonly SettingSpec[] LandGfoldPlayer = { GfoldHoverHandoffAltM };

    /// <summary>The LEGS settings of every landing.</summary>
    public static readonly SettingSpec[] LandLegs = { LegsDeployBufferS };
    public static readonly BoolSpec[] LandLegsBools = { LegsAutoDeploy };

    public static readonly SettingSpec[] LandFromOrbitExpert = { BrakingAltitudeKm, DeorbitArrivalDescentDeg, DescentRate, LandingVerticalGateM, OrbitalEntryAimFraction, OrbitalEntryAimCrossMargin, OrbitalEntryAimHorizonH };
    public static readonly BoolSpec[] LandFromOrbitExpertBools = { DeorbitArrivalAngleEnabled, LandingGimbalSteers };
    public static readonly SettingSpec[] LandEntryExpert = { LandingAccelLimitG, ThreeDofRcsDeadbandDeg };
    public static readonly BoolSpec[] LandEntryExpertBools = { ThreeDofNewAttitude };
    public static readonly SettingSpec[] LandTouchdownExpert = { LandingAccelLimitG };
    public static readonly SettingSpec[] LandGfoldExpert = Array.Empty<SettingSpec>();

    public static readonly SettingSpec[] HoverExpert =
        { TermTouchdownRate, TermConstAltM, TermMaxDescRate, TermMaxTiltDeg, TermNudgeStep };

    public static readonly SettingSpec[] TuningAscent = { ConvexQAlphaMax, ConvexHandoverAltKm };
    public static readonly SettingSpec[] TuningBoostback = { BoostbackSlewDegS, GlideKp, GlideKi, GlideKd };
    public static readonly SettingSpec[] TuningApproach = { DownrangeFactor, AimAltKm, GateUprangeKm, GfoldHandoffTgo };

    // LandingPlanFloorMargin is one value of both plans, so it is in both landing sets and counted once in AllTuning.
    public static readonly SettingSpec[] TuningThreeDof =
    {
        ThreeDofSmoothTau, ThreeDofTurnAccelDegS2, ThreeDofGlideCeiling, ThreeDofBurnCeiling, LandingPlanFloorMargin,
        ThreeDofTrackKp, ThreeDofTrackKd, ThreeDofTrackTiltDeg,
    };
    public static readonly SettingSpec[] TuningGfold =
    {
        GfoldGlideSlopeDeg, GfoldPointingDeg, GfoldVMaxMs, GfoldThrottleMin, GfoldThrottleMax, GfoldSlewReg,
        GfoldIntervalS, GfoldNodes, GfoldKp, GfoldKd, GfoldSmoothTau, GfoldSolveTimeLimitS,
    };
    public static readonly SettingSpec[] TuningGfoldLimits = { GfoldGlideSlopeDeg, GfoldPointingDeg, GfoldVMaxMs, GfoldThrottleMin, GfoldThrottleMax };
    public static readonly SettingSpec[] TuningGfoldTracking = { GfoldKp, GfoldKd, GfoldSmoothTau, GfoldIntervalS };
    public static readonly SettingSpec[] TuningGfoldSolver = { GfoldNodes, GfoldSlewReg, GfoldSolveTimeLimitS };

    public static readonly SettingSpec[] TuningSixDof =
    {
        SixDofNodes, SixDofTiltDeg, SixDofThrottleFloor, SixDofSigmaSeed, SixDofSigmaSamples, SixDofGlideSlopeDeg, SixDofFunnelNearDeg, SixDofFunnel300Deg, SixDofFunnel1000Deg, SixDofSideSpeedPerM, SixDofAoaLimitDeg, SixDofLastSecondsSmooth,
        SixDofVzMaxMs, SixDofNodeDtTarget, SixDofColdIntervalS, SixDofReplanSec, SixDofRateDampShare,
        SixDofControlSmooth, SixDofChangeWeight, SixDofProximal, SixDofTrackKp, SixDofTrackKd, LandingPlanFloorMargin, SixDofSurfaceShare,
        CutSupervisorSinkMs, CutSupervisorShortfallM, CutSupervisorMaxHeightM, CutSupervisorWatchHeightM,
    };
    public static readonly BoolSpec[] TuningSixDofBools =
    {
        SixDofFloorAuto, SixDofGfoldSeed, SixDofFixedTime, SixDofVzEnabled, SixDofNodeGates, SixDofThreaded,
        SixDofSpreadCold, SixDofBiasEnabled, SixDofTrack, ScvxClarabel, CutSupervisorOn,
    };
    public static readonly SettingSpec[] TuningSixDofLimits =
        { SixDofTiltDeg, SixDofThrottleFloor, SixDofGlideSlopeDeg, SixDofFunnelNearDeg, SixDofFunnel300Deg, SixDofFunnel1000Deg, SixDofSideSpeedPerM, SixDofAoaLimitDeg, SixDofLastSecondsSmooth, SixDofVzMaxMs, LandingPlanFloorMargin, SixDofSurfaceShare };
    public static readonly BoolSpec[] TuningSixDofLimitBools = { SixDofFloorAuto, SixDofVzEnabled };
    public static readonly SettingSpec[] TuningSixDofTracking = { SixDofTrackKp, SixDofTrackKd, SixDofReplanSec };
    public static readonly BoolSpec[] TuningSixDofTrackingBools = { SixDofTrack, SixDofBiasEnabled };
    public static readonly SettingSpec[] TuningSixDofCut = { CutSupervisorSinkMs, CutSupervisorShortfallM, CutSupervisorMaxHeightM, CutSupervisorWatchHeightM };
    public static readonly BoolSpec[] TuningSixDofCutBools = { CutSupervisorOn };
    public static readonly SettingSpec[] TuningSixDofSolver =
    {
        SixDofNodes, SixDofNodeDtTarget, SixDofSigmaSeed, SixDofSigmaSamples, SixDofColdIntervalS, SixDofRateDampShare,
        SixDofControlSmooth, SixDofChangeWeight, SixDofProximal,
    };
    public static readonly BoolSpec[] TuningSixDofSolverBools = { SixDofNodeGates, SixDofGfoldSeed, SixDofFixedTime, SixDofThreaded, SixDofSpreadCold, ScvxClarabel };

    public static readonly SettingSpec[] TuningHover = { TermQuadK, TermKpV, TermKiV, TermKdV, TermKpL, TermKiL, TermKdL };

    public static readonly SettingSpec[] TuningOrbitalEntry =
    {
        OrbitalEntryTrackOmega, OrbitalEntryMeasureSmoothS, OrbitalEntryGainDragFloor, OrbitalEntrySmoothS, OrbitalEntryCorridorWeight,
        OrbitalEntryResolveS, OrbitalEntryBellyflopResolveS,
    };

    public static readonly SettingSpec[] TuningLanding = Distinct(
        Concat(Concat(Concat(TuningApproach, TuningOrbitalEntry), TuningThreeDof), Concat(Concat(TuningGfold, TuningSixDof), TuningHover)));

    public static readonly SettingSpec[] AllTuning = Distinct(
        Concat(Concat(Concat(TuningAscent, TuningBoostback), Concat(Concat(TuningApproach, TuningOrbitalEntry), TuningThreeDof)),
            Concat(Concat(TuningGfold, TuningSixDof), TuningHover)));

    public static readonly BoolSpec[] AllTuningBools = TuningSixDofBools;

    /// <summary>Every numeric spec, for the uniqueness and default checks.</summary>
    public static readonly SettingSpec[] AllDoubles =
    {
        PeKm, ApKm, IncDeg, LanDeg, ArgPeDeg, ChaseOffsetKm, MoonTransferPeKm, GLimitG, TurnStartAltKm, TurnRateDegS, ForceRollDeg,
        ConvexQMaxKpa, ConvexThrottleMinPct, ConvexQAlphaMax, ConvexHandoverAltKm, FairingAltitudeKm, FairingQKpa,
        BoostbackSeparationS, BoostbackPitchDeg, GlideMaxAoaDeg, GlideNominalAoaDeg, BoostbackClearanceM, BoostbackGlideMissKm, BoostbackLargeMissKm, BoosterCorrectionDvMs,
        BoostbackSlewDegS, GlideKp, GlideKi, GlideKd,
        SiteLatDeg, SiteLonDeg, BrakingAltitudeKm, DeorbitArrivalDescentDeg, DescentRate, LandingVerticalGateM,
        DownrangeFactor, AimAltKm, GateUprangeKm, GfoldHandoffTgo, VehicleHeightM, GfoldHoverHandoffAltM,
        LegsDeployBufferS, LandingAccelLimitG, LandingPlanFloorMargin,
        GfoldGlideSlopeDeg, GfoldPointingDeg, GfoldVMaxMs, GfoldThrottleMin, GfoldThrottleMax, GfoldSlewReg,
        GfoldIntervalS, GfoldNodes, GfoldKp, GfoldKd, GfoldSmoothTau, GfoldSolveTimeLimitS,
        SixDofNodes, SixDofTiltDeg, SixDofThrottleFloor, SixDofSigmaSeed,
        SixDofSigmaSamples, SixDofGlideSlopeDeg, SixDofFunnelNearDeg, SixDofFunnel300Deg, SixDofFunnel1000Deg, SixDofSideSpeedPerM, SixDofAoaLimitDeg, SixDofLastSecondsSmooth, SixDofVzMaxMs, SixDofNodeDtTarget, SixDofColdIntervalS,
        SixDofReplanSec, SixDofRateDampShare, SixDofControlSmooth, SixDofChangeWeight, SixDofAggression, SixDofProximal, SixDofTrackKp, SixDofTrackKd,
        CutSupervisorSinkMs, CutSupervisorShortfallM, CutSupervisorMaxHeightM, CutSupervisorWatchHeightM,
        ThreeDofStandbyQkPa, ThreeDofEngageQkPa, ThreeDofEngageTgoS, ThreeDofSixDofTimeS, ThreeDofSmoothTau, ThreeDofTurnAccelDegS2, ThreeDofGlideCeiling,
        ThreeDofBurnCeiling, ThreeDofTrackKp, ThreeDofTrackKd, ThreeDofTrackTiltDeg, ThreeDofRcsDeadbandDeg,
        TermTouchdownRate, TermConstAltM, TermQuadK, TermMaxDescRate, TermMaxTiltDeg, TermNudgeStep,
        TermKpV, TermKiV, TermKdV, TermKpL, TermKiL, TermKdL,
        AeroPassApKm, OrbitalEntryQMaxKPa, OrbitalEntryGMax, OrbitalEntryHeatMaxKWm2, OrbitalEntryNoseRadiusM, OrbitalEntryHandoverAltKm, OrbitalEntryHandoverMach, OrbitalEntryBellyflopArmMach, OrbitalEntryBellyflopAimUprangeM, OrbitalEntryRetroAimShortKm, OrbitalEntryBellyflopTouchdownS, OrbitalEntryBellyflopAngleMaxDeg, OrbitalEntryBellyflopPitchUpDeg, OrbitalEntryBellyflopBankMaxDeg, OrbitalEntryBellyflopResolveS,
        OrbitalEntryAoaDeg, OrbitalEntryAoaMinDeg, OrbitalEntryAoaMaxDeg, OrbitalEntryBellyAxis,
        OrbitalEntryBankMinDeg, OrbitalEntryCrossMargin, OrbitalEntryBankMaxDeg, OrbitalEntryOverbankDeg, OrbitalEntryReversalBandDeg, OrbitalEntryRollRateDegS, OrbitalEntryTrackRollRateDegS,
        OrbitalEntryStartDragMs2, OrbitalEntryResolveS, OrbitalEntryRcsDeadbandDeg, OrbitalEntryTrackOmega, OrbitalEntryGainDragFloor, OrbitalEntryMeasureSmoothS, OrbitalEntryCorridorWeight, OrbitalEntrySmoothS, OrbitalEntryAimFraction, OrbitalEntryAimCrossMargin, OrbitalEntryAimHorizonH,
    };

    public static readonly BoolSpec[] AllBools =
    {
        GLimitEnabled, AutoLaunch, MatchTargetArgPe, ArgPeFixed, OptimiseInsertion, InsertBeforeApoapsis,
        FlyConvexAscent, ConvexOptimiseTiming, ShowConvexPlan, ForceRoll, AscentOwnAttitude, AscentAeroControl, LaunchDescending, Engage, AutoStage, DeorbitArrivalAngleEnabled, LandingGimbalSteers,
        VehicleHeightAuto, LegsAutoDeploy, ParkIdleEngines, SixDofFloorAuto, SixDofGfoldSeed, SixDofFixedTime, SixDofVzEnabled, SixDofNodeGates,
        SixDofThreaded, SixDofSpreadCold, SixDofBiasEnabled, SixDofTrack, ScvxClarabel, CutSupervisorOn, ThreeDofNewAttitude,
        OrbitalEntryTrimAoa, OrbitalEntryEngageInAir, AeroPass, OrbitalEntryAimDeorbit, OrbitalEntryOwnAttitude, OrbitalEntryUseRcs, LandFlip, EntryFlip,
        BellyflopFollowsTouchdown,
    };

    #endregion

    private static T[] Concat<T>(T[] a, T[] b)
    {
        var all = new T[a.Length + b.Length];
        Array.Copy(a, all, a.Length);
        Array.Copy(b, 0, all, a.Length, b.Length);
        return all;
    }

    private static SettingSpec[] Distinct(SettingSpec[] specs)
    {
        var keys = new HashSet<string>(StringComparer.Ordinal);
        var list = new List<SettingSpec>(specs.Length);
        foreach (SettingSpec spec in specs)
        {
            if (keys.Add(spec.Key))
                list.Add(spec);
        }
        return list.ToArray();
    }
}
