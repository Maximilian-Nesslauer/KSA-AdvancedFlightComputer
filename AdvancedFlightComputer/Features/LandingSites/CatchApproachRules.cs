using AdvancedFlightComputer.Guidance.Scvx.SixDof;

namespace AdvancedFlightComputer.Features.LandingSites;

/// <summary>Why a hand-over to touchdown guidance is due (CatchApproachRules.HandoverDue).</summary>
internal enum HandoverReason
{
    /// <summary>Not due yet.</summary>
    None,
    /// <summary>Touchdown's plan is about to turn away from the attitude flown (SixDofTurnAwayDue).</summary>
    TurnAway,
    /// <summary>Touchdown's plan lights its engine within the lead (THREE-DOF TAKEOVER BEFORE IGNITION).</summary>
    Ignition,
    /// <summary>The handing-over mode's plan reaches its ground within the lead (THREE-DOF TAKEOVER BEFORE IMPACT): the backstop.</summary>
    Impact,
    /// <summary>A catch whose standby plan has used up half its corridor margin, and more of it than before (CatchMarginTracker).</summary>
    CatchMargin,
    /// <summary>A catch from a retro glide: the glide's own ignition comes within the lead (CatchApproachRules.RetroCatchHandoverDue), the backstop that never leaves a catch to entry guidance's burn.</summary>
    GlideIgnition,
}

/// <summary>What holds a catch's hand-over on its standby plan's own rules, the ignition and the turn-away (CatchApproachRules.CatchPlanHoldWhy).</summary>
[Flags]
internal enum CatchPlanHold
{
    /// <summary>Nothing holds it.</summary>
    None = 0,
    /// <summary>
    /// Its plans do not show a COMMITTED IGNITION (CatchIgnitionCommit.Committed): over the window, the time to their ignition has not been falling at about a second
    /// a second, or there are not yet enough plans to tell. Both plan rules wait for one.
    /// </summary>
    Uncommitted = 1,
}

/// <summary>What a catch does when its standby has no plan for the hand-over (CatchApproachRules.NoPlanBackstop).</summary>
internal enum NoPlanAction
{
    /// <summary>Nothing yet, or a plan is ready.</summary>
    None,
    /// <summary>Wave the catch off ("NO TOUCHDOWN PLAN"): the standby starts again for the ground off the structure.</summary>
    WaveOff,
    /// <summary>Hand over to touchdown guidance with its cold solve still running.</summary>
    ForceHandover,
}

/// <summary>What a catch standby does with the plan its stale restart has come for (CatchApproachRules.StandbyKeep).</summary>
internal enum StandbyKeepAction
{
    /// <summary>The restart as it always was: cold, from the formula, the ignition lock dropped with the plan.</summary>
    Restart,
    /// <summary>No restart: the plan stays published with its ignition lock, and the re-solves carry on from their own trajectory.</summary>
    Keep,
    /// <summary>Restarted from the plan shifted to now, not from the formula (the lock goes, as with any restart).</summary>
    RestartFromPlan,
}

/// <summary>
/// The catch approach's rules that do not need the game (CatchCorridor.cs has the solver's side): where bellyflop aims a catch's fall and which way its nose points, when touchdown guidance takes
/// the craft, whether a wave-off climbs first, and where it climbs and lands. NO FIXED GATE: a catch is handed over when the standby's own plan says so, its ignition
/// (which the corridor moves earlier) less the lead, or when its margin in the corridor runs low.
/// </summary>
internal static class CatchApproachRules
{
    /// <summary>
    /// WHICH SIDE OF A CATCH BELLYFLOP AIMS ITS FALL ON: the tower's (false), or out on the open side (true). The tower's since 2026-12-11 (the user: "the ship should fall on
    /// the tower side, facing towards the tower. it then flips overhead the tower", and "disable approaches from the open side for now"): the fall is aimed BELLYFLOP AIM
    /// SHORT out on the tower's side with the nose over the tower toward the catch, whatever direction the ship came from. A ship that takes over low may start its flip
    /// before it is there; the log says where it is. AFC_CATCH_OPEN_SIDE=1 aims on the open side with the nose toward the catch from there, and flies the overfly
    /// (CatchPointSpec.OverflyM), which is read but not flown otherwise.
    ///  WHY. The flip and the burn push the ship 60 to 90 m the way its nose pointed. The catches of 2026-11-30 17:57 to 12-06 19:46 all fell 46-58 m out on the tower's side with
    ///  the nose toward the catch, and the push brought them onto it. 505b5b7a took that for a sign error and moved the aim to the open side, but left the nose:
    ///  the push then went away from the catch, and the ship needed about 120 m more height at the hand-over.
    ///  THE PRICE: a fall with no ignition comes down on the tower, not clear of it.
    /// </summary>
    public static readonly bool CatchFromOpenSide = Environment.GetEnvironmentVariable("AFC_CATCH_OPEN_SIDE") == "1";

    /// <summary>
    /// How far out on the catch's open side boostback, its glide and entry guidance aim a catch, m (the user's rule, 2026-12-12: "aim the glide 100m uprange of the
    /// pad, on the open arms side. then touchdown takes over for the final landing", "we are always planning on catching from open side as this is an rtls scenario").
    /// The glide then comes down short of the tower, never onto it, and touchdown guidance flies the last 100 m to the arms through the funnel's open side. Unlike
    /// bellyflop's fall, which aims on the tower's side (CatchFromOpenSide), an engine-first booster arrives from the open side.
    ///  0 SINCE 2026-12-12 17:30 (the user: "aim the retro glide at the target, remove the 100m offset"): the glide now comes in along the open side by its own
    ///  approach line (ThreeDof.KeepApproachLine), so it no longer needs aiming short to arrive from that side. The offset is kept as a knob at zero.
    /// </summary>
    public const double RetroAimOutM = 0.0;

    // ALONG THE CATCH AXIS (2026-12-13, the user after flying Super Heavy tower catches with that day's build: "SH ONLY WORKED ON THE LAST RUN, BUT CAUGHT WELL. can we
    // please increase the constraints on sh for the glide and touchdown? it should approach / burn almost entirely along the catch axis for catches"). The axis is the
    // vertical through the catch point, as real Super Heavy catches fly it: the glide brings the booster over the tower high up with little speed sideways, and the
    // burn comes nearly straight down with a small final divert. Three rules, retro-glide catches only (CatchAim.FromGlide; the Starship's bellyflop catch is unchanged):
    //  1. the late glide's angle of attack capped where the fins cannot hold it (Scvx3DofConfig.LateAlphaMaxDeg), 2. the speed along the approach line at the glide's
    //  ignition held to a dead band (Scvx3DofConfig.ApproachGateWeight), 3. touchdown's lit burn kept inside a cone about the axis (Scvx6DofConfig.AxisConeB).

    /// <summary>
    /// The late glide's angle-of-attack cap for a retro catch, deg (Scvx3DofConfig.LateAlphaMaxDeg), at and under <see cref="RetroLateAlphaBelowM"/>, widening to the glide's
    /// own limit over <see cref="RetroLateAlphaRampM"/> above it. In the day's three flights the plan asked its full 7.5 deg at about 4 km (Mach 1.0-1.05), where the fins
    /// held only 2-3 deg; above 7 km they held 7.5 to within 0.3 deg. AFC_X_GLIDE_LATE_AOA=deg (0 off), AFC_X_GLIDE_LATE_AOA_BELOW=m.
    /// </summary>
    public const double RetroLateAlphaDeg = 2.5;
    public const double RetroLateAlphaBelowM = 5000.0;
    public const double RetroLateAlphaRampM = 2000.0;

    /// <summary>
    /// The approach gate's dead band for a retro catch, m/s (Scvx3DofConfig.ApproachGateSpeedMs): the speed along the approach line at the glide's ignition, over which it is
    /// priced at <see cref="RetroGateWeight"/>. With the line's rows on the speed across it, the burn starts with about this much sideways and, the terminal miss and the
    /// retrograde-tied burn placing it, about v sigma_B / 2 out (105 m at 1.4 km for 15 m/s and a 14 s burn, 4 deg off the vertical). The flights' hand-overs: 50-94 m/s.
    /// AFC_X_GLIDE_GATE=0 off, AFC_X_GLIDE_GATE_MS=v, AFC_X_GLIDE_GATE_W=w.
    /// </summary>
    public const double RetroGateSpeedMs = 15.0;

    /// <summary>
    /// The approach gate's weight (Scvx3DofConfig.ApproachGateWeight), per 10 m/s over the dead band: 100 a m/s, about 3x the line's speed across it (1e4 / XScale), and late
    /// in the glide 0.15-0.4 m of terminal miss (1e5 / XScale) a m/s, so it never moves the landing; high up about 5 m a m/s, which lines up early, where the lift is.
    /// </summary>
    public const double RetroGateWeight = 1e3;

    /// <summary>
    /// TOUCHDOWN'S AXIS CONE for a glide catch (Scvx6DofConfig.AxisConeB): every lit node's horizontal offset from the catch point within A + B (height over it), 15 m at
    /// 100 m, 55 m at 500 m, 130 m at 1250 m, soft at <see cref="GlideCatchAxisConeWeight"/>, with the hand-over's own excess as a fading allowance so it never fights a
    /// hand-over that cannot meet it. Flight 4 of 2026-12-13 planned 88 m off at 736 m against the 77 m this allows. AFC_X_AXIS_CONE=0 off, AFC_X_AXIS_CONE_B=b,
    /// AFC_X_AXIS_CONE_W=w.
    /// </summary>
    public const double GlideCatchAxisConeA = 5.0;
    public const double GlideCatchAxisConeB = 0.10;

    /// <summary>
    /// The axis cone's weight, per 250 m a node. Offline (--catch --band-only --axis-cone 0.10 --axis-w w, 2026-12-13) a hand-over at 2.5 km, 100 m out, 18 m/s in,
    /// -250 m/s (what the glide's gate hands over) went from 15.7 m off the axis at 736 m and 26.6 m at 300 m without the cone to 7.6-8.1 m and 9.9-11.1 m at 300, 1e3
    /// and 3e3, for 60 kg, the burn's worst lean 18 -> 14 deg; at 1e2 (the approach band's weight, first proposed) it converged worse than without it (25 m, the end
    /// 5 m/s off), at 1e4 the ignition moved 330 m. Unlike the band's rows it never stopped a plan converging at 1e3-1e4.
    /// </summary>
    public const double GlideCatchAxisConeWeight = 1e3;

    /// <summary>The late glide's cap for a retro catch, deg, from its switch (AFC_X_GLIDE_LATE_AOA, NaN unset): the switch where set (0 is off), <see cref="RetroLateAlphaDeg"/> otherwise; 0 when not a catch.</summary>
    public static double RetroLateAlphaDegFor(bool catchGlide, double switchDeg)
        => !catchGlide ? 0.0 : double.IsFinite(switchDeg) && switchDeg >= 0.0 ? switchDeg : RetroLateAlphaDeg;

    /// <summary>The height the late cap applies in full under, m, from its switch (AFC_X_GLIDE_LATE_AOA_BELOW, 0 or NaN unset).</summary>
    public static double RetroLateAlphaBelowMFor(double switchM)
        => double.IsFinite(switchM) && switchM > 0.0 ? switchM : RetroLateAlphaBelowM;

    /// <summary>
    /// The approach gate for a retro catch from its switches: on unless AFC_X_GLIDE_GATE=0 (<paramref name="switchedOff"/>) or not a catch, its dead band
    /// AFC_X_GLIDE_GATE_MS where set (NaN unset).
    /// </summary>
    public static (bool On, double SpeedMs) RetroGateFor(bool catchGlide, bool switchedOff, double switchSpeedMs)
        => (catchGlide && !switchedOff, double.IsFinite(switchSpeedMs) && switchSpeedMs >= 0.0 ? switchSpeedMs : RetroGateSpeedMs);

    /// <summary>
    /// How long before the glide's ignition the approach line and gate start to hold for a retro catch (Scvx3DofConfig.ApproachLeadS, 2026-12-14, the user: "the
    /// booster finds it cheaper to swerve at the last moment to kill speed. we want to discourage that"): the hand-over's lead <paramref name="handoverLeadS"/>
    /// (THREE-DOF TAKEOVER BEFORE IGNITION), so the glide is lined up and slowed along the axis when touchdown takes it. Held at the ignition node alone, the glide's
    /// cheapest plan lined up in its last seconds, after the hand-over, and touchdown inherited the swerve. 0 (ignition alone) without a catch or switched
    /// off (<paramref name="switchedOff"/>): OFF by default since its flight of 2026-12-14 10:55 (the glide's solves failed from 20 km); AFC_X_GLIDE_GATE_LEAD=1 on.
    /// </summary>
    public static double RetroGateLeadSFor(bool catchGlide, bool switchedOff, double handoverLeadS)
        => catchGlide && !switchedOff && double.IsFinite(handoverLeadS) && handoverLeadS > 0.0 ? handoverLeadS : 0.0;

    /// <summary>The approach gate's weight a glide config is built with (Scvx3DofConfig.ApproachGateWeight), from AFC_X_GLIDE_GATE_W (NaN unset; 0 allocates nothing).</summary>
    public static double RetroGateWeightFor(double switchWeight)
        => double.IsFinite(switchWeight) && switchWeight >= 0.0 ? switchWeight : RetroGateWeight;

    /// <summary>
    /// THE APPROACH FUNNEL for a retro catch (Scvx3DofConfig.ApproachFunnelWeight, 2026-12-13, the user: "it still overflies the tower. it should come in from the arm
    /// direction the whole way down, after positioning itself earlier on in its glide"): the speed along the catch's approach line on every glide node held under
    /// <see cref="RetroFunnelSpeedMs"/> at and under <see cref="RetroFunnelBaseM"/>, widening <see cref="RetroFunnelPerKm"/> m/s a km above it: 15 m/s at the
    /// hand-over (2.6-3.5 km), 52 at 5 km, 127 at 8 km. The evening's four flights closed on the site at about 220 m/s at 9-15 km and 160 at 5-6 and were handed
    /// over at 2.6-2.7 km 110-150 m out on the open side still moving 44-52 m/s toward the tower; the burn then carried them 84-114 m past the axis over the tower
    /// and back. The glide's plan had put its braking in its last ~5 s before ignition (62 m/s at 4.5 km, 36 at 3.3, 15 at 2.1 in the offline case), and the
    /// hand-over 5 s before that ignition cut it off. The funnel ends at the hand-over's height, not the ignition's, so the braking is planned higher.
    ///  Offline (--3dof-ksa --funnel-sweep, case 7 with the gate and the 2.5 deg late cap): at lift x8 the plan brakes at 4.8-7.4 km and is 300 m out at 16 m/s by
    ///  3.5 km (without: 290 m out at 36 m/s at 3.3 km), +0.7 % propellant, 16 iterations (18 without); at lift x5.8 (the game's 0.72) -3.3 %, 23 iterations; x4
    ///  -1.4 %, 13. Funnelled from 1.5 km at 12 m/s a km instead, it was too tight for the distance the glide must cover: the plan lit at 5.5 km 2.2 km out, +39 %,
    ///  never converged.
    ///  OFF BY DEFAULT since 2026-12-14: in the flight of 2026-12-13 21:27 the glide was already at its angle-of-attack and fin limits, the funnel asked braking the air
    ///  could not give, the plan's burn grew to 18.6 s (14-15 s before), re-solves were refused on mass from 38 km down and the glide handed over at 2967 m with no plan.
    /// AFC_X_GLIDE_FUNNEL=1 on, AFC_X_GLIDE_FUNNEL_MS=v, AFC_X_GLIDE_FUNNEL_BASE=m, AFC_X_GLIDE_FUNNEL_PER_KM=s, AFC_X_GLIDE_FUNNEL_W=w (0 allocates nothing).
    /// </summary>
    public const double RetroFunnelSpeedMs = 15.0;
    public const double RetroFunnelBaseM = 3500.0;
    public const double RetroFunnelPerKm = 25.0;

    /// <summary>The funnel's weight a node, per 10 m/s over it (the gate's scale): about a third of the gate's, on each of the glide's 12 nodes. Offline the plan is the same from 1e2 to 1e3.</summary>
    public const double RetroFunnelWeight = 3e2;

    /// <summary>The approach funnel for a glide (on, speed m/s, base m, widening m/s a metre), from its switches (NaN unset): on for a retro catch unless switched off.</summary>
    public static (bool On, double SpeedMs, double BaseM, double PerM) RetroFunnelFor(bool catchGlide, bool switchedOff, double switchSpeedMs, double switchBaseM, double switchPerKm)
        => (catchGlide && !switchedOff,
            double.IsFinite(switchSpeedMs) && switchSpeedMs >= 0.0 ? switchSpeedMs : RetroFunnelSpeedMs,
            double.IsFinite(switchBaseM) && switchBaseM >= 0.0 ? switchBaseM : RetroFunnelBaseM,
            (double.IsFinite(switchPerKm) && switchPerKm >= 0.0 ? switchPerKm : RetroFunnelPerKm) / 1000.0);

    /// <summary>The funnel's weight a glide config is built with (Scvx3DofConfig.ApproachFunnelWeight), from AFC_X_GLIDE_FUNNEL_W (NaN unset; 0 allocates nothing).</summary>
    public static double RetroFunnelWeightFor(double switchWeight)
        => double.IsFinite(switchWeight) && switchWeight >= 0.0 ? switchWeight : RetroFunnelWeight;

    /// <summary>
    /// Touchdown's axis cone for a build (Scvx6DofConfig.AxisConeA, AxisConeB, AxisConeWeight): only for a catch flown from a retro glide (<paramref name="glideCatch"/>,
    /// CatchAim.FromGlide), not with AFC_X_AXIS_CONE=0 (<paramref name="switchedOff"/>); B and the weight from AFC_X_AXIS_CONE_B and AFC_X_AXIS_CONE_W where set (NaN
    /// unset). (0, 0, 0) is none, which assembles exactly the problem without it.
    /// </summary>
    public static (double A, double B, double Weight) GlideCatchAxisConeFor(bool glideCatch, bool switchedOff, double switchB, double switchWeight)
    {
        if (!glideCatch || switchedOff)
            return (0.0, 0.0, 0.0);
        double b = double.IsFinite(switchB) && switchB >= 0.0 ? switchB : GlideCatchAxisConeB;
        double w = double.IsFinite(switchWeight) && switchWeight >= 0.0 ? switchWeight : GlideCatchAxisConeWeight;
        return b > 0.0 && w > 0.0 ? (GlideCatchAxisConeA, b, w) : (0.0, 0.0, 0.0);
    }

    /// <summary>
    /// THE GLIDE CATCH'S BURN TILT, deg from vertical, or 0 for none (an experiment, OFF by default, AFC_X_GLIDE_CATCH_TILT=deg, 0 or NaN unset): touchdown's angle-of-attack
    /// limit with the air fixed straight up (Ksa6DofSetup.TryBuild), so a glide catch's burn leans at most this from vertical, never more than the AOA LIMIT
    /// <paramref name="aoaLimitDeg"/> it replaces. Only meant on once the gate hands over at 20 m/s or less sideways.
    /// </summary>
    public static double GlideCatchTiltDegFor(bool glideCatch, double switchDeg, double aoaLimitDeg)
        => glideCatch && double.IsFinite(switchDeg) && switchDeg > 0.0 && aoaLimitDeg > 0.0 ? Math.Min(aoaLimitDeg, switchDeg) : 0.0;

    /// <summary>
    /// THE GLIDE CATCH'S COAST, ROLL FREE: the share of the catch twist's price on the coast's nodes (Scvx6DofConfig.CatchTwistCoastShare) - none for a catch flown
    /// from a retro glide (<paramref name="glideCatch"/>, CatchAim.FromGlide), unless AFC_X_GLIDE_COAST_ROLL_FREE=0 (<paramref name="switchedOff"/>); the config's
    /// own <paramref name="share"/> (a quarter) for everything else, the Starship's bellyflop catch among them. The burn keeps the full price.
    ///  WHY (2026-12-13, the Super Heavy catches of 16:39, 16:41 and 16:53). The standby's cold solves stalled from 16 km to the hand-over on a qz defect at
    ///  interval 0, 4-14x the gate, and touchdown took the glide with no plan. The coast rolls on the grid fins and the RCS (the plan has all three fins, at the catch's 0.6 share; their roll is weak
    ///  supersonic at 14-16 km, where the stalls began, and the plan's RCS gives about 2 deg/s^2): with 40-60 deg of twist at node 0 the price made a roll jump over interval 0, paid in loosely priced virtual control (~600), cheaper than
    ///  carrying the twist honestly (~1e4). The roll authority is not the cause: the same offline repro stalls at the quarter share with 8-15x the roll torque (~0.2-0.45 MN m). The morning's flight converged only because the glide was rolling the booster toward
    ///  the catch heading at 2-6 deg/s. Offline (a tail-first 50-node standby, RCS 0.030 rad/s^2, twist 0-45 deg, roll rate 0 or -0.09 rad/s): of the 8 cases
    ///  with 15-45 deg of twist, at the quarter share 7 never got under the gate and 1 only at iteration 20 with its coast collapsed to 0 s; with none all 8 did in
    ///  3-5 iterations, the twist rolled out on RCS over the coast. Shares of 0.05 and 0.02 still stalled at 25-45 deg.
    ///  A bellyflop catch keeps its quarter, as before (unchanged, not re-tested).
    /// </summary>
    public static double TwistCoastShareFor(bool glideCatch, bool switchedOff, double share)
        => glideCatch && !switchedOff ? 0.0 : share;

    /// <summary>
    /// The unit vector over the ground, site frame, from where a catch's fall is aimed to the catch point: the open direction from the tower's side, against it from the open
    /// side (<paramref name="fromOpenSide"/>, CatchFromOpenSide). The aim (BellyflopAimOffset) lies against it, and the nose (CatchFallRules.NoseHeading) takes the heading
    /// along the catch's line nearest it, or it itself with no line. False with no open side declared: a landing, or a catch that keeps the landing's aim.
    /// </summary>
    public static bool TowardCatch(double openX, double openY, bool fromOpenSide, out double x, out double y)
    {
        double length = Math.Sqrt(openX * openX + openY * openY);
        if (!(length > 0.5))
        {
            x = y = double.NaN;
            return false;
        }
        double sign = fromOpenSide ? -1.0 : 1.0;
        (x, y) = (sign * openX / length, sign * openY / length);
        return true;
    }

    /// <summary>
    /// The horizontal offset, site frame, added to the craft's position to give bellyflop's planner its state about the aim point. The planner flies the position plus this
    /// offset to zero, so THE AIM POINT IS THE SITE LESS THE OFFSET, and the offset points from the aim to the site. A landing, and a catch with no open side, aim BELLYFLOP
    /// AIM SHORT short of the site along the bearing to it. A catch with an open side aims it along that side's line instead (TowardCatch), so every approach ends on the arms'
    /// centreline: along the bearing the point sat off it by the aim short times the sine of the angle between the approach and the arms (the user, 2026-11-30:
    /// "consistently off to the side, but still aligned with the target").
    /// </summary>
    /// <param name="openX">The catch's open side, unit and horizontal, with <paramref name="openY"/>; 0 or NaN for none.</param>
    /// <param name="overflyM">The catch's overfly, m: from the open side only, the distance in place of AIM SHORT where the catch declares one.</param>
    public static (double X, double Y) BellyflopAimOffset(double aimShortM, double bearingX, double bearingY, double openX, double openY, double overflyM, bool fromOpenSide)
    {
        double distance = Math.Max(aimShortM, 0.0);
        if (!TowardCatch(openX, openY, fromOpenSide, out double x, out double y))
            return (distance * bearingX, distance * bearingY);
        if (fromOpenSide && overflyM > 0.0)
            distance = overflyM;
        return (distance * x, distance * y);
    }

    /// <summary>The offset's part along the bearing, m: what the entry's range target adds (bellyflop takes the crossrange).</summary>
    public static double AlongTrack((double X, double Y) offset, double bearingX, double bearingY) => offset.X * bearingX + offset.Y * bearingY;

    /// <summary>
    /// THE EARLIEST A CATCH'S MARGIN HAND-OVER COMES, s before the standby plan's ignition (HandoverDue's marginLeadMaxS): a corridor margin that runs low further out
    /// waits until then; the hand-over by ignition (THREE-DOF TAKEOVER BEFORE IGNITION) comes after it.
    ///  WHY (harness 2026-11-29 03:31-04:08). Right after the standby's cold solve converged near 2 km its warm plans swung their burn while they settled, and the
    ///  margin rule handed catches over there, 23-27 s before the ignition, on two plans in a row under the mass floor or a 0.5 m funnel excess. Handing over early
    ///  wins nothing back: those ships planned 32-34 s burns and ran dry, where the ones handed over at the latest (5 s before the ignition, 740-840 m) did not. The
    ///  margin is the standby's tightening, so a hand-over 10 s out still has the flown corridor to meet.
    ///  10 s, not the catch-harness line's 20 (18308542, on a line whose catch hand-over by ignition came 15 s before it; here it comes 5 s before): the
    ///  flights handed over 23-27 s out (03:31:50, 03:32:14, 03:39:09, 03:51:58, 03:52:10, 03:52:22) planned their burns up from about 23 s to 28-33 s some 13-17 s
    ///  before the ignition and lit at 847-917 m, so a hand-over 20 s out would still come before that growth; the one handed over 9.1 s out (03:58:20) planned
    ///  14-17 s burns and lit at 449 m, as the ones handed over at the latest did (310-580 m). AFC_XBF_CatchMarginHandoverLeadMaxS overrides it for an A/B.
    /// </summary>
    public const double CatchMarginHandoverLeadMaxS = 10.0;

    /// <summary>
    /// A COMMITTED IGNITION (CatchIgnitionCommit): the window of standby plans its rate is measured over, in hand-over leads (THREE-DOF TAKEOVER BEFORE IGNITION):
    /// twice the lead, so a plan handed over at its ignition less the lead has shown that ignition holding from three leads out.
    ///  WHY (2026-11-29 17:29-18:44). The 25 s floor (CatchPlanHandoverEarliestS, gone) held six of nine catches to 23-25 s before bellyflop's ground on plans that
    ///  lit about 5 s ahead with 35-56 s burns, their ignition sliding along with the clock; three crashed. Over one lead, 17:32:25's plans looked committed at
    ///  74144-74148 (the ignition held at 74152-74153 while the time to it fell from 8.8 s to 5 s) and then slid on; over two the window takes in the 4.6 s jump
    ///  before that, and every replay in CatchHandoverGuardChecks comes out as below.
    /// </summary>
    public const double CommitWindowLeads = 2.0;

    /// <summary>
    /// A COMMITTED IGNITION's rate tolerance (CatchIgnitionCommit), s of ignition drift per s of plan time: the midpoint between a committed ignition (it stays put,
    /// the time to it falls a second a second) and a sliding one (it moves with the clock, the time to it holds). The measured drift must be inside it by
    /// CommitSigmas of its uncertainty.
    /// </summary>
    public const double CommitRateTolerance = 0.5;

    /// <summary>
    /// How many of the measured drift's uncertainties (CatchIgnitionCommit.RateUncertainty) must fit inside CommitRateTolerance: the larger of the fit's own standard
    /// error (the scatter of the plans' ignitions about it) and the window's sampling resolution, one re-solve spacing over the window.
    /// </summary>
    public const double CommitSigmas = 2.0;

    /// <summary>What holds a catch's standby plan's own hand-over rules now (the ignition less the lead, the turn-away): an ignition not committed (CatchIgnitionCommit.Committed).</summary>
    public static CatchPlanHold CatchPlanHoldWhy(bool committed) => committed ? CatchPlanHold.None : CatchPlanHold.Uncommitted;

    /// <summary>The hold's reasons for the log, e.g. "ITS IGNITION NOT COMMITTED: THE TIME TO IT FELL 0.04 s A SECOND (+-0.12) OVER 9.8 s OF 48 PLANS, NOT ABOUT 1".</summary>
    public static string CatchPlanHoldText(CatchPlanHold why, CatchIgnitionCommit commit)
    {
        if ((why & CatchPlanHold.Uncommitted) == 0)
            return "";
        if (commit == null || !double.IsFinite(commit.Rate))
            return FormattableString.Invariant(
                $"ITS IGNITION NOT COMMITTED: {commit?.WindowCount ?? 0} PLANS OVER {(commit != null && double.IsFinite(commit.WindowSpanS) ? commit.WindowSpanS : 0.0):F1} s, TOO FEW TO TELL");
        string text = FormattableString.Invariant(
            $"ITS IGNITION NOT COMMITTED: THE TIME TO IT FELL {1.0 - commit.Rate:F2} s A SECOND (+-{commit.RateUncertainty:F2}) OVER {commit.WindowSpanS:F1} s OF {commit.WindowCount} PLANS");
        if (!commit.Steady && double.IsFinite(commit.OlderRate) && double.IsFinite(commit.NewerRate))
            return text + FormattableString.Invariant(
                $", NOT STEADY: {1.0 - commit.OlderRate:F2} (+-{commit.OlderRateUncertainty:F2}) OVER THE OLDER HALF, {1.0 - commit.NewerRate:F2} (+-{commit.NewerRateUncertainty:F2}) OVER THE NEWER");
        return text + ", NOT ABOUT 1";
    }

    /// <summary>
    /// When the hand-over to touchdown guidance is due, and why: the earliest of the standby plan's ignition less <paramref name="leadS"/>, the handing-over mode's ground
    /// less <paramref name="impactLeadS"/> (relative to that mode's own plan, so never a fixed height) and <paramref name="turnAway"/>; for a catch whose corridor margin
    /// runs low (<paramref name="marginLow"/>), now, but no earlier than <paramref name="marginLeadMaxS"/> before the ignition (CatchMarginHandoverLeadMaxS). Without a
    /// catch this is today's rule exactly.
    /// A CATCH'S PLAN RULES (the ignition less the lead, the turn-away) only on a COMMITTED IGNITION (<paramref name="planCommitted"/>: CatchIgnitionCommit.Committed);
    /// the margin and the mode's ground less the lead are backstops and are never held. The default (committed) is the rule as it was before 2026-11-29 15:11 exactly.
    /// <paramref name="ignitionRuleHeld"/> (AFC_X_LOCK_SETTLE, IgnitionSearchRules.LockSettleHolds) holds the ignition less the lead alone, the rest as it is; false by default.
    /// </summary>
    public static (double Due, HandoverReason Reason) HandoverDue(double now, double ignition, double leadS, double modeEnd, double impactLeadS, double turnAway,
                                                                bool isCatch, bool marginLow, double marginLeadMaxS = CatchMarginHandoverLeadMaxS,
                                                                bool planCommitted = true, bool ignitionRuleHeld = false)
    {
        double byIgnition = ignition - Math.Max(leadS, 0.0), byImpact = modeEnd - Math.Max(impactLeadS, 0.0);
        if (ignitionRuleHeld)
            byIgnition = double.PositiveInfinity;
        if (isCatch && !planCommitted)
        {
            byIgnition = double.PositiveInfinity;
            turnAway = double.PositiveInfinity;
        }
        double due = Math.Min(Math.Min(byIgnition, byImpact), turnAway);
        if (isCatch && marginLow && now < due && !(now < ignition - marginLeadMaxS))
            return (now, HandoverReason.CatchMargin);
        if (!(now >= due))
            return (due, HandoverReason.None);
        HandoverReason why = now >= turnAway && turnAway <= Math.Min(byIgnition, byImpact) ? HandoverReason.TurnAway
            : byIgnition <= byImpact ? HandoverReason.Ignition : HandoverReason.Impact;
        return (due, why);
    }

    /// <summary>What the margin rule reads off a standby plan's excess (CatchMarginTracker.Note): the geometry alone, never the mass floor's PROPELLANT flag.</summary>
    public static double MarginReading(CatchExcess excess) => excess?.GeometryWorst ?? 0.0;

    // ---------------------------------------------------------------- a catch from a retro burn

    // A CATCH FROM A RETRO BURN. Entry guidance's glide (3-DOF: RETRO BURN after an orbital entry, a booster's glide after its boostback, LAND NOW's RETRO BURN) ends in
    // touchdown guidance as bellyflop does, so a catch flies through it on the SAME machinery as through bellyflop, not a copy of it: touchdown guidance takes the
    // craft in the glide, before any engine lights, owns the ignition (its standby plans the coast and the burn, and the catch's ignition search locks the ignition),
    // and plans inside the catch's corridor and keep-outs, at chopstick height, as a ground landing's touchdown with its site raised. The hand-over waits for a committed
    // ignition with the same backstops as bellyflop's (HandoverDue, NoPlanBackstop). Only three things differ, below: the switches that let entry guidance fly its own
    // burn are overridden for a catch, the standby starts as early as bellyflop's (TOUCHDOWN FROM before the glide's ground), and the glide's own ignition is one more
    // backstop, since unlike bellyflop the glide lights an engine itself.
    //  WHY (the user, 2026-12-07): "we also need a path for a catch from a retro burn ... as a start, this should use existing catch machinery." Through entry
    //  guidance's own burn, the catch would have been flown on a point-mass plan that knows neither the corridor nor the keep-outs, and handed to touchdown guidance
    //  mid-burn, 5 s from the catch point (ThreeDofSixDofTimeS).

    /// <summary>
    /// Whether touchdown guidance owns the ignition of entry guidance's glide (takes the craft before the engine lights, VehicleAutopilotState.SixDofOwnsIgnition), and
    /// whether entry guidance hands over to it and prepares it at all (ThreeDofSixDofHandover, ThreeDofTouchdownPrepare): the switch as set, or always for a catch
    /// (<paramref name="isCatch"/>), which is never left to entry guidance's own burn.
    /// </summary>
    public static bool RetroTouchdownTakes(bool setting, bool isCatch) => setting || isCatch;

    /// <summary>
    /// Whether touchdown guidance's standby runs in entry guidance's glide at <paramref name="now"/>: <paramref name="prepareS"/> (TOUCHDOWN PREPARES, 15 s) before the
    /// glide's ignition, as before; for a catch also from <paramref name="touchdownFromS"/> (TOUCHDOWN FROM, bellyflop's, 45 s) before the glide's ground, whichever
    /// is earlier, so the catch's ignition search has as long to find and lock an ignition as it has under bellyflop. A plan with no ignition or ground starts nothing.
    /// </summary>
    public static bool RetroStandbyDue(double now, double glideIgnition, double glideEnd, double prepareS, bool isCatch, double touchdownFromS)
        => glideIgnition - now <= prepareS || (isCatch && glideEnd - now <= touchdownFromS);

    /// <summary>
    /// A CATCH'S HAND-OVER FROM A RETRO GLIDE: the catch's own rule (HandoverDue with <paramref name="isCatch"/>: the touchdown plan's ignition less
    /// <paramref name="leadS"/> and the turn-away only on a committed ignition, the margin, the glide's ground less <paramref name="impactLeadS"/>), and the glide's
    /// OWN ignition less the lead (<paramref name="glideIgnition"/>) as one more backstop, never held: unlike bellyflop, the glide lights an engine itself, and a catch
    /// left to that burn is flown on a plan without its corridor or keep-outs. A glide whose burn is shorter than THREE-DOF TAKEOVER BEFORE IMPACT (a booster's 5-7 s)
    /// never reaches it, the ground's backstop comes first; a longer burn (a ship's, after an orbital entry) can. NaN for no glide ignition: HandoverDue's rule alone.
    /// </summary>
    public static (double Due, HandoverReason Reason) RetroCatchHandoverDue(double now, double touchdownIgnition, double leadS, double glideIgnition, double glideEnd,
                                                                          double impactLeadS, double turnAway, bool marginLow, double marginLeadMaxS, bool committed)
    {
        (double due, HandoverReason why) = HandoverDue(now, touchdownIgnition, leadS, glideEnd, impactLeadS, turnAway, true, marginLow, marginLeadMaxS, committed);
        double byGlide = glideIgnition - Math.Max(leadS, 0.0);
        if (why == HandoverReason.CatchMargin || !(byGlide < due))
            return (due, why);
        return (byGlide, now >= byGlide ? HandoverReason.GlideIgnition : HandoverReason.None);
    }

    /// <summary>
    /// The "ground" a retro glide's catch with no standby plan is backstopped on (NoPlanBackstop's modeEnd): the glide's own ground <paramref name="glideEnd"/>, or,
    /// earlier, its ignition less <paramref name="leadS"/> plus <paramref name="impactLeadS"/>, so the forced hand-over (impactLeadS before modeEnd) is due
    /// <paramref name="leadS"/> before the glide lights its own burn, as RetroCatchHandoverDue's glide backstop is with a plan, and the wave-off
    /// (NoPlanWaveOffLeadS before modeEnd) before that. The glide's ground alone for no ignition.
    ///  WHY (review, 2026-12-07). The backstop runs only in the glide, before its ignition (StepEntryTouchdownPrepare). On the glide's ground, a glide burn longer
    ///  than its leads (12 s, 20 s; a booster's after a boostback is 15-20 s) lit with neither due, and entry guidance flew its own burn at the catch with no
    ///  corridor or keep-outs, which is what a catch from a retro burn is there to stop.
    /// </summary>
    public static double RetroNoPlanEnd(double glideIgnition, double glideEnd, double leadS, double impactLeadS)
        => double.IsFinite(glideIgnition) ? Math.Min(glideEnd, glideIgnition - Math.Max(leadS, 0.0) + Math.Max(impactLeadS, 0.0)) : glideEnd;

    /// <summary>
    /// The glide plan a catch's standby and hand-over step on (StepEntryTouchdownPrepare): entry guidance's published plan, or for a catch, while entry guidance
    /// cold-retries with none, the plan the glide keeps flying (<paramref name="kept"/>, Drop3Dof's, until its ignition lock), unless AFC_X_RETRO_KEPT_PLAN=0
    /// (<paramref name="switchedOff"/>). A landing waits for a published plan, as before.
    ///  WHY (2026-12-13, 16:53). Entry guidance's glide re-solves were refused on mass from 4.6 km; each drop left it with no published plan while its cold retry
    ///  converged or gave up, and the standby, the catch's hand-over and its no-plan backstop all returned early on that. The standby stepped 0.6 s between
    ///  3.75 km and 1.3 km (20261213-165417-events.log, 551.50-552.07 then 560.56), there was no hand-over at all, and entry guidance lit its own burn at 1.4 km and crashed. At 16:39 and 16:41 the cold retries
    ///  happened to publish just in time for the backstop. The kept plan is the one being flown; its ignition is the glide's until a new plan publishes.
    /// </summary>
    public static T? RetroPreparePlan<T>(T? published, T? kept, bool isCatch, bool switchedOff) where T : class
        => published ?? (isCatch && !switchedOff ? kept : null);

    // ---------------------------------------------------------------- a stale standby plan kept

    /// <summary>The oldest stale standby plan kept past the restart (StandbyKeep), and the oldest the hand-over then takes, s (AFC_X_STANDBY_KEEP, AFC_X_RETRO_KEEP).</summary>
    public const double StandbyKeepMaxAgeS = 6.0;

    /// <summary>The least time to a kept plan's ignition, s: under it the plan is restarted from instead, so the restart comes before the ignition it would run past.</summary>
    public const double StandbyKeepIgnitionLeadS = 1.0;

    /// <summary>
    /// What a catch standby whose stale restart is due (<paramref name="stale"/>: nothing published for SixDofStandbyStaleRestartS) does with its published plan,
    /// where a keep switch applies (<paramref name="applies"/>; otherwise the restart as before): KEEP it, with its ignition lock, while it has a coast, is no older
    /// than <paramref name="maxAgeS"/> and lights more than <paramref name="leadS"/> from now; past either, RESTART FROM IT while its ignition is still ahead; the
    /// cold restart otherwise. NEVER A DRIFTED PLAN (<paramref name="drifted"/>): the hand-over's readiness has no drift check, so a kept drifted plan could be flown
    /// from the wrong place (2026-12-11 review, F1). A NaN age is never kept; a NaN ignition restarts cold.
    ///  WHY (harness 2026-12-12 night, shfix r6, a Super Heavy retro catch): a plan converged and locked 13.5 s from its ignition was thrown away by the stale
    ///  restart after 3.1 s of refused warm re-solves, not drifted; the cold solves from 4.9 km never converged again and the hand-over came with no plan.
    /// </summary>
    public static StandbyKeepAction StandbyKeep(bool applies, bool stale, bool drifted, bool hasCoast, double ageS, double ignitionInS,
                                                double maxAgeS = StandbyKeepMaxAgeS, double leadS = StandbyKeepIgnitionLeadS)
    {
        if (!applies || !stale || drifted || !hasCoast)
            return StandbyKeepAction.Restart;
        if (ageS <= maxAgeS && ignitionInS > leadS)
            return StandbyKeepAction.Keep;
        return ignitionInS > 0.0 ? StandbyKeepAction.RestartFromPlan : StandbyKeepAction.Restart;
    }

    /// <summary>
    /// The oldest standby plan a retro glide's hand-over (and its claim on the next step) takes, s: <paramref name="standbyAgeS"/> (SixDofStandbyMaxPlanAgeS, 0.5 s)
    /// as always, unless AFC_X_RETRO_KEEP is on (<paramref name="keepOn"/>) for a catch: then bellyflop's (IgnitionSearchRules.HandoverPlanAgeS, 2.5 s, which a
    /// search's adopted plan, solved about 2 s back, fits in), or <paramref name="keptAgeS"/> for the plan the keep holds while it is still the one published
    /// (<paramref name="keptPublished"/>). One rule for both readiness tests: with the claim left at 0.5 s, no kept plan could ever be handed over, and while
    /// it stayed "ready" for the step the no-plan backstop never ran either (2026-12-13 review).
    /// </summary>
    public static double RetroHandoverAgeS(bool keepOn, bool isCatch, bool keptPublished, double standbyAgeS, double keptAgeS = StandbyKeepMaxAgeS)
        => !keepOn || !isCatch ? standbyAgeS : keptPublished ? keptAgeS : IgnitionSearchRules.HandoverPlanAgeS;

    // ---------------------------------------------------------------- no standby plan

    /// <summary>
    /// A catch's backstop when its standby has published no plan the hand-over can take (NoPlanBackstop): the catch is waved off this long before the handing-over mode's
    /// ground, s, so the standby starts again for a ground landing off the structure while there is height to plan it.
    /// </summary>
    public const double NoPlanWaveOffLeadS = 20.0;

    /// <summary>
    /// How long a standby must have gone without a plan the hand-over can take before the backstop acts, s, the wave-off and the forced hand-over alike: the standby's
    /// own restart after a stale plan (SixDofStandbyStaleRestartS), so a standby between a restart and its next plan, or one a refused re-solve has left a moment
    /// past the hand-over's plan age, is not waved off or taken for it.
    /// </summary>
    public const double NoPlanWaveOffAfterS = 3.0;

    /// <summary>
    /// What a catch does with no standby plan ready at <paramref name="now"/>, once the standby has had none for NoPlanWaveOffAfterS (<paramref name="noPlanForS"/>):
    /// from <paramref name="modeEnd"/> less <paramref name="impactLeadS"/> (THREE-DOF TAKEOVER BEFORE IMPACT, the published plan's own backstop) with a standby running
    /// (<paramref name="standbyRunning"/>), hand over anyway, so touchdown guidance flies on with its cold solve rather than the handing-over mode flying the craft into
    /// the structure; before that, from <paramref name="modeEnd"/> less <paramref name="waveOffLeadS"/>, wave the catch off, once (<paramref name="wavedOff"/>), unless
    /// the standby's cold solve is worth waiting for (<paramref name="coldSolveWorthWaiting"/>: ColdSolveWorthWaiting, its gate falling or near), which the forced
    /// hand-over then takes on. Nothing with a plan ready: the hand-over rule (HandoverDue) has it.
    ///  WHY (harness 2026-11-29 03:58 p6 and 04:08 p2). Every hand-over rule, the impact backstop included, read the published plan, and those standbys never published
    ///  one: their cold solves were restarted eleven times from 2 km down to 63 m, and bellyflop flew the ship into the tower belly first at 41 m/s.
    /// </summary>
    public static NoPlanAction NoPlanBackstop(double now, double modeEnd, bool planReady, double noPlanForS, bool standbyRunning, bool wavedOff,
                                              double waveOffLeadS = NoPlanWaveOffLeadS, double impactLeadS = 12.0, bool coldSolveWorthWaiting = false)
    {
        if (planReady || !double.IsFinite(modeEnd) || noPlanForS < NoPlanWaveOffAfterS)
            return NoPlanAction.None;
        if (standbyRunning && now >= modeEnd - Math.Max(impactLeadS, 0.0))
            return NoPlanAction.ForceHandover;
        if (!wavedOff && now >= modeEnd - Math.Max(waveOffLeadS, 0.0) && !coldSolveWorthWaiting)
            return NoPlanAction.WaveOff;
        return NoPlanAction.None;
    }

    /// <summary>
    /// Whether a catch standby's cold solve is worth waiting for rather than waving the catch off (NoPlanBackstop): more than ColdGateWindow iterations run, and its
    /// gate still falling fast enough to get through within <paramref name="iterationsLeft"/> (ColdGateStillFalling) or near it (the last window's best within
    /// ColdGateNearRatio). A solve too new to judge is not: a wave-off holds for evidence, not for hope.
    /// </summary>
    public static bool ColdSolveWorthWaiting(IReadOnlyList<double> gates, int iterationsLeft)
    {
        if (gates == null || gates.Count <= ColdGateWindow)
            return false;
        if (ColdGateStillFalling(gates, iterationsLeft))
            return true;
        double best = double.PositiveInfinity;
        for (int i = gates.Count - ColdGateWindow; i < gates.Count; i++)
            if (double.IsFinite(gates[i]))
                best = Math.Min(best, gates[i]);
        return best <= ColdGateNearRatio;
    }

    // ---------------------------------------------------------------- the standby's cold solve

    /// <summary>The iterations over which a catch standby's cold-solve gate is judged to be falling (ColdGateStillFalling).</summary>
    public const int ColdGateWindow = 4;

    /// <summary>A cold solve whose latest gate is more than this many times its best in the window has run off, and is not falling (ColdGateStillFalling).</summary>
    public const double ColdGateRunOffShare = 2.0;

    /// <summary>A stalled iterate seeds the restart only while its own gate is under this many times the tolerances; past it, the formula's seed does.</summary>
    public const double ColdIterateSeedMaxGate = 5.0;

    /// <summary>
    /// A cold solve whose best gate in the last ColdGateWindow iterations is within this many times the tolerances is NEAR (CatchColdStalled): it runs on
    /// ColdGateNearExtraIterations past the guidance's stall count before a flat gate restarts it.
    ///  WHY (harness 2026-11-29). The 50-node solves that published sat flat at 1.46-1.47 and then dropped straight through: 04:24:08 went 1.47, 1.46, then 0.63
    ///  at its tenth; 04:24:44 1.47 three times, 1.46, then 0.633 at its twelfth. The never flights' 50-node solves were restarted at their twelfth after five
    ///  iterations at 1.44-1.48, which the fall alone (ColdGateStillFalling) restarts the same.
    /// </summary>
    public const double ColdGateNearRatio = 1.5;

    /// <summary>The iterations a NEAR cold solve (ColdGateNearRatio) runs on past the guidance's stall count.</summary>
    public const int ColdGateNearExtraIterations = 4;

    /// <summary>
    /// The restart of a catch standby's run of stalled cold solves from which the stalled iterate seeds the next (CatchColdRestart's iterateSeeds), 1-based: the first
    /// restart is the formula's seed as flown, which converged the 2026-11-29 03:52:22 p5 and 03:57:56 p2 restarts in 8-10 iterations; the iterate's seed, there for
    /// the never flights' eleven formula restarts, is not flown. AFC_XBF_CatchIterateSeedFromRestart overrides it (1: every restart).
    /// </summary>
    public const int CatchIterateSeedFromRestart = 2;

    /// <summary>
    /// Whether a cold solve's gate (the warm gate's ratio after each iteration, in order; one not finite counts as +infinity) is still falling fast enough to be worth
    /// running on: the best within the last <paramref name="window"/> iterations under the best before them, by a ratio that, kept up, brings it through the gate (1.0)
    /// within <paramref name="iterationsLeft"/> more iterations, its latest iterate not run off from that best (ColdGateRunOffShare). True while there are no more
    /// iterations than the window.
    ///  The 2026-11-29 04:08 p2 standby's first cold solve went 2.59, 2.61, 2.36, 2.27, 2.28, 1.59, 1.60, 1.62, 1.25 from its fourth iteration and was restarted at the
    ///  twelfth as stalled (Ksa6DofGuidance.NeedsMoreNodes asks only that twelve have run); its 50-node restart sat at 1.47-1.44 for five, which at that rate needs some
    ///  seventy more: a stall. The 04:06 p6 standby's first went 1.55, 1.58, 1.20, 1.19, 1.17, 1.16 to its twelfth: falling, and near.
    /// </summary>
    public static bool ColdGateStillFalling(IReadOnlyList<double> gates, int iterationsLeft, int window = ColdGateWindow)
    {
        if (gates == null || gates.Count <= window)
            return true;
        int n = gates.Count;
        double before = double.PositiveInfinity, best = double.PositiveInfinity;
        for (int i = 0; i < n; i++)
        {
            double g = double.IsFinite(gates[i]) && gates[i] >= 0.0 ? gates[i] : double.PositiveInfinity;
            if (i < n - window)
                before = Math.Min(before, g);
            best = Math.Min(best, g);
        }
        if (!double.IsFinite(best))
            return false;
        // Not one whose latest iterate has run off from its best (the 03:58 p6 standby's from 685 m: 10.6 to 50.5 in two).
        double last = gates[n - 1];
        if (double.IsFinite(last) && last > ColdGateRunOffShare * best)
            return false;
        if (best <= 1.0 || !double.IsFinite(before))
            return true;
        if (!(best < before))
            return false;
        // Windows still to go at this window's ratio: ln(1 / best) / ln(best / before).
        double windows = Math.Log(best) / Math.Log(before / best);
        return windows * window <= Math.Max(iterationsLeft, 0);
    }

    /// <summary>
    /// Whether a catch's cold solve (the standby's, or touchdown guidance's after it took the standby) has stalled: the guidance's own flag
    /// (<paramref name="needsMoreNodes"/>: its stall count of iterations run, the gate not met), its gate no longer falling fast enough to get through within
    /// <paramref name="iterationsLeft"/> (ColdGateStillFalling), and not NEAR the gate (ColdGateNearRatio) within ColdGateNearExtraIterations past
    /// <paramref name="stallIterations"/>.
    /// </summary>
    public static bool CatchColdStalled(bool needsMoreNodes, IReadOnlyList<double> gates, int iterationsLeft, int stallIterations = 12)
    {
        if (!needsMoreNodes || ColdGateStillFalling(gates, iterationsLeft))
            return false;
        if (gates != null && gates.Count < stallIterations + ColdGateNearExtraIterations)
        {
            double best = double.PositiveInfinity;
            for (int i = Math.Max(gates.Count - ColdGateWindow, 0); i < gates.Count; i++)
                if (double.IsFinite(gates[i]))
                    best = Math.Min(best, gates[i]);
            if (best <= ColdGateNearRatio)
                return false;
        }
        return true;
    }

    /// <summary>
    /// A catch standby's cold solve after an iteration that did not reach the gate: whether to restart it, and from what. <paramref name="needsMoreNodes"/> is the
    /// guidance's own stall flag (twelve iterations run, the gate not met), which restarts it only once it has stalled (CatchColdStalled: the gate no longer falling
    /// fast enough to get through it by the limit, and not near it); <paramref name="coldLimit"/> iterations restart it whatever. A restart is seeded with the stalled
    /// iterate's burn and coast (<paramref name="iterSigma"/>, <paramref name="iterCoast"/>) when <paramref name="iterateSeeds"/> (CatchIterateSeedFromRestart) and
    /// the gate its last iteration reached (<paramref name="gates"/>' last) is under ColdIterateSeedMaxGate, else with the formula's (<paramref name="seedSigma"/>,
    /// <paramref name="seedCoast"/>).
    ///  WHY (2026-11-29 04:08 p2). Every restart went back to bellyflop's 15 s seed, and the burn the solve had grown from it, about 1.5 s an iteration toward the 23-29 s
    ///  its iterates reached, was thrown away each time: eleven restarts from 2 km to 63 m, and no plan.
    /// </summary>
    public static (bool Restart, double Sigma, double Coast, bool FromIterate) CatchColdRestart(bool needsMoreNodes, int coldIterations, int coldLimit,
                                                                                        IReadOnlyList<double> gates, double iterSigma, double iterCoast,
                                                                                        double seedSigma, double seedCoast, bool iterateSeeds = true,
                                                                                        int stallIterations = 12)
    {
        bool stalled = CatchColdStalled(needsMoreNodes, gates, coldLimit - coldIterations, stallIterations);
        if (!stalled && coldIterations < coldLimit)
            return (false, seedSigma, seedCoast, false);
        // The gate of the iteration just run, not the guidance's last gated ratio, which an iteration refused before the gate leaves at an earlier one's.
        double lastGate = gates is { Count: > 0 } ? gates[^1] : double.PositiveInfinity;
        bool usable = iterateSeeds && double.IsFinite(lastGate) && lastGate <= ColdIterateSeedMaxGate && double.IsFinite(iterSigma) && iterSigma > 0.0
                      && double.IsFinite(iterCoast) && iterCoast >= 0.0;
        return usable ? (true, iterSigma, iterCoast, true) : (true, seedSigma, seedCoast, false);
    }

    // ---------------------------------------------------------------- the wave-off

    /// <summary>A wave-off is LATE, and climbs to a hover first, when touchdown guidance flies the craft with its engine lit or its CoM under <paramref name="lateM"/> above the catch point.</summary>
    public static bool WaveOffIsLate(bool touchdownFlies, bool engineLit, double comAboveCatchM, double lateM)
        => touchdownFlies && (engineLit || !(comAboveCatchM >= lateM));

    /// <summary>The point a late wave-off climbs to, site frame relative to the catch point (+z up): out along the open side and up.</summary>
    public static (double X, double Y, double Z) HoverPoint(double openX, double openY, double outM, double upM)
        => (Math.Max(outM, 0.0) * openX, Math.Max(outM, 0.0) * openY, Math.Max(upM, 0.0));

    /// <summary>Where a waved-off craft lands, horizontally from the catch point as it stands: along the open side and across it (up x open).</summary>
    public static (double X, double Y) ApronPoint(double openX, double openY, double alongM, double acrossM)
        => (alongM * openX - acrossM * openY, alongM * openY + acrossM * openX);

    /// <summary>
    /// The climb's height above the catch point: the wanted one, clipped to what the propellant pays for after the divert's landing (with 20 % on it), never under
    /// <paramref name="leastM"/> (the tail clear of every box). <paramref name="climbKgPerM"/> is the propellant a metre of climb at the minimum throttle costs. Unaffordable when
    /// even the least height is not paid for: the craft then goes straight to the divert.
    /// </summary>
    public static double ClimbHeightM(double wantedM, double leastM, double nowM, double propellantKg, double climbKgPerM, double divertKg,
                                      out bool clipped, out bool unaffordable)
    {
        clipped = false;
        unaffordable = false;
        double spare = propellantKg - 1.2 * Math.Max(divertKg, 0.0);
        double perM = Math.Max(climbKgPerM, 0.0);
        double reach = perM > 0.0 ? nowM + spare / perM : double.PositiveInfinity;
        double height = Math.Max(wantedM, leastM);
        if (reach < height)
        {
            clipped = true;
            height = reach;
        }
        if (height < leastM || spare <= 0.0)
        {
            unaffordable = true;
            return Math.Max(leastM, nowM);
        }
        return height;
    }

    /// <summary>
    /// The first of <paramref name="candidates"/> (ground points, site frame relative to the catch point) where an upright landing hull, radius <paramref name="radiusM"/> from
    /// the ground to <paramref name="heightM"/>, stands at least <paramref name="clearM"/> clear of every raw box; -1 for none.
    /// </summary>
    public static int FirstClearCandidate(IReadOnlyList<(double X, double Y, double GroundZ)> candidates, IReadOnlyList<CatchSiteBox> boxes,
                                          double radiusM, double heightM, double clearM)
    {
        for (int i = 0; i < candidates.Count; i++)
        {
            (double x, double y, double g) = candidates[i];
            if (!double.IsFinite(x) || !double.IsFinite(y) || !double.IsFinite(g))
                continue;
            bool clear = true;
            foreach (CatchSiteBox b in Structure(boxes))
            {
                for (double h = 0.0; h <= Math.Max(heightM, 0.0) + 1e-9 && clear; h += Math.Max(heightM / 8.0, 0.5))
                    if (BoxDistance(b, x, y, g + h) < radiusM + clearM)
                        clear = false;
                if (!clear)
                    break;
            }
            if (clear)
                return i;
        }
        return -1;
    }

    /// <summary>
    /// The boxes that are structure, without the air to keep out of on the approach (CatchSiteBox.ApproachOnly): what a wave-off's legs keep clear of. Counted there, a box
    /// 150 m tall over a tower's top would have a late wave-off climb over it, 150 m higher than the structure asks.
    /// </summary>
    public static CatchSiteBox[] Structure(IReadOnlyList<CatchSiteBox> boxes) => [.. boxes.Where(b => !b.ApproachOnly)];

    /// <summary>The distance from a point to a raw oriented box, m (0 inside).</summary>
    public static double BoxDistance(CatchSiteBox b, double x, double y, double z)
    {
        double dx = x - b.Center[0], dy = y - b.Center[1], dz = z - b.Center[2];
        double[] across = b.Across;
        double a = Math.Max(Math.Abs(dx * b.Along[0] + dy * b.Along[1] + dz * b.Along[2]) - b.HalfAlong, 0.0);
        double c = Math.Max(Math.Abs(dx * across[0] + dy * across[1] + dz * across[2]) - b.HalfAcross, 0.0);
        double u = Math.Max(Math.Abs(dx * b.Up[0] + dy * b.Up[1] + dz * b.Up[2]) - b.HalfUp, 0.0);
        return Math.Sqrt(a * a + c * c + u * u);
    }

    /// <summary>The height above the catch point at which a hull hanging <paramref name="belowComM"/> under its CoM has its tail above every raw box's top plus its margin, m.</summary>
    public static double TailClearHeightM(IReadOnlyList<CatchSiteBox> boxes, double belowComM)
    {
        double top = double.NegativeInfinity;
        foreach (CatchSiteBox b in Structure(boxes))
        {
            double z = b.Center[2] + Math.Abs(b.Along[2]) * b.HalfAlong + Math.Abs(b.Across[2]) * b.HalfAcross + Math.Abs(b.Up[2]) * b.HalfUp + b.MarginM;
            top = Math.Max(top, z);
        }
        return double.IsFinite(top) ? top + Math.Max(belowComM, 0.0) : 0.0;
    }
}

/// <summary>
/// What a catch's fall is turned by, site frame (x east, y north): the catch's open side and its line, horizontal, and the craft's fitting line along its nose and its span
/// (bellyflop's, belly x nose). Zero for what is not declared or not found; all zero for a landing.
/// </summary>
internal readonly record struct CatchFallSite(double OpenX, double OpenY, double LineX, double LineY, double FittingNose, double FittingSpan, bool FromOpenSide)
{
    /// <summary>The heading (radians from east, counterclockwise) from where the fall is aimed to the catch point (CatchApproachRules.TowardCatch); NaN with no open side.</summary>
    public double Toward => CatchApproachRules.TowardCatch(OpenX, OpenY, FromOpenSide, out double x, out double y) ? Math.Atan2(y, x) : double.NaN;
}

/// <summary>
/// HOW A CATCH'S FALL IS AIMED AND TURNED, the one copy: the state from the aim, the nose's heading, the bearing bellyflop's yaw is measured from, the turn's size and the yaw
/// reference. GuidanceWindow.StepBellyflop flies them and the offline falls (--catch-descent) call the same ones in the same order. Headings are radians from east,
/// counterclockwise, in the site frame. When the turn starts is CatchDescent.NoseTurnDue.
/// </summary>
internal static class CatchFallRules
{
    /// <summary>Within this of the catch point, m, the direction to it is not the way the craft is going (BearingToSite).</summary>
    public const double BearingFromNoseM = 100.0;

    /// <summary>The bearing taken from the nose is held within this of the heading wanted, deg: inside the 90 deg bellyflop's yaw may stand off its bearing (BellyflopConfig.YawMaxDeg).</summary>
    public const double BearingFromNoseMaxDeg = 75.0;

    /// <summary>The nose this far off its heading when touchdown guidance starts to plan is said to the player, deg.</summary>
    public const double NoseOffWarnDeg = 15.0;

    /// <summary>The craft's state from the aim point: its position plus the aim's offset (CatchApproachRules.BellyflopAimOffset), so the fall the planner ends at zero ends at the site less the offset.</summary>
    public static double[] AimState(ReadOnlySpan<double> x, double offsetX, double offsetY) => [x[0] + offsetX, x[1] + offsetY, x[2], x[3], x[4], x[5]];

    /// <summary>
    /// The heading the nose is to end at: along the catch's line, so the fitting line lies on it (CatchAimRules.BellyflopNoseHeading), of its two directions the one
    /// nearest <paramref name="kept"/> (the one chosen at the take-over; NaN before), else nearest the catch from the aim, else, with no open side, nearest the bearing.
    /// With no line, the one kept, else straight at the catch. NaN for a landing, and for a catch with neither a line nor an open side.
    /// </summary>
    public static double NoseHeading(in CatchFallSite site, double bearing, double kept)
    {
        double toward = site.Toward;
        double prefer = double.IsFinite(kept) ? kept : double.IsFinite(toward) ? toward : bearing;
        if (CatchAimRules.BellyflopNoseHeading(site.FittingNose, site.FittingSpan, site.LineX, site.LineY, prefer, out double nose))
            return nose;
        return double.IsFinite(kept) ? kept : toward;
    }

    /// <summary>
    /// The bearing while it is followed, before bellyflop flies and after its site has moved: from the craft to the site. Within BearingFromNoseM of a catch with an open
    /// side, from the nose as flown instead, held to BearingFromNoseMaxDeg of the heading wanted: over the site the direction to it is any direction, and a nose already
    /// round was pulled up to 70 deg off again by it, with under a minute to go (2350 m up and 3 m out, offline, 2026-12-11).
    /// </summary>
    /// <param name="x">The craft from the site, site frame.</param>
    /// <param name="noseNow">The nose's heading as flown; NaN where it has none.</param>
    public static double BearingToSite(in CatchFallSite site, ReadOnlySpan<double> x, double held, double noseNow, double kept)
    {
        double range = Math.Sqrt(x[0] * x[0] + x[1] * x[1]);
        if (range <= BearingFromNoseM && double.IsFinite(site.Toward) && double.IsFinite(noseNow))
        {
            double want = NoseHeading(site, noseNow, kept), most = BearingFromNoseMaxDeg * Math.PI / 180.0;
            return CatchAimRules.Wrap(want + Math.Clamp(CatchAimRules.Wrap(noseNow - want), -most, most));
        }
        return range > 0.0 ? Math.Atan2(-x[1], -x[0]) : held;
    }

    /// <summary>
    /// The bearing once bellyflop flies: held, and for a catch with an open side, once the nose turns (<paramref name="turned"/>), brought round with it, as far as the nose
    /// has come and never past the heading wanted. Bellyflop's yaw may stand at most 90 deg off it, and the turn can be 180.
    ///  WHY WITH THE NOSE. The plans price what lies across the bearing at every node and what lies along it only at the end. Left at the approach's bearing with the nose round,
    ///  the ship's miss along the bearing lay across its nose, where only bank closes it: each plan put it off, at about twice the sideways force the craft's bank has once the
    ///  flaps hold it, and the ship came down up to 28 m north or south of the aim (offline, 2026-12-11; 6 m at most with the bearing brought round).
    ///  THE COST. A half turn is asked for at most 90 deg at a time, so from a take-over at 3 to 5 km on the open side the nose comes round later than with a bearing that
    ///  leads it: from 4 km and 600 m out, 32 deg off 23 s before the ground against 3 (--catch-descent's model). Led at every height, a fall from 20 km missed.
    /// </summary>
    public static double BearingHeld(in CatchFallSite site, double held, double noseNow, double kept, bool turned)
    {
        if (!turned || !double.IsFinite(site.Toward) || !double.IsFinite(noseNow))
            return held;
        // Both measured against the yaw reference's sense (YawRefDeg), so a turn of exactly half a circle goes the way the plans turn the nose.
        double left = -CatchAimRules.Wrap(held - NoseHeading(site, held, kept)), come = CatchAimRules.Wrap(noseNow - held);
        return left * come > 0.0 ? CatchAimRules.Wrap(held + Math.Sign(left) * Math.Min(Math.Abs(left), Math.Abs(come))) : held;
    }

    /// <summary>How far the nose is off <paramref name="heading"/>, deg, from where it points now, or from the bearing where it has no heading; 0 for no heading wanted.</summary>
    public static double NoseOffDeg(double heading, double bearing, double noseNow)
        => double.IsFinite(heading) ? Math.Abs(CatchAimRules.Wrap(heading - (double.IsFinite(noseNow) ? noseNow : bearing))) * 180.0 / Math.PI : 0.0;

    /// <summary>The yaw bellyflop's plans pull to, deg off the bearing (BellyflopConfig.YawRefDeg): 0, the nose along the bearing, until the nose turns, then to <paramref name="heading"/>, within the plans' yaw limit.</summary>
    public static double YawRefDeg(double heading, double bearing, bool turned, double yawMaxDeg)
        => turned ? CatchAimRules.BellyflopYawRef(bearing, heading, yawMaxDeg * Math.PI / 180.0) * 180.0 / Math.PI : 0.0;

    /// <summary>For the log: where the craft is from the catch point and how far its nose is off the heading wanted.</summary>
    public static string PlaceText(ReadOnlySpan<double> x, double heading, double bearing, double noseNow)
        => FormattableString.Invariant($"x {x[0]:F0}, y {x[1]:F0} m from the catch point (x east, y north) at {x[2]:F0} m")
           + (double.IsFinite(heading) ? FormattableString.Invariant($", the nose {NoseOffDeg(heading, bearing, noseNow):F0} deg off the {Degrees(heading):F0} deg it is to point") : "");

    /// <summary>For the log: which side of the catch the fall is aimed on, and where. The aim is the site less <paramref name="offset"/>.</summary>
    public static string AimText(in CatchFallSite site, (double X, double Y) offset)
        => FormattableString.Invariant($"the fall is aimed {Math.Sqrt(offset.X * offset.X + offset.Y * offset.Y):F0} m out ")
           + (!double.IsFinite(site.Toward) ? "along the approach" : site.FromOpenSide ? "on the open side" : "on the tower's side")
           + FormattableString.Invariant($", x {0.0 - offset.X:F0}, y {0.0 - offset.Y:F0} m from the catch point (x east, y north)");

    private static double Degrees(double heading) => Math.Round(CatchAimRules.Wrap(heading) * 180.0 / Math.PI) + 0.0;
}

/// <summary>
/// The catch corridor's margin through a standby (CatchCorridorValues tightened, Scvx6DofSolver.CatchExcessOf): low once the worst normalised excess is at least
/// <see cref="LowAt"/> on two plans in a row AND more than <see cref="GrowthAtLeast"/> above the least seen since the standby began. So it fires as the margin erodes
/// while the handing-over mode flies on, and not on a corridor that was never met from here (a structural excess, said once instead).
/// </summary>
internal sealed class CatchMarginTracker
{
    public const double LowAt = 0.5, GrowthAtLeast = 0.25, NotMetAt = 1.0;
    private int _runs;
    private double _least = double.PositiveInfinity;
    private bool _structural;

    /// <summary>Whether the margin is low now.</summary>
    public bool Low { get; private set; }

    /// <summary>No plan noted since the last Reset: the next Note is the first.</summary>
    public bool Fresh => double.IsPositiveInfinity(_least);

    /// <summary>The last plan's worst normalised excess.</summary>
    public double Last { get; private set; }

    /// <summary>Starts again: a new standby, or a refused hand-over that restarts it.</summary>
    public void Reset()
    {
        _runs = 0;
        _least = double.PositiveInfinity;
        _structural = false;
        Low = false;
        Last = 0.0;
    }

    /// <summary>One published standby plan's worst normalised excess. True once, for the first plan, when the corridor is not met from here at all (the note to log).</summary>
    public bool Note(double worst)
    {
        if (!double.IsFinite(worst))
            return false;
        bool first = double.IsPositiveInfinity(_least);
        Last = worst;
        _least = Math.Min(_least, worst);
        bool eroding = worst >= LowAt && worst - _least >= GrowthAtLeast;
        _runs = eroding ? _runs + 1 : 0;
        Low = _runs >= 2;
        if (first && worst >= NotMetAt && !_structural)
        {
            _structural = true;
            return true;
        }
        return false;
    }
}

/// <summary>
/// A catch standby's plans' ignitions, for the hand-over (CatchApproachRules.CatchPlanHoldWhy): each published plan noted once, by its node 0's time and its
/// ignition, and COMMITTED while, over the plans of the last window (CatchApproachRules.CommitWindowLeads hand-over leads of plan time, filled to within one re-solve
/// spacing), the time to their ignition falls at about a second a second: the least-squares drift of the ignition against plan time (Rate: 0 committed, 1 sliding
/// with the clock) inside CatchApproachRules.CommitRateTolerance by CatchApproachRules.CommitSigmas of its uncertainty (RateUncertainty: the larger of the fit's
/// standard error and one re-solve spacing over the window), and STEADY: the drift over the window's older half and over its newer half apart by no more than
/// CatchApproachRules.CommitRateTolerance beyond CatchApproachRules.CommitSigmas of their combined uncertainty (each measured as the window's is), so a window-wide drift that only averages a jump and a slide is
/// not taken for one that holds (2026-11-29 20:50 p4). A rate on plan time, so it reads the same under time warp; fewer than three plans (in either half) say nothing.
///  WHY (2026-11-29 18:19:47, 18:43:58): the standby's plans lit about 5 s ahead for 15-20 s, the ignition moving with the clock (74143.5, 146.4, 147.4, 150.6,
///  153.5, 155.7), and the hand-over took them at the 25 s floor; 18:21:39's plans moved theirs 0.5-1 s a second and were handed over by bellyflop's ground less the
///  lead; 17:32:25's probe plan held its ignition at 74172.48 to the second.
/// </summary>
internal sealed class CatchIgnitionCommit
{
    private readonly List<(double At, double Ignition)> _plans = new();
    private object? _last;

    /// <summary>Plans noted since the last Reset, within the window.</summary>
    public int Count => _plans.Count;

    /// <summary>The ignition's least-squares drift against plan time over the window, s per s (1 less the rate the time to it falls); NaN with too few plans.</summary>
    public double Rate { get; private set; } = double.NaN;

    /// <summary>The drift's uncertainty: the larger of the fit's standard error and the mean re-solve spacing over the window; NaN with too few plans.</summary>
    public double RateUncertainty { get; private set; } = double.NaN;

    /// <summary>The plans in the window.</summary>
    public int WindowCount { get; private set; }

    /// <summary>The plan time the window's plans span, s.</summary>
    public double WindowSpanS { get; private set; } = double.NaN;

    /// <summary>Whether the newest plans show a committed ignition.</summary>
    public bool Committed { get; private set; }

    /// <summary>Starts again: a new standby, a plan the catch probe put in (CatchProbe.cs), or a refused hand-over that restarts it.</summary>
    public void Reset()
    {
        _plans.Clear();
        _last = null;
        Rate = RateUncertainty = WindowSpanS = OlderRate = NewerRate = OlderRateUncertainty = NewerRateUncertainty = double.NaN;
        WindowCount = 0;
        Committed = Steady = false;
    }

    /// <summary>
    /// One published standby plan (<paramref name="plan"/>, compared by reference so a plan read on every step counts once), its node 0 at <paramref name="at"/> and
    /// its ignition at <paramref name="ignition"/>, sim s, judged over the last <paramref name="windowS"/> s of plan time. False when it was noted already.
    /// </summary>
    public bool Note(object? plan, double at, double ignition, double windowS)
    {
        if (plan != null && ReferenceEquals(plan, _last))
            return false;
        _last = plan;
        if (!double.IsFinite(at) || !double.IsFinite(ignition))
        {
            Committed = Steady = false;
            Rate = RateUncertainty = OlderRate = NewerRate = OlderRateUncertainty = NewerRateUncertainty = double.NaN;
            return true;
        }
        // A plan older than the newest (a restart's) starts the history again.
        if (_plans.Count > 0 && at < _plans[^1].At)
            _plans.Clear();
        _plans.Add((at, ignition));
        double window = Math.Max(windowS, 0.0);
        _plans.RemoveAll(p => p.At < at - window - 1e-9);
        Judge(window);
        return true;
    }

    /// <summary>The ignition's drift over the older half of the window and over the newer half (CatchApproachRules.CommitWindowLeads leads: a lead each), s per s; NaN with too few plans in either.</summary>
    public double OlderRate { get; private set; } = double.NaN;

    /// <inheritdoc cref="OlderRate"/>
    public double NewerRate { get; private set; } = double.NaN;

    /// <summary>Their uncertainties, each as RateUncertainty is for the window (its fit's standard error, or its own sampling resolution: one spacing over the half).</summary>
    public double OlderRateUncertainty { get; private set; } = double.NaN;

    /// <inheritdoc cref="OlderRateUncertainty"/>
    public double NewerRateUncertainty { get; private set; } = double.NaN;

    /// <summary>
    /// The window's two halves drift alike: their rates differ by no more than CatchApproachRules.CommitRateTolerance beyond CatchApproachRules.CommitSigmas of their
    /// combined uncertainty. False with too few plans
    /// in a half to fit (three).
    /// </summary>
    public bool Steady { get; private set; }

    private void Judge(double window)
    {
        int n = _plans.Count;
        WindowCount = n;
        WindowSpanS = n > 0 ? _plans[^1].At - _plans[0].At : double.NaN;
        Committed = Steady = false;
        Rate = RateUncertainty = OlderRate = NewerRate = OlderRateUncertainty = NewerRateUncertainty = double.NaN;
        if (n < 3 || !(WindowSpanS > 0.0))
            return;
        if (!Fit(0, n, out double rate, out double se))
            return;
        double spacing = WindowSpanS / (n - 1);
        Rate = rate;
        RateUncertainty = Math.Max(se, window > 0.0 ? spacing / window : double.PositiveInfinity);
        // Filled: the oldest plan kept within one re-solve spacing of the window's start.
        bool filled = WindowSpanS + spacing >= window - 1e-9;

        // STEADY: one straight line describes the window, the drift over its older half the drift over its newer half within their uncertainties. A drift through
        // zero is not a committed ignition when it is the average of a jump and a slide: at 2026-11-29 20:50 p4 the plans' ignitions fell 14 s in 2 s and then slid
        // along with the clock at 0.8 s a second, and as the jump left the window the whole window's fit passed through a fall of 1.2 s a second (+-0.14), inside the
        // tolerance by its uncertainty; each half's drift was nothing of the kind.
        double mid = _plans[0].At + WindowSpanS / 2.0;
        int split = _plans.FindIndex(p => p.At > mid);
        double half = window / 2.0;
        if (split >= 3 && n - split >= 3 && Fit(0, split, out double ro, out double so) && Fit(split, n, out double rn, out double sn))
        {
            OlderRate = ro;
            NewerRate = rn;
            OlderRateUncertainty = Math.Max(so, half > 0.0 ? spacing / half : double.PositiveInfinity);
            NewerRateUncertainty = Math.Max(sn, half > 0.0 ? spacing / half : double.PositiveInfinity);
            // Unsteady when the halves are apart by more than the tolerance the window's drift is judged against, beyond their uncertainty; not by their precision
            // alone: re-solved every 0.12 s in flight a half's sampling floor is 0.024, and 09:12's halves (0.07 and 0.16, both well inside the tolerance) read as
            // unsteady on a gentle curve, its as-flown hand-over lost (2026-11-29 review). p4's (about -3.1 and +0.8) are nothing like it.
            Steady = Math.Abs(ro - rn) <= CatchApproachRules.CommitRateTolerance + CatchApproachRules.CommitSigmas
                     * Math.Sqrt(OlderRateUncertainty * OlderRateUncertainty + NewerRateUncertainty * NewerRateUncertainty);
        }
        Committed = filled && Steady && Math.Abs(rate) + CatchApproachRules.CommitSigmas * RateUncertainty <= CatchApproachRules.CommitRateTolerance;
    }

    // The least-squares drift of the ignition against plan time over plans [from, to), and its standard error (the scatter about it); false when it cannot be fitted.
    private bool Fit(int from, int to, out double rate, out double se)
    {
        rate = se = double.NaN;
        int n = to - from;
        if (n < 3)
            return false;
        double tm = 0.0, ym = 0.0;
        for (int i = from; i < to; i++)
        {
            tm += _plans[i].At;
            ym += _plans[i].Ignition;
        }
        tm /= n;
        ym /= n;
        double sxx = 0.0, sxy = 0.0;
        for (int i = from; i < to; i++)
        {
            sxx += (_plans[i].At - tm) * (_plans[i].At - tm);
            sxy += (_plans[i].At - tm) * (_plans[i].Ignition - ym);
        }
        if (!(sxx > 0.0))
            return false;
        rate = sxy / sxx;
        double sse = 0.0;
        for (int i = from; i < to; i++)
        {
            double e = _plans[i].Ignition - (ym + rate * (_plans[i].At - tm));
            sse += e * e;
        }
        se = Math.Sqrt(sse / (n - 2) / sxx);
        return true;
    }
}
