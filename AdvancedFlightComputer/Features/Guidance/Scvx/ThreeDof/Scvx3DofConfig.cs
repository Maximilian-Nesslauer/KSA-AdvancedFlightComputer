namespace AdvancedFlightComputer.Guidance.Scvx.ThreeDof;

/// <summary>
/// Problem shape, limits and SCvx weights for the glide-and-burn subproblem.
///
/// Defaults mirror 3dof.py so the C# result can be diffed against the script. Everything the script does not have defaults to OFF, so the default config assembles exactly the script's problem; the guidance switches those on for flight.
/// </summary>
public sealed class Scvx3DofConfig
{
    private const int NX = PointMass3Dof.NX;

    public int Nodes { get; init; } = 30;

    /// <summary>
    /// Intervals in the glide phase, at the front of the grid. The glide is intervals 0..K-1 (nodes 0..K) with the engine off, the burn intervals K..N-2 (nodes K..N-1); node K is the ignition instant and belongs to both.
    ///
    /// ZERO MEANS NO GLIDE: the same class then assembles the burn-only problem the guidance switches to once ignition is committed, with no glide duration variable at all.
    /// </summary>
    public int GlideIntervals { get; init; } = 12;

    public bool HasGlide => GlideIntervals > 0;
    public int BurnIntervals => Nodes - 1 - GlideIntervals;

    public double ThrottleFloor { get; init; } = 0.40;

    /// <summary>
    /// Highest throttle the PLAN may use. Settable, so the guidance can hold back headroom before ignition and release it after without rebuilding the solver: a min-fuel landing burn rides full throttle, and a committed ignition time with no headroom left cannot absorb arriving a little late.
    /// </summary>
    public double ThrottleCeiling { get; set; } = 1.0;

    /// <summary>
    /// Largest THRUST acceleration a burn node may plan, m/s^2, or 0 for none: thrust &lt;= AccelMax * mass, by the model's own nozzle law. A min-fuel burn on a high thrust-to-weight booster otherwise lights as late as it can and brakes at its throttle ceiling - 5-6 g over 2 s in flight - where a tenth of a second of lag is metres per second of error. A path constraint like the others, soft with them (<see cref="PathSlackWeight"/>), so a dispersion that needs more gets it rather than no plan. Needs a <see cref="KsaPointMassModel"/>, whose thrust law it reads; with any other model the rows are vacuous.
    /// </summary>
    public double AccelMax { get; init; }

    /// <summary>Angle-of-attack limit, degrees, at nodes faster than <see cref="AlphaSpeedThreshold"/>.</summary>
    public double AlphaMaxDeg { get; init; } = 10.0;

    /// <summary>Below this speed the airflow direction means nothing, so neither the angle-of-attack limit nor the retrograde row applies. 3dof.py's V_THRESH.</summary>
    public double AlphaSpeedThreshold { get; init; } = 5.0;

    /// <summary>
    /// q-alpha limit, Pa per radian of sin(alpha), or 0 for none. Where set, the node's angle-of-attack radius is min(sin(AlphaMax), QAlphaMax / q_bar): a large angle at the bottom of a burn, where the air is slow, loads nothing, while the same angle at ignition can. Off by default, as in the script.
    /// </summary>
    public double QAlphaMax { get; init; }

    /// <summary>Keep the body axis against the airflow, b . v_hat &lt;= 0: the booster flies engine first.</summary>
    public bool Retrograde { get; init; } = true;

    /// <summary>
    /// Per-channel bounds on the state from node 1 onward; infinite entries are off. Node 0 is pinned to the measured state by an equality, so a bound it already breaks would make the problem infeasible rather than expensive - the reason the 6-DOF's path constraints start at node 1 too.
    ///
    /// The ground floor is a minimum on r_z and the dry mass a minimum on m. 3dof.py's "do not overshoot the pad" pair is v_x &lt;= 2 and r_x &gt;= -10.
    /// </summary>
    public double[] StateMin { get; init; } = Filled(double.NegativeInfinity);
    public double[] StateMax { get; init; } = Filled(double.PositiveInfinity);

    /// <summary>
    /// Body axis at the final node, a unit vector, or null for free. Upright for a landing: the vehicle arrives standing on its engine.
    /// </summary>
    public double[]? TerminalAttitude { get; init; }

    /// <summary>
    /// Attitude rate limit, rad/s, or 0 for none: |b_k+1 - b_k| &lt;= rate * (interval duration). The plan's attitude is flown by the flight computer, which turns at a finite rate; a point-mass model otherwise assumes it turns instantly.
    ///
    /// The duration is sigma * dtau, and sigma is a VARIABLE, so the bound is an exact second-order cone with sigma in its head - no linearisation.
    /// </summary>
    public double AttitudeRateMax { get; init; }

    /// <summary>Hold the body axis constant during engine-off coast intervals.</summary>
    public bool GlideAttitudeFixed { get; init; }

    /// <summary>
    /// Turn ACCELERATION limit, rad/s^2, or 0 for none: how fast the body axis's turn rate may change, |b_k+1 - 2 b_k + b_k-1| &lt;= accel * dt^2 at every node, from the measured turn rate at node 0 (see <see cref="Scvx3DofSolver.SetAttitudeRateAnchor"/>) to a stop at the last. A rate limit alone lets the plan change its turn rate instantly, which no vehicle can: planned at 10 deg/s and nothing else, the 2026-10-09 booster's burns swung 24 deg at ignition and flicked upright in the last second at 10-25 deg/s^2, against the 3-4.6 its RCS gives with the engines off, and it was 12 deg off its command by ignition.
    ///  How the vehicle turns is not modelled - gimbals, RCS, fins are all one number - which is the point: this solver flies the part of the descent where aerodynamics matter, and the gimbals' thrust-dependent authority belongs to the 6-DOF after it.
    ///  sigma is a variable and dt^2 = (sigma dtau)^2 is not affine in it; the cone takes its tangent at the reference, which lies under it, so a step is held to a slightly tighter limit than the true one and the row is exact at convergence.
    /// </summary>
    public double AttitudeAccelMax { get; init; }

    /// <summary>
    /// Allocate the row that holds node 0's body axis within a cone about a given direction, set per solve through <see cref="Scvx3DofSolver.SetAttitudeAnchor"/>. Node 0's attitude is a control, not a measured state, so without this a plan may open with an instant rotation.
    /// </summary>
    public bool AttitudeAnchor { get; init; }

    /// <summary>
    /// Penalty per metre on missing the terminal position, and per m/s on the terminal velocity, or 0 to keep each hard. L1, so exact: above a finite weight the slack is zero whenever the target is reachable, and it only opens when the alternative is no plan at all. See Scvx6DofConfig.TerminalMissWeight.
    /// </summary>
    public double TerminalMissWeight { get; init; }
    public double TerminalSpeedWeight { get; init; }

    /// <summary>
    /// Penalty per unit of violation of the path constraints - the angle-of-attack cone, the retrograde row, the state bounds and the attitude-rate cone - or 0 to keep them hard, as 3dof.py does.
    ///
    /// SOFT FOR FLIGHT, for the reason the 6-DOF's glideslope is soft. SCvx keeps every step inside a trust region about the reference, so a hard constraint the reference breaks by more than one radius cannot be met by ANY step: the subproblem is infeasible, and shrinking the region only makes that worse. A cold seed is not built to satisfy every path limit, and in flight the measured state can arrive outside one. With an L1 slack the subproblem is always solvable and the slack is exactly zero whenever the constraint can be met - an exact penalty, above a finite weight, rather than a trade - so a feasible plan is the same plan, hard or soft.
    ///
    /// Each unit is the constraint's own: sin(alpha) for the cone, b . v_hat for the retrograde row, the channel's XScale for a bound, radians for the rate.
    /// </summary>
    public double PathSlackWeight { get; init; }

    public bool SoftPath => PathSlackWeight > 0.0;

    public double RhoVc { get; init; } = 1e5;

    /// <summary>
    /// Enables pure-dual Augmented-Lagrangian SCvx (SCvx*) on the collocation defects.
    /// Off by default to match 3dof.py, while flight configs enable it with <see cref="AlPenaltyGrow"/> = 1.0.
    /// </summary>
    public bool UseAugmentedLagrangian { get; init; }
    public double AlDualMax { get; init; } = 1e6;
    public double AlStepTrigger { get; init; } = 0.08;
    public double AlPenaltyGrow { get; init; } = 1.0;
    public double AlRhoMax { get; init; } = 1e7;

    /// <summary>
    /// The scale each state channel's virtual control is priced on, NX long, or null for <see cref="XScale"/>: the dynamics penalty is RhoVc * sum (w / scale)^2, in the subproblem and in the merit alike. An entry of 0 or less keeps that channel on XScale.
    ///  DECOUPLED FROM XScale, which also sets the column scaling and the trust region, so a channel's price can be chosen for what a jump in it means without touching either - the ascent's DScale (launch3dof.py's Dscale). The convergence test still reads the defect on XScale.
    ///  Why it matters: priced on XScale, a velocity jump is measured against the speed at engage, and the quadratic makes a small jump repeated on every interval nearly free - cheaper, below some size per interval, than the L1 terminal slack it can stand in for. On the 2026-10-09 7 t booster a plan carried 0.18 m/s of phantom braking on every interval, about 9 m/s over the burn, at a twentieth of the price of arriving that much faster.
    /// </summary>
    public double[]? VirtualControlScale { get; init; }

    /// <summary>The scale channel <paramref name="i"/>'s virtual control is priced on: <see cref="VirtualControlScale"/> where it sets one, <see cref="XScale"/> otherwise.</summary>
    public double VirtualControlScaleOf(int i)
        => VirtualControlScale is { } s && i < s.Length && s[i] > 0.0 ? s[i] : XScale[i];

    /// <summary>
    /// THE BURN'S TILT LIMIT, TIGHTENING TOWARDS THE PAD: a burn node with t seconds of the burn left may lean its body axis no more than BurnTiltFloor + BurnTiltPerS * t off vertical, radians and radians per second; 0 for none. A path constraint like the others, soft with them.
    ///  WHAT IT IS FOR IS THE GLIDE. The burn must end at rest over the pad, and its sideways push is its thrust times the sine of its lean, so a burn held to this lean can take off only so much sideways speed: at 3 g and 2 deg + 2 deg per second, about 18 m/s over a 5 s burn. A plan that would arrive at ignition with more has to bend its glide towards vertical first. Nothing else in the problem prices how slanted the craft arrives: on KSA 5901 boosters reached ignition 18 deg off vertical with 31 m/s sideways, where they came at 10 deg and 18 m/s, and touchdown guidance, handed the burn there, was still leaning 17.6 deg with 2.9 s left - more than its gimbals could take off in the time (2026-11-18).
    ///  The limit's cosine is not affine in the burn time; each row takes its tangent at the reference, as the turn-acceleration cone does.
    /// </summary>
    public double BurnTiltPerS { get; init; }
    public double BurnTiltFloor { get; init; } = 2.0 * Math.PI / 180.0;

    /// <summary>The tilt limit, radians, with <paramref name="leftS"/> seconds of the burn left; never past 60 deg, where the constraint stops meaning anything.</summary>
    public double BurnTiltLimit(double leftS)
        => Math.Min(BurnTiltFloor + BurnTiltPerS * Math.Max(leftS, 0.0), Math.PI / 3.0);

    public double WThrottleRate { get; init; } = 0.05;
    public double WAttitudeRate { get; init; } = 0.10;

    /// <summary>Proximal weight on (X - Xbar)/Xscale, for conditioning without biasing sigma. See Scvx6DofConfig.ProximalWeight. Off by default, as in the script.</summary>
    public double ProximalWeight { get; init; }

    /// <summary>
    /// Phase-duration bounds, seconds. SETTABLE, so the guidance can pin a duration per cycle (min == max) without rebuilding the solver: that is how the glide's duration is committed once ignition is close, and how the burn's is counted down after it.
    /// </summary>
    public double GlideSigmaMin { get; set; } = 0.0;
    public double GlideSigmaMax { get; set; } = 40.0;
    public double BurnSigmaMin { get; set; } = 5.0;
    public double BurnSigmaMax { get; set; } = 50.0;
    /// <summary>
    /// Duration and state scales: the units the solver works in, and so the units the trust region is measured in. 3dof.py's Xscale, whose mass entry is its m0, by default.
    ///
    /// SETTABLE, and read afresh on every assembly, so the guidance can size them to the problem that is left each cycle - the range to the pad, the speed - without rebuilding the solver: the column scaling is applied as the matrix is filled, so only the numbers change, never the pattern. A scale fixed at engage is a hundred times too coarse by the end of the burn: the trust region still allows a step the size of the whole entry, and the solver's tolerance, which is relative, is metres where the burn needs centimetres. See Ksa6DofSetup.TryBuild for the same lesson. Change them only between solves.
    /// </summary>
    public double SigmaScale { get; set; } = 30.0;
    public double[] XScale { get; set; } = [1000, 1000, 6000, 300, 300, 300, 28000];

    /// <summary>
    /// THE APPROACH LINE (2026-12-12): a catch is flown in along its open side, so at the ignition node (the glide's end, the burn's start) the craft is asked to be on a
    /// horizontal line and to move along it: |n . r - c| and |n . v| each an L1 slack at this weight, normalised as the terminal miss's are. Soft and below the terminal
    /// miss's weight, so a glide that cannot line up fully still lands where it is aimed, as near the line as it can. Zero allocates nothing; with a weight, the rows
    /// are there and ApproachOn says whether they bind this solve (a glide with no catch, or a burn-only solve, leaves them vacuous).
    /// </summary>
    public double ApproachLineWeight { get; init; }
    /// <summary>The approach line's horizontal unit normal (n, site frame x and y) and its offset c (n . r on the line, m). Settable between solves.</summary>
    public double ApproachNormalX { get; set; }
    public double ApproachNormalY { get; set; }
    public double ApproachOffset { get; set; }
    public bool ApproachOn { get; set; }

    /// <summary>
    /// THE APPROACH GATE (2026-12-13, the user after flying Super Heavy tower catches: "it should approach / burn almost entirely along the catch axis for catches"):
    /// at the ignition node the speed ALONG the approach line, |o . v_K|, is held to <see cref="ApproachGateSpeedMs"/> by one L1 slack with a dead band,
    /// s >= |o . v_K| - V, priced at this weight per <see cref="ApproachGateScaleMs"/>. With the line's own rows pricing |n . v_K| from zero, the whole sideways speed at
    /// ignition is about V, so the burn comes down near the vertical through the catch point and needs only a small final divert.
    ///  WHY. The line priced only the position and the speed ACROSS it; the speed along it was free, and a retrograde-tied burn's propellant depends on the speed's size,
    ///  not its direction, so the glide handed Super Heavy over 50-90 m/s sideways (2026-12-13 flights, 2026-12-12 night harness) and the burn flew an S across the
    ///  tower. The glide's lift can take that out cheaply: about 15 m/s^2 at 9-11 km, 150 m/s in 25 s even at the 0.7 of the model's lift the game gives.
    ///  ON A FIXED SCALE, NOT XScale: the guidance resizes XScale to the range left (Guidance3Dof.Rescale), and a price on it would rise as the range closes and move the
    ///  ignition. Zero allocates nothing; with a weight, the rows are always there and <see cref="ApproachGateOn"/> says whether they bind this solve (vacuous otherwise).
    /// </summary>
    public double ApproachGateWeight { get; init; }
    /// <summary>Whether the approach gate binds this solve. Settable between solves; read with the ignition node, so a burn-only solve leaves it vacuous.</summary>
    public bool ApproachGateOn { get; set; }
    /// <summary>The approach line's horizontal unit direction (o, site frame x and y), along which the gate measures the speed. Settable between solves.</summary>
    public double ApproachAlongX { get; set; }
    public double ApproachAlongY { get; set; }
    /// <summary>The gate's dead band, m/s: speed along the line up to this costs nothing.</summary>
    public double ApproachGateSpeedMs { get; set; } = 15.0;
    /// <summary>The speed the gate's price is per, m/s: fixed (see <see cref="ApproachGateWeight"/>).</summary>
    public const double ApproachGateScaleMs = 10.0;

    /// <summary>
    /// FROM THE HAND-OVER, NOT ONLY AT IGNITION (2026-12-14, the user: "the booster finds it cheaper to swerve at the last moment to kill speed. we want to discourage
    /// that"): the line and the gate hold on every glide node from the one at or before <see cref="ApproachLeadS"/> ahead of ignition through the ignition node K,
    /// each with its one slack as the worst node's (ApproachFirstNode). Zero holds them at K alone, as before.
    ///  WHY. Touchdown guidance takes a catch THREE-DOF TAKEOVER BEFORE IGNITION (5 s) ahead of the glide's ignition. Held at K alone, the cheapest glide lined up in
    ///  its last few seconds, which the hand-over cut off: touchdown was handed a swerve half done, 110-150 m out on the open side still moving 44-52 m/s toward the
    ///  tower, and finished it in the burn (flights of 2026-12-13 evening). Settable between solves.
    /// </summary>
    public double ApproachLeadS { get; set; }

    /// <summary>The first glide node the line and the gate hold on: the last node at or before <paramref name="leadS"/> ahead of ignition, on a glide of
    /// <paramref name="sigmaGlide"/> seconds over <paramref name="glideIntervals"/> intervals; never under node 1. K itself with no lead or no glide.</summary>
    public static int ApproachFirstNode(int glideIntervals, double sigmaGlide, double leadS)
    {
        if (glideIntervals <= 0 || !(leadS > 0.0) || !(sigmaGlide > 0.0) || !double.IsFinite(sigmaGlide) || !double.IsFinite(leadS))
            return glideIntervals;
        double back = Math.Ceiling(leadS * glideIntervals / sigmaGlide - 1e-9);
        return (int)Math.Clamp(glideIntervals - back, 1.0, glideIntervals);
    }

    /// <summary>
    /// THE APPROACH FUNNEL (2026-12-13, the user after the evening's Super Heavy catches: "it still overflies the tower. it should come in from the arm direction the
    /// whole way down, after positioning itself earlier on in its glide"): on every glide node k = 1..K the speed along the approach line, |o . v_k|, is held under
    /// <see cref="ApproachFunnelSpeedAt"/>(z_k) - <see cref="ApproachFunnelSpeedMs"/> at and under <see cref="ApproachFunnelBaseM"/>, rising
    /// <see cref="ApproachFunnelPerM"/> a metre above it - one L1 slack a node, priced at this weight per <see cref="ApproachGateScaleMs"/> as the gate is.
    /// The bound is linear in z on the reference's side of the base, so each row is exact on that piece.
    ///  WHY. The gate priced only the ignition node, so the glide kept its speed toward the tower until it was low: the evening's four flights closed on the site at
    ///  about 220 m/s at 9-15 km and 160 at 5-6, and were handed over at 2.6-2.7 km only 110-150 m out on the open side still moving 44-52 m/s toward the tower; under
    ///  5 km the late angle-of-attack cap leaves too little lift to take that out, and the burn carried the booster 84-114 m past the axis over the tower and back
    ///  (navbox 20261213-205333/205523/205657-cycle.csv). The funnel asks the glide to shed it high up, where the lift is, so it is over the catch's open side early and
    ///  comes down along the axis. Zero allocates nothing; with a weight the rows are always there and <see cref="ApproachFunnelOn"/> says whether they bind.
    /// </summary>
    public double ApproachFunnelWeight { get; init; }
    /// <summary>Whether the approach funnel binds this solve (it uses the gate's direction, ApproachAlongX/Y). Settable between solves.</summary>
    public bool ApproachFunnelOn { get; set; }
    /// <summary>The funnel's speed at and under <see cref="ApproachFunnelBaseM"/>, m/s.</summary>
    public double ApproachFunnelSpeedMs { get; set; } = 15.0;
    /// <summary>The height over the site under which the funnel holds <see cref="ApproachFunnelSpeedMs"/>, m.</summary>
    public double ApproachFunnelBaseM { get; set; } = 3500.0;
    /// <summary>How fast the funnel widens above its base, m/s a metre.</summary>
    public double ApproachFunnelPerM { get; set; } = 0.025;
    /// <summary>The funnel's speed at height <paramref name="heightM"/> over the site, m/s.</summary>
    public double ApproachFunnelSpeedAt(double heightM)
        => Math.Max(ApproachFunnelSpeedMs, 0.0) + Math.Max(ApproachFunnelPerM, 0.0) * Math.Max((double.IsFinite(heightM) ? heightM : 0.0) - ApproachFunnelBaseM, 0.0);

    /// <summary>
    /// THE LATE GLIDE'S ANGLE-OF-ATTACK CAP, degrees, or 0 for none (2026-12-13, the same ask): on GLIDE nodes (k &lt; K; the burn keeps <see cref="AlphaMaxDeg"/>) the
    /// angle-of-attack radius is min(sin(AlphaMax), <see cref="LateSinAlphaAt"/>(z)), z the node's height in the site frame: sin(LateAlphaMaxDeg) at or under
    /// <see cref="LateAlphaBelowM"/>, sin(AlphaMax) from <see cref="LateAlphaRampM"/> above it, linear in the sine between. Soft with the other path limits.
    ///  WHY. In all three of the day's Super Heavy retro catches the glide plan's ask jumped to its full 7.5 deg at about 4 km (Mach 1.0-1.05, 10 s before the glide's
    ///  ignition): the model's lift is about 1.4x the game's for this booster, the shortfall piles up in the transonic end, and there the fins hold only 2-3 deg. Asked
    ///  for 7.5, fins pinned at 45 deg; one run rolled up to 67 deg/s and reached the hand-over with no plan (navbox 20261213-153749/154238-entry.csv). The plan must not
    ///  count on lift the booster cannot fly; the lining up (<see cref="ApproachGateWeight"/>) is then asked for higher up, where the fins hold their angle.
    ///  Only b-vector values change with the height, never the pattern. Settable between solves.
    /// </summary>
    public double LateAlphaMaxDeg { get; set; }
    /// <summary>The height, site frame, m, at and under which the late cap applies in full.</summary>
    public double LateAlphaBelowM { get; set; } = 5000.0;
    /// <summary>The height over <see cref="LateAlphaBelowM"/>, m, through which the cap widens to <see cref="AlphaMaxDeg"/>.</summary>
    public double LateAlphaRampM { get; set; } = 2000.0;
    public bool LateAlphaOn => LateAlphaMaxDeg > 0.0;

    /// <summary>The late cap's sine at height <paramref name="heightM"/> (site frame, m); <see cref="SinAlphaMax"/> with the cap off or where it is no tighter.</summary>
    public double LateSinAlphaAt(double heightM)
    {
        double sinMax = SinAlphaMax;
        if (!LateAlphaOn || !double.IsFinite(heightM))
            return sinMax;
        double sinLate = Math.Sin(LateAlphaMaxDeg * Math.PI / 180.0);
        if (sinLate >= sinMax)
            return sinMax;
        double share = LateAlphaRampM > 0.0 ? Math.Clamp((heightM - LateAlphaBelowM) / LateAlphaRampM, 0.0, 1.0) : heightM > LateAlphaBelowM ? 1.0 : 0.0;
        return sinLate + share * (sinMax - sinLate);
    }

    public double SinAlphaMax => Math.Sin(AlphaMaxDeg * Math.PI / 180.0);
    public bool SoftTerminal => TerminalMissWeight > 0.0 || TerminalSpeedWeight > 0.0;

    private static double[] Filled(double v)
    {
        var a = new double[NX];
        Array.Fill(a, v);
        return a;
    }
}
