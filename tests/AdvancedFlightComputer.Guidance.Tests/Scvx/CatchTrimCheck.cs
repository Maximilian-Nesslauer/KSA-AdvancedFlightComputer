using System.Globalization;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// --catch-trim: THE ENGINES' TRIM ON A CATCH (CatchLean, CatchCorridorBuilder.LeanWithin, GuidanceWindow.LeanCatchEnd), the 2026-11-29 overfly-0 catches' failure: one
/// landing Raptor off the axis holds its own moment with a 2.73 deg gimbal trim, so an upright hull pushes sideways at g tan(2.73 deg); at the catch heading that
/// force points at the tower, and the learnt bias adds 0.12-0.16 m/s^2 more. The upright window centred on vertical (3 deg) leaves 10.1 (sin 3 deg - 0.048) = 0.05 m/s^2
/// to stand against it, so the plans made up the rest with phantom velocity (each interval under the 0.5 m/s gate) and the ship drifted into the arms at 1 m/s.
/// <para>
/// The --catch Starship model with its engine moment set for a 2.73 deg trim in body y (tdy/T = -0.048), the cone centred there; the catch heading laying body x (the
/// pins) along the catch's line, body +y along the open side, so the trim's side force points at the tower; a 0.14 m/s^2 bias toward the tower folded into gravity
/// as Ksa6DofGuidance does; the flight's soft end attitude and last seconds' tilt price; RCS (and flaps) of 0.5 MN m a pitch axis, enough to turn the hull but not to
/// hold the engine's 0.82 MN m moment, which the flights' plans held on the gimbal (tdy/T -0.044; --trim-rcs N m: at 3 MN m the plans hold it on the RCS, gimbal the
/// thrust down the axis, and the old window holds too). From 80 m above the end, sinking 6 m/s, upright on the catch axis, both corridors fly the same closed loop as
/// Ksa6DofGuidance.Update does (CatchFlownCheck's flying loop): the published plan flown, a warm re-solve every 0.2 s (trust 0.05 and 5 iterations, then the wide
/// retry; the flight's tight virtual-control price) published through the flight's gate, a refused one leaving the last plan flown; the craft on the plan's own
/// attitude, rates and mass (a perfect attitude loop), its position and velocity integrated at 10 ms from the plan's thrust through that attitude on the true model,
/// so a plan's phantom velocity is drift; the last plan flown to its end.
///  1. The lean's geometry: the trimmed thrust vertical at the leaned end, the fitting on the catch axis, the pin line level, the hull within the tower's 5 deg.
///  2. OLD (the window on vertical, the end upright, the CoM on the axis): the plans' summed phantom velocity toward the tower, and the pins' drift along the arms at the end.
///  3. NEW (the window on the trim lean, the end leaned, the CoM end 0.7 m off so the fitting ends on the axis): honest plans, the pins held within the tower's 0.8 m.
/// </para>
/// </summary>
internal static partial class CatchCorridorCheck
{
    private const double TrimDeg = 2.73, TrimMassKg = 95_000.0, TrimDryKg = 86_161.0;
    private const double TrimEndSinkMs = 0.3;   // SixDof's SixDofTouchdownSinkMs
    private const double TrimCycleS = 0.2, TrimLateBurnS = 1.0;
    private const int TrimNodes = 25, TrimWarmIterations = 5;
    // KSAStarbase's CatchCore: |Ey| <= 0.8 m along the arms below dz 2, the pin line within 2 deg of level below dz 1, the axis within 5 deg of vertical.
    private const double TowerAlongArmM = 0.8, TowerPinTiltDeg = 2.0, TowerAxisTiltDeg = 5.0;

    /// <summary>
    /// One flight of the check: the trim (deg, body y), the bias the plans know (toward the tower, m/s^2) and the truth's (NaN: the same), an RCS side force the plans
    /// do not know (N, toward the tower), the start (height above the end, sink, CoM and velocity along the open side, the hull leaned by this, deg, the way the trim leans it (toward the open
    /// side), the heading turned half a turn, the RCS pitch-yaw torque (N m), and the catch's axisAimBelowFittingM.
    /// </summary>
    private sealed record TrimCase(string Name, double TrimDeg = TrimDeg, double Bias = 0.14, double BiasTruth = double.NaN, double SideN = 0.0,
                                   double Above = 80.0, double Sink = 6.0, double X0 = 0.0, double V0 = 0.0, double StartLeanDeg = 0.0, bool Flip = false,
                                   double Rcs = 5.0e5, double AimBelow = 0.0)
    {
        public double Truth => double.IsFinite(BiasTruth) ? BiasTruth : Bias;
    }

    /// <summary>The case from the command line: --trim-deg, --trim-bias, --trim-bias-truth, --trim-side-n, --trim-above, --trim-sink, --trim-x0, --trim-v0, --trim-start-lean, --trim-flip, --trim-rcs, --trim-aim-below.</summary>
    private static TrimCase TrimCaseFromArgs() => new("command line",
        Arg("--trim-deg", TrimDeg), Arg("--trim-bias", 0.14), Arg("--trim-bias-truth", double.NaN), Arg("--trim-side-n", 0.0),
        Arg("--trim-above", 80.0), Arg("--trim-sink", 6.0), Arg("--trim-x0", 0.0), Arg("--trim-v0", 0.0), Arg("--trim-start-lean", 0.0),
        Environment.GetCommandLineArgs().Contains("--trim-flip"), Arg("--trim-rcs", 5.0e5), Arg("--trim-aim-below", 0.0));

    private sealed class TrimRun
    {
        public string Label = "";
        public bool ColdConverged, MeritOk = true;
        public string MeritNote = "";
        public int Plans, Refused;
        // Per plan: the summed phantom velocity along the open side (negative toward the tower) and horizontal, and the warm gate's worst ratio.
        public double PhantomTowardWorst, PhantomHorizontalWorst, PhantomTowardMean, GateWorst;
        // The pins (the fitting) along the arms (the open side, negative toward the tower) and across them at the end, the CoM's speed along the arms there; the worst |Ey| in the last 2 m.
        public double EndEy, EndEz, EndDriftMs, LowEyWorst, AxisTiltWorst, PinTiltWorst, UprightOverWorst;
        public double EndZ, EndVz;
        // The hull's axis along the arms where it meets the depth TrimAxisDepthM under the pins (the tower's datum measure), at the end and worst in the last 2 m.
        public double EndAxisEy, LowAxisEyWorst;
    }

    // The depth under the pins at which the tower reads the hull's axis near the end, m: KSAStarbase's catch point 3 m under them, its datum about 1 m under that.
    private const double TrimAxisDepthM = 4.0;

    internal static int Trim(bool verbose)
    {
        _verbose = verbose;
        double savedRcs = RcsPitchNm;
        TrimCase c = TrimCaseFromArgs();
        RcsPitchNm = c.Rcs;
        try
        {
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"CATCH TRIM: the upright window, the end attitude and the end target on the engines' {c.TrimDeg:F2} deg trim, a {c.Bias:F2} m/s^2 bias toward the tower ({c.Truth:F2} true, {c.SideN / 1e3:F0} kN unknown), from {c.Above:F0} m sinking {c.Sink:F0} m/s, {c.X0:+0.0;-0.0;0.0} m and {c.V0:+0.00;-0.00;0.00} m/s along the open side, RCS {c.Rcs / 1e3:F0} kN m{(c.Flip ? ", heading flipped" : "")}"));
            // The geometry on the check's own 2.73 deg trim and heading, whatever the case.
            bool ok = TrimGeometry(0.0, -Math.Tan(TrimDeg * Math.PI / 180.0), Math.Atan2(-Open[0], Open[1]), out _);
            Console.WriteLine();
            TrimRun old = TrimFly("OLD: window on vertical, end upright", c, leaned: false);
            PrintTrim(old);
            TrimRun neu = TrimFly("NEW: window on the trim lean, end leaned", c, leaned: true);
            PrintTrim(neu);
            Console.WriteLine();
            // The old window reproduces the flights' failure: plans that claim phantom velocity toward the open side (a push away from the tower they do not get), and
            // the pins carried toward the tower out of its 0.8 m.
            bool reproduced = old.PhantomTowardMean > 0.3 && old.EndEy < -TowerAlongArmM;
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"  {(reproduced ? "PASS" : "FAIL")} old window reproduces the drift: plans' phantom toward the open side {old.PhantomTowardMean:+0.00;-0.00;0.00} m/s summed on average (up to {old.PhantomTowardWorst:+0.00;-0.00;0.00}), pins {old.EndEy:+0.00;-0.00;0.00} m along the arms at the end (tower {TowerAlongArmM} m)"));
            bool honest = neu.ColdConverged && neu.MeritOk && neu.PhantomHorizontalWorst < 0.3 && neu.Refused == 0;
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"  {(honest ? "PASS" : "FAIL")} new window's plans honest: summed phantom at most {neu.PhantomHorizontalWorst:F2} m/s horizontal ({neu.PhantomTowardWorst:+0.00;-0.00;0.00} toward the open side), gate worst {neu.GateWorst:F2}x, {neu.Refused} refused, merit {(neu.MeritOk ? "consistent" : neu.MeritNote)}"));
            bool held = Held(neu);
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"  {(held ? "PASS" : "FAIL")} new window holds the catch axis: pins {neu.EndEy:+0.00;-0.00;0.00} m along the arms at the end, at most {neu.LowEyWorst:F2} m in the last 2 m (tower {TowerAlongArmM}), axis tilt at most {neu.AxisTiltWorst:F2} deg (tower {TowerAxisTiltDeg}), pin line at most {neu.PinTiltWorst:F2} deg (tower {TowerPinTiltDeg})"));
            ok &= reproduced && honest && held;
            Console.WriteLine();
            Console.WriteLine(ok ? "PASS - the catch on the engines' trim" : "FAIL - see above");
            return ok ? 0 : 1;
        }
        finally
        {
            RcsPitchNm = savedRcs;
        }
    }

    // ------------------------------------------------------------------- 1. the lean's geometry

    private static bool TrimGeometry(double trimX, double trimY, double yaw, out CatchLean lean)
    {
        Console.WriteLine();
        Console.WriteLine("  1. the lean's geometry");
        var notes = new List<string>();
        CatchLean raw = CatchLean.FromTrim(trimX, trimY, 1.0, 0.0);
        lean = CatchCorridorBuilder.LeanWithin(Spec(), raw, out double radiusDeg, notes);
        foreach (string note in notes)
            Console.WriteLine($"     NOTE {note}");
        double cw = Math.Cos(0.5 * yaw), cz = Math.Sin(0.5 * yaw);
        (double w, double x, double y, double z) = lean.After(cw, cz);
        double norm = Math.Sqrt(trimX * trimX + trimY * trimY + 1.0);
        (double tx, double ty, double tz) = CatchLean.Rotate(w, x, y, z, trimX / norm, trimY / norm, 1.0 / norm);
        double thrustTiltDeg = Math.Acos(Math.Clamp(tz, -1.0, 1.0)) * 180.0 / Math.PI;
        // Upright at the catch heading, the trim's side force: along the open side (negative toward the tower).
        (double ux, double uy, _) = CatchLean.Rotate(cw, 0.0, 0.0, cz, trimX / norm, trimY / norm, 1.0 / norm);
        double uprightSide = (ux * Open[0] + uy * Open[1]) * G;
        (double ax, double ay, double az) = CatchLean.Axis(w, x, y, z);
        double axisTiltDeg = Math.Acos(Math.Clamp(az, -1.0, 1.0)) * 180.0 / Math.PI;
        // The CoM end that puts the fitting on the catch axis (LeanCatchEnd), and the pin line (body x) after the lean.
        double ex = -FittingAboveCom * ax, ey = -FittingAboveCom * ay;
        (double px, double py, double pz) = CatchLean.Rotate(w, x, y, z, 1.0, 0.0, 0.0);
        double pinTiltDeg = Math.Asin(Math.Clamp(Math.Abs(pz), 0.0, 1.0)) * 180.0 / Math.PI;
        double pinAcross = Math.Abs(px * Across[0] + py * Across[1]);
        (double sx, double sy) = lean.TiltOf(w, x, y, z);
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"     trim {Math.Atan(Math.Sqrt(trimX * trimX + trimY * trimY)) * 180.0 / Math.PI:F2} deg: upright at the catch heading it pushes {uprightSide:+0.000;-0.000} m/s^2 along the open side; lean {lean.Deg:F3} deg, window {radiusDeg:F2} deg about it"));
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"     at the leaned end: trimmed thrust {thrustTiltDeg:E2} deg from vertical, hull axis {axisTiltDeg:F3} deg, CoM end ({ex:+0.000;-0.000}, {ey:+0.000;-0.000}) m = {(ex * Open[0] + ey * Open[1]):+0.000;-0.000} m along the open side, fitting {Math.Sqrt(Math.Pow(ex + FittingAboveCom * ax, 2) + Math.Pow(ey + FittingAboveCom * ay, 2)):E2} m off the axis"));
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"     pin line {pinTiltDeg:E2} deg off level, {pinAcross:F4} along the catch's line; the window's measure at the end {Math.Sqrt(sx * sx + sy * sy):E2}"));
        // A trim with a part across the pins: that part of the lean held to CatchLean.LineTiltMaxDeg.
        CatchLean skew = CatchLean.FromTrim(trimX + 0.03, trimY, 1.0, 0.0);
        (double kw, double kx, double ky, double kz) = skew.After(cw, cz);
        (_, _, double kpz) = CatchLean.Rotate(kw, kx, ky, kz, 1.0, 0.0, 0.0);
        double skewPinDeg = Math.Asin(Math.Abs(kpz)) * 180.0 / Math.PI;
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"     a trim with 1.7 deg across the pins: the lean tilts the pin line {skewPinDeg:F3} deg (held to {CatchLean.LineTiltMaxDeg} deg)"));
        // A lean the hull's limit cannot take with a degree about it: cut to leave MinLeanWindowDeg.
        CatchLean big = CatchCorridorBuilder.LeanWithin(Spec(), CatchLean.FromTrim(0.0, -Math.Tan(4.0 * Math.PI / 180.0)), out double bigRadius);
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"     a 4 deg trim: lean cut to {big.Deg:F2} deg, window {bigRadius:F2} deg about it (hull at most {big.Deg + bigRadius:F2} deg)"));
        // No window: the lean still held within the hull's limit (it came back as given, a 6 deg trim past the tower's 5 deg).
        CatchLean bare = CatchCorridorBuilder.LeanWithin(Spec() with { UprightTiltDeg = double.NaN }, CatchLean.FromTrim(0.0, -Math.Tan(6.0 * Math.PI / 180.0)), out double bareRadius);
        // A stated limit under MinLeanWindowDeg cuts the lean to nothing; the next call (Build's, after the guidance's) keeps the radius the first gave.
        CatchCorridorSpec tight = Spec() with { UprightMaxTiltDeg = 0.8 };
        CatchLean cut = CatchCorridorBuilder.LeanWithin(tight, raw, out double cutRadius);
        CatchCorridorBuilder.LeanWithin(tight, cut, out double cutAgain);
        // The funnel follows the leaned end off the axis: a capped box face keeps that much more (LeanEndOffsetM), and the capture check takes the pins' offset.
        double endOff = CatchCorridorBuilder.LeanEndOffsetM(Spec(), Hull, lean);
        double aimOff = CatchCorridorBuilder.LeanEndOffsetM(Spec() with { AxisAimBelowFittingM = 4.0 }, Hull, lean);
        double pinsOff = CatchCorridorBuilder.LeanPinsOffsetM(Spec() with { AxisAimBelowFittingM = 4.0 }, Hull, lean);
        // The last seconds' tilt price about the lean: zero at the leaned end at any heading, the hull's own tilt without a lean.
        Scvx6DofSolver.PhaseRows(new CatchCorridorValues { Lean = lean }, out double[] m1, out double[] m2);
        double phaseWorst = 0.0;
        for (double h = 0.0; h < 2.0 * Math.PI; h += 0.7)
        {
            (double hw, double hx, double hy, double hz) = lean.After(Math.Cos(0.5 * h), Math.Sin(0.5 * h));
            phaseWorst = Math.Max(phaseWorst, Math.Abs(m1[0] * hw + m1[1] * hx + m1[2] * hy + m1[3] * hz) + Math.Abs(m2[0] * hw + m2[1] * hx + m2[2] * hy + m2[3] * hz));
        }
        Scvx6DofSolver.PhaseRows(null, out double[] i1, out double[] i2);
        bool phaseIdentity = i1[0] == 0.0 && i1[1] == 1.0 && i1[2] == 0.0 && i1[3] == 0.0 && i2[0] == 0.0 && i2[1] == 0.0 && i2[2] == 1.0 && i2[3] == 0.0;
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"     no window, a 6 deg trim: lean {bare.Deg:F2} deg (limit {CatchCorridorBuilder.DefaultUprightMaxTiltDeg}); a 0.8 deg limit: lean {cut.Deg:F2} deg, radius {cutRadius:F2} then {cutAgain:F2} deg"));
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"     the CoM end off the axis {endOff:F3} m ({aimOff:F3} m with the axis aimed 4 m under the fitting, the pins then {pinsOff:F3} m off with a {CatchCorridorBuilder.CaptureYawAllowanceDeg} deg heading error); last seconds' tilt price at the leaned end, any heading, {phaseWorst:E2}"));
        bool fixes = Math.Abs(bare.Deg - CatchCorridorBuilder.DefaultUprightMaxTiltDeg) < 1e-6 && double.IsNaN(bareRadius)
                     && cut.IsIdentity && Math.Abs(cutRadius - 0.8) < 1e-9 && Math.Abs(cutAgain - cutRadius) < 1e-12
                     && Math.Abs(endOff - FittingAboveCom * Math.Sin(TrimDeg * Math.PI / 180.0)) < 1e-6
                     && Math.Abs(aimOff - (FittingAboveCom - 4.0) * Math.Sin(TrimDeg * Math.PI / 180.0)) < 1e-6
                     && phaseWorst < 1e-12 && phaseIdentity;
        Console.WriteLine($"     {(fixes ? "PASS" : "FAIL")} the lean capped without a window, LeanWithin idempotent, the end's offsets, the tilt price about the lean");
        bool ok = fixes && thrustTiltDeg < 1e-6 && Math.Abs(axisTiltDeg - TrimDeg) < 1e-6 && pinTiltDeg < 1e-6 && Math.Abs(pinAcross - 1.0) < 1e-9
                  && uprightSide < -0.4 && Math.Sqrt(sx * sx + sy * sy) < 1e-12 && lean.Deg + radiusDeg <= CatchCorridorBuilder.DefaultUprightMaxTiltDeg + 1e-9
                  && Math.Abs(skewPinDeg - CatchLean.LineTiltMaxDeg) < 1e-3 && Math.Abs(big.Deg + bigRadius - CatchCorridorBuilder.DefaultUprightMaxTiltDeg) < 1e-6
                  && Math.Abs(bigRadius - CatchCorridorBuilder.MinLeanWindowDeg) < 1e-6
                  // No lean: the values are the ones built before the lean existed.
                  && CatchCorridorBuilder.Build(Spec(), Hull, Zf, 120.0, 0.0, 0.0).Upright!.RhoC == CatchCorridorBuilder.Build(Spec(), Hull, Zf, 120.0, 0.0, 0.0, lean: default).Upright!.RhoC;
        Console.WriteLine($"     {(ok ? "PASS" : "FAIL")} the lean's geometry");
        return ok;
    }

    // ------------------------------------------------------------------- 2 and 3. the closed loop

    // Body +y along the open side: (-sin yaw, cos yaw) = Open; flipped, along the tower.
    private static double TrimYaw(TrimCase c) => Math.Atan2(-Open[0], Open[1]) + (c.Flip ? Math.PI : 0.0);

    private static Dynamics6Dof.Params TrimParams(double trimX, double trimY, double biasMs2)
    {
        Dynamics6Dof.Params p = Params();
        // Ksa6DofSetup: GimbalTrimX = m_y / L, GimbalTrimY = -m_x / L.
        p.ThrustMomentX = -Arm * trimY;
        p.ThrustMomentY = Arm * trimX;
        p.Isp = FlownIsp;
        p.MassFlowOffset = FlownMdot0;
        // The learnt bias toward the tower, folded into gravity (Ksa6DofGuidance.CommitInputs).
        p.Gx = -biasMs2 * Open[0];
        p.Gy = -biasMs2 * Open[1];
        return p;
    }

    private static double[] TrimEnd(double yaw, CatchLean lean, double aimBelow)
    {
        var xf = new double[NX];
        xf[2] = Zf;
        xf[5] = -TrimEndSinkMs;
        double cw = Math.Cos(0.5 * yaw), cz = Math.Sin(0.5 * yaw);
        if (lean.IsIdentity)
        {
            xf[6] = cw;
            xf[9] = cz;
            return xf;
        }
        // GuidanceWindow.LeanCatchEnd.
        (xf[6], xf[7], xf[8], xf[9]) = lean.After(cw, cz);
        (double ax, double ay, _) = CatchLean.Axis(xf[6], xf[7], xf[8], xf[9]);
        xf[0] = -(FittingAboveCom - aimBelow) * ax;
        xf[1] = -(FittingAboveCom - aimBelow) * ay;
        return xf;
    }

    private static TrimRun TrimFly(string label, TrimCase c, bool leaned, bool quiet = false)
    {
        const int n = TrimNodes;
        var r = new TrimRun { Label = label };
        double trimX = 0.0, trimY = -Math.Tan(c.TrimDeg * Math.PI / 180.0), yaw = TrimYaw(c);
        CatchCorridorSpec spec = Spec() with { AxisAimBelowFittingM = c.AimBelow };
        // The lean as the guidance makes it (GuidanceWindow.CatchLeanFor): the trim's, within the catch's tilt; the pins along body x.
        CatchLean lean = leaned ? CatchCorridorBuilder.LeanWithin(spec, CatchLean.FromTrim(trimX, trimY, 1.0, 0.0), out _) : default;
        Dynamics6Dof.Params dyn = TrimParams(trimX, trimY, c.Bias);
        // The truth: the bias it really has, and an RCS side force the plans do not know (toward the tower).
        Dynamics6Dof.Params truth = TrimParams(trimX, trimY, c.Truth + c.SideN / TrimMassKg);
        var x0 = new double[NX];
        x0[0] = c.X0 * Open[0];
        x0[1] = c.X0 * Open[1];
        x0[2] = Zf + c.Above;
        x0[3] = c.V0 * Open[0];
        x0[4] = c.V0 * Open[1];
        x0[5] = -c.Sink;
        x0[6] = Math.Cos(0.5 * yaw);
        x0[9] = Math.Sin(0.5 * yaw);
        if (c.StartLeanDeg != 0.0)
        {
            // The hull leaned by StartLeanDeg the way the trim leans it (toward the open side at the catch heading, as the flown hulls were; toward the tower flipped).
            CatchLean st = CatchLean.FromTrim(trimX, trimY, 1.0, 0.0).WithDeg(c.StartLeanDeg);
            (x0[6], x0[7], x0[8], x0[9]) = st.After(Math.Cos(0.5 * yaw), Math.Sin(0.5 * yaw));
        }
        x0[13] = TrimMassKg;
        double[] xf = TrimEnd(yaw, lean, c.AimBelow);
        double massFloor = TrimDryKg + 0.01 * (TrimMassKg - TrimDryKg);
        var notes = new List<string>();
        CatchCorridorValues values = Families(CatchCorridorBuilder.Build(spec, Hull, Zf, 120.0, 0.0, massFloor, notes, uprightAtIntervalLow: true, lean: lean));
        if (quiet)
            notes.Clear();
        foreach (string note in notes)
            Console.WriteLine($"    NOTE {note}");
        double burn = 15.0;
        Scvx6DofConfig cfg = Config(x0, xf, n, 0, burn, CatchCorridorLayout.Of(values), floor: FlownFloorEngine * FlownTmax / Tmax, trimX: trimX, trimY: trimY);
        // The flight's end attitude and last seconds (Ksa6DofSetup at LAST SECONDS SMOOTH 0.3).
        cfg.TerminalAttitudeWeight = 2.0e3;
        cfg.TerminalRateWeight = 2.0e3;
        cfg.TerminalPhaseS = 3.0;
        cfg.TerminalPhaseTiltWeight = 30.0;
        cfg.TerminalPhaseRateWeight = 7.5;
        using var s = new Scvx6DofSolver(cfg, dyn)
        {
            SubproblemEps = Scvx6DofSolver.RealTimeEpsFor(dyn, n),
            MaxSubproblemIterations = 20000,
            EscalatedSubproblemIterations = 40000,
        };
        ColdSeed6Dof.Build(x0, xf, burn, n, cfg, dyn, out double[] xs0, out double[] us0);
        s.Initialize(x0, xf, xs0, us0, burn);
        s.SetCatchValues(values);
        var pricing = new FlightPricing(cfg, TrimMassKg, true) { Stage = FlightPricing.Stages };
        pricing.Apply(s, n, 0, burn, burn, 0.0);
        for (int i = 0; i < 60; i++)
        {
            double[] reference = (double[])s.ReferenceX.Clone();
            double meritPart = s.CatchMeritPart, atReference = s.CatchCostAt(reference);
            ScvxIteration it = s.Iterate();
            double zero = s.CatchZeroStepCost(reference);
            double scale = 100.0 * Math.Max(1.0, Math.Abs(atReference));
            if (r.MeritOk && (Math.Abs(zero - atReference) > 1e-6 * scale || meritPart < atReference - 1e-6 * scale))
            {
                r.MeritOk = false;
                r.MeritNote = string.Create(CultureInfo.InvariantCulture, $"cold iteration {i}: rows {zero:G6} at zero step, merit {meritPart:G6}, reference {atReference:G6}");
            }
            if (_verbose)
                Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                    $"        {i,2}: solved {it.Solved,-5} accepted {it.Accepted,-5} rho {it.Rho,8:G3} trust {it.TrustRegion,7:G3} burn {s.Sigma,5:F2} defect {it.DefectNorm:G3} catch {s.CatchMeritPart:G4}"));
            double gate = it.Accepted ? s.WeightedDefect(GateTolerance(x0[13]), 4, 25.0, out _, out _, out _) : double.PositiveInfinity;
            if (it.Accepted && it.Step < s.StepTolerance && (it.DefectNorm < s.DefectTolerance || gate <= 1.0))
            {
                r.ColdConverged = true;
                break;
            }
            if (!it.Solved && s.TrustRegion <= s.TrustRegionMin * 1.001)
                break;
        }

        // THE FLYING LOOP as Ksa6DofGuidance.Update runs it: the published plan flown, re-solved warm from it every TrimCycleS (trust 0.05 and 5 iterations, then the wide
        // retry), published through the flight's gate; a refused re-solve leaves the last plan flown.
        double[]? gateState;
        FlightGate(s, x0[13], out gateState, out _);
        FlownPlan flying = Publish(s, 0.0, gateState ?? (double[])s.ReferenceX.Clone());
        NotePlan(r, s, flying.X, 0.0, x0);
        double[] state = (double[])x0.Clone();
        double now = 0.0, sumToward = r.PhantomTowardWorst;
        var traj = new List<double[]>();
        while (true)
        {
            double elapsed = now - flying.T;
            double left = flying.Sigma - elapsed;
            bool last = left - TrimCycleS < TrimLateBurnS || now > 40.0 || state[2] - Zf < 0.5;
            double span = last ? Math.Max(left, 0.0) : TrimCycleS;
            FlyPlan(flying, elapsed, span, truth, state, traj);
            now += span;
            if (last)
                break;
            elapsed = now - flying.T;
            double burnNew = flying.Sigma - elapsed;
            var xs = new double[n * NX];
            var us = new double[flying.U.Length];
            Resample(flying.X, flying.U, n, 0, 0.0, flying.Sigma, elapsed, 0.0, burnNew, xs, us);
            ColdReferenceShift.Apply(xs, n, burnNew, state, 0, 0.0, keepEnd: true);
            bool ok = false;
            for (int attempt = 0; attempt < 2 && !ok; attempt++)
            {
                s.Reseed(state, xs, us, burnNew, trustRegion: attempt == 0 ? 0.05 : s.TrustRegionMax);
                pricing.Apply(s, n, 0, burnNew, burnNew, 0.0);
                s.Solve(attempt == 0 ? TrimWarmIterations : 15);
                ok = FlightGate(s, state[13], out gateState, out _) <= 1.0;
                if (ok)
                {
                    flying = Publish(s, now, gateState!);
                    sumToward += NotePlan(r, s, flying.X, now, state);
                }
            }
            if (!ok)
                r.Refused++;
            if (_verbose)
                Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                    $"        t {now,5:F1} {(ok ? "published" : "REFUSED  ")} state axis {AxisAlongDeg(state, 0):+0.00;-0.00;0.00} deg toward open, w {state[10]:+0.000;-0.000} {state[11]:+0.000;-0.000}, v along {state[3] * Open[0] + state[4] * Open[1]:+0.00;-0.00;0.00}, gate {FlightGate(s, state[13], out _, out string gw):F2}x ({gw}), flying since {flying.T:F1}"));
        }
        r.PhantomTowardMean = sumToward / Math.Max(r.Plans, 1);
        double[] end = traj[^1];
        r.EndEy = PinsAlong(end);
        r.EndAxisEy = AxisAlongAt(end, TrimAxisDepthM);
        r.EndEz = PinsAcross(end);
        r.EndDriftMs = end[3] * Open[0] + end[4] * Open[1];
        r.EndZ = end[2] - Zf;
        r.EndVz = end[5];
        foreach (double[] x in traj)
        {
            (double ax, double ay, double az) = CatchLean.Axis(x[6], x[7], x[8], x[9]);
            if (x[2] - Zf <= 10.0)
                r.AxisTiltWorst = Math.Max(r.AxisTiltWorst, Math.Acos(Math.Clamp(az, -1.0, 1.0)) * 180.0 / Math.PI);
            if (x[2] - Zf <= 2.0)
            {
                r.LowEyWorst = Math.Max(r.LowEyWorst, Math.Abs(PinsAlong(x)));
                r.LowAxisEyWorst = Math.Max(r.LowAxisEyWorst, Math.Abs(AxisAlongAt(x, TrimAxisDepthM)));
                (_, _, double pz) = CatchLean.Rotate(x[6], x[7], x[8], x[9], 1.0, 0.0, 0.0);
                r.PinTiltWorst = Math.Max(r.PinTiltWorst, Math.Asin(Math.Clamp(Math.Abs(pz), 0.0, 1.0)) * 180.0 / Math.PI);
            }
        }
        return r;
    }

    private static double AxisAlongDeg(double[] x, int k)
    {
        (double ax, double ay, _) = CatchLean.Axis(x[k * NX + 6], x[k * NX + 7], x[k * NX + 8], x[k * NX + 9]);
        return Math.Asin(Math.Clamp(ax * Open[0] + ay * Open[1], -1.0, 1.0)) * 180.0 / Math.PI;
    }

    /// <summary>The fitting (the pins) along the arms, the open side (negative toward the tower), m: the CoM plus the fitting's height up the hull's axis.</summary>
    private static double PinsAlong(double[] x)
    {
        (double ax, double ay, _) = CatchLean.Axis(x[6], x[7], x[8], x[9]);
        return (x[0] + FittingAboveCom * ax) * Open[0] + (x[1] + FittingAboveCom * ay) * Open[1];
    }

    /// <summary>The hull's axis along the arms <paramref name="depth"/> m under the pins, m: where the tower reads the axis near the end.</summary>
    private static double AxisAlongAt(double[] x, double depth)
    {
        (double ax, double ay, _) = CatchLean.Axis(x[6], x[7], x[8], x[9]);
        return (x[0] + (FittingAboveCom - depth) * ax) * Open[0] + (x[1] + (FittingAboveCom - depth) * ay) * Open[1];
    }

    /// <summary>The tower's limits held: the pins within 0.8 m along the arms at the end and over the last 2 m, the axis within 5 deg, the pin line within 2 deg, the end reached (not climbed away).</summary>
    private static bool Held(TrimRun r)
        => Math.Abs(r.EndEy) <= TowerAlongArmM && r.LowEyWorst <= TowerAlongArmM && r.AxisTiltWorst <= TowerAxisTiltDeg && r.PinTiltWorst <= TowerPinTiltDeg && Math.Abs(r.EndZ) < 1.0;

    private static double PinsAcross(double[] x)
    {
        (double ax, double ay, _) = CatchLean.Axis(x[6], x[7], x[8], x[9]);
        return (x[0] + FittingAboveCom * ax) * Across[0] + (x[1] + FittingAboveCom * ay) * Across[1];
    }

    /// <summary>A published plan's phantom velocity and gate into the run; returns its phantom along the open side.</summary>
    private static double NotePlan(TrimRun r, Scvx6DofSolver s, double[] plan, double now, double[] state)
    {
        (double phx, double phy, _, double phh) = s.PhantomVelocity(plan);
        double toward = phx * Open[0] + phy * Open[1];
        r.Plans++;
        if (r.Plans == 1 || Math.Abs(toward) > Math.Abs(r.PhantomTowardWorst))
            r.PhantomTowardWorst = toward;
        r.PhantomHorizontalWorst = Math.Max(r.PhantomHorizontalWorst, phh);
        r.GateWorst = Math.Max(r.GateWorst, FlightGate(s, state[13], out _, out _));
        r.UprightOverWorst = Math.Max(r.UprightOverWorst, s.CatchExcessOf(plan).UprightDeg);
        if (_verbose)
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"      t {now,5:F1} z {state[2] - Zf,6:F2} pins Ey {PinsAlong(state):+0.00;-0.00;0.00} burn {s.Sigma,5:F2} node 3 axis {AxisAlongDeg(plan, 3):+0.00;-0.00;0.00} deg toward open, phantom toward open {toward:+0.00;-0.00;0.00} horizontal {phh:F2} m/s"));
        return toward;
    }

    /// <summary>
    /// The craft for <paramref name="span"/> s on the published plan from <paramref name="from"/> s into it: its attitude, rates and mass the plan's (slerped and
    /// interpolated), its position and velocity integrated at 10 ms from the plan's controls through that attitude on the true model (<paramref name="dyn"/>), so what
    /// the plan's dynamics do not give it, it does not get. Every step's state is appended to <paramref name="traj"/>.
    /// </summary>
    private static void FlyPlan(FlownPlan plan, double from, double span, Dynamics6Dof.Params dyn, double[] state, List<double[]> traj)
    {
        const int n = TrimNodes;
        double[] x = plan.X, u = plan.U;
        int nu = u.Length / n;
        double burn = plan.Sigma;
        var xs = new double[NX];
        var us = new double[nu];
        var f = new double[NX];
        Span<double> q = stackalloc double[4];
        int steps = Math.Max((int)Math.Ceiling(span / 0.01), 1);
        double h = span / steps;
        for (int i = 0; i < steps; i++)
        {
            (int k, double fr) = Locate(Math.Min(from + (i + 0.5) * h, burn), n, 0, 0.0, burn);
            ColdSeed6Dof.Slerp(x.AsSpan(k * NX + 6, 4), x.AsSpan((k + 1) * NX + 6, 4), fr, q);
            for (int j = 0; j < 6; j++) xs[j] = state[j];
            q.CopyTo(xs.AsSpan(6, 4));
            for (int j = 10; j < NX; j++) xs[j] = x[k * NX + j] + fr * (x[(k + 1) * NX + j] - x[k * NX + j]);
            for (int j = 0; j < nu; j++) us[j] = u[k * nu + j] + fr * (u[(k + 1) * nu + j] - u[k * nu + j]);
            Dynamics6Dof.Eval(xs, us, dyn, f);
            for (int j = 0; j < 3; j++)
            {
                state[3 + j] += h * f[3 + j];
                state[j] += h * state[3 + j];
            }
            // The attitude, rates and mass at the step's end, the plan's.
            (int ke, double fe) = Locate(Math.Min(from + (i + 1) * h, burn), n, 0, 0.0, burn);
            ColdSeed6Dof.Slerp(x.AsSpan(ke * NX + 6, 4), x.AsSpan((ke + 1) * NX + 6, 4), fe, q);
            q.CopyTo(state.AsSpan(6, 4));
            for (int j = 10; j < NX; j++) state[j] = x[ke * NX + j] + fe * (x[(ke + 1) * NX + j] - x[ke * NX + j]);
            traj.Add((double[])state.Clone());
        }
    }

    private static void PrintTrim(TrimRun r)
        => Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"  {r.Label}: cold {(r.ColdConverged ? "converged" : "NOT CONVERGED")}, {r.Plans} plans ({r.Refused} over the gate, worst {r.GateWorst:F2}x); phantom along the open side per plan mean {r.PhantomTowardMean:+0.00;-0.00;0.00}, worst {r.PhantomTowardWorst:+0.00;-0.00;0.00} m/s, horizontal up to {r.PhantomHorizontalWorst:F2} m/s; window excess up to {r.UprightOverWorst:F2} deg\n" +
            $"     end {r.EndZ:F2} m above the plan's end at {r.EndVz:F2} m/s: pins {r.EndEy:+0.00;-0.00;0.00} m along the arms (toward the open side), {r.EndEz:+0.00;-0.00;0.00} m across, CoM drifting {r.EndDriftMs:+0.00;-0.00;0.00} m/s along them; last 2 m: |Ey| up to {r.LowEyWorst:F2} m, pin line up to {r.PinTiltWorst:F2} deg; last 10 m axis tilt up to {r.AxisTiltWorst:F2} deg; the axis {TrimAxisDepthM:F0} m under the pins {r.EndAxisEy:+0.00;-0.00;0.00} m along the arms at the end, up to {r.LowAxisEyWorst:F2} m in the last 2 m"));

    // ------------------------------------------------------------------- the set

    /// <summary>
    /// --catch-trim-set: the leaned window (NEW) and the window on vertical (OLD) flown on flight-like cases (the 2026-11-29 physics review's), the RCS at what the
    /// flights' thrusters delivered (185 kN m a pitch axis) unless a case says, the hull starting at the trim lean toward the open side as the flown hulls were (4-5 deg
    /// at 60 m), and a table of which hold the tower's limits. NEW must hold every case but the REPORTED ones: an upright start with that RCS (this loop runs away
    /// on the plans' last-interval sink defect, which the gate's far slack lets through, OLD as well), an unknown 18 kN side force, and the flight's state at 38 m
    /// (1.1 m/s toward the tower with 3 s to go), both past the craft's authority at the lean.
    /// </summary>
    internal static int TrimSet(bool verbose)
    {
        _verbose = verbose;
        double savedRcs = RcsPitchNm;
        const double delivered = 1.85e5;
        TrimCase[] cases =
        [
            new("80 m at 6 m/s", StartLeanDeg: TrimDeg, Rcs: delivered),
            new("80 m, bias 0.20", Bias: 0.20, StartLeanDeg: TrimDeg, Rcs: delivered),
            new("80 m, RCS 50 kN m", StartLeanDeg: TrimDeg, Rcs: 5.0e4),
            new("80 m, bias 0.20, RCS 50 kN m", Bias: 0.20, StartLeanDeg: TrimDeg, Rcs: 5.0e4),
            new("80 m, trim 2.5", TrimDeg: 2.5, StartLeanDeg: 2.5, Rcs: delivered),
            new("80 m, trim 3.0, bias 0.20", TrimDeg: 3.0, Bias: 0.20, StartLeanDeg: 3.0, Rcs: delivered),
            new("80 m, heading flipped", Flip: true, StartLeanDeg: TrimDeg, Rcs: delivered),
            new("80 m, heading flipped, bias 0.20", Bias: 0.20, Flip: true, StartLeanDeg: TrimDeg, Rcs: delivered),
            new("60 m at 15 m/s", Above: 60.0, Sink: 15.0, StartLeanDeg: TrimDeg, Rcs: delivered),
            new("60 m at 15 m/s, 2 m out", Above: 60.0, Sink: 15.0, X0: 2.0, StartLeanDeg: TrimDeg, Rcs: delivered),
            new("60 m, 2 m out, bias 0.20", Above: 60.0, Sink: 15.0, X0: 2.0, StartLeanDeg: TrimDeg, Bias: 0.20, Rcs: delivered),
            new("80 m, true bias 0.18, plans' 0.14", BiasTruth: 0.18, StartLeanDeg: TrimDeg, Rcs: delivered),
            new("80 m, axis aimed 4 m under the fitting", AimBelow: 4.0, StartLeanDeg: TrimDeg, Rcs: delivered),
            new("REPORTED: 80 m, upright start", Rcs: delivered),
            new("REPORTED: 80 m, upright start, RCS 500 kN m", Rcs: 5.0e5),
            new("REPORTED: unknown 18 kN side force", SideN: 1.8e4, StartLeanDeg: TrimDeg, Rcs: delivered),
            new("REPORTED: the flight's 38 m state", Above: 38.0, Sink: 13.0, X0: 0.9, V0: -1.08, StartLeanDeg: TrimDeg, Rcs: delivered),
        ];
        try
        {
            Console.WriteLine("CATCH TRIM SET: the window on the trim lean (NEW) and on vertical (OLD) on flight-like cases (pins, and the axis 4 m under them, along the arms in m, toward the open side positive)");
            Console.WriteLine();
            int held = 0, oldHeld = 0, mustHold = 0, failed = 0;
            foreach (TrimCase c in cases)
            {
                RcsPitchNm = c.Rcs;
                bool reported = c.Name.StartsWith("REPORTED", StringComparison.Ordinal);
                foreach (bool leaned in new[] { false, true })
                {
                    TrimRun r = TrimFly(c.Name, c, leaned, quiet: true);
                    bool ok = Held(r) && r.ColdConverged;
                    if (leaned)
                    {
                        if (ok) held++;
                        if (!reported) { mustHold++; if (!ok) failed++; }
                    }
                    else if (ok)
                        oldHeld++;
                    Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                        $"  {(leaned ? "NEW" : "OLD")} {(ok ? "HOLD" : "MISS")} {c.Name,-44} plans {r.Plans,3} refused {r.Refused,2} phantom mean {r.PhantomTowardMean,6:+0.00;-0.00;0.00} worst {r.PhantomHorizontalWorst,5:F2} m/s | end z {r.EndZ,7:F2} pins {r.EndEy,6:+0.00;-0.00;0.00} (2 m: {r.LowEyWorst,5:F2}) axis {r.EndAxisEy,6:+0.00;-0.00;0.00} (2 m: {r.LowAxisEyWorst,5:F2}) tilt {r.AxisTiltWorst,4:F2} deg"));
                }
            }
            Console.WriteLine();
            bool pass = failed == 0;
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture, $"{(pass ? "PASS" : "FAIL")} - NEW held {held} of {cases.Length} ({mustHold - failed} of the {mustHold} that must), OLD {oldHeld}"));
            return pass ? 0 : 1;
        }
        finally
        {
            RcsPitchNm = savedRcs;
        }
    }
}
