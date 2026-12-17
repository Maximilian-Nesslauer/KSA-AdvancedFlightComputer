using System.Globalization;
using AdvancedFlightComputer.Guidance.Numerics;
using AdvancedFlightComputer.Guidance.Numerics.Flight;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// --catch: THE CATCH CORRIDOR (CatchCorridor.cs) on touchdown plans from the logged Starship hand-overs of 2026-11-28 (20:56 aim short 200 m, 21:13 aim short 0),
/// on a Starship-like model (the 21:13 model line: 2.44 MN, floor 0.367, gimbal 11.8 deg, arm 18.5 m, Isp 351 s) in drag-only air sized to the logged belly fall
/// (787 m^2 belly first, 50 m^2 engine first), with RCS to turn in the coast, and a tower fixture placed as OLIT-1 stood (the tower 32 m west of the catch point, the
/// arms pre-closed with their pads 10.5 m off the axis, a launch mount under it). The funnel, upright and envelope numbers are the ones KSAStarship's Bundle emits; the
/// boxes, the capture band (+-2.5 m here, Bundle's -8.5 / +1) and the 60 m catch height are a hand-made stand-in. --catch-replay reads Bundle's own file.
///  1. The corridor's geometry: the funnel, the capture check, the boxes' growth and cap, the upright height.
///  2. Merit consistency: on every iteration the catch rows as assembled cost, at zero step, exactly what the solver prices the reference's corridor at, and never
///     more than the merit holds for it (so the predicted reduction cannot go negative on them); no more rejected steps than without the corridor.
///  3. The envelope's rows: a node under the plan's end and a climbing node leave the subproblem solvable.
///  4. Per state, corridor off and on: convergence, the ignition (time and height), propellant, and the converged plan sampled every 0.25 s against the funnel,
///     the capture box (the tower's ARMED wave-off condition), the raw boxes plus half their margin (a hull capsule), the upright window and the envelope.
///  5. A corridor that cannot be met (a funnel 0.05 m wide) reports its excess on the first plan: a structural excess, which the hand-over's growth rule ignores.
/// </summary>
internal static partial class CatchCorridorCheck
{
    private const int NX = Dynamics6Dof.NX;
    private const double G = 9.81, Tmax = 2.4357e6, Floor = 0.367, GimbalDeg = 11.8, Arm = 18.46, Isp = 351.0;
    private const double CdABelly = 787.0, CdAAxial = 50.0;
    private const double Zf = -12.53, FittingAboveCom = 12.83;
    private const double CatchAltM = 60.0;   // the catch point above the ground (and sea level), m
    private static readonly CatchHull Hull = new(23.0, 28.0, 7.5, FittingAboveCom);
    // The open side: from the tower to the catch axis, bearing 87 deg (site x east, y north).
    private static readonly double[] Open = [Math.Sin(87.0 * Math.PI / 180.0), Math.Cos(87.0 * Math.PI / 180.0), 0.0];
    private static readonly double[] Across = [-Open[1], Open[0], 0.0];
    private static readonly double[] Up = [0.0, 0.0, 1.0];

    private static bool _verbose;

    private static double Arg(string flag, double dflt)
    {
        string[] a = Environment.GetCommandLineArgs();
        int at = Array.IndexOf(a, flag);
        return at >= 0 && at + 1 < a.Length ? double.Parse(a[at + 1], CultureInfo.InvariantCulture) : dflt;
    }
    private const int PricingStageAt = 8;
    // The pitch and yaw torque the coast turns with, N m: the RCS and the flaps together (--rcs N m). At 0.6 MN m (RCS alone) the coast cannot turn fast enough and the plans keep a rate defect at their first interval.
    private static double RcsPitchNm = 3.0e6;

    private static double[] GateTolerance(double mass)
    {
        var tol = new double[NX];
        for (int i = 0; i < 3; i++) { tol[i] = 1.0; tol[3 + i] = 0.5; tol[10 + i] = 0.01; }
        for (int i = 0; i < 4; i++) tol[6 + i] = Math.Sin(0.5 * Math.PI / 180.0);
        tol[13] = mass * 1e-3;
        return tol;
    }

    internal static int Run(bool verbose)
    {
        _verbose = verbose;
        {
            string[] a = Environment.GetCommandLineArgs();
            int at = Array.IndexOf(a, "--rcs");
            if (at >= 0 && at + 1 < a.Length) RcsPitchNm = double.Parse(a[at + 1], CultureInfo.InvariantCulture);
        }
        Console.WriteLine("CATCH CORRIDOR: funnel, upright window, keep-out boxes, speed envelope and mass floor on the 2026-11-28 Starship hand-overs");
        if (Environment.GetCommandLineArgs().Contains("--band-only"))
        {
            bool bandOk = ApproachBandCheck(Params(), [-285.507, -261.645, 2027.170, 3.2417, 2.9478, -46.4664, 0.639836, -0.662291, 0.288829, -0.261838, -0.000437, -0.000086, 0.000882, 95078.2]);
            // --axis-cone b [--axis-w w]: the glide catch's axis cone (2026-12-13) on three retro hand-overs as Super Heavy flew them.
            if (Environment.GetCommandLineArgs().Contains("--axis-cone"))
            {
                Console.WriteLine();
                bandOk &= AxisConeCheck(Params());
            }
            return bandOk ? 0 : 1;
        }
        bool ok = Geometry();
        ok &= EnvelopeRows();
        ok &= KeepOutAttitudeAndRepeats();

        Dynamics6Dof.Params dyn = Params();
        double[] A = [-174.404, -161.603, 517.758, 3.1471, 2.8006, -42.5755, 0.627334, -0.656440, 0.274824, -0.316243, 0.007245, -0.000820, 0.001120, 95057.7];
        double[] B = [-33.677, -30.722, 517.264, 3.0884, 2.9349, -42.5098, 0.645517, -0.661792, 0.288688, -0.248996, 0.000742, 0.002370, -0.001962, 95028.7];
        double[] C = [-285.507, -261.645, 2027.170, 3.2417, 2.9478, -46.4664, 0.639836, -0.662291, 0.288829, -0.261838, -0.000437, -0.000086, 0.000882, 95078.2];
        double[] dAway = (double[])B.Clone();
        dAway[0] = 150.0 * Open[0];
        dAway[1] = 150.0 * Open[1];
        // The nose toward the catch: the same belly fall turned 180 deg about up.
        double[] dToward = (double[])dAway.Clone();
        YawBy(dToward, Math.PI);

        var cases = new (string Name, double[] X0, double Coast, double Burn, int Nodes, int CoastIntervals, double Tighten)[]
        {
            ("B 21:13 hand-over (aim short 0)", B, 6.7, 9.1, 25, 10, 0.0),
            ("A 20:56 hand-over (tower side, 238 m off)", A, 8.5, 17.3 * 0.6, 25, 10, 0.0),
            ("D overfly 150 m, nose away (as bellyflop yaws)", dAway, 6.7, 9.1, 25, 10, 0.0),
            ("D overfly 150 m, nose toward the catch", dToward, 6.7, 9.1, 25, 10, 0.0),
            ("C 20:56 standby start, 2 km", C, 34.8, 11.6, 25, 10, 0.0),
            ("C 20:56 standby start, 2 km, tightened", C, 34.8, 11.6, 25, 10, 1.0),
        };
        string[] argv = Environment.GetCommandLineArgs();
        int only = Array.IndexOf(argv, "--case") is int ci && ci >= 0 && ci + 1 < argv.Length ? int.Parse(argv[ci + 1], CultureInfo.InvariantCulture) : -1;
        for (int ci2 = 0; ci2 < cases.Length; ci2++)
        {
            if (only >= 0 && ci2 != only)
                continue;
            var c = cases[ci2];
            Console.WriteLine();
            Console.WriteLine($"  {c.Name}");
            Result off = Solve(dyn, c.X0, c.Coast, c.Burn, c.Nodes, c.CoastIntervals, null, 0.0);
            Result on = Solve(dyn, c.X0, c.Coast, c.Burn, c.Nodes, c.CoastIntervals, Spec(), c.Tighten);
            Print("corridor off", off);
            Print(c.Tighten > 0 ? "corridor on (T=1)" : "corridor on", on);
            ok &= on.MeritOk;
            if (!on.MeritOk)
                Console.WriteLine($"      FAIL merit: {on.MeritNote}");
            if (on.RejectedRho > Math.Max(off.RejectedRho, 0) + 3)
                Console.WriteLine($"      WARN {on.RejectedRho} steps rejected on rho against {off.RejectedRho} without the corridor");
            // The 21:13 hand-over (case 0) is held to it: converged, the corridor met when sampled, and the ignition earlier and higher than without it. The rest are reported.
            bool required = ci2 == 0;
            string fail = required ? "FAIL" : "WARN";
            if (on.Converged)
            {
                bool met = on.FunnelOverM <= 0.25 && on.HullPenetrationM <= 0.0 && on.CaptureOverM <= 0.0;
                Console.WriteLine($"      {(met ? "PASS" : fail)} corridor sampled: funnel +{Math.Max(on.FunnelOverM, 0):F2} m, capture +{Math.Max(on.CaptureOverM, 0):F2} m, hull into boxes {Math.Max(on.HullPenetrationM, 0):F2} m ({on.HullBox}), tilt +{Math.Max(on.UprightOverDeg, 0):F2} deg, sink +{Math.Max(on.EnvelopeOverMs, 0):F2} m/s");
                bool earlier = off.Converged && on.Coast < off.Coast - 1.0 && on.IgnitionZ > off.IgnitionZ;
                Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                    $"      {(earlier ? "PASS" : fail)} ignition {off.Coast - on.Coast:F2} s earlier and {on.IgnitionZ - off.IgnitionZ:F0} m higher than without the corridor, for {on.X[13] - on.FinalMass - (off.X[13] - off.FinalMass):F0} kg more propellant"));
                if (required)
                    ok &= met && earlier;
            }
            else
            {
                Console.WriteLine($"      {fail} the corridor plan did not converge in {on.Iterations} iterations ({on.Status})");
                if (required)
                    ok = false;
            }
        }

        Console.WriteLine();
        ok &= ApproachBandCheck(dyn, C);

        Console.WriteLine();
        ok &= Structural(dyn, B);
        Console.WriteLine();
        Timing(dyn, B);

        Console.WriteLine();
        Console.WriteLine(ok ? "PASS - the catch corridor" : "FAIL - see above");
        return ok ? 0 : 1;
    }

    // ------------------------------------------------------------------- the fixture

    /// <summary>OLIT-1's catch numbers as KSAStarship's Bundle emits them, and its boxes placed as it stood, in the site frame relative to the catch point.</summary>
    internal static CatchCorridorSpec Spec(double funnelR0 = 0.5) => new()
    {
        FunnelR0 = funnelR0, FunnelS0 = 0.02, FunnelNeckM = 40.0, FunnelTopM = 300.0, FunnelRTopM = 90.0,
        CaptureAlongM = 3.0, CaptureAcrossM = 5.0, CaptureBandBottomM = -2.5, CaptureBandTopM = 2.5,
        UprightTiltDeg = 3.0, UprightRampM = 30.0,
        ApproachDecelMs2 = 5.0, ApproachEndSpeedMs = 1.0,
        Boxes =
        [
            // The tower's lattice and crown: 14 m square, from the ground to 23 m above the catch point, its centre 32 m from the axis toward the tower.
            Box("tower lattice", -32.0, 0.0, (-CatchAltM + 23.0) / 2.0, 7.0, 7.0, (CatchAltM + 23.0) / 2.0, 5.0),
            // The carriage on the tower's face.
            Box("carriage", -23.0, 0.0, 2.0, 2.0, 6.0, 4.0, 3.0),
            // The arms pre-closed: from their hinges 21.5 m toward the tower to 5 m past the axis, their pads 10.5 m off it either side.
            Box("arm +", -8.25, 12.0, 0.0, 13.25, 1.5, 1.5, 1.0),
            Box("arm -", -8.25, -12.0, 0.0, 13.25, 1.5, 1.5, 1.0),
            // The launch mount under the axis, its top 45 m under the catch point.
            Box("launch mount", 0.0, 0.0, -CatchAltM + 7.5, 10.0, 10.0, 7.5, 3.0),
        ],
    };

    private static CatchSiteBox Box(string name, double along, double across, double z, double halfAlong, double halfAcross, double halfUp, double margin)
        => new(name, [along * Open[0] + across * Across[0], along * Open[1] + across * Across[1], z], (double[])Open.Clone(), (double[])Up.Clone(),
               halfAlong, halfAcross, halfUp, margin);

    private static CatchCorridorValues Values(CatchCorridorSpec spec, double tighten, double massFloor, List<string>? notes = null)
    {
        return Families(CatchCorridorBuilder.Build(spec, Hull, Zf, 120.0, tighten, massFloor, notes));
    }

    private static CatchCorridorValues Families(CatchCorridorValues v)
    {
        // --families fuekm: only these of the funnel, upright window, envelope, keep-out boxes and mass floor (for finding which one a plan fights).
        string[] argv = Environment.GetCommandLineArgs();
        int at = Array.IndexOf(argv, "--families");
        if (at < 0 || at + 1 >= argv.Length)
            return v;
        string f = argv[at + 1];
        return new CatchCorridorValues
        {
            Funnel = f.Contains('f') ? v.Funnel : null, FunnelLoose = f.Contains('f') ? v.FunnelLoose : null, EtaOffsetM = v.EtaOffsetM,
            Upright = f.Contains('u') ? v.Upright : null, UprightLoose = f.Contains('u') ? v.UprightLoose : null,
            Envelope = f.Contains('e') ? v.Envelope : null, EnvelopeLoose = f.Contains('e') ? v.EnvelopeLoose : null,
            Boxes = f.Contains('k') ? v.Boxes : [], KeepOutDeltaM = v.KeepOutDeltaM,
            MassFloorKg = f.Contains('m') ? v.MassFloorKg : 0.0, Tighten = v.Tighten,
        };
    }

    /// <summary>
    /// A hull point's slope in attitude (KeepOutBox.PointJacobianQ, 2026-12-06 review B6; not on the rows yet) against central differences of the hull point the merit reads (PointOf, normalised),
    /// unit and not, and its q . J = 0; and a box that falls back to the CoM-only growth held once (KeepOutBox.Repeats, #32): one slot per raw box that is not a repeat.
    /// </summary>
    private static bool KeepOutAttitudeAndRepeats()
    {
        Console.WriteLine();
        Console.WriteLine("  keep-outs: a hull point's slope in attitude, and the fallback box held once");
        var box = new KeepOutBox("t", [0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1], [1, 1, 1, 1, 1, 1], 1, 1, 1, 0) { AxisOffsetM = 28.0 };
        var rng = new Random(7);
        double worst = 0.0, homog = 0.0;
        Span<double> jac = stackalloc double[12];
        for (int trial = 0; trial < 50; trial++)
        {
            var x = new double[NX];
            double scale = trial % 2 == 0 ? 1.0 : 0.7 + 0.6 * rng.NextDouble();
            double qn = 0.0;
            for (int c = 0; c < 4; c++) { x[Dynamics6Dof.IQ + c] = rng.NextDouble() * 2.0 - 1.0; qn += x[Dynamics6Dof.IQ + c] * x[Dynamics6Dof.IQ + c]; }
            for (int c = 0; c < 4; c++) x[Dynamics6Dof.IQ + c] *= scale / Math.Sqrt(qn);
            box.PointJacobianQ(x, 0, jac);
            for (int c = 0; c < 4; c++)
            {
                const double h = 1e-6;
                double[] xp = (double[])x.Clone(), xm = (double[])x.Clone();
                xp[Dynamics6Dof.IQ + c] += h;
                xm[Dynamics6Dof.IQ + c] -= h;
                box.PointOf(xp, 0, out double px, out double py, out double pz);
                box.PointOf(xm, 0, out double mx, out double my, out double mz);
                worst = Math.Max(worst, Math.Abs((px - mx) / (2 * h) - jac[c]));
                worst = Math.Max(worst, Math.Abs((py - my) / (2 * h) - jac[4 + c]));
                worst = Math.Max(worst, Math.Abs((pz - mz) / (2 * h) - jac[8 + c]));
            }
            for (int a = 0; a < 3; a++)
            {
                double dot = 0.0;
                for (int c = 0; c < 4; c++) dot += jac[4 * a + c] * x[Dynamics6Dof.IQ + c];
                homog = Math.Max(homog, Math.Abs(dot));
            }
        }
        var com = new KeepOutBox("c", [0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1], [1, 1, 1, 1, 1, 1], 1, 1, 1, 0);
        var unit = new double[NX];
        unit[Dynamics6Dof.IQ] = 1.0;
        com.PointJacobianQ(unit, 0, jac);
        bool comZero = true;
        foreach (double j in jac) comZero &= j == 0.0;
        bool slope = worst < 1e-5 && homog < 1e-9 && comZero;
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"     d(hull point)/dq 28 m off the CoM against central differences: worst {worst:E1} m per unit q, q . J {homog:E1}, the CoM's slope zero {comZero}: {(slope ? "PASS" : "FAIL")}"));

        // Arms 9 m off the axis close the corridor for a 7.5 m hull at its points: they fall back to the CoM-only growth, which must be held once per raw box.
        var tight = Spec() with { Boxes = [Box("arm +", -8.0, 9.0, 0.0, 13.0, 1.5, 1.5, 1.0), Box("arm -", -8.0, -9.0, 0.0, 13.0, 1.5, 1.5, 1.0)] };
        var notes = new List<string>();
        CatchCorridorValues v = CatchCorridorBuilder.Build(tight, Hull, Zf, 120.0, 0.0, 0.0, notes);
        int perBox = CatchCorridorBuilder.HullAxisPoints(Hull).Length;
        bool fellBack = notes.Exists(n => n.Contains("KEPT THE COM-ONLY GROWTH", StringComparison.Ordinal));
        bool once = v.Boxes.Length == 2 * perBox;
        for (int b = 0; b < 2 && once; b++)
            for (int p = 0; p < perBox; p++)
            {
                KeepOutBox s = v.Boxes[b * perBox + p];
                once &= s.Repeats == (p > 0) && s.AxisOffsetM == 0.0 && s.FaceHalf.SequenceEqual(v.Boxes[b * perBox].FaceHalf);
            }
        bool repeats = fellBack && once;
        Console.WriteLine($"     arms too close for the hull points: fell back {fellBack}, held once per raw box (the rest repeats, same faces) {once}: {(repeats ? "PASS" : "FAIL")}");
        return slope && repeats;
    }

    private static bool Geometry()
    {
        Console.WriteLine();
        Console.WriteLine("  1. the corridor's geometry");
        var notes = new List<string>();
        CatchCorridorValues v = CatchCorridorBuilder.Build(Spec(), Hull, Zf, 120.0, 0.0, 0.0, notes);
        FunnelWall f = v.Funnel!;
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"     funnel c {f.C:E3}; f = {f.F(40):F2} / {f.F(60):F2} / {f.F(100):F2} / {f.F(200):F1} / {f.F(300):F1} m at 40/60/100/200/300 m, slope {f.Slope(300):F2} above"));
        bool ok = Math.Abs(f.C - 1.235e-3) < 2e-6 && Math.Abs(f.F(300) - 90.0) < 1e-9;
        // Convex and C1: the tangent is under the wall everywhere and touches it at its height.
        double worst = double.NegativeInfinity;
        for (double eb = -10; eb <= 600; eb += 7.3)
            for (double e = -10; e <= 900; e += 3.1)
                worst = Math.Max(worst, f.Tangent(eb, e) - f.F(e));
        double c1 = Math.Abs((f.F(300 + 1e-6) - f.F(300 - 1e-6)) / 2e-6 - f.Slope(300)) + Math.Abs((f.F(40 + 1e-6) - f.F(40 - 1e-6)) / 2e-6 - f.Slope(40));
        ok &= worst <= 1e-9 && c1 < 1e-5;
        Console.WriteLine($"     tangent over the wall at most {worst:E1} m, C1 error {c1:E1}: {(worst <= 1e-9 && c1 < 1e-5 ? "PASS" : "FAIL")}");
        foreach (KeepOutBox b in v.Boxes)
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"     {b.Name,-14} grown to faces {string.Join(" ", b.FaceHalf.Select(a => a.ToString("F1", CultureInfo.InvariantCulture)))} m, top {b.TopZ:F1} m; clearance of the plan's end {b.Clearance(0, 0, Zf):F2} m"));
        foreach (string n in notes)
            Console.WriteLine($"     note: {n}");
        double gap = v.Boxes.Where(b => b.Name.StartsWith("arm", StringComparison.Ordinal)).Min(b => b.Clearance(0, 0, 0));
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture, $"     the CoM's gap between the arms +-{-v.Boxes[2].Distance(3, 0, 0, 0) + 0:F2} m (inner face clearance at the axis {gap:F2} m); upright below {v.Upright!.HuM:F1} m above the plan's end"));
        ok &= gap > 0.0 && CatchCorridorBuilder.EndInside(v, Zf) == null;
        ok &= v.Upright.HuM > 50.0 && v.Upright.HuM < 100.0;
        // No narrowing (2026-11-29): a capture box half as wide leaves the funnel as declared at the band; CaptureChecked still measures how far it reaches past it.
        var narrow = new List<string>();
        CatchCorridorValues vn = CatchCorridorBuilder.Build(Spec() with { CaptureAlongM = 2.0 }, Hull, Zf, 120.0, 0.0, 0.0, narrow);
        double etaBand = 2.5 + Hull.LDownM + Hull.FittingAboveComM;
        CatchCorridorBuilder.CaptureChecked(Spec() with { CaptureAlongM = 2.0 }, Hull, out double wouldScale, out _);
        bool declared = Math.Abs(vn.Funnel!.F(etaBand) - v.Funnel!.F(etaBand)) < 1e-12 && wouldScale < 1.0 && !narrow.Any(n => n.StartsWith("FUNNEL", StringComparison.Ordinal));
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"     capture 2 m along: the wall at the band {vn.Funnel.F(etaBand):F2} m, as declared (the capture check would scale it {wouldScale:P0}): {(declared ? "PASS" : "FAIL")}"));
        ok &= declared;
        Console.WriteLine(ok ? "     PASS" : "     FAIL");
        return ok;
    }

    // ------------------------------------------------------------------- the model

    private static Dynamics6Dof.Params Params(double rcsRollNm = 3.0e4)
    {
        double[] mach = AeroTable.DefaultMachBreakpoints;
        double[] fine = [-20, -15, -10, -5, 0, 5, 10, 15, 20];
        var engine = new double[mach.Length * fine.Length * fine.Length * 3];
        for (int im = 0; im < mach.Length; im++)
            for (int ia = 0; ia < fine.Length; ia++)
                for (int ib = 0; ib < fine.Length; ib++)
                {
                    (double ux, double uy, double uz) = BodyAeroTable.AirDirection(fine[ia] * Math.PI / 180, fine[ib] * Math.PI / 180, BodyAeroFrame.TailFirst);
                    Drag(engine, ((im * fine.Length + ia) * fine.Length + ib) * 3, ux, uy, uz);
                }
        var lam = new List<double>();
        for (double l = -195; l <= 195.001; l += 15) lam.Add(l);
        double[] mu = [-90, -75, -60, -45, -30, -15, 0, 15, 30, 45, 60, 75, 90];
        var sphere = new double[mach.Length * lam.Count * mu.Length * 3];
        for (int im = 0; im < mach.Length; im++)
            for (int ia = 0; ia < lam.Count; ia++)
                for (int ib = 0; ib < mu.Length; ib++)
                {
                    (double ux, double uy, double uz) = BodyAeroTable.SphereDirection(lam[ia] * Math.PI / 180, mu[ib] * Math.PI / 180, BodyAeroFrame.TailFirst);
                    Drag(sphere, ((im * lam.Count + ia) * mu.Length + ib) * 3, ux, uy, uz);
                }
        var rcs = new Dynamics6Dof.RcsModel();
        rcs.MaxPosNm[0] = rcs.MaxNegNm[0] = RcsPitchNm;
        rcs.MaxPosNm[1] = rcs.MaxNegNm[1] = RcsPitchNm;
        rcs.MaxPosNm[2] = rcs.MaxNegNm[2] = rcsRollNm;
        return new Dynamics6Dof.Params
        {
            Gx = 0, Gy = 0, Gz = -G, G0 = 9.80665, Isp = Isp, LArm = Arm,
            Ixx = 2.6262e7, Iyy = 2.6386e7, Izz = 1.0061e6,
            AeroAltitudeOffset = CatchAltM,
            BodyAero = new BodyAero6Dof
            {
                Atmosphere = ExponentialAtmosphere.Earth,
                Force = new BodyAeroTable(mach, fine, fine, engine),
                SphereForce = new BodyAeroTable(mach, lam.ToArray(), mu, sphere, BodyAeroFrame.TailFirst, sphere: true),
                ReferenceArea = 1.0,
                ReferenceLength = 50.0,
                // The model's +Z (thrust axis) along the tables' +x (the nose).
                ModelToTable = [0, 0, 1, 1, 0, 0, 0, 1, 0],
            },
            Rcs = rcs,
        };
    }

    // A slender body in cross-flow (--drag-only: drag along the motion alone): the axial and the cross-flow parts of the air each push against their own
    // component, C = -(CdA_axial |u_x| u_x, CdA_belly |u_perp| u_perp), so a belly-flopper tilted off belly first glides (L/D = cot of the angle from the axis).
    private static void Drag(double[] c, int at, double ux, double uy, double uz)
    {
        double n = Math.Sqrt(ux * ux + uy * uy + uz * uz);
        ux /= n; uy /= n; uz /= n;
        if (DragOnly)
        {
            double cda = CdAAxial * ux * ux + CdABelly * (1.0 - ux * ux);
            c[at] = -cda * ux;
            c[at + 1] = -cda * uy;
            c[at + 2] = -cda * uz;
            return;
        }
        double perp = Math.Sqrt(uy * uy + uz * uz);
        c[at] = -CdAAxial * Math.Abs(ux) * ux;
        c[at + 1] = -CdABelly * perp * uy;
        c[at + 2] = -CdABelly * perp * uz;
    }

    private static bool DragOnly => Environment.GetCommandLineArgs().Contains("--drag-only");

    private static void YawBy(double[] x, double a)
    {
        // Premultiply by a rotation about site +z: q' = (cos a/2, 0, 0, sin a/2) * q; velocity and position kept.
        double cw = Math.Cos(0.5 * a), sz = Math.Sin(0.5 * a);
        double w = x[6], qx = x[7], qy = x[8], qz = x[9];
        x[6] = cw * w - sz * qz;
        x[7] = cw * qx - sz * qy;
        x[8] = cw * qy + sz * qx;
        x[9] = cw * qz + sz * w;
    }

    private static double[] Target(double[] x0)
    {
        var xf = new double[NX];
        xf[2] = Zf;
        xf[5] = -0.5;
        // Upright at the present heading (TerminalAttitude's default).
        double qw = x0[6], qz = x0[9], m = Math.Sqrt(qw * qw + qz * qz);
        xf[6] = m > 1e-9 ? qw / m : 1.0;
        xf[9] = m > 1e-9 ? qz / m : 0.0;
        return xf;
    }

    /// <param name="xScale">The state scales (Scvx6DofConfig.XScale) to build with in place of x0's: a problem sized like another (a catch probe's, on the guidance it may replace).</param>
    /// <param name="windowBurn">The burn the final braking window is sized on, s, in place of <paramref name="burn"/> (the 2026-11-29 flights' CatchFinalBraking on the plan in hand).</param>
    /// <param name="finalBraking">The final braking cap (g + 5 m/s^2 over the last 4 s) as the 2026-11-29 flights flew it; false as this build flies a catch, with none.</param>
    private static Scvx6DofConfig Config(double[] x0, double[] xf, int n, int c, double burn, CatchCorridorLayout? layout, double tmax = Tmax, double floor = double.NaN,
                                         double[]? xScale = null, double windowBurn = double.NaN, double twistWeight = 0.0, double rcsRollNm = 3.0e4, bool finalBraking = true)
    {
        double throttleFloor = double.IsFinite(floor) ? floor : Floor;
        double length = Math.Max(Math.Sqrt((x0[0] - xf[0]) * (x0[0] - xf[0]) + (x0[1] - xf[1]) * (x0[1] - xf[1]) + (x0[2] - xf[2]) * (x0[2] - xf[2])), 1.0);
        double speed = Math.Sqrt(x0[3] * x0[3] + x0[4] * x0[4] + x0[5] * x0[5]);
        double velocity = Math.Max(Math.Max(speed, Math.Sqrt(length * G)), 1.0);
        double omega = Math.Max(120.0 * Math.PI / 180.0 / Math.Max(burn * 0.5, 1.0), 1e-3);
        int burnIntervals = n - 1 - c;
        double sizedWindow = double.IsFinite(windowBurn) && windowBurn > 0.0 ? windowBurn : burn;
        int window = Math.Clamp((int)Math.Ceiling(4.0 / (sizedWindow / burnIntervals) - 1e-9) + 1, 2, burnIntervals + 1);
        double tilt = 2.0 * Math.Acos(Math.Clamp(Math.Sqrt(x0[6] * x0[6] + x0[9] * x0[9]), 0, 1)) * 180 / Math.PI;
        return new Scvx6DofConfig
        {
            Nodes = n,
            CoastIntervals = c,
            CoastSigmaMax = 60.0,
            Tmax = tmax,
            ThrottleFloor = throttleFloor,
            GimbalMaxDeg = GimbalDeg,
            GimbalArm = Arm,
            TauRollMax = 1011.0,
            RollTorqueFollowsThrust = true,
            RcsMaxPosNm = [RcsPitchNm, RcsPitchNm, rcsRollNm],
            RcsMaxNegNm = [RcsPitchNm, RcsPitchNm, rcsRollNm],
            RcsWeight = Arg("--rcs-weight", 0.1),
            RateMaxRadS = 15.0 * Math.PI / 180.0,
            RateLimitIncludesRoll = c == 0,
            TiltMaxDeg = Math.Min(Math.Max(120.0, tilt + 5.0), 175.0),
            GroundFloor = Scvx6DofConfig.GroundFloorFor(xf[2]),
            TerminalAccelMax = finalBraking ? Math.Max(G + 5.0, 1.05 * throttleFloor * tmax / x0[13]) : 0.0,
            TerminalAccelNodes = finalBraking ? window : 0,
            WW = 0.002 / (n * 3.0 * omega * omega),
            WDu = 0.05,
            TerminalMissWeight = 1.0e5,
            TerminalSpeedWeight = 1.0e4,
            TerminalMissScaleM = 250.0,
            TerminalSpeedScaleMs = 100.0,
            SigmaMin = burn * 0.15,
            SigmaMax = burn * 4.0,
            SigmaScale = burn,
            XScale = xScale != null ? (double[])xScale.Clone() : [length, length, length, velocity, velocity, velocity, 1, 1, 1, 1, 1, 1, 1, x0[13]],
            CatchLayout = layout,
            // --catch-twist: the catch twist's price (Scvx6DofConfig.CatchTwistWeight), 0 (none) for every other check.
            CatchTwistWeight = twistWeight,
        };
    }

    // ------------------------------------------------------------------- a solve

    private sealed class Result
    {
        public ScvxStatus Status;
        public bool Converged;
        public int Iterations, Accepted, RejectedRho;
        public double Coast, Burn, IgnitionZ, FinalMass, MissM, SpeedMs, ElapsedMs, Gate = double.PositiveInfinity;
        // The axis cone's merit against its slacks, worst relative gap over accepted steps (AxisConeCheck).
        public double AxisMeritGap;
        public bool MeritOk = true;
        public string MeritNote = "";
        public double FunnelOverM = double.NegativeInfinity, CaptureOverM = double.NegativeInfinity, HullPenetrationM = double.NegativeInfinity, UprightOverDeg = double.NegativeInfinity, EnvelopeOverMs = double.NegativeInfinity;
        public string HullBox = "";
        // Where the upright window's sampled excess is worst: the height over the catch point, the tilt there and the window's.
        public double UprightOverAtM = double.NaN, UprightOverTiltDeg = double.NaN, UprightOverWindowDeg = double.NaN;
        public CatchExcess Excess = CatchExcess.None;
        public double[] X = [];
        public Scvx6DofSolver? Solver;
    }

    private static Result Solve(Dynamics6Dof.Params dyn, double[] x0, double coast, double burn, int n, int c, CatchCorridorSpec? spec, double tighten,
                                int maxIterations = 80, bool keep = false, double massFloorKg = double.NaN, double tmax = Tmax, double[]? open = null,
                                double[]? xfIn = null, double twistWeight = 0.0, double rcsRollNm = 3.0e4, double[]? refinedVc = null,
                                double axisB = 0.0, double axisW = 0.0)
    {
        double[] xf = xfIn != null ? (double[])xfIn.Clone() : Target(x0);
        double dry = x0[13] - 12_000.0;
        CatchCorridorValues? values = spec != null ? Values(spec, tighten, double.IsFinite(massFloorKg) ? massFloorKg : dry + 0.01 * (x0[13] - dry)) : null;
        Scvx6DofConfig cfg = Config(x0, xf, n, c, burn, values != null ? CatchCorridorLayout.Of(values) with { KeepOutWeight = Arg("--ko-weight", new CatchCorridorLayout(false, false, false, 0, false).KeepOutWeight), BandWeight = Arg("--band-weight", new CatchCorridorLayout(false, false, false, 0, false).BandWeight) } : null, tmax,
                                    twistWeight: twistWeight, rcsRollNm: rcsRollNm);
        // The glide catch's axis cone (Scvx6DofConfig.AxisConeB; AxisConeCheck): off unless asked.
        cfg.AxisConeA = axisB > 0.0 && axisW > 0.0 ? AdvancedFlightComputer.Features.LandingSites.CatchApproachRules.GlideCatchAxisConeA : 0.0;
        cfg.AxisConeB = axisW > 0.0 ? axisB : 0.0;
        cfg.AxisConeWeight = axisB > 0.0 ? axisW : 0.0;
        var s = new Scvx6DofSolver(cfg, dyn)
        {
            SubproblemEps = Scvx6DofSolver.RealTimeEpsFor(dyn, n),
            MaxSubproblemIterations = 20000,
            EscalatedSubproblemIterations = 40000,
        };
        ColdSeed6Dof.BuildWithCoast(x0, xf, coast, burn, n, c, cfg, dyn, out double[] xs, out double[] us);
        s.Initialize(x0, xf, xs, us, burn, coastSigmaSeed: coast);
        s.SetCatchValues(values);
        var r = new Result();
        var clock = System.Diagnostics.Stopwatch.StartNew();
        for (int i = 0; i < maxIterations; i++)
        {
            // The pricing stage, as flight's: virtual control on the problem's scales for a cold start, then on 5 m and 5 m/s (Ksa6DofSetup.VirtualControlPositionScaleM).
            if (i == PricingStageAt)
                s.SetVirtualControlScale(refinedVc ?? [5, 5, 5, 5, 5, 5, 0, 0, 0, 0, 0, 0, 0, values != null && values.MassFloorKg > 0.0 ? Scvx6DofConfig.CatchMassVirtualControlShare * x0[13] : 0]);
            double[] reference = (double[])s.ReferenceX.Clone();
            double meritPart = s.CatchMeritPart, atReference = s.CatchCostAt(reference);
            ScvxIteration it = s.Iterate();
            r.Iterations++;
            if (values != null)
            {
                double zero = s.CatchZeroStepCost(reference);
                // Merit units (the fuel term is about 0.04): the solver meets the slacks to its tolerance.
                double scale = 100.0 * Math.Max(1.0, Math.Abs(atReference));
                if (Math.Abs(zero - atReference) > 1e-6 * scale && r.MeritOk)
                {
                    r.MeritOk = false;
                    r.MeritNote = string.Create(CultureInfo.InvariantCulture, $"iteration {i}: the rows cost {zero:G6} at zero step, the merit prices the reference at {atReference:G6}");
                }
                if (meritPart < atReference - 1e-6 * scale && r.MeritOk)
                {
                    r.MeritOk = false;
                    r.MeritNote = string.Create(CultureInfo.InvariantCulture, $"iteration {i}: the merit holds {meritPart:G6} for the corridor, under its at-reference value {atReference:G6}");
                }
            }
            // The axis cone's rows as assembled cost, at zero step, exactly what the merit prices the reference at (AxisConeCostAt): the rows are exact in the state.
            if (cfg.AxisConeEnabled && it.Solved)
            {
                double zero = s.AxisConeZeroStepCost(reference), merit = s.AxisConeCostAt(reference);
                r.AxisMeritGap = Math.Max(r.AxisMeritGap, Math.Abs(zero - merit) / Math.Max(1.0, Math.Abs(merit)));
            }
            if (it.Solved && !it.Accepted) r.RejectedRho++;
            if (it.Accepted) r.Accepted++;
            if (_verbose)
                Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                    $"        {i,2}: solved {it.Solved,-5} accepted {it.Accepted,-5} rho {it.Rho,8:G3} trust {it.TrustRegion,7:G3} coast {s.CoastSigma,5:F2} burn {s.Sigma,5:F2} defect {it.DefectNorm:G3} ({Scvx6DofSolver.ChannelName(it.DefectChannel)} at {it.DefectNode}) catch {s.CatchMeritPart:G4}{(it.Solved ? "" : " FAILED " + s.LastFailureReason)}"));
            // Converged as SCvx judges it, or stationary with a plan the flight gate would fly (the defect within its tolerance on every interval: SixDofRcsCheck.Tolerance).
            if (it.Accepted)
                r.Gate = s.WeightedDefect(GateTolerance(x0[13]), n - 2, 1.0, out _, out _, out _);
            if (it.Accepted && it.Step < s.StepTolerance && (it.DefectNorm < s.DefectTolerance || r.Gate <= 1.0))
            {
                r.Converged = true;
                break;
            }
            if (!it.Solved && s.TrustRegion <= s.TrustRegionMin * 1.001)
                break;
        }
        r.ElapsedMs = clock.Elapsed.TotalMilliseconds;
        r.Status = r.Converged ? ScvxStatus.Converged : ScvxStatus.IterationLimit;
        double[] x = s.ReferenceX;
        r.X = (double[])x.Clone();
        r.Coast = s.CoastSigma;
        r.Burn = s.Sigma;
        r.IgnitionZ = x[c * NX + 2];
        int last = (n - 1) * NX;
        r.FinalMass = x[last + 13];
        r.MissM = Math.Sqrt(Math.Pow(x[last] - xf[0], 2) + Math.Pow(x[last + 1] - xf[1], 2) + Math.Pow(x[last + 2] - xf[2], 2));
        r.SpeedMs = Math.Sqrt(Math.Pow(x[last + 3] - xf[3], 2) + Math.Pow(x[last + 4] - xf[4], 2) + Math.Pow(x[last + 5] - xf[5], 2));
        r.Excess = s.CatchExcessOf(x);
        Sample(x, n, c, s.CoastSigma, s.Sigma, spec ?? Spec(), open ?? Open, r, x0);
        if (keep) r.Solver = s; else s.Dispose();
        return r;
    }

    private static void Print(string label, Result r)
        => Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"    {label,-20} {(r.Converged ? "converged" : "NOT CONVERGED"),-13} in {r.Iterations,2} ({r.Accepted} accepted, {r.RejectedRho} rejected, gate {r.Gate:F2}x) {r.ElapsedMs / 1e3,5:F1} s; ignition in {r.Coast,5:F2} s at {r.IgnitionZ - Zf,6:F0} m above the end, burn {r.Burn,5:F2} s, propellant {r.X[13] - r.FinalMass,6:F0} kg, end {r.MissM:F2} m / {r.SpeedMs:F2} m/s off; corridor sampled: funnel {r.FunnelOverM:+0.00;-0.00} m, capture {r.CaptureOverM:+0.00;-0.00} m, hull into boxes {r.HullPenetrationM:+0.00;-0.00} m; margin used {r.Excess.Worst:F2} ({(r.Excess.Family.Length > 0 ? r.Excess.Family : "-")})"));

    // ------------------------------------------------------------------- the plan, sampled

    // The plan every 0.25 s on its own interpolation (Hermite in position, slerp in attitude) against the loose corridor: the funnel past the entry allowance, the
    // capture box while the hull is in the band, a hull capsule (radius R from tail to nose) against the RAW boxes plus half their margin, the upright window, the envelope.
    private static void Sample(double[] x, int n, int c, double coast, double burn, CatchCorridorSpec spec, double[] open, Result r, double[] x0)
    {
        CatchCorridorValues loose = CatchCorridorBuilder.Build(spec, Hull, Zf, 120.0, 0.0, 0.0);
        double[] acrossOpen = [-open[1], open[0], 0.0];
        double funnelEntry = Math.Max(0.0, Math.Sqrt(x0[0] * x0[0] + x0[1] * x0[1]) - loose.Funnel!.F(x0[2] - Zf + 0.3));
        double total = coast + burn;
        Span<double> p = stackalloc double[3];
        Span<double> v = stackalloc double[3];
        Span<double> q = stackalloc double[4];
        for (double t = 0.25; t <= total + 1e-9; t += 0.25)
        {
            int k;
            double frac, dt;
            if (c > 0 && t < coast) { dt = coast / c; k = Math.Min((int)(t / dt), c - 1); frac = t / dt - k; }
            else { dt = burn / (n - 1 - c); double b = Math.Min((t - coast) / dt, n - 1 - c - 1e-9); int kb = (int)b; k = c + kb; frac = b - kb; }
            PlanStateInterpolation.SamplePositionVelocity(x, k, k + 1, frac, dt, p, v);
            ColdSeed6Dof.Slerp(x.AsSpan(k * NX + 6, 4), x.AsSpan((k + 1) * NX + 6, 4), frac, q);
            double node = k + frac;
            double allowance = Scvx6DofSubproblemScs.GlideSlopeAllowanceAt(funnelEntry, (int)Math.Ceiling(node), n);
            double eta = p[2] - Zf + 0.3;
            r.FunnelOverM = Math.Max(r.FunnelOverM, Math.Sqrt(p[0] * p[0] + p[1] * p[1]) - loose.Funnel.F(eta) - allowance);
            // Body z in the site frame (column 2 of the rotation).
            double qw = q[0], qx = q[1], qy = q[2], qz = q[3];
            double bx = 2 * (qx * qz + qw * qy), by = 2 * (qy * qz - qw * qx), bz = 1 - 2 * (qx * qx + qy * qy);
            // The capture box: the pins (the fitting) inside +-along / +-across of the axis while any of the hull is in the band.
            double tail = p[2] - Hull.LDownM * bz, nose = p[2] + Hull.LUpM * bz;
            if (Math.Min(tail, nose) <= spec.CaptureBandTopM && Math.Max(tail, nose) >= spec.CaptureBandBottomM)
            {
                double px = p[0] + FittingAboveCom * bx, py = p[1] + FittingAboveCom * by;
                double along = px * open[0] + py * open[1], across = px * acrossOpen[0] + py * acrossOpen[1];
                r.CaptureOverM = Math.Max(r.CaptureOverM, Math.Max(Math.Abs(along) - spec.CaptureAlongM, Math.Abs(across) - spec.CaptureAcrossM));
            }
            // The hull capsule against the raw boxes plus half their margin.
            for (double s = -Hull.LDownM; s <= Hull.LUpM + 1e-9; s += 1.0)
            {
                double hx = p[0] + s * bx, hy = p[1] + s * by, hz = p[2] + s * bz;
                foreach (CatchSiteBox b in spec.Boxes)
                {
                    double pen = Hull.RadiusM + 0.5 * b.MarginM - BoxDistance(b, hx, hy, hz);
                    if (pen > r.HullPenetrationM) { r.HullPenetrationM = pen; r.HullBox = $"{b.Name} at {t:F2} s"; }
                }
            }
            if (loose.Upright != null)
            {
                double tilt = 2.0 * Math.Asin(Math.Clamp(Math.Sqrt(qx * qx + qy * qy), 0, 1)) * 180 / Math.PI;
                double window = loose.Upright.TiltDeg(p[2] - Zf);
                if (tilt - window > r.UprightOverDeg)
                {
                    r.UprightOverAtM = p[2] - Zf;
                    r.UprightOverTiltDeg = tilt;
                    r.UprightOverWindowDeg = window;
                }
                r.UprightOverDeg = Math.Max(r.UprightOverDeg, tilt - window);
            }
            if (loose.Envelope != null)
                r.EnvelopeOverMs = Math.Max(r.EnvelopeOverMs, -v[2] - loose.Envelope.SinkLimit(p[2] - Scvx6DofConfig.GroundFloorFor(Zf)) - 0.0);
        }
    }

    // The distance from a point to a raw oriented box, m (0 inside).
    private static double BoxDistance(CatchSiteBox b, double x, double y, double z)
    {
        double dx = x - b.Center[0], dy = y - b.Center[1], dz = z - b.Center[2];
        double[] ac = b.Across;
        double a = Math.Max(Math.Abs(dx * b.Along[0] + dy * b.Along[1] + dz * b.Along[2]) - b.HalfAlong, 0);
        double c = Math.Max(Math.Abs(dx * ac[0] + dy * ac[1] + dz * ac[2]) - b.HalfAcross, 0);
        double u = Math.Max(Math.Abs(dx * b.Up[0] + dy * b.Up[1] + dz * b.Up[2]) - b.HalfUp, 0);
        return Math.Sqrt(a * a + c * c + u * u);
    }

    // ------------------------------------------------------------------- 3. the envelope's rows

    private static bool EnvelopeRows()
    {
        Console.WriteLine();
        Console.WriteLine("  3. the envelope's rows near the floor and on a climb");
        Dynamics6Dof.Params dyn = Params();
        // A short burn from 30 m above the end, sinking 6 m/s, upright: seeded with a node 0.9 m under the plan's end and one climbing at 5 m/s.
        double[] x0 = [0.5, -0.3, Zf + 30.0, 0.2, 0.1, -6.0, 1, 0, 0, 0, 0, 0, 0, 88_000.0];
        double[] xf = Target(x0);
        const int n = 10;
        CatchCorridorValues v = CatchCorridorBuilder.Build(Spec(), Hull, Zf, 120.0, 0.0, 0.0);
        Scvx6DofConfig cfg = Config(x0, xf, n, 0, 6.0, CatchCorridorLayout.Of(v));
        using var s = new Scvx6DofSolver(cfg, dyn) { SubproblemEps = 1e-4, MaxSubproblemIterations = 20000 };
        ColdSeed6Dof.Build(x0, xf, 6.0, n, cfg, dyn, out double[] xs, out double[] us);
        xs[(n - 2) * NX + 2] = Zf - 0.9;
        xs[3 * NX + 5] = +5.0;
        s.Initialize(x0, xf, xs, us, 6.0);
        s.SetCatchValues(v);
        double before = s.CatchCostAt(xs);
        ScvxIteration it = s.Iterate();
        double zero = s.CatchZeroStepCost(xs);
        // At the floor itself the sink allowed is v_e; at the plan's end, sqrt(v_e^2 + 2 a_e).
        double atFloor = v.Envelope!.SinkLimit(0.0), atEnd = v.Envelope.SinkLimit(1.0);
        bool ok = it.Solved && Math.Abs(zero - before) <= 1e-6 * Math.Max(1, before) && Math.Abs(atFloor - 1.0) < 1e-12 && Math.Abs(atEnd - Math.Sqrt(11.0)) < 1e-12;
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"     solved {it.Solved} ({s.LastFailureReason}); the rows' zero-step cost {zero:G6} against the merit's {before:G6}; sink allowed {atFloor:F2} m/s at the floor, {atEnd:F2} at the end: {(ok ? "PASS" : "FAIL")}"));
        return ok;
    }

    // ------------------------------------------------------------------- 4b. the approach band (2026-12-12)

    /// <summary>
    /// The approach band (ApproachBand) on a hand-over 400 m out on the open side and 150 m across its line, at 2 km: solved with the band off and on, the funnel as
    /// it is in both. Held to: the band's plan converges with its merit consistent (the rows' zero-step cost against the merit's price of the reference), and keeps
    /// closer to the line below 300 m than the plan without it.
    /// </summary>
    private static bool ApproachBandCheck(Dynamics6Dof.Params dyn, double[] c)
    {
        Console.WriteLine("  4b. the approach band: 2 km hand-over 400 m out on the open side, 150 m across the line, moving 30 m/s across it toward the line, 20 m/s in");
        double[] x0 = (double[])c.Clone();
        x0[0] = 400.0 * Open[0] + 150.0 * Across[0];
        x0[1] = 400.0 * Open[1] + 150.0 * Across[1];
        // Moving across the line toward and past it, as the 17:22 booster was (38 m/s south, 80 m north of the line at 2.8 km): Arg --band-vx.
        double vAcross = Arg("--band-vx", -30.0), vAlong = Arg("--band-vin", -20.0);
        x0[3] = vAcross * Across[0] + vAlong * Open[0];
        x0[4] = vAcross * Across[1] + vAlong * Open[1];
        CatchCorridorSpec offSpec = Spec() with { FunnelOpenX = Open[0], FunnelOpenY = Open[1], ApproachBand = false };
        CatchCorridorSpec onSpec = offSpec with { ApproachBand = true };
        CatchCorridorValues probe = CatchCorridorBuilder.Build(onSpec, Hull, Zf, 120.0, 0.0, 0.0);
        bool built = probe.Band is { On: true } bd && Math.Abs(bd.Nx * Open[0] + bd.Ny * Open[1]) < 1e-12 && Math.Abs(bd.Half(100.0) - 10.7) < 1e-9
                     && CatchCorridorLayout.Of(probe).Band && CatchCorridorLayout.Of(CatchCorridorBuilder.Build(offSpec, Hull, Zf, 120.0, 0.0, 0.0)).Band
                     && !CatchCorridorLayout.Of(CatchCorridorBuilder.Build(Spec(), Hull, Zf, 120.0, 0.0, 0.0)).Band;
        Console.WriteLine($"     the band built along the open side, in the layout on and off, absent without an open side: {(built ? "PASS" : "FAIL")}");
        Result off = Solve(dyn, x0, 34.8, 11.6, 25, 10, offSpec, 0.0);
        Result on = Solve(dyn, x0, 34.8, 11.6, 25, 10, onSpec, 0.0);
        Print("band off", off);
        Print("band on", on);
        (double offWorst, double offMean) = AcrossBelow(off.X, 25, 300.0);
        (double onWorst, double onMean) = AcrossBelow(on.X, 25, 300.0);
        (double offAll, _) = AcrossBelow(off.X, 25, double.PositiveInfinity);
        (double onAll, _) = AcrossBelow(on.X, 25, double.PositiveInfinity);
        bool closer = on.Converged && on.MeritOk && onMean < offMean;
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"     across the line under 300 m: worst {offWorst:F1} -> {onWorst:F1} m, mean {offMean:F1} -> {onMean:F1} m; whole plan worst {offAll:F1} -> {onAll:F1} m; propellant {on.X[13] - on.FinalMass - (off.X[13] - off.FinalMass):+0;-0} kg; merit {(on.MeritOk ? "consistent" : on.MeritNote)}: {(closer ? "PASS" : "FAIL")}"));
        return built && closer;
    }

    /// <summary>The worst and mean distance across the open side's line, m, of the plan's nodes from 1 whose CoM is under <paramref name="belowM"/> above the plan's end.</summary>
    private static (double Worst, double Mean) AcrossBelow(double[] x, int n, double belowM)
    {
        double worst = 0.0, sum = 0.0;
        int count = 0;
        for (int k = 1; k < n; k++)
        {
            if (x[k * NX + 2] - Zf > belowM)
                continue;
            double d = Math.Abs(x[k * NX] * Across[0] + x[k * NX + 1] * Across[1]);
            worst = Math.Max(worst, d);
            sum += d;
            count++;
        }
        return (worst, count > 0 ? sum / count : 0.0);
    }

    // ------------------------------------------------------------------- 5. a structural excess

    private static bool Structural(Dynamics6Dof.Params dyn, double[] b)
    {
        Console.WriteLine("  5. a corridor that cannot be met: 2 t of propellant left for a landing that needs more, standby tightened");
        Result r = Solve(dyn, b, 6.7, 9.1, 25, 10, Spec(), 1.0, maxIterations: 30, massFloorKg: b[13] - 2000.0);
        Print("2 t left", r);
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"     first plan's margin used {r.Excess.Worst:F2} ({r.Excess.Family} at node {r.Excess.Node}; funnel {r.Excess.FunnelM:F2} m, boxes {r.Excess.KeepOutM:F2} m, tilt {r.Excess.UprightDeg:F2} deg, sink {r.Excess.EnvelopeMs:F2} m/s); merit {(r.MeritOk ? "consistent" : r.MeritNote)}"));
        // Its excess is there from the first plan: the hand-over's growth rule (CatchAimRules.CatchMarginTracker, UiLogic --catch checks) does not fire on it. And the
        // margin the rule reads is the geometry's alone (CatchApproachRules.MarginReading): a plan short of propellant hands nothing over by itself.
        double reading = AdvancedFlightComputer.Features.LandingSites.CatchApproachRules.MarginReading(r.Excess);
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"     the margin the hand-over reads (the geometry alone): {reading:F2} ({(r.Excess.GeometryFamily.Length > 0 ? r.Excess.GeometryFamily : "-")}), {r.Excess.MassKg:F0} kg short"));
        bool ok = r.MeritOk && r.Excess.Family == "PROPELLANT" && r.Excess.Worst >= 1.0 && r.Excess.MassKg > 1.0 && reading < 1.0;
        Console.WriteLine(ok ? "     PASS" : "     FAIL");
        return ok;
    }

    // ------------------------------------------------------------------- timing

    private static void Timing(Dynamics6Dof.Params dyn, double[] b)
    {
        Console.WriteLine("  timing: warm re-solves at 25 nodes, 0.1 s apart on the plan, corridor off and on");
        foreach (bool on in new[] { false, true })
        {
            Result r = Solve(dyn, b, 6.7, 9.1, 25, 10, on ? Spec() : null, 0.0, keep: true);
            Scvx6DofSolver s = r.Solver!;
            var times = new List<double>();
            double[] x = (double[])s.ReferenceX.Clone();
            double[] u = (double[])s.ReferenceU.Clone();
            double coast = s.CoastSigma, burn = s.Sigma;
            for (int i = 1; i <= 10; i++)
            {
                // The craft 0.1 s on along the plan's first coast interval.
                double dt = coast / 10.0;
                double frac = 0.1 * i / dt;
                Span<double> p = stackalloc double[3];
                Span<double> v = stackalloc double[3];
                PlanStateInterpolation.SamplePositionVelocity(x, 0, 1, Math.Min(frac, 1.0), dt, p, v);
                double[] x0 = (double[])x[..NX].Clone();
                p.CopyTo(x0.AsSpan(0, 3));
                v.CopyTo(x0.AsSpan(3, 3));
                var clock = System.Diagnostics.Stopwatch.StartNew();
                ColdReferenceShift.Apply(x, 25, burn, x0, 10, Math.Max(coast - 0.1 * i, 0.1));
                s.Reseed(x0, x, u, burn, trustRegion: 0.05, coastSigma: Math.Max(coast - 0.1 * i, 0.1));
                s.Solve(3);
                times.Add(clock.Elapsed.TotalMilliseconds);
                x = (double[])s.ReferenceX.Clone();
                u = (double[])s.ReferenceU.Clone();
                coast = s.CoastSigma;
                burn = s.Sigma;
            }
            times.Sort();
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture, $"     corridor {(on ? "on " : "off")}: p50 {times[times.Count / 2]:F0} ms, max {times[^1]:F0} ms per 3-iteration re-solve"));
            s.Dispose();
        }
    }
}
