using System.Globalization;
using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Guidance.Numerics;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// --catch-approach: AN EXPERIMENT, not a check (it always returns 0). The catch approach's corridor variants flown closed loop from the 2026-11-29 13:20-13:36
/// catches' hand-overs and mid-flight states, to choose how to loosen the approach (the user's 2026-11-29 direction: the ship flips above the arms, holds, and creeps
/// in; it should descend smoothly into place with the arms swinging in from the sides).
/// <para>
/// The problem is built as touchdown guidance builds a catch (Ksa6DofSetup: the descent floor 0.5 m/s, the glide funnel 20/30/60 deg, the last 3 s smoothing at
/// the default 0.3, the end weights, the catch twist price, NO LATER IGNITION 0.2 s, 40 deg/s), on --catch's Starship model with the 13:xx flights' roll RCS and
/// the flights' engine (2.447 MN, the plans' floor 0.3965, Isp 350 s + 44.6 kg/s) and a learnt bias up (--bias-up, 0.3 m/s^2: the floor then holds about the weight
/// at the end, twrMin about 1, as the flights had). The corridor is KSAStarship's own catch file (--file-now: today's, arms at 8.6 m; --file-head: HEAD's, arms
/// at 10.5 m) placed as the fixture places it, the funnel rebuilt per variant (radius, the capture-box shrink at the arms on or off), the 12 m arms HEAD's moved
/// out 1.5 m across the catch, the soft tilt price the corridor's upright window (an L1 price per node on the tilt over the window's angle, below N m above the
/// plan's end, widening above it) at its own weight, and the final braking cap (TerminalAccelMax over the last window).
/// </para>
/// <para>
/// The flight: a cold solve from the start state, then every --dt s (0.2) a warm re-solve (5 iterations from the warm trust region, a wide 15-iteration retry once)
/// from the state flown, published through the flight's gate. The craft flies its published plan exactly plus an unmodelled lateral acceleration --dist (0.1
/// m/s^2, site -y, across the arms), so each re-solve starts from a state its plan did not predict, as the flights' did. At the ignition the problem is rebuilt
/// without a coast, seeded from the plan flown. Metrics are on the states flown.
/// </para>
/// Knobs: --variants a,b (keys), --starts a,b (keys), --dist a, --dt s, --bias-up a, --verbose.
/// </summary>
internal static partial class CatchCorridorCheck
{
    private const double ApproachZf = -FittingAboveCom;   // the plan's end: the pins at the catch point (CatchAimRules.ApproachClearanceM 0)
    private const double ApproachDryKg = 86_000.0;
    // --floor f: the plans' throttle floor (the plans' 0.3965 by default; the probe's plans flew the engines' 0.3653).
    private static double ApproachFloor = FlownFloorBuilt;
    // --rcs-roll Nm, --twist-weight w: the roll RCS (the 13:xx flights' 150 kN m) and the catch twist price (CatchAimRules.TwistPricePerDeg2S; the 13:xx flights flew none).
    private static double ApproachRollNm = TwistRcsRollNm, ApproachTwistW = CatchAimRules.TwistPricePerDeg2S;

    /// <param name="Prod">The corridor exactly as this build's CatchApproach builds it from the file (the declared funnel, AFC's late tilt price, no final braking): the other fields but the key and the arms are not read.</param>
    private sealed record ApproachVariant(string Key, string Arms, double FunnelR0, bool Shrink, double TiltN, double TiltW, double TiltDeg, double DecelMs2, double WindowS,
                                          double PhaseS = 3.0, double PhaseTiltW = 30.0, double FunnelSlope = 0.02, bool Prod = false);

    private sealed record ApproachStart(string Key, string Name, double[] X0, double Coast, double Burn);

    private sealed class ApproachFlight
    {
        public string Variant = "", Start = "";
        public bool ColdOk;
        public int ColdIterations, Solves, Refused;
        public double ColdMs;
        public List<double> SolveMs = [];
        public List<(double T, double[] X, bool Lit)> Samples = [];
        public double IgnitionT = double.NaN;
        public string Note = "";
        /// <summary>
        /// Every accepted plan's WHOLE-PLAN defect (WeightedDefect over all its intervals, no far slack), as a multiple of the flight gate's tolerance: the flight
        /// below is the plan's own states (TrueAt), so a phantom force in a plan would be flown as real motion and never show as a slide; this is what shows it.
        /// </summary>
        public List<double> WholeDefect = [];
        /// <summary>PROTOTYPE: each accepted plan before the ignition: the time it was published, the ignition it promised and its end, absolute flight seconds, and its burn.</summary>
        public List<(double T, double Ign, double End, double Burn)> Promised = [];
        public double BurnAtIgnition = double.NaN, IgnitionH = double.NaN;
    }

    /// <summary>The whole-plan defect of the solver's plan with the dynamics' own states (ApproachFlight.WholeDefect).</summary>
    private static double WholePlanDefect(Scvx6DofSolver s, double[] states, double mass0) =>
        s.WeightedDefect(states, GateTolerance(mass0), s.ReferenceX.Length / NX - 2, 1.0, out _, out _, out _);

    private static ApproachVariant[] ApproachVariants() =>
    [
        // Today: arms at 8.6 m, funnel 2 m shrunk at the arms by the capture box, no tilt price, braking cap g + 5 over 4 s.
        new("base",      "8.6",  2.0, true,  0,  0,     0, 5, 4),
        // (1) the arms alone.
        new("arms105",   "10.5", 2.0, true,  0,  0,     0, 5, 4),
        new("arms12",    "12",   2.0, true,  0,  0,     0, 5, 4),
        // (2) the funnel.
        new("f2open",    "8.6",  2.0, false, 0,  0,     0, 5, 4),
        new("f3open",    "10.5", 3.0, false, 0,  0,     0, 5, 4),
        new("f4open",    "12",   4.0, false, 0,  0,     0, 5, 4),
        new("f3shrunk",  "10.5", 3.0, true,  0,  0,     0, 5, 4),
        // (3) the soft tilt price: below N m, over 1 deg, per unit half-angle sine per node.
        new("t20",       "8.6",  2.0, true,  20, 1e4,   1, 5, 4),
        new("t30",       "8.6",  2.0, true,  30, 1e4,   1, 5, 4),
        new("t50",       "8.6",  2.0, true,  50, 1e4,   1, 5, 4),
        new("t30w3k",    "8.6",  2.0, true,  30, 3e3,   1, 5, 4),
        new("t30w30k",   "8.6",  2.0, true,  30, 3e4,   1, 5, 4),
        // the time-based alternative: the last-seconds tilt price over 6 s at twice the weight.
        new("phase6",    "8.6",  2.0, true,  0,  0,     0, 5, 4, 6.0, 60.0),
        // (4) the braking cap.
        new("d8w3",      "8.6",  2.0, true,  0,  0,     0, 8, 3),
        new("d10w2",     "8.6",  2.0, true,  0,  0,     0, 10, 2),
        new("doff",      "8.6",  2.0, true,  0,  0,     0, 0, 0),
        // Combinations.
        new("c1",        "10.5", 3.0, false, 30, 1e4,   1, 8, 3),
        new("c2",        "10.5", 3.0, false, 30, 1e4,   1, 0, 0),
        new("c3",        "10.5", 3.0, false, 50, 1e4,   1, 8, 3),
        new("c4",        "12",   4.0, false, 30, 1e4,   1, 8, 3),
        new("c5",        "10.5", 3.0, false, 30, 3e3,   1, 8, 3),
        new("c6",        "10.5", 3.0, false, 0,  0,     0, 8, 3),
        new("c7",        "10.5", 3.0, false, 30, 3e4,   1, 8, 3),
        new("c8",        "10.5", 3.0, false, 30, 1e4,   2, 8, 3),
        new("c9",        "10.5", 3.0, false, 50, 1e4,   1, 0, 0),
        new("c10",       "10.5", 3.0, false, 30, 1e4,   1, 10, 2),
        new("c11",       "10.5", 3.0, false, 50, 3e3,   1, 0, 0),
        new("c12",       "10.5", 2.5, false, 30, 1e4,   1, 0, 0),
        new("c13",       "12",   3.0, false, 30, 1e4,   1, 0, 0),
    ];

    private static ApproachStart[] ApproachStarts()
    {
        // The site frame, the catch point the origin; the mid-flight states' heights moved so their pins stand as high above this plan's end as above the flight's.
        static double[] Lift(double[] x, double zEndFlight) { var y = (double[])x.Clone(); y[2] += ApproachZf - zEndFlight; return y; }
        return
        [
            new("h1", "13:20 hand-over", [2.12397, -2.75868, 550.906, -0.352472, 0.00604761, -45.4256, 0.493945, -0.508906, 0.503245, -0.493738, -0.00140227, 0.00106713, -0.00175593, 106224], 8.2, 9.7),
            new("h2", "13:24 hand-over", [-6.74375, -5.98118, 561.161, 0.121503, -0.235914, -46.47, 0.507681, -0.48483, 0.538987, -0.465502, 0.0346655, 0.0042755, -0.02816, 105231], 7.3, 11.2),
            new("h3", "13:28 hand-over", [-5.84834, -4.74835, 559.823, 0.156598, 0.0390922, -46.1267, 0.487868, -0.511764, 0.509069, -0.490847, 0.00195685, 0.00317467, -0.010997, 105697], 8.2, 9.7),
            new("h4", "13:36 hand-over", [-6.35741, -7.0467, 559.155, 0.205055, 0.161383, -46.0737, 0.503873, -0.521865, 0.496097, -0.477134, 7.06139e-05, 0.00161901, -0.000263097, 106101], 8.2, 9.6),
            new("m4a", "13:36 pins 60 m", Lift([3.15138, -2.41958, 46.4061, -2.82014, -1.56383, -19.0042, 0.540459, -0.0135367, 0.00339372, -0.841255, -0.103248, -0.0997655, -0.160641, 103302], -13.48), 0.0, 7.5),
            new("m4b", "13:36 pins 30 m", Lift([1.66251, -2.36562, 16.0505, 0.225103, 0.354634, -9.39518, 0.548938, -0.0145424, 0.035266, -0.834992, 0.00887961, 0.0291343, 0.0542023, 102012], -13.75), 0.0, 6.0),
            // 13:36 just before and in its hold: 2.5 m across the arms, past the grown arm boxes' 2.5 m gap.
            new("m4c", "13:36 pins 10 m", Lift([0.924214, -2.46506, -3.9595, -0.291347, 0.0217941, -9.18617, 0.563919, -0.0207418, 0.0341704, -0.824862, 0.00913828, 0.000777664, 0.0258902, 101277], -13.92), 0.0, 3.7),
            new("m4d", "13:36 pins 5 m", Lift([0.620862, -2.48803, -9.08541, -0.471729, -0.0635176, -4.00331, 0.570737, -0.0213953, 0.032573, -0.820207, -0.00175587, -0.00726579, 0.0244025, 100875], -14.03), 0.0, 4.0),
            new("m2", "13:24 pins 30 m", Lift([-0.156948, -1.73215, 15.9786, -1.55885, -0.289291, -17.4712, 0.836143, -0.0469365, 0.0221864, -0.546049, -0.0492704, -0.00956682, -0.170689, 101079], -13.88), 0.0, 4.0),
            new("m3", "13:28 pins 60 m", Lift([1.88998, 0.865785, 46.5956, 1.60359, -2.05376, -36.6093, 0.567731, 0.0266187, 0.0691021, -0.819876, 0.154477, -0.0728854, -0.140155, 103591], -13.33), 0.0, 5.0),
        ];
    }

    internal static int Approach(bool verbose)
    {
        _verbose = verbose;
        string[] argv = Environment.GetCommandLineArgs();
        string? Text(string flag) { int at = Array.IndexOf(argv, flag); return at >= 0 && at + 1 < argv.Length ? argv[at + 1] : null; }
        // By default the file the 13:xx flights flew (the arms at 8.6 m: CatchLateTiltCheck's FlownCatchFileName); the tower's file now is the fixture's FileName.
        string fileNow = Text("--file-now") ?? Path.Combine(AppContext.BaseDirectory, "fixtures", FlownCatchFileName);
        string fileHead = Text("--file-head") ?? fileNow;
        double dist = Arg("--dist", 0.1), dt = Arg("--dt", 0.2), bias = Arg("--bias-up", 0.3);
        ApproachFloor = Arg("--floor", FlownFloorBuilt);
        ApproachRollNm = Arg("--rcs-roll", TwistRcsRollNm);
        ApproachTwistW = Arg("--twist-weight", CatchAimRules.TwistPricePerDeg2S);
        HashSet<string>? onlyV = Text("--variants")?.Split(',').ToHashSet();
        HashSet<string>? onlyS = Text("--starts")?.Split(',').ToHashSet();

        KsaStarshipCatchFixture.Placed now = KsaStarshipCatchFixture.Place(KsaStarshipCatchFixture.Load(fileNow));
        KsaStarshipCatchFixture.Placed head = KsaStarshipCatchFixture.Place(KsaStarshipCatchFixture.Load(fileHead));
        double[] open = now.Open, across = [-now.Open[1], now.Open[0], 0.0];
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"CATCH APPROACH EXPERIMENT: open side ({open[0]:F3}, {open[1]:F3}), {now.Spec.Boxes.Length} boxes; disturbance {dist:F2} m/s^2 site -y, re-solve every {dt:F2} s, bias up {bias:F2} m/s^2"));
        Dynamics6Dof.Params dyn = Params(ApproachRollNm);
        dyn.Isp = FlownIsp;
        dyn.MassFlowOffset = FlownMdot0;
        dyn.Gz = -G + bias;

        CatchSiteBox[] Arms12(CatchSiteBox[] boxes) => boxes.Select(b =>
        {
            if (!b.Name.Contains("arm", StringComparison.Ordinal) || b.Name.StartsWith("QD", StringComparison.Ordinal))
                return b;
            double side = Math.Sign(b.Center[0] * across[0] + b.Center[1] * across[1]);
            return b with { Center = [b.Center[0] + 1.5 * side * across[0], b.Center[1] + 1.5 * side * across[1], b.Center[2]] };
        }).ToArray();

        var rows = new List<string>();
        foreach (ApproachVariant v in ApproachVariants())
        {
            if (onlyV != null && !onlyV.Contains(v.Key))
                continue;
            CatchCorridorSpec baseSpec = v.Arms == "8.6" ? now.Spec : head.Spec;
            CatchSiteBox[] boxes = v.Arms == "12" ? Arms12(head.Spec.Boxes) : baseSpec.Boxes;
            CatchCorridorSpec spec = ApproachSpec(v, now.Spec, boxes);
            var notes = new List<string>();
            CatchCorridorValues built = CatchCorridorBuilder.Build(spec, Hull, ApproachZf, 120.0, 0.0, 0.0, notes, 0.0, uprightAtIntervalLow: true);
            double gapArm = built.Boxes.Where(b => b.Name.Contains("arm", StringComparison.Ordinal) && !b.Name.StartsWith("QD", StringComparison.Ordinal)).Select(b => b.Clearance(0, 0, 0)).DefaultIfEmpty(double.NaN).Min();
            // The arms' raw inner faces from the catch's axis, m.
            double rawFace = spec.Boxes.Where(b => b.Name == "port arm" || b.Name == "starboard arm").Select(b => Math.Abs(b.Center[0] * across[0] + b.Center[1] * across[1]) - b.HalfAcross).DefaultIfEmpty(double.NaN).Min();
            Console.WriteLine();
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"  {v.Key}: arms {v.Arms} m (raw inner face {rawFace:F2} m off the axis), funnel {v.FunnelR0:F1} m {(v.Shrink ? "shrunk" : "open")} -> {built.Funnel!.F(0):F2} m at the catch point, {built.Funnel.F(36.8):F2} m at the arms' band, {built.Funnel.F(10):F2} / {built.Funnel.F(30):F2} / {built.Funnel.F(60):F2} m at 10/30/60 m; grown arm boxes leave the CoM {gapArm:F2} m at the catch point; tilt {(v.TiltN > 0 ? $"{v.TiltDeg:F0} deg below {v.TiltN:F0} m at {v.TiltW:G3}" : "none")}; braking {(v.DecelMs2 > 0 ? $"g + {v.DecelMs2:F0} over {v.WindowS:F0} s" : "off")}; phase {v.PhaseS:F0} s at {v.PhaseTiltW:F0}"));
            if (_verbose)
                foreach (string n in notes.Distinct()) Console.WriteLine("    note: " + n);
            foreach (ApproachStart st in ApproachStarts())
            {
                if (onlyS != null && !onlyS.Contains(st.Key))
                    continue;
                ApproachFlight f = FlyApproach(dyn, v, st, built, spec, dist, dt);
                string row = ApproachRow(f, built, spec);
                Console.WriteLine("    " + row);
                rows.Add($"{v.Key,-9} {st.Key,-4} {row}");
            }
        }
        Console.WriteLine();
        Console.WriteLine("SUMMARY");
        foreach (string r in rows) Console.WriteLine(r);
        return 0;
    }

    /// <summary>
    /// The variant's corridor spec from the file's placed one (KsaStarshipCatchFixture.Place, as CatchCorridorSpecNow builds it): this build's own for a Prod variant;
    /// otherwise the variant's funnel, no upright window or envelope, and with Shrink the funnel narrowed to the capture box at the arms as the corridor builder did
    /// before 2026-11-29 (CatchCorridorBuilder.CaptureChecked's scale on its radius and slope, the top kept).
    /// </summary>
    private static CatchCorridorSpec ApproachSpec(ApproachVariant v, CatchCorridorSpec file, CatchSiteBox[] boxes)
    {
        if (v.Prod)
            return file with { Boxes = boxes };
        CatchCorridorSpec spec = file with
        {
            FunnelR0 = v.FunnelR0, FunnelS0 = v.FunnelSlope, UprightTiltDeg = double.NaN, UprightSoft = false, UprightWeight = double.NaN, ApproachDecelMs2 = 0.0, Boxes = boxes,
        };
        if (v.Shrink)
        {
            CatchCorridorBuilder.CaptureChecked(spec, Hull, out double k, out _);
            spec = spec with { FunnelR0 = spec.FunnelR0 * k, FunnelS0 = spec.FunnelS0 * k };
        }
        return spec;
    }

    /// <summary>The variant's corridor values: the built ones with the soft tilt window in place of none; for a Prod variant the built ones as they are, with the mass floor.</summary>
    private static CatchCorridorValues ApproachValues(CatchCorridorValues built, ApproachVariant v, double massFloor)
    {
        if (v.Prod)
            return new CatchCorridorValues
            {
                Funnel = built.Funnel, FunnelLoose = built.FunnelLoose, EtaOffsetM = built.EtaOffsetM, Upright = built.Upright, UprightLoose = built.UprightLoose,
                Envelope = built.Envelope, EnvelopeLoose = built.EnvelopeLoose, Boxes = built.Boxes, KeepOutDeltaM = built.KeepOutDeltaM, MassFloorKg = massFloor,
                Tighten = built.Tighten, UprightAtIntervalLow = built.UprightAtIntervalLow, UprightSoft = built.UprightSoft, UprightWeight = built.UprightWeight,
            };
        UprightWindow? up = null;
        if (v.TiltN > 0.0)
        {
            double rhoC = Math.Sin(0.5 * v.TiltDeg * Math.PI / 180.0), rhoCraft = Math.Sin(0.5 * 120.0 * Math.PI / 180.0);
            up = new UprightWindow(rhoC, (rhoCraft - rhoC) / 20.0, v.TiltN);
        }
        return new CatchCorridorValues
        {
            Funnel = built.Funnel, FunnelLoose = built.FunnelLoose, EtaOffsetM = built.EtaOffsetM, Upright = up, UprightLoose = up, Envelope = null, EnvelopeLoose = null,
            Boxes = built.Boxes, KeepOutDeltaM = 0.0, MassFloorKg = massFloor, Tighten = 0.0, UprightAtIntervalLow = true,
        };
    }

    private static Scvx6DofConfig ApproachConfig(double[] x0, double[] xf, int n, int c, double burn, CatchCorridorLayout layout, ApproachVariant v, double windowBurn)
    {
        double length = Math.Max(Math.Sqrt((x0[0] - xf[0]) * (x0[0] - xf[0]) + (x0[1] - xf[1]) * (x0[1] - xf[1]) + (x0[2] - xf[2]) * (x0[2] - xf[2])), 1.0);
        double speed = Math.Sqrt(x0[3] * x0[3] + x0[4] * x0[4] + x0[5] * x0[5]);
        double velocity = Math.Max(Math.Max(speed, Math.Sqrt(length * G)), 1.0);
        double omega = Math.Max(120.0 * Math.PI / 180.0 / Math.Max(burn * 0.5, 1.0), 1e-3);
        int window = v.DecelMs2 > 0.0 ? CatchAimRules.FinalWindowNodes(n, c, windowBurn, v.WindowS) : 0;
        double tilt = 2.0 * Math.Acos(Math.Clamp(Math.Sqrt(x0[6] * x0[6] + x0[9] * x0[9]), 0, 1)) * 180 / Math.PI;
        double alpha = 1.0 / (FlownIsp * 9.80665);
        return FlightPrices.Apply(new Scvx6DofConfig
        {
            Nodes = n,
            CoastIntervals = c,
            CoastSigmaMax = 60.0,
            Tmax = FlownTmax,
            ThrottleFloor = ApproachFloor,
            GimbalMaxDeg = GimbalDeg,
            GimbalArm = Arm,
            TauRollMax = 1011.0,
            RollTorqueFollowsThrust = true,
            RcsMaxPosNm = [RcsPitchNm, RcsPitchNm, ApproachRollNm],
            RcsMaxNegNm = [RcsPitchNm, RcsPitchNm, ApproachRollNm],
            RcsWeight = 0.1,
            RateMaxRadS = 40.0 * Math.PI / 180.0,
            RateLimitIncludesRoll = c == 0,
            TiltMaxDeg = Math.Min(Math.Max(120.0, tilt + 5.0), 175.0),
            GroundFloor = Scvx6DofConfig.GroundFloorFor(xf[2]),
            TerminalAccelMax = window > 0 ? Math.Max(G + v.DecelMs2, 1.05 * ApproachFloor * FlownTmax / x0[13]) : 0.0,
            TerminalAccelNodes = window,
            CatchLayout = layout,
            WW = 0.002 / (n * 3.0 * omega * omega),
            // As Ksa6DofSetup sizes it: a metre per second of burn's fuel price (FuelWeight alpha).
            CoastRateWeight = c > 1 ? 1.0 * FlightPrices.FuelWeight(FlownIsp) * alpha / ((c - 1) * 0.05 * 0.05) : 0.0,
            WDu = 0.05,
            GlideSlopeDeg = 10.0,
            GlideFunnelHeightsM = [51.0, 300.0, 1000.0],
            GlideFunnelHalfAngleDeg = [20.0, 30.0, 60.0],
            DescentFloorMs = 0.5,
            TerminalMissWeight = 1.0e5,
            TerminalSpeedWeight = 2.0e5,
            TerminalHeightMissFactor = 20.0,
            TerminalAttitudeWeight = 2.0e3,
            TerminalRateWeight = 2.0e3,
            TerminalSideSpeedFactor = 0.25,
            TerminalPhaseS = v.PhaseS,
            TerminalPhaseTiltWeight = v.PhaseTiltW,
            TerminalPhaseRateWeight = 7.5,
            CoastGrowthCapS = 0.2,
            CatchTwistWeight = ApproachTwistW,
            TerminalMissScaleM = 250.0,
            TerminalSpeedScaleMs = 100.0,
            SigmaMin = burn * 0.15,
            SigmaMax = burn * 4.0,
            SigmaScale = burn,
            XScale = [length, length, length, velocity, velocity, velocity, 1, 1, 1, 1, 1, 1, 1, x0[13]],
        }, FlownIsp);
    }

    private static double[] TightVc(double mass) => [5, 5, 5, 5, 5, 5, 0.005, 0.005, 0.005, 0.005, 0.01, 0.01, 0.01, Scvx6DofConfig.CatchMassVirtualControlShare * mass];

    /// <summary>A plan's state and control at time t from its start, any coast layout (Hermite in position, slerp in attitude, linear in the rest).</summary>
    private static void PlanAt(double[] xo, double[] uo, int n, int c, double coast, double burn, double t, Span<double> x, Span<double> u)
    {
        int nu = uo.Length / n;
        double end = NodeTime(n - 1, n, c, coast, burn);
        t = Math.Clamp(t, 0.0, end);
        int j = 0;
        while (j < n - 2 && NodeTime(j + 1, n, c, coast, burn) <= t) j++;
        double t0 = NodeTime(j, n, c, coast, burn), dtk = NodeTime(j + 1, n, c, coast, burn) - t0;
        double f = dtk > 1e-9 ? Math.Clamp((t - t0) / dtk, 0.0, 1.0) : 0.0;
        Span<double> p = stackalloc double[3];
        Span<double> v = stackalloc double[3];
        Span<double> q = stackalloc double[4];
        PlanStateInterpolation.SamplePositionVelocity(xo, j, j + 1, f, dtk, p, v);
        ColdSeed6Dof.Slerp(xo.AsSpan(j * NX + 6, 4), xo.AsSpan((j + 1) * NX + 6, 4), f, q);
        p.CopyTo(x[..3]);
        v.CopyTo(x.Slice(3, 3));
        q.CopyTo(x.Slice(6, 4));
        for (int i = 10; i < NX; i++) x[i] = xo[j * NX + i] + f * (xo[(j + 1) * NX + i] - xo[j * NX + i]);
        for (int i = 0; i < nu; i++) u[i] = uo[j * nu + i] + f * (uo[(j + 1) * nu + i] - uo[j * nu + i]);
    }

    private sealed record ApproachPlan(double T, double[] X, double[] U, double Sigma, double Coast, int C)
    {
        public double End => T + Coast + Sigma;
    }

    private static ApproachFlight FlyApproach(Dynamics6Dof.Params dyn, ApproachVariant v, ApproachStart st, CatchCorridorValues built, CatchCorridorSpec spec, double dist, double dt)
    {
        const int n = 25;
        var f = new ApproachFlight { Variant = v.Key, Start = st.Key };
        double[] x0 = st.X0;
        double massFloor = ApproachDryKg + 0.01 * (x0[13] - ApproachDryKg);
        CatchCorridorValues values = ApproachValues(built, v, massFloor);
        CatchCorridorLayout layout = v.Prod ? CatchCorridorLayout.Of(values) : CatchCorridorLayout.Of(values) with { UprightWeight = v.TiltN > 0.0 ? v.TiltW : 5.0e4 };
        // --end-yaw-now (a diagnostic): the end heading the present one, so the plan has no roll to make.
        double[] xf = Environment.GetCommandLineArgs().Contains("--end-yaw-now") ? Target(x0) : TwistTarget(x0);
        xf[2] = ApproachZf;
        xf[5] = -0.3;
        int c = st.Coast > 0.0 ? 10 : 0;

        Scvx6DofSolver Build(double[] xs0, int cc, double burn, double coast, double windowBurn, double[]? xSeed, double[]? uSeed, out Scvx6DofConfig cfg)
        {
            cfg = ApproachConfig(xs0, xf, n, cc, burn, layout, v, windowBurn);
            var s = new Scvx6DofSolver(cfg, dyn) { SubproblemEps = Scvx6DofSolver.RealTimeEpsFor(dyn, n), MaxSubproblemIterations = 20000, EscalatedSubproblemIterations = 40000 };
            double[] xs, us;
            if (xSeed != null && uSeed != null) { xs = xSeed; us = uSeed; }
            else if (cc > 0) ColdSeed6Dof.BuildWithCoast(xs0, xf, coast, burn, n, cc, cfg, dyn, out xs, out us);
            else ColdSeed6Dof.Build(xs0, xf, burn, n, cfg, dyn, out xs, out us);
            s.Initialize(xs0, xf, xs, us, burn, coastSigmaSeed: coast);
            s.SetCatchValues(values);
            return s;
        }

        // The cold solve: the loose price for 8 iterations, then the flight's tight one, to SCvx's step tolerance or a gated iterate.
        var clock = System.Diagnostics.Stopwatch.StartNew();
        Scvx6DofSolver s = Build(x0, c, st.Burn, st.Coast, st.Burn, null, null, out Scvx6DofConfig cfg0);
        double gate = double.PositiveInfinity;
        for (int i = 0; i < 80; i++)
        {
            if (i == 8)
                s.SetVirtualControlScale(TightVc(x0[13]));
            ScvxIteration it = s.Iterate();
            f.ColdIterations++;
            if (it.Accepted && i >= 8)
                gate = FlightGate(s, x0[13], out _, out _);
            if (it.Accepted && i >= 8 && it.Step < s.StepTolerance && (it.DefectNorm < s.DefectTolerance || gate <= 1.0))
                break;
            if (!it.Solved && s.TrustRegion <= s.TrustRegionMin * 1.001)
                break;
        }
        f.ColdMs = clock.Elapsed.TotalMilliseconds;
        gate = FlightGate(s, x0[13], out double[]? st0, out string where0);
        f.ColdOk = gate <= 1.0;
        if (!f.ColdOk)
            f.Note += string.Create(CultureInfo.InvariantCulture, $"cold gate {gate:F2}x ({where0}); ");
        if (st0 != null)
            f.WholeDefect.Add(WholePlanDefect(s, st0, x0[13]));
        var plan = new ApproachPlan(0.0, st0 ?? (double[])s.ReferenceX.Clone(), (double[])s.ReferenceU.Clone(), s.Sigma, s.CoastSigma, c);
        Scvx6DofConfig cfgCur = cfg0;
        if (c > 0) f.Promised.Add((0.0, plan.Coast, plan.End, plan.Sigma));
        int nu = plan.U.Length / n;
        double now = 0.0;
        double tPub = 0.0;
        double[] dp = new double[3], dv = new double[3];
        var xt = new double[NX];
        var ut = new double[nu];
        var acc = new[] { 0.0, -dist, 0.0 };
        double[] TrueAt(double t)
        {
            double tau = t - plan.T;
            PlanAt(plan.X, plan.U, n, plan.C, plan.Coast, plan.Sigma, tau, xt, ut);
            var x = (double[])xt.Clone();
            for (int i = 0; i < 3; i++)
            {
                x[i] += dp[i] + dv[i] * tau + 0.5 * acc[i] * tau * tau;
                x[3 + i] += dv[i] + acc[i] * tau;
            }
            return x;
        }
        bool lit = plan.C == 0 || plan.Coast <= 1e-6;
        if (lit) f.IgnitionT = 0.0;
        f.Samples.Add((0.0, (double[])x0.Clone(), lit));
        try
        {
            for (int step = 0; step < 400; step++)
            {
                double next = now + dt;
                // Record the flight every 0.05 s to the next re-solve.
                for (double t = now + 0.05; t <= next + 1e-9; t += 0.05)
                {
                    double[] xs = TrueAt(t);
                    bool litNow = plan.C == 0 || t - plan.T >= plan.Coast;
                    if (litNow && !double.IsFinite(f.IgnitionT)) f.IgnitionT = plan.T + plan.Coast;
                    f.Samples.Add((t, xs, litNow));
                }
                now = next;
                double[] x = TrueAt(now);
                double left = plan.End - now;
                double h = x[2] - ApproachZf;
                if (left <= 0.3 || h <= 0.2)
                {
                    // To the plan's end without re-solving: what is left is flown as planned.
                    for (double t = now + 0.05; t <= plan.End + 1e-9 && (TrueAt(t)[2] - ApproachZf) > -0.5; t += 0.05)
                        f.Samples.Add((t, TrueAt(t), true));
                    break;
                }
                double elapsed = now - plan.T;
                double coastNew = plan.C > 0 ? Math.Max(plan.Coast - elapsed, 0.0) : 0.0;
                double burnNew = plan.Sigma - Math.Max(elapsed - plan.Coast, 0.0);
                if (burnNew < 0.5)
                    continue;
                var xsS = new double[n * NX];
                var usS = new double[n * nu];
                int cNew = plan.C;
                bool rebuild = plan.C > 0 && coastNew < 0.3;
                if (rebuild)
                {
                    // The ignition: the problem rebuilt with no coast, sized on the burn left and seeded from the plan flown.
                    cNew = 0;
                    for (int k = 0; k < n; k++)
                        PlanAt(plan.X, plan.U, n, plan.C, plan.Coast, plan.Sigma, elapsed + coastNew + burnNew * k / (n - 1), xsS.AsSpan(k * NX, NX), usS.AsSpan(k * nu, nu));
                    ColdReferenceShift.Apply(xsS, n, burnNew, x, 0, 0.0, keepEnd: true);
                    s.Dispose();
                    s = Build(x, 0, burnNew, 0.0, burnNew, xsS, usS, out cfgCur);
                    f.BurnAtIgnition = burnNew;
                    f.IgnitionH = x[2] - ApproachZf;
                    s.Reseed(x, xsS, usS, burnNew, trustRegion: s.TrustRegionMax, coastSigma: 0.0);
                    coastNew = 0.0;
                }
                else
                {
                    for (int k = 0; k < n; k++)
                        PlanAt(plan.X, plan.U, n, plan.C, plan.Coast, plan.Sigma, elapsed + NodeTime(k, n, plan.C, coastNew, burnNew), xsS.AsSpan(k * NX, NX), usS.AsSpan(k * nu, nu));
                    ColdReferenceShift.Apply(xsS, n, burnNew, x, plan.C, coastNew, keepEnd: true);
                    // No plan-change price: touchdown has the craft (Ksa6DofGuidance.AnchorIgnition prices the standby only).
                    cfgCur.IgnitionAnchorS = double.NaN;
                }
                bool ok = false;
                var sc = System.Diagnostics.Stopwatch.StartNew();
                for (int attempt = 0; attempt < 2 && !ok; attempt++)
                {
                    if (!rebuild || attempt > 0)
                        s.Reseed(x, xsS, usS, burnNew, trustRegion: attempt == 0 ? 0.05 : s.TrustRegionMax, coastSigma: coastNew);
                    s.SetVirtualControlScale(TightVc(x0[13]));
                    s.Solve(attempt == 0 && !rebuild ? 5 : 15);
                    ok = FlightGate(s, x0[13], out double[]? stF, out _) <= 1.0;
                    if (ok)
                    {
                        // The craft as it was at the re-solve's start: the disturbance from here on is new.
                        plan = new ApproachPlan(now, stF!, (double[])s.ReferenceU.Clone(), s.Sigma, s.CoastSigma, cNew);
                        f.WholeDefect.Add(WholePlanDefect(s, stF!, x0[13]));
                        if (cNew > 0) f.Promised.Add((now, now + s.CoastSigma, now + s.CoastSigma + s.Sigma, s.Sigma));
                        Array.Clear(dp); Array.Clear(dv);
                    }
                }
                f.SolveMs.Add(sc.Elapsed.TotalMilliseconds);
                f.Solves++;
                if (!ok)
                {
                    f.Refused++;
                    // Keep flying the old plan: the disturbance keeps adding up against it.
                    if (rebuild)
                        f.Note += "rebuild refused; ";
                }
                _ = tPub;
            }
        }
        finally
        {
            s.Dispose();
        }
        return f;
    }

    private static double TiltOf(double[] x) => 2.0 * Math.Asin(Math.Clamp(Math.Sqrt(x[7] * x[7] + x[8] * x[8]) / Math.Sqrt(x[6] * x[6] + x[7] * x[7] + x[8] * x[8] + x[9] * x[9]), 0, 1)) * 180 / Math.PI;

    private static (double Px, double Py) PinsXY(double[] x)
    {
        double qw = x[6], qx = x[7], qy = x[8], qz = x[9];
        double bx = 2 * (qx * qz + qw * qy), by = 2 * (qy * qz - qw * qx);
        return (x[0] + FittingAboveCom * bx, x[1] + FittingAboveCom * by);
    }

    /// <summary>A flight's numbers: the flip's height (lit, under 10 deg), the pins off the axis, tilt and sink at pins heights, the hold and creep, propellant, the end.</summary>
    private sealed record ApproachMetrics(bool ColdOk, int Solves, int Refused, double FlipH, double R30, double R10, double R5, double R1, double Tilt10, double Tilt1,
                                          double Sink10, double Sink5, double CreepS, double T30To1, double PropKg, double MeanMs, double MaxMs, double HullM, double EndR,
                                          double EndTilt, double EndH, double EndVz);

    private static ApproachMetrics ApproachMetricsOf(ApproachFlight f, CatchCorridorValues built, CatchCorridorSpec spec)
    {
        string row = ApproachRow(f, built, spec, out ApproachMetrics m);
        _ = row;
        return m;
    }

    private static string ApproachRow(ApproachFlight f, CatchCorridorValues built, CatchCorridorSpec spec) => ApproachRow(f, built, spec, out _);

    private static string ApproachRow(ApproachFlight f, CatchCorridorValues built, CatchCorridorSpec spec, out ApproachMetrics metrics)
    {
        var s = f.Samples;
        double H(double[] x) => x[2] - ApproachZf;
        // Crossing values at pins heights (first crossing downward), linear between samples.
        double[] At(double h, Func<double[], double> what)
        {
            for (int i = 1; i < s.Count; i++)
            {
                double a = H(s[i - 1].X), b = H(s[i].X);
                if (a > h && b <= h)
                {
                    double w = (a - h) / Math.Max(a - b, 1e-9);
                    return [what(s[i - 1].X) * (1 - w) + what(s[i].X) * w, s[i - 1].T * (1 - w) + s[i].T * w];
                }
            }
            return [double.NaN, double.NaN];
        }
        double PinsR(double[] x) { (double px, double py) = PinsXY(x); return Math.Sqrt(px * px + py * py); }
        double ComR(double[] x) => Math.Sqrt(x[0] * x[0] + x[1] * x[1]);
        // The flip: the first lit sample under 10 deg of tilt.
        double flipT = double.NaN, flipH = double.NaN;
        foreach (var (t, x, lit) in s)
            if (lit && TiltOf(x) < 10.0) { flipT = t; flipH = H(x); break; }
        double creep = 0.0, slowAbove2 = 0.0;
        for (int i = 1; i < s.Count; i++)
        {
            double[] x = s[i].X;
            double dtk = s[i].T - s[i - 1].T;
            if (s[i].Lit && -x[5] < 1.0 && H(x) > 2.0) creep += dtk;
        }
        _ = slowAbove2;
        double t30 = At(30, x => 0)[1], t1 = At(1, x => 0)[1];
        // Margins: the funnel (CoM against the wall at its eta), the grown boxes (CoM), the raw boxes against the hull capsule (physical).
        double funnel = double.PositiveInfinity, grown = double.PositiveInfinity, phys = double.PositiveInfinity;
        string physBox = "";
        foreach (var (t, x, lit) in s)
        {
            double h = H(x);
            if (h < 120.0 && built.Funnel != null)
                funnel = Math.Min(funnel, built.Funnel.F(Math.Max(h, 0.0)) - ComR(x));
            foreach (KeepOutBox b in built.Boxes)
                grown = Math.Min(grown, b.Clearance(x[0], x[1], x[2]));
            double qw = x[6], qx = x[7], qy = x[8], qz = x[9];
            double bx = 2 * (qx * qz + qw * qy), by = 2 * (qy * qz - qw * qx), bz = 1 - 2 * (qx * qx + qy * qy);
            for (double a = -Hull.LDownM; a <= Hull.LUpM + 1e-9; a += 1.0)
                foreach (CatchSiteBox b in spec.Boxes)
                {
                    double d = BoxDistance(b, x[0] + a * bx, x[1] + a * by, x[2] + a * bz) - Hull.RadiusM;
                    if (d < phys) { phys = d; physBox = b.Name; }
                }
        }
        double[] last = s[^1].X;
        double prop = s[0].X[13] - last[13];
        // PROTOTYPE: the ignition's slide: the promised ignition first and last, its largest and mean move between accepted plans, the burn at the ignition.
        string ign = "";
        if (f.Promised.Count > 0)
        {
            var pr = f.Promised;
            double sumAbs = 0, maxAbs = 0, sumEnd = 0;
            for (int i = 1; i < pr.Count; i++) { double d = pr[i].Ign - pr[i - 1].Ign; sumAbs += Math.Abs(d); maxAbs = Math.Max(maxAbs, Math.Abs(d)); sumEnd += Math.Abs(pr[i].End - pr[i - 1].End); }
            int m = Math.Max(pr.Count - 1, 1);
            ign = string.Create(CultureInfo.InvariantCulture,
                $" | IGN first {pr[0].Ign:F2} last {pr[^1].Ign:F2} lit {f.IgnitionT:F2}s slide {pr[^1].Ign - pr[0].Ign:+0.00;-0.00} |d| mean {sumAbs / m:F3} max {maxAbs:F2} endmove {sumEnd / m:F3} plans {pr.Count} burn0 {pr[0].Burn:F1} burnIgn {f.BurnAtIgnition:F1} hIgn {f.IgnitionH:F0}");
        }
        double mean = f.SolveMs.Count > 0 ? f.SolveMs.Average() : 0.0, max = f.SolveMs.Count > 0 ? f.SolveMs.Max() : 0.0;
        double r30 = At(30, PinsR)[0], r10 = At(10, PinsR)[0], r5 = At(5, PinsR)[0], r1 = At(1, PinsR)[0];
        double tl30 = At(30, TiltOf)[0], tl10 = At(10, TiltOf)[0], tl1 = At(1, TiltOf)[0];
        double v10 = At(10, x => -x[5])[0], v5 = At(5, x => -x[5])[0];
        metrics = new ApproachMetrics(f.ColdOk, f.Solves, f.Refused, flipH, r30, r10, r5, r1, tl10, tl1, v10, v5, creep, t1 - t30, prop, mean, max, phys, PinsR(last),
                                      TiltOf(last), H(last), last[5]);
        return string.Create(CultureInfo.InvariantCulture,
            $"cold {(f.ColdOk ? "ok" : "NOT")} {f.ColdIterations,2}it {f.ColdMs / 1e3,4:F1}s | flown {s[^1].T,4:F1}s | flip {flipH,6:F0}m@{flipT,5:F1}s | pins r 30/10/5/1 {r30,4:F1} {r10,4:F1} {r5,4:F1} {r1,4:F1} | tilt 30/10/1 {tl30,4:F1} {tl10,4:F1} {tl1,4:F1} | sink 10/5 {v10,4:F1} {v5,4:F1} | creep {creep,4:F1}s | 30->1 m {t1 - t30,4:F1}s | prop {prop,5:F0}kg | solves {f.Solves,3} refused {f.Refused,2} mean {mean,4:F0} max {max,4:F0}ms | funnel {funnel,5:F2} grown {grown,5:F2} hull {phys,5:F2}m ({physBox}) | end r {PinsR(last):F2} tilt {TiltOf(last):F1} h {H(last):F2} vz {last[5]:F2}{ign}{(f.Note.Length > 0 ? " | " + f.Note : "")}");
    }
}
