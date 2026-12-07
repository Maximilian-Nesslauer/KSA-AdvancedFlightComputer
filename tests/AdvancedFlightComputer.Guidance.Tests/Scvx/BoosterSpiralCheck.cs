using System.Globalization;
using AdvancedFlightComputer.Guidance.Numerics;
using AdvancedFlightComputer.Guidance.Numerics.Flight;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;
using AdvancedFlightComputer.Guidance.Scvx.ThreeDof;

/// <summary>
/// --booster-spiral: THE SUPER HEAVY THAT SPIRALLED DOWN (2026-12-06 21:11, KittenSpaceAgency.261206.9.log, 'NewRocket_1_1' on its 'INNER 3' group), closed loop from that
/// flight's hand-over and three later states, with the angle-of-attack limit (Scvx6DofConfig.AoaMaxDeg) and without it.
/// <para>
/// THE FLIGHT. Touchdown took the burn at 2677 m, 286 m/s, 487 m from the pad. Its plans flew the hull as an airbrake: 50-60 deg of attack at 80-120 m/s, the booster's
/// body giving 23-26 m^2 of normal force per degree (0.5 m/s^2 a degree at 100 m/s, nearly linear to 50 deg), the thrust on its floor (TWR 1.1-1.2). It went 100 m past
/// the pad, came back at 60 deg of tilt, stopped 37 m off at 160 m up and circled in, its course turning through 360 deg in the last 50 m.
/// </para>
/// THE MODEL: the plan's craft from the flight's own model line (7.30 MN on three Raptors, plan floor 0.398, 11.8 deg of gimbal on a 26.9 m arm, 1.6e8 kg m^2, Isp 351,
/// the plan ending 29.9 m over the site) and the plan's thrust-axis air model (KsaPointMassModel, the 3-DOF scenario's tables) scaled to the flight's AERO CHECK lines:
/// 2.8 m/s^2 of drag and 0.5 m/s^2 of lift a degree at 100 m/s at 265 t. The plant's lift is 9 % stronger than the model's, as SixDofLiftCheck's. The config is the
/// flight's (Ksa6DofSetup) as far as the model carries it, its virtual control at the refined price and mass's on a 0.5 % share, as Ksa6DofSetup prices it with the
/// limit (on the whole mass the plans from 1181.5 booked phantom propellant at the first interval, over the gate's 0.1 %, and no re-solve was kept, limit or none).
/// THE LOOP is SixDofLiftCheck's: a warm re-solve from the true state every 0.15 s, three iterations, kept only inside the game's gate; the plan's controls flown
/// open loop between re-solves. Reported for each start and limit: how far the course turns while moving over 5 m/s, how far the craft goes round the pad (bearing
/// swept more than 5 m out), how far past the pad it goes, the largest sideways speed under 200 m, the largest tilt and angle of attack (over 30 m/s), the
/// propellant, and how it ends.
/// HELD, from the hand-over and the two states before the stall (h, m1, m2): with the limit, the largest angle of attack within 10 deg of it or under 60 % of the
/// flight's, the end within the pass bar (3 m, 2 m/s down, 1 m/s sideways) or within 0.5 of the flight's, and the propellant within 10 % of it. The stalled state (l,
/// slow at 173 m on a floor it cannot hover on, where any plan must lean to throw thrust away) is reported, not held.
/// WHAT THIS CANNOT SHOW: the game's air on the hull at 50 deg (the model's lift is a Newtonian sin-cos shape, the flight's nearly linear), the attitude feedback and the
/// flight's own gate and node steps; the plant is the plan's own dynamics. Knobs: --limits "0,15,20" (deg, 0 the flight's), --aoa-limit-weight 100,
/// --aoa-full-from 60, --aoa-blend 10, --starts "h,m1,m2,l", --verbose (with --cold-diag, --gate-diag).
/// </summary>
internal static class BoosterSpiralCheck
{
    private const int NX = Dynamics6Dof.NX;
    private const int NU = Dynamics6Dof.NUBase;
    private const double WarmTrustRegion = 0.05;   // Ksa6DofGuidance.WarmTrustRegion
    // The flight's model line (21:06:18 and the hand-over's): Tmax, plan floor, gimbal, arm, inertia, Isp, roll torque; the plan's end height.
    private const double Tmax = 7303838.0, Floor = 0.398, Isp = 351.0, Gravity = 9.80;
    private const double Arm = 26.89, Ixx = 1.6e8, Izz = 3.2e6, GimbalDeg = 11.8, SlewPerS = 2.0, RollNm = 1.29e6;
    private const double TargetZ = 29.9;
    // The flight's AERO CHECK lines at 265 t: 2.8 m/s^2 of drag and 0.5 m/s^2 of lift a degree, both at 100 m/s.
    private const double DragPer100 = 2.8, LiftPerDeg100 = 0.5, PlantLiftFactor = 1.09;

    // The flight's states, from its cycle log (navbox-logs/20261206-211106-cycle.csv): position from the site, velocity, attitude, rates, mass; the burn time its plan
    // had there; and whether the check holds it (the stalled one it reports).
    private static readonly (string Key, string Name, double Sigma, bool Held, double[] X)[] Starts =
    [
        ("h", "hand-over 1177.6", 18.5, true, [404.959, 268.08, 2674.82, -65.9934, -85.1316, -264.264, 0.97661, -0.14751, 0.115878, -0.105098, 0.0400651, 0.0149014, -0.0634369, 271524]),
        ("m1", "1181.5 closing at 63 m/s", 20.1, true, [164.01, 51.8498, 1776.66, -63.304, -27.3068, -203.036, 0.82892, -0.114255, 0.149646, -0.526729, -0.00771351, 0.0973043, -0.414009, 267647]),
        ("m2", "1186.6 78 m past", 13.1, true, [-77.9916, 53.1756, 905.197, -15.5891, 5.9658, -145.89, 0.218901, -0.0616819, 0.00483691, 0.973783, 0.0478181, 0.210427, -0.341001, 262361]),
        ("l", "1194.8 stalled 38 m off at 173 m (reported, not held)", 10.9, false, [-32.7101, 19.6867, 172.579, 1.14763, -2.52186, -54.3253, 0.0922742, -0.171172, -0.0213089, 0.980679, -0.0103484, -0.217596, 0.162681, 253190]),
    ];

    private static string? Text(string flag)
    {
        string[] argv = Environment.GetCommandLineArgs();
        int at = Array.IndexOf(argv, flag);
        return at >= 0 && at + 1 < argv.Length ? argv[at + 1] : null;
    }

    private static double Number(string flag, double fallback) => Text(flag) is { } s ? double.Parse(s, CultureInfo.InvariantCulture) : fallback;

    internal static int Run(bool verbose)
    {
        var defaults = new Scvx6DofConfig();
        // Each limit in deg; 0 is the flight's, without one. The default is the flight's against Ksa6DofSetup's.
        double[] limits = (Text("--limits") ?? $"0,{Ksa6DofLimitDeg.ToString(CultureInfo.InvariantCulture)}").Split(',').Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray();
        double blend = Number("--aoa-blend", defaults.AoaBlendSpeedMs);
        HashSet<string> keys = (Text("--starts") ?? "h,m1,m2,l").Split(',').ToHashSet();
        Console.WriteLine("SUPER HEAVY ON THREE ENGINES (2026-12-06 21:11): touchdown closed loop from the flight's states, with the angle-of-attack limit and without");
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"  {Tmax / 1e6:F2} MN, floor {Floor:F3}, gimbal {GimbalDeg:F1} deg on {Arm:F1} m; air {DragPer100:F1} m/s^2 drag and {LiftPerDeg100:F2} m/s^2/deg lift at 100 m/s (plant lift x{PlantLiftFactor:F2})"));
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"  limit priced {Number("--aoa-limit-weight", defaults.AoaLimitWeight):G3} per deg s over, in full from {Number("--aoa-full-from", defaults.AoaFullFromMs):F0} m/s, the air's direction leaning to vertical at {blend:F0} m/s"));
        Console.WriteLine("  turn = course turned while over 5 m/s, sweep = bearing round the pad while over 5 m out, past = farthest past the pad from the start's side");
        bool ok = Rows();
        foreach ((string key, string name, double sigma, bool held, double[] x0) in Starts)
        {
            if (!keys.Contains(key))
                continue;
            Console.WriteLine();
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"{name}: {x0[2]:F0} m up, {Math.Sqrt(x0[0] * x0[0] + x0[1] * x0[1]):F0} m off, {Math.Sqrt(x0[3] * x0[3] + x0[4] * x0[4]):F1} m/s sideways, {-x0[5]:F0} m/s down, {x0[13] / 1000:F1} t"));
            Flight? without = null;
            foreach (double max in limits)
            {
                KsaPointMassModel model = Model(DragPer100, LiftPerDeg100, x0[13], 1.0);
                KsaPointMassModel truth = Model(DragPer100, LiftPerDeg100, x0[13], PlantLiftFactor);
                Flight f = Loop(Params(model), Params(truth), x0, sigma, max, blend, verbose);
                Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                    $"  limit {(max > 0.0 ? $"{max,3:F0} deg" : "   none")}: turn {f.TurnDeg,4:F0} deg, sweep {f.SweepDeg,4:F0} deg, past {f.PastM,5:F1} m, side under 200 m {f.SideLowMs,4:F1} m/s, tilt {f.TiltDeg,3:F0} deg, aoa {f.AoaDeg,3:F0} deg, {f.PropellantKg,6:F0} kg; ends {f.EndHeightM,4:F1} m over the plan's end, {f.MissM,4:F1} m off, {f.SinkMs,4:F1} m/s down, {f.SideMs,4:F1} m/s sideways; {f.Kept} kept {f.Refused} refused"));
                if (max == 0.0)
                    without = f;
                else if (without != null && held)
                {
                    bool aoa = f.AoaDeg <= Math.Max(0.6 * without.AoaDeg, max + 10.0);
                    bool lands = (f.MissM <= 3.0 || f.MissM <= without.MissM + 0.5) && (f.SinkMs <= 2.0 || f.SinkMs <= without.SinkMs + 0.5) && (f.SideMs <= 1.0 || f.SideMs <= without.SideMs + 0.5);
                    bool fuel = f.PropellantKg <= 1.1 * without.PropellantKg;
                    if (!aoa) Console.WriteLine("    FAIL the angle of attack is more than 10 deg over the limit and over 60 % of the flight's");
                    if (!lands) Console.WriteLine("    FAIL it ends outside the pass bar and worse than without the limit");
                    if (!fuel) Console.WriteLine("    FAIL it burns over 10 % more than without the limit");
                    ok &= aoa && lands && fuel;
                }
            }
        }
        Console.WriteLine();
        Console.WriteLine(ok ? "BOOSTER SPIRAL: PASS" : "BOOSTER SPIRAL: FAIL");
        return ok ? 0 : 1;
    }

    /// <summary>
    /// The limit's measure against the angle itself: for random attitudes and air directions (rising air included), 2 asin ||(a.q, b.q)|| from AoaRows is the angle
    /// between the thrust axis and the air (AoaDeg), so the cone's radius sin(limit / 2) is the limit.
    /// </summary>
    private static bool Rows()
    {
        var rng = new Random(7);
        Span<double> q = stackalloc double[4], v = stackalloc double[3], u = stackalloc double[3], a = stackalloc double[4], b = stackalloc double[4];
        double worst = 0.0;
        for (int t = 0; t < 2000; t++)
        {
            double n = 0.0;
            for (int i = 0; i < 4; i++) { q[i] = rng.NextDouble() * 2.0 - 1.0; n += q[i] * q[i]; }
            for (int i = 0; i < 4; i++) q[i] /= Math.Sqrt(n);
            for (int i = 0; i < 3; i++) v[i] = (rng.NextDouble() * 2.0 - 1.0) * 100.0;
            Scvx6DofConfig.AoaDirection(v, t % 2 == 0 ? 0.0 : 10.0, u);
            Scvx6DofConfig.AoaRows(u, a, b);
            double pa = 0.0, pb = 0.0;
            for (int i = 0; i < 4; i++) { pa += a[i] * q[i]; pb += b[i] * q[i]; }
            double fromRows = 2.0 * Math.Asin(Math.Min(Math.Sqrt(pa * pa + pb * pb), 1.0)) * 180.0 / Math.PI;
            worst = Math.Max(worst, Math.Abs(fromRows - Scvx6DofConfig.AoaDeg(q, u)));
        }
        bool ok = worst < 1e-6;
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture, $"  {(ok ? "ok  " : "FAIL")} the limit's rows measure the angle of attack: worst {worst:E1} deg over 2000 attitudes and airs"));
        return ok;
    }

    /// <summary>The limit checked: AOA LIMIT's suggested value (VehicleAutopilotState.SixDofAoaLimitDeg, off by default since the harness flights of 2026-12-07 still circled).</summary>
    private const double Ksa6DofLimitDeg = 15.0;

    private sealed class Flight
    {
        public double TurnDeg, SweepDeg, PastM, SideLowMs, TiltDeg, AoaDeg, PropellantKg, EndHeightM, MissM, SinkMs, SideMs;
        public int Kept, Refused;
    }

    // ------------------------------------------------------------------- the model

    private static KsaPointMassModel Model(double dragPer100, double liftPerDeg100, double mass, double liftFactor)
    {
        KsaPointMassModel unit = Build(1.0, 1.0);
        Measure(unit, out double d, out double l);
        return Build(dragPer100 * mass / d, liftFactor * liftPerDeg100 * mass / l);
    }

    private static KsaPointMassModel Build(double dragScale, double liftScale)
    {
        KsaPointMassModel s = ThreeDofScenario.Model();
        return new KsaPointMassModel
        {
            Mu = s.Mu, MeanRadius = s.MeanRadius, CentreZ = s.CentreZ,
            OmegaX = s.OmegaX, OmegaY = s.OmegaY, OmegaZ = s.OmegaZ,
            Atmosphere = s.Atmosphere, Drag = s.Drag, LiftSlope = s.LiftSlope,
            ReferenceArea = s.ReferenceArea, VacuumThrust = s.VacuumThrust, ExitArea = s.ExitArea, MassFlow = s.MassFlow,
            DragScale = dragScale, LiftScale = liftScale,
        };
    }

    /// <summary>Drag, N, and lift, N per degree, at 100 m/s straight down, 100 m up, from 2 deg off the airflow (SixDofLiftCheck's).</summary>
    private static void Measure(KsaPointMassModel m, out double drag, out double liftPerDeg)
    {
        m.AeroForce(new Dual(100.0), new Dual(0.0), new Dual(0.0), new Dual(-100.0), new Dual(0.0), new Dual(0.0), new Dual(1.0), out _, out _, out Dual fz);
        double a = 2.0 * Math.PI / 180.0;
        m.AeroForce(new Dual(100.0), new Dual(0.0), new Dual(0.0), new Dual(-100.0), new Dual(Math.Sin(a)), new Dual(0.0), new Dual(Math.Cos(a)), out Dual fx, out _, out _);
        drag = fz.V;
        liftPerDeg = Math.Abs(fx.V) / 2.0;
    }

    private static Dynamics6Dof.Params Params(KsaPointMassModel aero) => new()
    {
        Gx = 0, Gy = 0, Gz = -Gravity, G0 = 9.80665, Isp = Isp,
        LArm = Arm, Ixx = Ixx, Iyy = Ixx, Izz = Izz,
        Aero = aero,
    };

    private static double[] Target(double mass)
    {
        var xf = new double[NX];
        xf[2] = TargetZ;
        xf[6] = 1.0;
        xf[13] = mass;
        return xf;
    }

    /// <summary>The flight's touchdown config as Ksa6DofSetup builds it for this craft, as far as the offline model carries it (no RCS, fins, tip line or coast).</summary>
    private static Scvx6DofConfig Config(int n, double sigma, double[] x0, double[] xf, double aoaMax, double blend)
    {
        double length = Math.Max(Math.Sqrt(x0[0] * x0[0] + x0[1] * x0[1] + (x0[2] - xf[2]) * (x0[2] - xf[2])), 1.0);
        double speed = Math.Sqrt(x0[3] * x0[3] + x0[4] * x0[4] + x0[5] * x0[5]);
        double velocity = Math.Max(Math.Max(speed, Math.Sqrt(length * Gravity)), 1.0);
        double omegaScale = Math.Max(120.0 * Math.PI / 180.0 / Math.Max(sigma * 0.5, 1.0), 1e-3);
        return new Scvx6DofConfig
        {
            Nodes = n,
            Tmax = Tmax,
            ThrottleFloor = Floor,
            GimbalMaxDeg = GimbalDeg,
            GimbalSlewPerS = SlewPerS,
            TauRollMax = RollNm,
            RollTorqueFollowsThrust = true,
            RateMaxRadS = 40.0 * Math.PI / 180.0,
            TiltMaxDeg = 120.0,
            GroundFloor = Scvx6DofConfig.GroundFloorFor(xf[2]),
            WW = 0.002 / (n * 3.0 * omegaScale * omegaScale),
            WDu = 0.05,
            ProximalWeight = 0.05,
            GlideSlopeDeg = 10.0,
            GlideFunnelHeightsM = [76.0, 300.0, 1000.0],
            GlideFunnelHalfAngleDeg = [20.0, 30.0, 60.0],
            VzMax = 0.0,
            TerminalMissWeight = 1.0e5,
            TerminalSpeedWeight = 2.0e5,
            TerminalHeightMissFactor = 20.0,
            TerminalAttitudeWeight = 2.0e3,
            TerminalRateWeight = 2.0e3,
            TerminalSideSpeedFactor = 0.25,
            TerminalPhaseS = 3.0,
            TerminalPhaseTiltWeight = 30.0,
            TerminalPhaseRateWeight = 7.5,
            DescentFloorMs = 0.5,
            SideSpeedPerM = Text("--side-speed") is { } sv ? double.Parse(sv, CultureInfo.InvariantCulture) : 0.0,
            AoaMaxDeg = aoaMax,
            AoaLimitWeight = Number("--aoa-limit-weight", new Scvx6DofConfig().AoaLimitWeight),
            AoaFullFromMs = Number("--aoa-full-from", new Scvx6DofConfig().AoaFullFromMs),
            AoaBlendSpeedMs = blend,
            TerminalMissScaleM = 250.0,
            TerminalSpeedScaleMs = 100.0,
            SigmaMin = sigma * 0.15,
            SigmaMax = sigma * 4.0,
            SigmaScale = sigma,
            VirtualControlScale = [5, 5, 5, 5, 5, 5, 0.005, 0.005, 0.005, 0.005, 0.01, 0.01, 0.01, Scvx6DofConfig.CatchMassVirtualControlShare * x0[13]],
            XScale = [length, length, length, velocity, velocity, velocity, 1, 1, 1, 1, 1, 1, 1, x0[13]],
        };
    }

    private static Scvx6DofSolver Solver(Scvx6DofConfig cfg, Dynamics6Dof.Params dyn)
    {
        var s = new Scvx6DofSolver(cfg, dyn) { SubproblemEps = 3e-4 };
        s.MaxSubproblemIterations = 9000;
        s.EscalatedSubproblemIterations = 9000;
        return s;
    }

    /// <summary>The game's gate: 1 m, 0.5 m/s, 0.5 deg, 0.01 rad/s, 0.1 % of the mass, an interval.</summary>
    private static double[] Tolerance(double mass)
    {
        var tol = new double[NX];
        for (int i = 0; i < 3; i++) { tol[i] = 1.0; tol[3 + i] = 0.5; tol[10 + i] = 0.01; }
        for (int i = 0; i < 4; i++) tol[6 + i] = Math.Sin(0.5 * Math.PI / 180.0);
        tol[13] = mass * 1e-3;
        return tol;
    }

    // ------------------------------------------------------------------- the closed loop

    private static Flight Loop(Dynamics6Dof.Params dyn, Dynamics6Dof.Params plant, double[] x0, double sigma, double aoaMax, double blend, bool verbose)
    {
        const int n = 25;
        const double cycle = 0.15, dt = 0.01;
        double[] xf = Target(x0[13]);
        Scvx6DofConfig cfg = Config(n, sigma, x0, xf, aoaMax, blend);
        Scvx6DofSolver s = Solver(cfg, dyn);
        ColdSeed6Dof.Build(x0, xf, sigma, n, cfg, dyn, out double[] xs, out double[] us);
        s.Initialize(x0, xf, xs, us, sigma);
        double[] tol = Tolerance(x0[13]);
        int its = 0;
        double gate0 = double.PositiveInfinity;
        for (int i = 0; i < 60; i++)
        {
            ScvxIteration it = s.Iterate();
            its++;
            gate0 = it.Accepted ? s.WeightedDefect(tol, n - 2, 1.0, out int gch, out int gnode, out _) : gate0;
            if (verbose && Environment.GetCommandLineArgs().Contains("--cold-diag"))
                Console.WriteLine(string.Create(CultureInfo.InvariantCulture, $"      {i,2}: accepted {it.Accepted,-5} trust {it.TrustRegion,8:G3} sigma {it.Sigma,5:F2} gate {gate0,8:F3}x cost {s.Cost:G4}"));
            if (it.Accepted && gate0 <= 0.05)
                break;
        }
        if (verbose)
        {
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture, $"    first plan: {its} iterations, gate {gate0:F3}x, burn {s.Sigma:F1} s, cost {s.Cost:G4}, aoa cost {s.AoaCost(s.ReferenceX):G4}"));
            PrintPlan("first plan", s.ReferenceX, n, blend);
        }

        double[] fx = (double[])s.ReferenceX.Clone(), fu = (double[])s.ReferenceU.Clone();
        double fs = s.Sigma, f0 = 0.0;
        double[] x = (double[])x0.Clone();
        var f = new Flight();
        double t = 0.0;
        var track = new List<double[]>();
        while (t < 60.0)
        {
            double left = fs - (t - f0);
            if (left > 0.4 && t > 0.0)
            {
                Shift(fx, fu, fs, t - f0, n, out double[] sx, out double[] su, out double ss);
                ColdReferenceShift.Apply(sx, n, ss, x);
                s.Reseed(x, sx, su, ss, trustRegion: Math.Clamp(s.TrustRegion, WarmTrustRegion, s.TrustRegionMax));
                double ratio = double.PositiveInfinity;
                for (int i = 0; i < 3; i++)
                {
                    ScvxIteration it = s.Iterate();
                    int gch = -1, gnode = -1;
                    double graw = double.NaN;
                    ratio = it.Accepted ? s.WeightedDefect(tol, n - 2, 1.0, out gch, out gnode, out graw) : double.PositiveInfinity;
                    if (Environment.GetCommandLineArgs().Contains("--gate-diag"))
                        Console.WriteLine(FormattableString.Invariant($"      t {t,5:F2} it {i}: accepted {it.Accepted,-5} rho {it.Rho,7:F3} trust {it.TrustRegion,7:G3} gate {ratio:F2}x on {(gch >= 0 ? Scvx6DofSolver.ChannelName(gch) : "-")} at {gnode} raw {graw:G3}, burn {s.Sigma:F2} s"));
                    if (ratio <= 0.05) break;
                }
                if (ratio <= 1.0)
                {
                    fx = (double[])s.ReferenceX.Clone();
                    fu = (double[])s.ReferenceU.Clone();
                    fs = s.Sigma;
                    f0 = t;
                    f.Kept++;
                }
                else
                    f.Refused++;
                if (verbose && f.Kept % 10 == 1 && ratio <= 1.0)
                    Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                        $"      t {t,5:F1} alt {x[2],6:F1} off ({x[0],6:F1},{x[1],6:F1}) v ({x[3],6:F1},{x[4],6:F1},{x[5],6:F1}) burn left {fs,5:F1} s"));
            }
            bool landed = false;
            for (double h = 0; h < cycle - 1e-9; h += dt)
            {
                double[] u = Sample(fu, NU, fs, n, t - f0);
                Step(x, u, plant, dt);
                t += dt;
                track.Add((double[])x.Clone());
                // The plan's end: at its height, or stopped (as the cut supervisor sees a stall) within 20 m of it.
                if (x[2] <= TargetZ || (x[5] > -0.05 && x[2] < TargetZ + 20.0)) { landed = true; break; }
            }
            if (landed || t - f0 > fs + 2.0) break;
        }
        Measure(f, track, x0, blend);
        f.EndHeightM = x[2] - TargetZ;
        f.MissM = Math.Sqrt(x[0] * x[0] + x[1] * x[1]);
        f.SinkMs = -x[5];
        f.SideMs = Math.Sqrt(x[3] * x[3] + x[4] * x[4]);
        f.PropellantKg = x0[13] - x[13];
        return f;
    }

    /// <summary>The flown path's shape (see Run).</summary>
    private static void Measure(Flight f, List<double[]> track, double[] x0, double blend)
    {
        double r0 = Math.Sqrt(x0[0] * x0[0] + x0[1] * x0[1]);
        double ex = r0 > 1e-6 ? x0[0] / r0 : 1.0, ey = r0 > 1e-6 ? x0[1] / r0 : 0.0;
        double prevCourse = double.NaN, prevBearing = double.NaN;
        Span<double> air = stackalloc double[3];
        foreach (double[] x in track)
        {
            double vh = Math.Sqrt(x[3] * x[3] + x[4] * x[4]);
            double course = Math.Atan2(x[4], x[3]);
            if (vh > 5.0)
            {
                if (double.IsFinite(prevCourse))
                    f.TurnDeg += Math.Abs(Wrap(course - prevCourse)) * 180.0 / Math.PI;
                prevCourse = course;
            }
            else
                prevCourse = double.NaN;
            double range = Math.Sqrt(x[0] * x[0] + x[1] * x[1]);
            double bearing = Math.Atan2(x[1], x[0]);
            if (range > 5.0)
            {
                if (double.IsFinite(prevBearing))
                    f.SweepDeg += Math.Abs(Wrap(bearing - prevBearing)) * 180.0 / Math.PI;
                prevBearing = bearing;
            }
            else
                prevBearing = double.NaN;
            f.PastM = Math.Max(f.PastM, -(x[0] * ex + x[1] * ey));
            if (x[2] - TargetZ < 200.0)
                f.SideLowMs = Math.Max(f.SideLowMs, vh);
            f.TiltDeg = Math.Max(f.TiltDeg, 2.0 * Math.Asin(Math.Clamp(Math.Sqrt(x[7] * x[7] + x[8] * x[8]), 0.0, 1.0)) * 180.0 / Math.PI);
            double speed = Math.Sqrt(vh * vh + x[5] * x[5]);
            if (speed > 30.0)
            {
                Scvx6DofConfig.AoaDirection(x.AsSpan(3, 3), 0.0, air);
                f.AoaDeg = Math.Max(f.AoaDeg, Scvx6DofConfig.AoaDeg(x.AsSpan(6, 4), air));
            }
        }
    }

    private static double Wrap(double a)
    {
        while (a > Math.PI) a -= 2.0 * Math.PI;
        while (a < -Math.PI) a += 2.0 * Math.PI;
        return a;
    }

    private static void PrintPlan(string label, double[] x, int n, double blend)
    {
        Console.WriteLine($"    {label}:");
        Span<double> air = stackalloc double[3];
        for (int k = 0; k < n; k += 3)
        {
            Scvx6DofConfig.AoaDirection(x.AsSpan(k * NX + 3, 3), blend, air);
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"      node {k,2}: ({x[k * NX],7:F1},{x[k * NX + 1],7:F1},{x[k * NX + 2],7:F1}) v ({x[k * NX + 3],6:F1},{x[k * NX + 4],6:F1},{x[k * NX + 5],7:F1}) aoa {Scvx6DofConfig.AoaDeg(x.AsSpan(k * NX + 6, 4), air),5:F1} deg"));
        }
    }

    /// <summary>The plan resampled at n nodes from <paramref name="elapsed"/> to its end.</summary>
    private static void Shift(double[] X, double[] U, double sigma, double elapsed, int n, out double[] sx, out double[] su, out double ss)
    {
        ss = Math.Max(sigma - elapsed, 0.3);
        sx = new double[n * NX];
        su = new double[n * NU];
        for (int k = 0; k < n; k++)
        {
            double tk = elapsed + k * ss / (n - 1);
            Array.Copy(Sample(X, NX, sigma, n, tk), 0, sx, k * NX, NX);
            Array.Copy(Sample(U, NU, sigma, n, tk), 0, su, k * NU, NU);
        }
    }

    private static double[] Sample(double[] V, int width, double sigma, int n, double t)
    {
        double sIdx = Math.Clamp(t / (sigma / (n - 1)), 0.0, n - 1.0);
        int a = Math.Min((int)sIdx, n - 2);
        double fr = sIdx - a;
        var r = new double[width];
        for (int i = 0; i < width; i++)
            r[i] = V[a * width + i] * (1 - fr) + V[(a + 1) * width + i] * fr;
        return r;
    }

    private static void Step(double[] x, double[] u, Dynamics6Dof.Params p, double h)
    {
        Span<double> k1 = stackalloc double[NX], k2 = stackalloc double[NX], k3 = stackalloc double[NX], k4 = stackalloc double[NX], tmp = stackalloc double[NX];
        Dynamics6Dof.Eval(x, u, p, k1);
        for (int i = 0; i < NX; i++) tmp[i] = x[i] + 0.5 * h * k1[i];
        Dynamics6Dof.Eval(tmp, u, p, k2);
        for (int i = 0; i < NX; i++) tmp[i] = x[i] + 0.5 * h * k2[i];
        Dynamics6Dof.Eval(tmp, u, p, k3);
        for (int i = 0; i < NX; i++) tmp[i] = x[i] + h * k3[i];
        Dynamics6Dof.Eval(tmp, u, p, k4);
        for (int i = 0; i < NX; i++) x[i] += h / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
        double norm = Math.Sqrt(x[6] * x[6] + x[7] * x[7] + x[8] * x[8] + x[9] * x[9]);
        for (int i = 6; i < 10; i++) x[i] /= norm;
    }
}
