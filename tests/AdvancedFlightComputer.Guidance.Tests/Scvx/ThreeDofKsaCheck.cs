using AdvancedFlightComputer.Guidance.Scvx.SixDof;
using AdvancedFlightComputer.Guidance.Scvx.ThreeDof;

/// <summary>
/// --3dof-ksa: glide-and-burn and burn-only solves of a returning booster on the KSA model.
///
///  1. COLD GLIDE AND BURN from a mid-glide state, seeded by Seed3Dof: converges, feasible against the true constraints, lands upright on the site at the terminal speed, and burns no more than the booster carries.
///  2. BURN ONLY (K = 0), from the plan's own ignition state with its burn as the seed - the problem the guidance swaps to once ignition is committed. Restricted to the same burn, it must agree with the glide-and-burn plan.
///  3. THE SAME GLIDE WITHOUT LIFT, to show what steering on lift is worth.
///  4. A BINDING ACCELERATION LIMIT on a booster with twice the engines - about 6 at landing, as the game's are - to zero/zero: converges, holds the burn's thrust acceleration under 3 g, and burns longer than the same booster unlimited.
/// </summary>
internal static class ThreeDofKsaCheck
{
    private const int NX = PointMass3Dof.NX;
    private const int NU = PointMass3Dof.NU;

    // Mid-glide: 32 km up, 9 km short of the site and 1.5 km off its line, falling at 950 m/s.
    private static readonly double[] X0 = [-9000, 1500, 32000, 300, -30, -950, ThreeDofScenario.WetMass];
    // Aim 20 m over the pad, still sinking at 2 m/s - the terminal hover takes the last metres.
    private static readonly double[] Xf = [0, 0, 20, 0, 0, -2];

    public static int Run(bool verbose)
    {
        bool ok = true;

        KsaPointMassModel model = ThreeDofScenario.Model();
        Scvx3DofConfig cfg = ThreeDofScenario.Config();
        Console.WriteLine("1. cold glide-and-burn solve, mid-glide");
        (bool pass1, Scvx3DofSolver plan) = SolveCold(model, cfg, verbose);
        ok &= pass1;

        Console.WriteLine();
        Console.WriteLine("2. burn only, from the plan's ignition state");
        ok &= BurnOnly(model, plan, verbose);

        Console.WriteLine();
        // Information, not a criterion: without lift this glide cannot slow enough for the propellant on board, and the solve is meant to say so by not converging rather than by inventing a plan.
        Console.WriteLine("3. the same glide with no lift (information only)");
        KsaPointMassModel noLift = model with { LiftSlope = null };
        (bool pass3, Scvx3DofSolver flat) = SolveCold(noLift, ThreeDofScenario.Config(), verbose);
        double propLift = X0[6] - plan.ReferenceX[^1];
        double propFlat = X0[6] - flat.ReferenceX[^1];
        Console.WriteLine(pass3
            ? $"  propellant with lift {propLift:F0} kg, without {propFlat:F0} kg"
            : $"  without lift there is no plan on {X0[6] - ThreeDofScenario.DryMass:F0} kg of propellant; with lift it takes {propLift:F0} kg");

        Console.WriteLine();
        Console.WriteLine("4. twice the engines to zero/zero, unlimited and then limited to 3 g");
        ok &= AccelLimit(model, verbose);

        Console.WriteLine();
        Console.WriteLine("5. pure-dual AL-SCvx vs quadratic L2 comparison and _jRef consistency");
        ok &= CompareAlVsL2(model, plan, flat, verbose);

        Console.WriteLine();
        Console.WriteLine("6. a catch's approach line 30 deg off the glide's own track: on it and along it at ignition");
        ok &= ApproachLine(model, plan, verbose);

        Console.WriteLine();
        Console.WriteLine("7. a retro catch's approach gate and late angle-of-attack cap (2026-12-13): game-like weights, near the axis at ignition");
        ok &= CatchGate(model, verbose);

        Console.WriteLine();
        Console.WriteLine("8. the gate and line from the hand-over, 5 s before ignition (2026-12-14): lined up and slowed when touchdown takes it");
        ok &= CatchGateLead(model, verbose);

        Console.WriteLine();
        Console.WriteLine(ok ? "PASS - glide-and-burn and burn-only solves on the KSA model" : "FAIL");
        return ok ? 0 : 1;
    }

    /// <summary>
    /// Scvx3DofConfig.ApproachLineWeight: the line through the site along a direction 30 deg off the way the glide comes in by itself (from -x); at the ignition
    /// node the plan must be on it and moving along it, far nearer than the free plan, and still land where aimed.
    /// </summary>
    private static bool ApproachLine(KsaPointMassModel model, Scvx3DofSolver free, bool verbose)
    {
        double a = 150.0 * Math.PI / 180.0;
        double ox = Math.Cos(a), oy = Math.Sin(a);
        double nx = -oy, ny = ox;
        // A tenth of the terminal miss's weight, as the game's setup has it (Ksa3DofSetup.Config).
        Scvx3DofConfig cfg = ThreeDofScenario.Config(approachLineWeight: 1e2);
        cfg.ApproachOn = true;
        cfg.ApproachNormalX = nx;
        cfg.ApproachNormalY = ny;
        cfg.ApproachOffset = 0.0;
        (bool pass, Scvx3DofSolver lined) = SolveCold(model, cfg, verbose);
        (double offFree, double velFree, double headFree) = AtIgnition(free, cfg.GlideIntervals, nx, ny, ox, oy);
        (double offLine, double velLine, double headLine) = AtIgnition(lined, cfg.GlideIntervals, nx, ny, ox, oy);
        Console.WriteLine($"  at ignition, off the line / across it / track off it: free {offFree:F0} m, {velFree:F1} m/s, {headFree:F0} deg; lined {offLine:F0} m, {velLine:F1} m/s, {headLine:F0} deg");
        double propFree = X0[6] - free.ReferenceX[^1], propLine = X0[6] - lined.ReferenceX[^1];
        Console.WriteLine($"  propellant {propFree:F0} kg free, {propLine:F0} kg lined up");
        bool ok = pass && Math.Abs(offLine) < 0.1 * Math.Abs(offFree) + 5.0 && Math.Abs(velLine) < 0.1 * Math.Abs(velFree) + 1.0;
        Console.WriteLine($"  {(ok ? "ok" : "FAIL")}");
        return ok;
    }

    /// <summary>
    /// ALONG THE CATCH AXIS (2026-12-13, the user: "it should approach / burn almost entirely along the catch axis for catches"): Scvx3DofConfig.ApproachGateWeight and
    /// LateAlphaMaxDeg on the game's weights (alpha 7.5, miss 1e5, line 1e4, gate 1e3), the line along the glide's own bearing so the gate is what is tested.
    ///  ON SUPER HEAVY'S LIFT, NOT THE SCENARIO'S: the scenario's Falcon 9 makes about 1.7 m/s^2 of lift at 7.5 deg and 10 km, Super Heavy measured about 15 in the game
    ///  (2026-12-13 flights; the model has 1.4x that), so the lift is scaled x8 here. On the Falcon 9's own lift (--3dof-ksa --gate-sweep) a 7.5 deg glide cannot line
    ///  up without spending all its propellant, and the late cap alone runs it dry: these rules are for the retro catch, which only Super Heavy flies.
    ///  Against the same problem with the gate off: at ignition |o . v| within the dead band (+1 m/s), |n . v| and |n . r| small, the ignition out on the open side no
    ///  further than 0.12 of its height; the terminal miss within +2 m and the iterations within 2x; the propellant within +5 % (the gate alone) or +10 % (the gate with
    ///  the late cap, against the line with the late cap: 6 % when built, the lining up then asked of the high glide alone). The late cap holds the glide's angle of
    ///  attack under 5 km to 2.5 deg (+0.1).
    /// </summary>
    private static bool CatchGate(KsaPointMassModel scenario, bool verbose)
    {
        KsaPointMassModel model = scenario with { LiftScale = SuperHeavyLiftScale };
        double ox = X0[0], oy = X0[1], ol = Math.Sqrt(ox * ox + oy * oy);
        ox /= ol;
        oy /= ol;
        double nx = -oy, ny = ox;
        const double gateMs = 15.0;
        Scvx3DofConfig Cfg(bool gate, double lateDeg)
        {
            Scvx3DofConfig c = ThreeDofScenario.Config(alphaMaxDeg: 7.5, approachLineWeight: 1e4, terminalMissWeight: 1e5, approachGateWeight: 1e3);
            c.ApproachOn = true;
            c.ApproachNormalX = nx;
            c.ApproachNormalY = ny;
            c.ApproachOffset = 0.0;
            c.ApproachGateOn = gate;
            c.ApproachAlongX = ox;
            c.ApproachAlongY = oy;
            c.ApproachGateSpeedMs = gateMs;
            c.LateAlphaMaxDeg = lateDeg;
            return c;
        }
        bool ok = true;
        foreach ((double late, double propShare) in new[] { (0.0, 1.05), (2.5, 1.10) })
        {
            Console.WriteLine(late > 0.0 ? $"  with the late cap, {late:F1} deg under 5 km; the line alone:" : "  the line alone (the gate's rows vacuous):");
            (bool passFree, Scvx3DofSolver free) = SolveCold(model, Cfg(false, late), verbose);
            Gate g0 = GateAt(free, ox, oy, nx, ny);
            Console.WriteLine($"  {g0}; glide alpha under 5 km {LateGlideAlpha(free, 5000.0):F2} deg");
            Console.WriteLine("  with the gate:");
            (bool pass, Scvx3DofSolver s) = SolveCold(model, Cfg(true, late), verbose);
            Gate g = GateAt(s, ox, oy, nx, ny);
            double lateAlpha = LateGlideAlpha(s, 5000.0);
            bool gateOk = Math.Abs(g.Along) <= gateMs + 1.0 && Math.Abs(g.Across) <= 3.0 && Math.Abs(g.Off) <= 10.0
                          && g.Out >= -1.0 && g.Out <= 0.12 * g.Height;
            bool costOk = g.Miss <= g0.Miss + 2.0 && g.Prop <= propShare * g0.Prop && s.IterationCount <= 2 * Math.Max(free.IterationCount, 10);
            bool capOk = late <= 0.0 || (lateAlpha <= late + 0.1 && LateGlideAlpha(free, 5000.0) <= late + 0.1);
            Console.WriteLine($"  {g}; gate excess {s.ApproachGateExcess(s.ReferenceX):F2} m/s; glide alpha under 5 km {lateAlpha:F2} deg; " +
                              $"propellant {100.0 * (g.Prop / g0.Prop - 1.0):+0.0;-0.0} %; iterations {s.IterationCount} vs {free.IterationCount}");
            bool caseOk = passFree && pass && gateOk && costOk && capOk;
            Console.WriteLine($"  {(caseOk ? "ok" : $"FAIL (converged {passFree}/{pass}, gate {gateOk}, cost {costOk}, cap {capOk})")}");
            ok &= caseOk;
        }
        return ok;
    }

    /// <summary>
    /// FROM THE HAND-OVER (2026-12-14, the user: "the booster finds it cheaper to swerve at the last moment to kill speed"): case 7's problem with the late cap, the
    /// line and gate held from the node at or before 5 s ahead of ignition (Scvx3DofConfig.ApproachLeadS) against at ignition alone. At Super Heavy's lift (x8) the
    /// held node's speed along the line within the dead band (+1 m/s) and its across speed small, converged, the miss within +2 m, the propellant within +10 %; at
    /// x5.8 (the game's 0.72 of the model) and x4 the same lines are printed for information.
    /// </summary>
    private static bool CatchGateLead(KsaPointMassModel scenario, bool verbose)
    {
        double ox = X0[0], oy = X0[1], ol = Math.Sqrt(ox * ox + oy * oy);
        ox /= ol;
        oy /= ol;
        double nx = -oy, ny = ox;
        const double gateMs = 15.0, leadS = 5.0;
        Scvx3DofConfig Cfg(double lead)
        {
            Scvx3DofConfig c = ThreeDofScenario.Config(alphaMaxDeg: 7.5, approachLineWeight: 1e4, terminalMissWeight: 1e5, approachGateWeight: 1e3);
            c.ApproachOn = true;
            c.ApproachNormalX = nx;
            c.ApproachNormalY = ny;
            c.ApproachGateOn = true;
            c.ApproachAlongX = ox;
            c.ApproachAlongY = oy;
            c.ApproachGateSpeedMs = gateMs;
            c.LateAlphaMaxDeg = 2.5;
            c.ApproachLeadS = lead;
            return c;
        }
        bool ok = true;
        foreach (double lift in new[] { SuperHeavyLiftScale, 5.8, 4.0 })
        {
            KsaPointMassModel model = scenario with { LiftScale = lift };
            Console.WriteLine($"  lift x{lift:F1}:");
            (bool pass0, Scvx3DofSolver at) = SolveCold(model, Cfg(0.0), verbose);
            (bool pass, Scvx3DofSolver s) = SolveCold(model, Cfg(leadS), verbose);
            int first = s.ApproachFirstNode, k = s.GlideIntervals;
            double dt = s.SigmaGlide / Math.Max(k, 1);
            Gate g0 = GateAt(at, ox, oy, nx, ny), g = GateAt(s, ox, oy, nx, ny);
            (double along0, double across0, double off0, double h0) = AtNode(at, first, ox, oy, nx, ny);
            (double along, double across, double off, double h) = AtNode(s, first, ox, oy, nx, ny);
            Console.WriteLine($"    at ignition alone: {g0}; iterations {at.IterationCount}");
            Console.WriteLine($"      {(k - first) * dt:F1} s before ignition (node {first} of {k}): along {along0:F1} m/s, across {across0:F1} m/s, off {off0:F1} m at {h0:F0} m");
            Console.WriteLine($"    from the hand-over: {g}; iterations {s.IterationCount}");
            Console.WriteLine($"      {(k - first) * dt:F1} s before ignition (node {first} of {k}): along {along:F1} m/s, across {across:F1} m/s, off {off:F1} m at {h:F0} m; " +
                              $"propellant {100.0 * (g.Prop / g0.Prop - 1.0):+0.0;-0.0} %");
            if (lift != SuperHeavyLiftScale)
                continue;
            bool held = first < k && Math.Abs(along) <= gateMs + 1.0 && Math.Abs(across) <= 3.0 && Math.Abs(off) <= 10.0;
            bool costOk = g.Miss <= g0.Miss + 2.0 && g.Prop <= 1.10 * g0.Prop;
            bool caseOk = pass0 && pass && held && costOk;
            Console.WriteLine($"    {(caseOk ? "ok" : $"FAIL (converged {pass0}/{pass}, held {held}, cost {costOk})")}");
            ok &= caseOk;
        }
        return ok;
    }

    private static (double along, double across, double off, double height) AtNode(Scvx3DofSolver s, int k, double ox, double oy, double nx, double ny)
    {
        double[] x = s.ReferenceX;
        double rx = x[k * NX], ry = x[k * NX + 1], vx = x[k * NX + 3], vy = x[k * NX + 4];
        return (ox * vx + oy * vy, nx * vx + ny * vy, nx * rx + ny * ry, x[k * NX + 2] - Xf[2]);
    }

    /// <summary>The lift scale that gives the scenario's booster Super Heavy's lift at 7.5 deg, about 15 m/s^2 at 9-11 km (case 7).</summary>
    private const double SuperHeavyLiftScale = 8.0;

    /// <summary>--3dof-ksa --gate-sweep: case 7's problem over the gate's weight, the late cap and the glide's limit, one line each (information).</summary>
    public static int GateSweep()
    {
        string[] argv = Environment.GetCommandLineArgs();
        int liftAt = Array.IndexOf(argv, "--lift");
        double liftScale = liftAt >= 0 ? double.Parse(argv[liftAt + 1], System.Globalization.CultureInfo.InvariantCulture) : SuperHeavyLiftScale;
        KsaPointMassModel model = ThreeDofScenario.Model() with { LiftScale = liftScale };
        Console.WriteLine($"lift x{liftScale}");
        double ox = X0[0], oy = X0[1], ol = Math.Sqrt(ox * ox + oy * oy);
        ox /= ol;
        oy /= ol;
        double nx = -oy, ny = ox;
        foreach (double alpha in new[] { 7.5, 15.0 })
            foreach (double late in new[] { 0.0, 2.5 })
                foreach (double w in new[] { 0.0, 1e1, 3e1, 1e2, 3e2, 1e3, 3e3 })
                    foreach (double gateMs in new[] { 15.0 })
                    {
                        Scvx3DofConfig c = ThreeDofScenario.Config(alphaMaxDeg: alpha, approachLineWeight: 1e4, terminalMissWeight: 1e5, approachGateWeight: Math.Max(w, 1e-9));
                        c.ApproachOn = true;
                        c.ApproachNormalX = nx;
                        c.ApproachNormalY = ny;
                        c.ApproachGateOn = w > 0.0;
                        c.ApproachAlongX = ox;
                        c.ApproachAlongY = oy;
                        c.ApproachGateSpeedMs = gateMs;
                        c.LateAlphaMaxDeg = late;
                        var buffer = new StringWriter();
                        TextWriter keep = Console.Out;
                        Console.SetOut(buffer);
                        (bool pass, Scvx3DofSolver s) = SolveCold(model, c, false);
                        Console.SetOut(keep);
                        if (s == null) { Console.WriteLine($"alpha {alpha} late {late} w {w}: no seed"); continue; }
                        Gate g = GateAt(s, ox, oy, nx, ny);
                        double peak = 0.0, over = 0.0;
                        double[] x = s.ReferenceX, u = s.ReferenceU;
                        for (int i = 0; i < s.Nodes; i++)
                        {
                            double vx = x[i * NX + 3], vy = x[i * NX + 4], vz = x[i * NX + 5], sp = Math.Sqrt(vx * vx + vy * vy + vz * vz);
                            double a = Math.Acos(Math.Clamp(-(u[i * NU] * vx + u[i * NU + 1] * vy + u[i * NU + 2] * vz) / sp, -1, 1)) * 180 / Math.PI;
                            peak = Math.Max(peak, a);
                        }
                        Console.WriteLine($"alpha {alpha,4} late {late,3} w {w,6:G3} {(pass ? "ok  " : "FAIL")} it {s.IterationCount,3}  peak alpha {peak,5:F1}  late alpha {LateGlideAlpha(s, 5000.0),5:F1}  {g}");
                    }
        return 0;
    }

    /// <summary>
    /// --3dof-ksa --funnel-sweep [--lift s] [--per-km s] [--base m] [--v0 v]: case 7's problem (gate 1e3 with the late cap 2.5 deg) with the approach funnel
    /// (Scvx3DofConfig.ApproachFunnelWeight) off and at a few weights; for each, the glide nodes' height, distance out along the line and speed along it against the
    /// funnel, then the gate's line, propellant and iterations (information, 2026-12-13).
    /// </summary>
    public static int FunnelSweep()
    {
        string[] argv = Environment.GetCommandLineArgs();
        double Arg(string name, double dflt) { int i = Array.IndexOf(argv, name); return i >= 0 ? double.Parse(argv[i + 1], System.Globalization.CultureInfo.InvariantCulture) : dflt; }
        double liftScale = Arg("--lift", SuperHeavyLiftScale);
        double perKm = Arg("--per-km", 12.0), baseM = Arg("--base", 1500.0), v0 = Arg("--v0", 15.0), late = Arg("--late", 2.5);
        KsaPointMassModel model = ThreeDofScenario.Model() with { LiftScale = liftScale };
        double ox = X0[0], oy = X0[1], ol = Math.Sqrt(ox * ox + oy * oy);
        ox /= ol;
        oy /= ol;
        double nx = -oy, ny = ox;
        Console.WriteLine($"lift x{liftScale}, late cap {late} deg, funnel {v0} m/s under {baseM} m, +{perKm} m/s a km");
        double prop0 = double.NaN;
        foreach (double w in new[] { 0.0, 1e2, 3e2, 1e3 })
        {
            Scvx3DofConfig c = ThreeDofScenario.Config(alphaMaxDeg: 7.5, approachLineWeight: 1e4, terminalMissWeight: 1e5, approachGateWeight: 1e3,
                                                       approachFunnelWeight: Math.Max(w, 1e-9));
            c.ApproachOn = true;
            c.ApproachNormalX = nx;
            c.ApproachNormalY = ny;
            c.ApproachGateOn = true;
            c.ApproachAlongX = ox;
            c.ApproachAlongY = oy;
            c.ApproachGateSpeedMs = 15.0;
            c.LateAlphaMaxDeg = late;
            c.ApproachFunnelOn = w > 0.0;
            c.ApproachFunnelSpeedMs = v0;
            c.ApproachFunnelBaseM = baseM;
            c.ApproachFunnelPerM = perKm / 1000.0;
            var buffer = new StringWriter();
            TextWriter keep = Console.Out;
            Console.SetOut(buffer);
            (bool pass, Scvx3DofSolver s) = SolveCold(model, c, false);
            Console.SetOut(keep);
            if (s == null) { Console.WriteLine($"w {w}: no seed"); continue; }
            Gate g = GateAt(s, ox, oy, nx, ny);
            if (w == 0.0) prop0 = g.Prop;
            double[] x = s.ReferenceX;
            Console.WriteLine($"funnel w {w,6:G3} {(pass ? "ok  " : "FAIL")} it {s.IterationCount,3} excess {s.ApproachFunnelExcess(x),6:F1} m/s  propellant {100.0 * (g.Prop / prop0 - 1.0):+0.0;-0.0} %  {g}");
            var line = new System.Text.StringBuilder("   h km / out m / along m/s (funnel):");
            for (int k = 0; k <= s.GlideIntervals; k++)
            {
                double h = x[k * NX + 2], outM = ox * x[k * NX] + oy * x[k * NX + 1], along = ox * x[k * NX + 3] + oy * x[k * NX + 4];
                line.Append(FormattableString.Invariant($" {h / 1000.0:F1}/{outM:F0}/{along:F0}({c.ApproachFunnelSpeedAt(h):F0})"));
            }
            Console.WriteLine(line.ToString());
        }
        return 0;
    }

    private readonly record struct Gate(double Along, double Across, double Off, double Out, double Height, double Miss, double Prop)
    {
        public override string ToString()
            => $"at ignition along {Along:F1} m/s, across {Across:F1} m/s, off the line {Off:F1} m, out {Out:F0} m at {Height:F0} m ({Out / Math.Max(Height, 1.0):F3}); miss {Miss:F2} m, propellant {Prop:F0} kg";
    }

    private static Gate GateAt(Scvx3DofSolver s, double ox, double oy, double nx, double ny)
    {
        int k = s.GlideIntervals, n = s.Nodes;
        double[] x = s.ReferenceX;
        double rx = x[k * NX], ry = x[k * NX + 1], vx = x[k * NX + 3], vy = x[k * NX + 4];
        double ex = x[(n - 1) * NX] - Xf[0], ey = x[(n - 1) * NX + 1] - Xf[1], ez = x[(n - 1) * NX + 2] - Xf[2];
        return new Gate(ox * vx + oy * vy, nx * vx + ny * vy, nx * rx + ny * ry, ox * rx + oy * ry, x[k * NX + 2] - Xf[2],
                        Math.Sqrt(ex * ex + ey * ey + ez * ez), X0[6] - x[^1]);
    }

    /// <summary>The largest angle of attack on the plan's glide nodes at or under <paramref name="belowM"/>, deg.</summary>
    private static double LateGlideAlpha(Scvx3DofSolver s, double belowM)
    {
        double[] x = s.ReferenceX, u = s.ReferenceU;
        double worst = 0.0;
        for (int i = 0; i < s.GlideIntervals; i++)
        {
            if (x[i * NX + 2] > belowM) continue;
            double vx = x[i * NX + 3], vy = x[i * NX + 4], vz = x[i * NX + 5], sp = Math.Sqrt(vx * vx + vy * vy + vz * vz);
            if (!(sp > 5.0)) continue;
            double c = -(u[i * NU] * vx + u[i * NU + 1] * vy + u[i * NU + 2] * vz) / sp;
            worst = Math.Max(worst, Math.Acos(Math.Clamp(c, -1.0, 1.0)) * 180.0 / Math.PI);
        }
        return worst;
    }

    private static (double off, double across, double trackDeg) AtIgnition(Scvx3DofSolver s, int k, double nx, double ny, double ox, double oy)
    {
        double[] x = s.ReferenceX;
        double rx = x[k * NX], ry = x[k * NX + 1], vx = x[k * NX + 3], vy = x[k * NX + 4];
        // The track against the line's inward direction, toward the site (-o).
        double track = Math.Atan2(vx * -oy + vy * ox, vx * -ox + vy * -oy) * 180.0 / Math.PI;
        return (nx * rx + ny * ry, nx * vx + ny * vy, Math.Abs(track));
    }

    private static bool CompareAlVsL2(KsaPointMassModel model, Scvx3DofSolver alPlan, Scvx3DofSolver alFlat, bool verbose)
    {
        (bool l2Ok, Scvx3DofSolver l2Plan) = SolveCold(model, ThreeDofScenario.Config(useAugmentedLagrangian: false), verbose);
        double alProp = X0[6] - alPlan.ReferenceX[^1];
        double l2Prop = X0[6] - l2Plan.ReferenceX[^1];
        // Verify _jRef matches TrueCost evaluated on the normalized stored reference (zero bias after NormaliseAttitudes).
        double recomputedCost = alPlan.TrueCost(alPlan.ReferenceX, alPlan.ReferenceU, alPlan.SigmaGlide, alPlan.SigmaBurn, out _, out _, out _);
        double jRefDiff = Math.Abs(alPlan.Cost - recomputedCost);
        bool costConsistent = jRefDiff <= 1e-9 * Math.Max(1.0, Math.Abs(recomputedCost));
        bool fuelBetterOrEqual = l2Ok && alProp <= l2Prop + 5.0;
        Console.WriteLine($"  AL-SCvx fuel {alProp:F1} kg vs L2 {l2Prop:F1} kg (delta {alProp - l2Prop:+0.0;-0.0} kg), no-lift iters {alFlat.IterationCount}, |_jRef - TrueCost|={jRefDiff:E2}");
        bool pass = fuelBetterOrEqual && costConsistent;
        Console.WriteLine($"  {(pass ? "ok" : "FAIL")}");
        return pass;
    }

    private static bool AccelLimit(KsaPointMassModel scenario, bool verbose)
    {
        KsaPointMassModel model = scenario with
        {
            VacuumThrust = 2 * scenario.VacuumThrust,
            MassFlow = 2 * scenario.MassFlow,
            ExitArea = 2 * scenario.ExitArea,
        };
        double[] zero = [0, 0, 0, 0, 0, 0];
        const double limit = 3.0 * 9.80665;
        // With the attitude anchor's rows, as the guidance builds its solvers: before the limit's back-pressure loss was linearised in position, this combination stalled near the optimum with every step rejected.
        (bool free, Scvx3DofSolver unlimited) = SolveCold(model, ThreeDofScenario.Config(anchor: true), verbose, zero);
        (bool limited, Scvx3DofSolver capped) = SolveCold(model, ThreeDofScenario.Config(anchor: true, accelMax: limit), verbose, zero);
        if (!free || !limited)
            return false;
        double peakFree = PeakAccel(model, unlimited), peakCapped = PeakAccel(model, capped);
        bool holds = peakCapped <= limit * 1.01;
        bool longer = capped.SigmaBurn > unlimited.SigmaBurn;
        Console.WriteLine($"  peak thrust acceleration {peakFree / 9.80665:F2} g over a {unlimited.SigmaBurn:F1} s burn unlimited, " +
                          $"{peakCapped / 9.80665:F2} g over {capped.SigmaBurn:F1} s limited to 3 g  {(holds && longer ? "ok" : "FAIL")}");
        return holds && longer;
    }

    /// <summary>The largest thrust acceleration over a plan's burn nodes, by the model's own law.</summary>
    private static double PeakAccel(KsaPointMassModel model, Scvx3DofSolver solver)
    {
        Scvx3DofConfig cfg = solver.Config;
        double peak = 0.0;
        for (int k = cfg.GlideIntervals; k < cfg.Nodes; k++)
        {
            ReadOnlySpan<double> x = solver.ReferenceX.AsSpan(k * NX, NX);
            peak = Math.Max(peak, model.Thrust(solver.ReferenceU[k * NU + PointMass3Dof.ITH], model.Altitude(x)) / x[PointMass3Dof.IM]);
        }
        return peak;
    }

    private static (bool, Scvx3DofSolver) SolveCold(KsaPointMassModel model, Scvx3DofConfig cfg, bool verbose, double[]? xf = null)
    {
        double[] Xf = xf ?? ThreeDofKsaCheck.Xf;
        if (!Seed3Dof.TryBuild(model, cfg, X0, Xf, new Seed3Dof.Options(), out double[] xs, out double[] us,
                               out double sg, out double sb))
        {
            Console.WriteLine("  seed failed");
            return (false, null!);
        }
        Console.WriteLine($"  seed: glide {sg:F1} s, burn {sb:F1} s, ignition at {xs[cfg.GlideIntervals * NX + 2] / 1000:F2} km");

        var solver = new Scvx3DofSolver(cfg, model);
        solver.Initialize(X0, Xf, xs, us, sg, sb);
        var sw = System.Diagnostics.Stopwatch.StartNew();
        ScvxStatus status = solver.Solve(maxIterations: 150);
        double ms = sw.Elapsed.TotalMilliseconds;
        PrintTrace(solver, verbose);
        Console.WriteLine($"  status={status}  iterations={solver.IterationCount}  {ms:F0} ms ({ms / Math.Max(1, solver.IterationCount):F1} ms/iter)");

        bool feasible = Report(model, cfg, solver, X0, Xf);
        bool pass = status == ScvxStatus.Converged && feasible;
        Console.WriteLine($"  {(pass ? "ok" : "FAIL")}");
        return (pass, solver);
    }

    private static bool BurnOnly(KsaPointMassModel model, Scvx3DofSolver plan, bool verbose)
    {
        Scvx3DofConfig two = plan.Config;
        int nb = two.Nodes - two.GlideIntervals;   // the plan's own burn resolution, so the two solve the same discretised burn
        // Anchored as the guidance anchors it at the swap: the burn starts from the attitude the glide arrives in, within a couple of degrees, not from whatever attitude would suit it.
        Scvx3DofConfig cfg = ThreeDofScenario.Config(nodes: nb, glideIntervals: 0, anchor: true);

        // Node 0 is the ignition state the plan predicts; the seed is its burn, resampled.
        var xs = new double[nb * NX];
        var us = new double[nb * NU];
        Resample3Dof.Resample(plan.ReferenceX, plan.ReferenceU, two.Nodes, two.GlideIntervals, plan.SigmaGlide, plan.SigmaBurn,
                              plan.SigmaGlide, nb, 0, 0.0, plan.SigmaBurn, cfg.ThrottleFloor, xs, us);
        double[] x0 = plan.ReferenceX.AsSpan(two.GlideIntervals * NX, NX).ToArray();
        Array.Copy(x0, xs, NX);

        var solver = new Scvx3DofSolver(cfg, model);
        solver.SetAttitudeAnchor(plan.ReferenceU.AsSpan(two.GlideIntervals * NU, 3), 2.0 * Math.PI / 180);
        solver.Initialize(x0, Xf, xs, us, 0.0, plan.SigmaBurn);
        double defect0 = solver.TrueCost(xs, us, 0.0, plan.SigmaBurn, out double d0, out _, out _);
        var sw = System.Diagnostics.Stopwatch.StartNew();
        ScvxStatus status = solver.Solve(maxIterations: 60);
        double ms = sw.Elapsed.TotalMilliseconds;
        PrintTrace(solver, verbose);
        Console.WriteLine($"  seed defect {d0:E2} (the plan's burn read onto its own nodes)");
        Console.WriteLine($"  status={status}  iterations={solver.IterationCount}  {ms:F0} ms");
        bool feasible = Report(model, cfg, solver, x0, Xf);

        double propPlan = x0[6] - plan.ReferenceX[^1];
        double propBurn = x0[6] - solver.ReferenceX[^1];
        double rel = Math.Abs(propBurn - propPlan) / propPlan;
        double dSig = Math.Abs(solver.SigmaBurn - plan.SigmaBurn);
        bool agrees = rel < 0.02 && dSig < 1.0;
        Console.WriteLine($"  burn {solver.SigmaBurn:F2} s vs the plan's {plan.SigmaBurn:F2} s; propellant {propBurn:F0} vs {propPlan:F0} kg (rel {rel:E1})  {(agrees ? "agrees" : "DIFFERS")}");
        bool pass = status == ScvxStatus.Converged && feasible && agrees;
        Console.WriteLine($"  {(pass ? "ok" : "FAIL")}");
        return pass;
    }

    private static void PrintTrace(Scvx3DofSolver solver, bool verbose)
    {
        if (!verbose) return;
        foreach (Scvx3DofIteration it in solver.Trace)
            Console.WriteLine(it.Solved
                ? $"    iter {it.Index,3}: rho={it.Rho,+7:F2} {(it.Accepted ? "accept" : "REJECT")}  tr={it.TrustRegion:F3}  " +
                  $"tg={it.SigmaGlide,6:F2} tb={it.SigmaBurn,6:F2}  step={it.Step:E2}  defect={it.DefectNorm:E2} " +
                  $"({Scvx3DofSolver.ChannelName(it.DefectChannel)}@{it.DefectNode})  J={it.Cost:E3}  ({it.SolverIterations} scs, {it.ElapsedMs:F0} ms)"
                : $"    iter {it.Index,3}: subproblem FAILED ({solver.LastFailureReason}) -> tr={it.TrustRegion:F4}");
    }

    /// <summary>The trajectory against its true constraints, and what it looks like.</summary>
    private static bool Report(KsaPointMassModel model, Scvx3DofConfig cfg, Scvx3DofSolver solver, double[] x0, double[] xf)
    {
        int n = cfg.Nodes, k = cfg.GlideIntervals;
        double[] x = solver.ReferenceX, u = solver.ReferenceU;
        double unit = 0, thErr = 0, alphaOver = 0, retro = 0, bounds = 0, ends = 0, rate = 0, peakAlpha = 0, peakQ = 0;
        double minTh = double.MaxValue, maxTh = 0;
        for (int i = 0; i < n; i++)
        {
            double bx = u[i * NU], by = u[i * NU + 1], bz = u[i * NU + 2], th = u[i * NU + 3];
            unit = Math.Max(unit, Math.Abs(Math.Sqrt(bx * bx + by * by + bz * bz) - 1));
            if (i < k) thErr = Math.Max(thErr, Math.Abs(th));
            else
            {
                thErr = Math.Max(thErr, Math.Max(cfg.ThrottleFloor - th, th - cfg.ThrottleCeiling));
                minTh = Math.Min(minTh, th);
                maxTh = Math.Max(maxTh, th);
            }
            double vx = x[i * NX + 3], vy = x[i * NX + 4], vz = x[i * NX + 5];
            double sp = Math.Sqrt(vx * vx + vy * vy + vz * vz);
            peakQ = Math.Max(peakQ, model.DynamicPressure(x.AsSpan(i * NX, NX)));
            if (sp > cfg.AlphaSpeedThreshold)
            {
                double a = Math.Acos(Math.Clamp(-(bx * vx + by * vy + bz * vz) / sp, -1, 1)) * 180 / Math.PI;
                peakAlpha = Math.Max(peakAlpha, a);
                alphaOver = Math.Max(alphaOver, a - cfg.AlphaMaxDeg);
                retro = Math.Max(retro, (bx * vx + by * vy + bz * vz) / sp);
            }
            if (i > 0)
                for (int c = 0; c < NX; c++)
                    bounds = Math.Max(bounds, Math.Max(cfg.StateMin[c] - x[i * NX + c], x[i * NX + c] - cfg.StateMax[c]));
            if (i < n - 1 && cfg.AttitudeRateMax > 0)
            {
                double dt = solver.NodeTime(i + 1) - solver.NodeTime(i);
                double db = Math.Sqrt(Math.Pow(u[(i + 1) * NU] - bx, 2) + Math.Pow(u[(i + 1) * NU + 1] - by, 2) + Math.Pow(u[(i + 1) * NU + 2] - bz, 2));
                rate = Math.Max(rate, db / Math.Max(dt, 1e-9) - cfg.AttitudeRateMax);
            }
        }
        for (int c = 0; c < NX; c++) ends = Math.Max(ends, Math.Abs(x[c] - x0[c]) / cfg.XScale[c]);
        for (int c = 0; c < 6; c++) ends = Math.Max(ends, Math.Abs(x[(n - 1) * NX + c] - xf[c]) / cfg.XScale[c]);
        double upright = 0;
        if (cfg.TerminalAttitude != null)
            for (int j = 0; j < 3; j++) upright = Math.Max(upright, Math.Abs(u[(n - 1) * NU + j] - cfg.TerminalAttitude[j]));
        solver.TrueCost(x, u, solver.SigmaGlide, solver.SigmaBurn, out double defect, out int ch, out int node);

        bool ok = unit < 1e-9 && thErr < 1e-6 && alphaOver < 0.05 && retro < 1e-3 && bounds < 1e-2 && ends < 1e-6
                  && upright < 1e-6 && rate < 1e-4 && defect < 1e-3;
        double[] xi = x.AsSpan(k * NX, NX).ToArray();
        double ignSpeed = Math.Sqrt(xi[3] * xi[3] + xi[4] * xi[4] + xi[5] * xi[5]);
        Console.WriteLine($"  glide {solver.SigmaGlide:F2} s, burn {solver.SigmaBurn:F2} s; ignition at {xi[2] / 1000:F2} km, {ignSpeed:F0} m/s, " +
                          $"q {model.DynamicPressure(xi) / 1000:F1} kPa; propellant {x0[6] - x[^1]:F0} kg of {x0[6] - ThreeDofScenario.DryMass:F0}");
        Console.WriteLine($"  peak alpha {peakAlpha:F1} deg, peak q {peakQ / 1000:F1} kPa, burn throttle {100 * minTh:F0}-{100 * maxTh:F0} %, " +
                          $"defect {defect:E1} ({Scvx3DofSolver.ChannelName(ch)}@{node})");
        Console.WriteLine($"  constraints: |b| {unit:E0}, throttle {thErr:E0}, alpha over {alphaOver:E0} deg, retro {retro:E0}, bounds {bounds:E0}, " +
                          $"ends {ends:E0}, upright {upright:E0}, rate over {rate:E0} rad/s  {(ok ? "feasible" : "VIOLATED")}");
        return ok;
    }
}
