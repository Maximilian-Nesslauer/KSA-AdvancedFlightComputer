using AdvancedFlightComputer.Guidance.Scvx.Bellyflop;

/// <summary>
/// --bellyflop: the belly-first terminal descent planner (docs/guidance/bellyflop-design.md) on a synthetic belly flop: a flat plate whose normal force goes as the square of the airflow's component on it (so L/D = tan(tilt), 0.36 at 20 deg), 70 t on 64 m^2, an Earth-like rotating body and an exponential atmosphere. From Mach 3, handed over at 50 deg belly angle of attack as the entry flies: a cold solve onto sites short of, beyond and beside the belly-first fall, then a closed loop flying the plan in air 10 % denser and drag 5 % weaker than planned, re-planning every 2 s warm, to the ground. Exit 1 on a plan that does not converge or a closed loop that misses by more than 500 m.
/// </summary>
internal static class BellyflopCheck
{
    const double Deg = Math.PI / 180.0;
    const double Mu = 3.986004418e14, R = 6_371_000.0, Omega = 7.2921159e-5, Lat = 28.6 * Deg;
    const double CN0 = 6.0;

    internal static BellyflopModel Model(double densityScale = 1.0, double forceScale = 1.0, double bearingX = 1.0, double bearingY = 0.0, bool spin = true) => new()
    {
        Mu = Mu, BodyRadius = R,
        OmegaX = 0.0, OmegaY = spin ? Omega * Math.Cos(Lat) : 0.0, OmegaZ = spin ? Omega * Math.Sin(Lat) : 0.0,
        Density = h => 1.225 * Math.Exp(-Math.Max(h, 0.0) / 7200.0),
        SpeedOfSound = 340.0, Mass = 70_000.0, ReferenceArea = 64.0,
        Coefficients = FlatPlate,
        BearingX = bearingX, BearingY = bearingY,
        DensityScale = densityScale, ForceScale = forceScale,
    };

    /// <summary>A flat belly: the force along the belly normal, against the travel, as the square of the airflow's component on it; a little skin friction along the airflow.</summary>
    static void FlatPlate(double mach, double alpha, double beta, out double cn, out double cs, out double cb)
    {
        double ta = Math.Tan(alpha), tb = Math.Tan(beta);
        double inv = 1.0 / Math.Sqrt(ta * ta + tb * tb + 1);
        double un = ta * inv, us = tb * inv, ub = inv;
        double normal = CN0 * ub * ub;
        const double friction = 0.05;
        cn = -friction * un;
        cs = -friction * us;
        cb = -normal - friction * ub;
    }

    /// <summary>The hand-over: Mach <paramref name="mach"/> at <paramref name="altitude"/>, flying towards +x on the entry's path (15 deg down at Mach 3, 3 deg at Mach 4, as flown); the site's offset from the craft is applied by the caller.</summary>
    static double[] HandOver(double downrangeToSite, double crossToSite, double mach, double altitude)
    {
        double v = mach * 340.0, gamma = (mach >= 4.5 ? 0.0 : mach >= 3.5 ? -3.0 : -15.0) * Deg;
        return [-downrangeToSite, -crossToSite, altitude, v * Math.Cos(gamma), 0.0, v * Math.Sin(gamma)];
    }

    public static int Run(bool verbose)
    {
        int bad = AttitudeRoundTripCheck();
        // The first flight handed over at Mach 3, 30 km; the default is now Mach 4, 32 km, for the time and reach a late hand-over lacked.
        foreach (var (mach, altitude) in new[] { (3.0, 30_000.0), (4.0, 32_000.0) })
        {
            Console.WriteLine(FormattableString.Invariant($" hand-over at Mach {mach:F0}, {altitude / 1000:F0} km:"));
            bad += RunFrom(mach, altitude, glide: false);
        }
        // The take-over from the entry itself: at Mach 5, level at 38 km, at the entry's 50 deg (40 from nose-first), with the site as far ahead as the entry would still glide (the second flight was 147 km out here). Bellyflop may glide on at up to BELLYFLOP PITCH UP.
        Console.WriteLine(" take-over at Mach 5, 38 km, from the entry's attitude:");
        bad += RunFrom(5.0, 38_000.0, glide: true);
        Console.WriteLine(" as flown 2026-11-23 (taken over at Mach 4.85, 10 km across, the entry banked 63 deg), force 15 % weak:");
        bad += FlightLike();
        bad += BearingCheck();
        bad += ShrinkingSigmaCheck();
        bad += YawRefCheck();
        Console.WriteLine(bad == 0 ? "PASS bellyflop" : $"FAIL bellyflop ({bad})");
        return bad == 0 ? 0 : 1;
    }

    /// <summary>
    /// --bellyflop-axes (and the start of --bellyflop): THE ATTITUDE READ BACK IS THE ATTITUDE FLOWN. BellyflopModel.AttitudeOf inverts Axes exactly: (alpha, beta, psi)
    /// built into a nose, span and belly and read back must come back to 1e-9 rad, with pitch and bank together, where reading the yaw from the reference nose at zero
    /// angles (the measure KsaBellyflopSetup.AnglesNow used before 2026-12-06) read it 4.6 deg off at 50 deg of pitch and 10 of bank. And a yaw re-based into another
    /// bearing's reference (PsiIn, BellyflopPlan.YawIn: a catch's flip bearing, a moved site) must build the same nose and belly there, to 1e-9.
    /// </summary>
    public static int AttitudeRoundTripCheck()
    {
        int bad = 0;
        double worst = 0, worstRebase = 0, oldAt5010 = double.NaN;
        var a = Model();
        // Falling vertically, steeply, shallow and climbing a little; across, along and against the bearing.
        double[][] states =
        [
            [0, 0, 5_000, 0, 0, -80],
            [1_000, -500, 12_000, 150, 40, -300],
            [-3_000, 2_000, 30_000, 900, -200, -250],
            [0, 0, 20_000, -400, 300, 30],
        ];
        (double A, double B, double P)[] controls =
        [
            (50, 10, 0), (50, 20, 0), (30, 20, 15), (55, 45, 0), (49.8, 9.7, 17.2), (-20, -30, -80), (0, 40, 120), (35, 0, -170), (0, 0, 0),
        ];
        foreach (double bearingDeg in new[] { 0.0, 37.0, -120.0 })
        {
            var m = Model(bearingX: Math.Cos(bearingDeg * Deg), bearingY: Math.Sin(bearingDeg * Deg));
            foreach (double turnDeg in new[] { 5.0, 60.0 })
            {
                var other = Model(bearingX: Math.Cos((bearingDeg + turnDeg) * Deg), bearingY: Math.Sin((bearingDeg + turnDeg) * Deg));
                foreach (double[] x in states)
                    foreach (var (ad, bd, pd) in controls)
                    {
                        double al = ad * Deg, be = bd * Deg, ps = pd * Deg;
                        if (!m.Axes(x, al, be, ps, out V3 n, out V3 s, out V3 b, out _) || !m.AttitudeOf(x, n, s, b, out double ra, out double rb, out double rp))
                        {
                            bad++;
                            continue;
                        }
                        double err = Math.Max(Math.Abs(ra - al), Math.Max(Math.Abs(rb - be), Math.Abs(Math.IEEERemainder(rp - ps, 2 * Math.PI))));
                        worst = Math.Max(worst, err);
                        double psiOther = m.PsiIn(other, x, al, be, ps);
                        if (!other.Axes(x, al, be, psiOther, out V3 n2, out _, out V3 b2, out _))
                        {
                            bad++;
                            continue;
                        }
                        worstRebase = Math.Max(worstRebase, Math.Max((n2 - n).Length, (b2 - b).Length));
                    }
            }
        }
        // The old measure at (50, 10, 0) falling vertically: the reference nose at zero angles against the nose projected across the airflow.
        {
            double[] x = states[0];
            if (a.Axes(x, 50 * Deg, 10 * Deg, 0, out V3 n, out _, out _, out double speed) && a.Axes(x, 0, 0, 0, out V3 n0, out _, out _, out _))
            {
                V3 f = new V3(x[3], x[4], x[5]) / speed;
                V3 np = n - f * V3.Dot(n, f);
                oldAt5010 = Math.Atan2(V3.Dot(V3.Cross(n0, np), f), V3.Dot(n0, np)) / Deg;
            }
        }
        // A plan's yaw re-based node by node flies the same attitudes under the turned bearing.
        var plan = new BellyflopPlan
        {
            StartTime = 0, Sigma = 30, Converged = true, Iterations = 1, MaxDefect = 0, MissM = 0, SolveMs = 0, Cold = true,
            X = new double[,] { { 0, 0, 9_000, 120, 30, -200 }, { 3_000, 700, 4_000, 60, 10, -120 }, { 4_000, 900, 500, 5, 2, -80 } },
            U = new double[,] { { 50 * Deg, 10 * Deg, 20 * Deg }, { 30 * Deg, -15 * Deg, 40 * Deg }, { 0, 5 * Deg, 44 * Deg } },
        };
        var turned = Model(bearingX: Math.Cos(8 * Deg), bearingY: Math.Sin(8 * Deg));
        BellyflopPlan rebased = plan.YawIn(a, turned);
        double worstPlan = 0;
        var xk = new double[6];
        for (int k = 0; k < plan.Nodes; k++)
        {
            for (int j = 0; j < 6; j++) xk[j] = plan.X[k, j];
            if (!a.Axes(xk, plan.U[k, 0], plan.U[k, 1], plan.U[k, 2], out V3 n, out _, out V3 b, out _)
                || !turned.Axes(xk, rebased.U[k, 0], rebased.U[k, 1], rebased.U[k, 2], out V3 n2, out _, out V3 b2, out _))
            {
                bad++;
                continue;
            }
            worstPlan = Math.Max(worstPlan, Math.Max((n2 - n).Length, (b2 - b).Length));
        }
        bool same = ReferenceEquals(plan.YawIn(a, Model()), plan);
        bool ok = bad == 0 && worst <= 1e-9 && worstRebase <= 1e-9 && worstPlan <= 1e-9 && same && Math.Abs(oldAt5010) > 1.0;
        Console.WriteLine(FormattableString.Invariant(
            $"  {(ok ? "ok  " : "FAIL")} attitude round trip (Axes then AttitudeOf): worst {worst:E1} rad (the old measure read {oldAt5010:F2} deg of yaw at 50 deg pitch, 10 bank, 0 yaw); re-based into a turned bearing, same nose and belly to {worstRebase:E1}, a plan's nodes to {worstPlan:E1}; same bearing kept as is {same}"));
        return ok ? 0 : 1;
    }

    /// <summary>
    /// The landing's plans as the planner gave them before BellyflopConfig.YawRefDeg existed (DefaultPlanFingerprint, run on the planner of e8a10520 on the developer's
    /// machine, Clarabel backend with build/native's clarabel_c.dll; without the native library the same commit gives 0x05B951C2E44E1118, a cold plan 1079 m off): a
    /// reference of 0 must plan exactly that. The solver's floating point can differ on another machine or native build; there, run the fingerprint on that commit's
    /// planner again before reading a mismatch as a change.
    /// </summary>
    const ulong DefaultPlanBeforeYawRef = 0x888723890F13B7FEUL;

    /// <summary>
    /// A CATCH'S YAW REFERENCE (BellyflopConfig.YawRefDeg): a landing (the reference at its default, 0) plans to the bit as the planner did before the reference existed
    /// (DefaultPlanBeforeYawRef). At 44 deg, the 2026-11-29 catches' (the rails 44 deg off the bearing to the tower), and at -44 and 80, closed loops re-planned every 2 s
    /// warm in air 10 % denser and drag 5 % weaker than planned must still land within 500 m and turn early: the yaw within 5 deg of the reference, and the pin line (the
    /// span, a Starship's wing line) within 5 deg of the line the reference lays it on, by 45 s before the ground (where touchdown's standby starts) and at the end. From
    /// Mach 3 at 30 km, and from the 10:50 in-game take-over (Mach 0.46 at 16.6 km, pitch 36 deg, 70 deg down), where the fall is not yet vertical and the yaw alone does
    /// not lay the pins on the rails.
    /// </summary>
    static int YawRefCheck()
    {
        int bad = 0;
        var (hash, sigma, miss0) = DefaultPlanFingerprint();
        bool same = hash == DefaultPlanBeforeYawRef;
        if (!same) bad++;
        Console.WriteLine(FormattableString.Invariant(
            $"  {(same ? "ok  " : "FAIL")} a landing (no yaw reference) plans to the bit as before the reference existed: 0x{hash:X16} against 0x{DefaultPlanBeforeYawRef:X16} (cold plan {sigma:F1} s, {miss0:F0} m)"));

        var model = Model();
        double alpha0 = 50 * Deg;
        double fall = new BellyflopPlanner().Solve(model, new BellyflopConfig { MissWeight = 0.0, ColdIterations = 1 }, HandOver(0, 0, 3.0, 30_000.0), 0.0, alpha0, 0, 0, null) is { Plan: { } pr } ? pr.X[pr.Nodes - 1, 0] : 20_000.0;
        double[] x0 = HandOver(fall + 1000.0, 500.0, 3.0, 30_000.0);
        foreach (double refDeg in new[] { 44.0, -44.0, 80.0 })
            bad += YawRefLoop("Mach 3, 30 km", model, x0, alpha0, refDeg);

        // The 10:50 take-over: Mach 0.46 at 16.6 km, the belly's pitch 36 deg, the path 70 deg down.
        double gamma = -70 * Deg, v = 0.46 * 340.0, alphaGame = 36 * Deg;
        double[] xGame = [0.0, 0.0, 16_600.0, v * Math.Cos(gamma), 0.0, v * Math.Sin(gamma)];
        double fallGame = new BellyflopPlanner().Solve(model, new BellyflopConfig { MissWeight = 0.0, ColdIterations = 1 }, xGame, 0.0, alphaGame, 0, 0, null) is { Plan: { } pg } ? pg.X[pg.Nodes - 1, 0] : 3_000.0;
        xGame[0] = -(fallGame + 300.0);
        xGame[1] = -200.0;
        bad += YawRefLoop("the 10:50 take-over", model, xGame, alphaGame, 44.0);
        return bad;
    }

    /// <summary>One closed loop of YawRefCheck; 1 when it fails.</summary>
    static int YawRefLoop(string from, BellyflopModel model, double[] x0, double alpha0, double refDeg)
    {
        Span<double> k1 = stackalloc double[6], k2 = stackalloc double[6], k3 = stackalloc double[6], k4 = stackalloc double[6], xt = stackalloc double[6];
        var c = AdvancedFlightComputer.Features.Guidance.BellyflopExperiment.Apply(new BellyflopConfig());
        c.YawRefDeg = refDeg;
        var truth = Model(1.10, 0.95);
        // The line the reference lays the span on, falling vertically along the bearing (+x): the nose at -ref, the span 90 deg clockwise of it.
        double line = (-refDeg - 90.0) * Deg;
        double[] x = (double[])x0.Clone();
        var planner = new BellyflopPlanner();
        BellyflopPlan? plan = null;
        double t = 0, nextPlan = 0, a = alpha0, b = 0, y = 0;
        int solves = 0, refused = 0;
        double within = double.NaN, withinAlt = double.NaN, pinWithin = double.NaN, pinWithinAlt = double.NaN, bMax = 0, pinStart = double.NaN;
        var log = new List<(double T, double Yaw, double Pin)>();
        const double dt = 0.05;
        while (truth.Altitude(x) > 0 && t < 900)
        {
            if (t >= nextPlan)
            {
                double flownMiss = plan != null ? BellyflopPlanner.ShotMiss(model, c, x, t, a, b, y, plan) : double.PositiveInfinity;
                var res = planner.Solve(model, c, x, t, a, b, y, plan);
                solves++;
                if (res.Plan != null && (res.Plan.Converged || res.Plan.MissM < flownMiss)) plan = res.Plan;
                if (res.Plan == null || !res.Plan.Converged) refused++;
                nextPlan = t + 2.0;
            }
            if (plan != null)
            {
                var (pa, pb, py) = plan.ControlAt(t);
                double step = c.AngleRateDegS * Deg * dt;
                a += Math.Clamp(pa - a, -step, step); b += Math.Clamp(pb - b, -step, step);
                y += Math.Clamp(py - y, -c.YawRateDegS * Deg * dt, c.YawRateDegS * Deg * dt);
            }
            // The pin line's heading off the line, deg, modulo a half turn (either end of the pins).
            double pin = truth.Axes(x, a, b, y, out _, out V3 span, out _, out _) && Math.Sqrt(span.X * span.X + span.Y * span.Y) > 0.2
                ? Math.Abs(Math.Asin(Math.Sin(Math.Atan2(span.Y, span.X) - line))) / Deg : 90.0;
            if (double.IsNaN(pinStart)) pinStart = pin;
            if (Math.Abs(y / Deg - refDeg) <= 5.0) { if (double.IsNaN(within)) { within = t; withinAlt = truth.Altitude(x); } }
            else within = withinAlt = double.NaN;
            if (pin <= 5.0) { if (double.IsNaN(pinWithin)) { pinWithin = t; pinWithinAlt = truth.Altitude(x); } }
            else pinWithin = pinWithinAlt = double.NaN;
            if (t > 10) bMax = Math.Max(bMax, Math.Abs(b));
            log.Add((t, y, pin));
            truth.Derivative(x, a, b, y, k1);
            for (int j = 0; j < 6; j++) xt[j] = x[j] + 0.5 * dt * k1[j];
            truth.Derivative(xt, a, b, y, k2);
            for (int j = 0; j < 6; j++) xt[j] = x[j] + 0.5 * dt * k2[j];
            truth.Derivative(xt, a, b, y, k3);
            for (int j = 0; j < 6; j++) xt[j] = x[j] + dt * k3[j];
            truth.Derivative(xt, a, b, y, k4);
            for (int j = 0; j < 6; j++) x[j] += dt / 6 * (k1[j] + 2 * k2[j] + 2 * k3[j] + k4[j]);
            t += dt;
        }
        double miss = Math.Sqrt(x[0] * x[0] + x[1] * x[1]);
        var standby = log.LastOrDefault(e => e.T <= t - 45.0);
        double pinEnd = log.Count > 0 ? log[^1].Pin : 90.0;
        bool ok = plan != null && miss <= 500 && Math.Abs(y / Deg - refDeg) <= 5.0 && Math.Abs(standby.Yaw / Deg - refDeg) <= 5.0 && standby.Pin <= 5.0 && pinEnd <= 5.0;
        Console.WriteLine(FormattableString.Invariant(
            $"  {(ok ? "ok  " : "FAIL")} yaw reference {refDeg:F0} deg from {from}, closed loop: lands {miss:F0} m off after {t:F0} s; {solves} solves, {refused} refused; yaw {standby.Yaw / Deg:F1} deg 45 s before the ground, {y / Deg:F1} at the end, within 5 deg from {within:F0} s ({withinAlt / 1000:F1} km) on; pins {pinStart:F1} deg off the line at the start, {standby.Pin:F1} 45 s before the ground, {pinEnd:F1} at the end, within 5 deg from {pinWithin:F0} s ({pinWithinAlt / 1000:F1} km) on; |bank| {bMax / Deg:F1} deg after 10 s"));
        return ok ? 0 : 1;
    }

    static int ShrinkingSigmaCheck()
    {
        var model = Model();
        var cfg = new BellyflopConfig { PitchUpMaxDeg = 35.0, AngleMaxDeg = 20.0, BankMaxDeg = 25.0 };
        // Start well above PitchUpMaxDeg (65 deg) so shortening sigma must stay primal feasible against rate limits.
        double[] x0 = HandOver(45_000.0, 2_000.0, 4.0, 32_000.0);
        var res = new BellyflopPlanner().Solve(model, cfg, x0, 0.0, 65.0 * Deg, 35.0 * Deg, 0.0, null);
        bool ok = res.Plan != null && res.Plan.Converged && res.Plan.MissM <= 100.0;
        Console.WriteLine(FormattableString.Invariant(
            $"  {(ok ? "ok  " : "FAIL")} shrinking-sigma steep hand-over (alpha 65 deg > 35 deg limit): converged {res.Plan?.Converged}, miss {res.Plan?.MissM ?? double.NaN:F1} m, defect {res.Plan?.MaxDefect ?? double.NaN:F4}, sigma {res.Plan?.Sigma ?? double.NaN:F1} s"));
        return ok ? 0 : 1;
    }

    /// <summary>
    /// The 2026-11-23 take-over: Mach 5 at 38 km, level, at the entry's 50 deg of pitch and its 63 deg of bank (bellyflop's yaw), the site beyond the flat fall and 10 km to the side, in air whose force is 15 % short of the model's (the 0.8 measured transonic). Closed loop, re-planned every 2 s warm; the horizontal distance to the site as the craft passes 12, 8 and 4 km says whether the miss is taken out while there is speed to, and the end within 500 m passes.
    /// </summary>
    static int FlightLike()
    {
        int bad = 0;
        var cfg = AdvancedFlightComputer.Features.Guidance.BellyflopExperiment.Apply(new BellyflopConfig());
        if (double.TryParse(Environment.GetEnvironmentVariable("AFC_BF_CROSS"), System.Globalization.CultureInfo.InvariantCulture, out double cw)) cfg.CrossWeight = cw;
        Lateral(cfg);
        var model = Model();
        double a0 = 50 * Deg, y0 = 63 * Deg;
        double fall = new BellyflopPlanner().Solve(model, new BellyflopConfig { MissWeight = 0.0, ColdIterations = 1 }, HandOver(0, 0, 5.0, 38_000.0), 0.0, a0, 0, 0, null) is { Plan: { } pr } ? pr.X[pr.Nodes - 1, 0] : 70_000.0;
        foreach (var (name, down, cross, yaw) in new[] { ("18 km beyond the fall, 10 km beside, banked 63", 18_000.0, 10_000.0, y0), ("18 km beyond, 10 km beside, the other way", 18_000.0, -10_000.0, y0), ("flat fall, 10 km beside, wings level", 0.0, 10_000.0, 0.0), ("28 km beyond, 20 km beside (harness, 2026-11-23)", 28_000.0, 20_000.0, 0.0), ("10 km short, 14 km beside (the edge of reach, as the harness 2026-11-24)", -10_000.0, 14_000.0, 0.0), ("15 km short, 10 km beside", -15_000.0, 10_000.0, 0.0) })
        {
            var truth = Model(1.0, 0.85);
            double[] x = HandOver(fall + down, cross, 5.0, 38_000.0);
            var planner = new BellyflopPlanner();
            BellyflopPlan? plan = null;
            double t = 0, nextPlan = 0, a = a0, b = 0, y = yaw;
            int solves = 0, refused = 0;
            var at = new Dictionary<int, double>();
            double yaw30 = double.NaN, cross30 = double.NaN, cross60 = double.NaN, cross120 = double.NaN;
            // The furthest the craft gets past the site along the bearing (+x), m: the falling leaf (BellyflopConfig.LateralConeDeg).
            double past = 0;
            const double dt = 0.05;
            Span<double> k1 = stackalloc double[6], k2 = stackalloc double[6], k3 = stackalloc double[6], k4 = stackalloc double[6], xt = stackalloc double[6];
            while (truth.Altitude(x) > 0 && t < 900)
            {
                if (t >= nextPlan)
                {
                    // As the mode flies it: a converged plan, or a refused one that lands nearer than the plan flown would from here.
                    double flownMiss = plan != null ? BellyflopPlanner.ShotMiss(model, cfg, x, t, a, b, y, plan) : double.PositiveInfinity;
                    var res = planner.Solve(model, cfg, x, t, a, b, y, plan);
                    solves++;
                    if (res.Plan != null && (res.Plan.Converged || res.Plan.MissM < flownMiss)) plan = res.Plan;
                    if (res.Plan == null || !res.Plan.Converged) refused++;
                    nextPlan = t + 2.0;
                }
                if (plan != null)
                {
                    var (pa, pb, py) = plan.ControlAt(t);
                    double step = cfg.AngleRateDegS * Deg * dt;
                    a += Math.Clamp(pa - a, -step, step); b += Math.Clamp(pb - b, -step, step);
                    y += Math.Clamp(py - y, -cfg.YawRateDegS * Deg * dt, cfg.YawRateDegS * Deg * dt);
                }
                if (double.IsNaN(yaw30) && t >= 30) { yaw30 = y; cross30 = x[1]; }
                if (double.IsNaN(cross60) && t >= 60) cross60 = x[1];
                if (double.IsNaN(cross120) && t >= 120) cross120 = x[1];
                past = Math.Max(past, x[0]);
                foreach (int km in new[] { 12, 8, 4 })
                    if (!at.ContainsKey(km) && truth.Altitude(x) <= km * 1000.0)
                        at[km] = Math.Sqrt(x[0] * x[0] + x[1] * x[1]);
                truth.Derivative(x, a, b, y, k1);
                for (int j = 0; j < 6; j++) xt[j] = x[j] + 0.5 * dt * k1[j];
                truth.Derivative(xt, a, b, y, k2);
                for (int j = 0; j < 6; j++) xt[j] = x[j] + 0.5 * dt * k2[j];
                truth.Derivative(xt, a, b, y, k3);
                for (int j = 0; j < 6; j++) xt[j] = x[j] + dt * k3[j];
                truth.Derivative(xt, a, b, y, k4);
                for (int j = 0; j < 6; j++) x[j] += dt / 6 * (k1[j] + 2 * k2[j] + 2 * k3[j] + k4[j]);
                t += dt;
            }
            double miss = Math.Sqrt(x[0] * x[0] + x[1] * x[1]);
            bool ok = miss <= 500 && plan != null;
            if (!ok) bad++;
            Console.WriteLine(FormattableString.Invariant(
                $"  {(ok ? "ok  " : "FAIL")} {name}: lands {miss,5:F0} m off after {t:F0} s; {solves} solves, {refused} refused; off the site {at.GetValueOrDefault(12, double.NaN) / 1000:F2} / {at.GetValueOrDefault(8, double.NaN) / 1000:F2} / {at.GetValueOrDefault(4, double.NaN) / 1000:F2} km at 12 / 8 / 4 km up; yaw {yaw30 / Deg:F0} deg at 30 s; across {cross30 / 1000:F1} / {cross60 / 1000:F1} / {cross120 / 1000:F1} km at 30 / 60 / 120 s; past the site {past:F0} m at most"));
        }
        return bad;
    }

    /// <summary>
    /// The same fall flown along +x and along +y, on a still body: the plan must not care which way the site frame is turned. The crossrange term priced the frame's y axis, not the bearing's, until 2026-11-24; every other check flies along +x, where the two are one.
    /// </summary>
    static int BearingCheck()
    {
        var cfg = AdvancedFlightComputer.Features.Guidance.BellyflopExperiment.Apply(new BellyflopConfig());
        double[] xa = HandOver(0, 0, 4.0, 32_000.0);
        double fall = new BellyflopPlanner().Solve(Model(spin: false), new BellyflopConfig { MissWeight = 0.0, ColdIterations = 1 }, xa, 0.0, 50 * Deg, 0, 0, null) is { Plan: { } pr } ? pr.X[pr.Nodes - 1, 0] : 40_000.0;
        double[] x = HandOver(fall + 3000.0, 6000.0, 4.0, 32_000.0);
        double[] xr = [-x[1], x[0], x[2], -x[4], x[3], x[5]];   // turned 90 deg about the vertical
        var a = new BellyflopPlanner().Solve(Model(spin: false), cfg, x, 0.0, 50 * Deg, 0, 0, null).Plan;
        var b = new BellyflopPlanner().Solve(Model(bearingX: 0.0, bearingY: 1.0, spin: false), cfg, xr, 0.0, 50 * Deg, 0, 0, null).Plan;
        if (a == null || b == null) { Console.WriteLine("  FAIL bearing: no plan"); return 1; }
        int mid = a.Nodes / 2;
        // b's +y is a's +x, and b's -x is a's +y.
        double crossA = a.X[mid, 1], crossB = -b.X[mid, 0];
        bool ok = a.Converged && b.Converged && Math.Abs(crossA - crossB) < 50 && Math.Abs(a.Sigma - b.Sigma) < 1.0;
        Console.WriteLine(FormattableString.Invariant(
            $"  {(ok ? "ok  " : "FAIL")} bearing along +x and +y, 3 km beyond, 6 km beside: across {crossA / 1000:F2} / {crossB / 1000:F2} km halfway, {a.Sigma:F1} / {b.Sigma:F1} s"));
        return ok ? 0 : 1;
    }

    /// <summary>AFC_BF_LATERAL overrides the lateral approach cone's half-angle, deg (0 off), to compare against.</summary>
    static void Lateral(BellyflopConfig cfg)
    {
        if (double.TryParse(Environment.GetEnvironmentVariable("AFC_BF_LATERAL"), System.Globalization.CultureInfo.InvariantCulture, out double deg)) cfg.LateralConeDeg = deg;
    }

    static int RunFrom(double mach, double altitude, bool glide)
    {
        double[] HandOver(double d, double c) => BellyflopCheck.HandOver(d, c, mach, altitude);
        int bad = 0;
        var cfg = AdvancedFlightComputer.Features.Guidance.BellyflopExperiment.Apply(new BellyflopConfig());
        Lateral(cfg);
        var model = Model();
        double alpha0 = 50 * Deg;

        // Where the craft falls flying belly-first from the hand-over: the site's distance a plan can reach either side of it.
        var probe = new BellyflopPlanner().Solve(model, new BellyflopConfig { MissWeight = 0.0, ColdIterations = 1 }, HandOver(0, 0), 0.0, alpha0, 0, 0, null);
        double fall = probe.Plan != null ? probe.Plan.X[probe.Plan.Nodes - 1, 0] : double.NaN;
        Console.WriteLine(FormattableString.Invariant($"  belly-first fall: {fall / 1000:F1} km downrange (seed, before any shaping)"));

        var cases = glide
            ? new[] { ("20 km beyond the fall", 20_000.0, 0.0), ("50 km beyond", 50_000.0, 0.0), ("80 km beyond", 80_000.0, 0.0), ("100 km beyond, 10 km beside", 100_000.0, 10_000.0), ("on the fall", 0.0, 0.0) }
            : null;
        foreach (var (name, down, cross) in cases ?? new[]
                 {
                     ("on the fall", 0.0, 0.0), ("2 km short", -2000.0, 0.0), ("3 km long", 3000.0, 0.0),
                     ("2 km beside", 0.0, 2000.0), ("4 km long, 2 km beside", 4000.0, 2000.0),
                     ("5 km beside (first flight)", 0.0, 5000.0), ("8 km short", -8000.0, 0.0), ("8 km long", 8000.0, 0.0),
                     ("15 km short", -15000.0, 0.0), ("15 km long", 15000.0, 0.0), ("10 km beside", 0.0, 10000.0), ("20 km beside", 0.0, 20000.0),
                 })
        {
            double[] x0 = HandOver(fall + down, cross);
            var res = new BellyflopPlanner().Solve(model, cfg, x0, 0.0, alpha0, 0, 0, null);
            var p = res.Plan;
            if (p == null) { Console.WriteLine($"  FAIL {name}: no plan ({res.Why})"); bad++; continue; }
            double aMax = 0, bMax = 0, yMax = 0;
            for (int k = 1; k < p.Nodes; k++)
            {
                aMax = Math.Max(aMax, Math.Abs(p.U[k, 0])); bMax = Math.Max(bMax, Math.Abs(p.U[k, 1])); yMax = Math.Max(yMax, Math.Abs(p.U[k, 2]));
            }
            bool ok = p.Converged;
            // The wide cases probe the reach and report it; a miss there is not a failure.
            bool wide = Math.Abs(down) > 5000 || Math.Abs(cross) > 4000;
            if (!ok && !wide) bad++;
            Console.WriteLine(FormattableString.Invariant(
                $"  {(ok ? "ok  " : wide ? "out " : "FAIL")} cold, {name,-24}: miss {p.MissM,6:F0} m, defect {p.MaxDefect:F3}, {p.Iterations} it, {p.SolveMs,5:F0} ms, {p.Sigma,5:F0} s; |pitch| {aMax / Deg,4:F1} |bank| {bMax / Deg,4:F1} |yaw| {yMax / Deg,4:F1} deg{(ok ? "" : "  " + res.Why)}"));
        }

        // Closed loop: denser air, weaker drag; re-plan every 2 s warm from the true state and the angles flown.
        var loops = glide
            ? new[] { ("closed loop, 60 km beyond the fall, 5 km beside", 60_000.0, 5000.0), ("closed loop, 100 km beyond", 100_000.0, 0.0) }
            : new[] { ("closed loop, 3 km long, 1.5 km beside", 3000.0, 1500.0), ("closed loop, 2 km short", -2000.0, 0.0) };
        foreach (var (name, down, cross) in loops)
        {
            var truth = Model(1.10, 0.95);
            double[] x = HandOver(fall + down, cross);
            var planner = new BellyflopPlanner();
            BellyflopPlan? plan = null;
            double t = 0, nextPlan = 0, a = alpha0, b = 0, y = 0;
            int solves = 0, refused = 0;
            double worstMs = 0, aMax = 0, bMax = 0, gMax = 0, qMax = 0, past = 0;
            const double dt = 0.05;
            Span<double> k1 = stackalloc double[6], k2 = stackalloc double[6], k3 = stackalloc double[6], k4 = stackalloc double[6], xt = stackalloc double[6];
            while (truth.Altitude(x) > 0 && t < 900)
            {
                if (t >= nextPlan)
                {
                    var res = planner.Solve(model, cfg, x, t, a, b, y, plan);
                    solves++;
                    if (res.Plan != null && res.Plan.Converged) { plan = res.Plan; worstMs = Math.Max(worstMs, plan.SolveMs); }
                    else refused++;
                    nextPlan = t + 2.0;
                }
                if (plan != null)
                {
                    var (pa, pb, py) = plan.ControlAt(t);
                    // The attitude follows the plan at the flaps' rate.
                    double step = cfg.AngleRateDegS * Deg * dt;
                    a += Math.Clamp(pa - a, -step, step); b += Math.Clamp(pb - b, -step, step);
                    y += Math.Clamp(py - y, -cfg.YawRateDegS * Deg * dt, cfg.YawRateDegS * Deg * dt);
                }
                if (t > 10) { aMax = Math.Max(aMax, Math.Abs(a)); bMax = Math.Max(bMax, Math.Abs(b)); }
                past = Math.Max(past, x[0]);
                if (truth.AirForce(x, a, b, y, out double fx, out double fy, out double fz))
                    gMax = Math.Max(gMax, Math.Sqrt(fx * fx + fy * fy + fz * fz) / truth.Mass / 9.81);
                double vNow = Math.Sqrt(x[3] * x[3] + x[4] * x[4] + x[5] * x[5]);
                qMax = Math.Max(qMax, 0.5 * truth.Density(truth.Altitude(x)) * truth.DensityScale * vNow * vNow);
                truth.Derivative(x, a, b, y, k1);
                for (int j = 0; j < 6; j++) xt[j] = x[j] + 0.5 * dt * k1[j];
                truth.Derivative(xt, a, b, y, k2);
                for (int j = 0; j < 6; j++) xt[j] = x[j] + 0.5 * dt * k2[j];
                truth.Derivative(xt, a, b, y, k3);
                for (int j = 0; j < 6; j++) xt[j] = x[j] + dt * k3[j];
                truth.Derivative(xt, a, b, y, k4);
                for (int j = 0; j < 6; j++) x[j] += dt / 6 * (k1[j] + 2 * k2[j] + 2 * k3[j] + k4[j]);
                t += dt;
            }
            double miss = Math.Sqrt(x[0] * x[0] + x[1] * x[1]);
            double vEnd = Math.Sqrt(x[3] * x[3] + x[4] * x[4] + x[5] * x[5]);
            bool ok = miss <= 500 && plan != null;
            if (!ok) bad++;
            Console.WriteLine(FormattableString.Invariant(
                $"  {(ok ? "ok  " : "FAIL")} {name}: lands {miss,5:F0} m from the site at {vEnd:F0} m/s after {t:F0} s; {solves} solves, {refused} refused, worst {worstMs:F0} ms; |pitch| {aMax / Deg:F1} |bank| {bMax / Deg:F1} deg after 10 s; load {gMax:F2} g, q {qMax / 1000:F1} kPa at most; past the site {past:F0} m at most"));
        }
        return bad;
    }

    /// <summary>
    /// A landing's bellyflop plans, hashed to the bit (FNV-1a over every node's state and control, the flight time, the miss and the iterations): a cold solve from the
    /// YawRefCheck hand-over, a warm re-solve from its plan 10 s on, and a cold solve begun 30 deg yawed. YawRefCheck holds it against the hash the planner gave before
    /// BellyflopConfig.YawRefDeg existed (DefaultPlanBeforeYawRef).
    /// </summary>
    internal static (ulong Hash, double Sigma, double Miss) DefaultPlanFingerprint()
    {
        var model = Model();
        var cfg = AdvancedFlightComputer.Features.Guidance.BellyflopExperiment.Apply(new BellyflopConfig());
        double alpha0 = 50 * Deg;
        double fall = new BellyflopPlanner().Solve(model, new BellyflopConfig { MissWeight = 0.0, ColdIterations = 1 }, HandOver(0, 0, 3.0, 30_000.0), 0.0, alpha0, 0, 0, null) is { Plan: { } pr } ? pr.X[pr.Nodes - 1, 0] : 20_000.0;
        double[] x0 = HandOver(fall + 1000.0, 500.0, 3.0, 30_000.0);
        var cold = new BellyflopPlanner().Solve(model, cfg, x0, 0.0, alpha0, 0, 0, null).Plan;
        ulong h = 14695981039346656037UL;
        void Mix(double v) { ulong b = (ulong)BitConverter.DoubleToInt64Bits(v); for (int i = 0; i < 8; i++) { h ^= (b >> (8 * i)) & 0xFF; h *= 1099511628211UL; } }
        void MixPlan(BellyflopPlan? p)
        {
            if (p == null) { Mix(double.NaN); return; }
            Mix(p.Sigma); Mix(p.MissM); Mix(p.Iterations); Mix(p.Converged ? 1 : 0);
            for (int k = 0; k < p.Nodes; k++)
            {
                for (int i = 0; i < p.U.GetLength(1); i++) Mix(p.U[k, i]);
                for (int i = 0; i < p.X.GetLength(1); i++) Mix(p.X[k, i]);
            }
        }
        MixPlan(cold);
        if (cold != null)
        {
            var x10 = new double[BellyflopModel.NX];
            cold.StateAt(10.0, x10);
            var (a, b, y) = cold.ControlAt(10.0);
            MixPlan(new BellyflopPlanner().Solve(model, cfg, x10, 10.0, a, b, y, cold).Plan);
        }
        MixPlan(new BellyflopPlanner().Solve(model, cfg, x0, 0.0, alpha0, 0, 30 * Deg, null).Plan);
        return (h, cold?.Sigma ?? double.NaN, cold?.MissM ?? double.NaN);
    }
}
