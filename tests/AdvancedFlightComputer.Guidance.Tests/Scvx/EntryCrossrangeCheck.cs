using AdvancedFlightComputer.Guidance.Scvx.OrbitalEntry;
using static OrbitalEntryCrossCheck;

/// <summary>
/// --entry-crossrange: THE CROSSRANGE SETS THE RANGE (EntryCrossrange, 2026-12-10).
///
/// 1. THE REACH. EntryCrossrange.Reach's one-sided crossrange from a start of the air, against a 3-D point mass over the turning Earth (OrbitalEntryCrossCheck.Truth) flown from the same state at the same bank, always to the same side, to the hand-over energy. Both sides: the planet's turn helps one and costs the other. Gated: within 15 % (or 20 km).
/// 2. THE FLIGHT. A starship-like craft from a 140 km interface, the site put where the aim puts it at 0-450 km across, flown with the planner and tracker in the loop as OrbitalEntry flies them: as it was (the corridor's long edge at PLAN MIN BANK, no floor) and with the crossrange's floor (each re-solve sized from the crossrange off the track, the aim at the middle of the corridor flown at it). With the craft as modelled by default; AFC_XR_LD flies it with less L/D than the aim thought (the planner learns it in the air, as the L/D scale does), and AFC_XR_FRACTION aims it further into the corridor, as the 17:45 flight met the air at 0.75. Reported: the miss at the hand-over along and across the track, the heading error there, the time the tracker spent at its top (lift-up, or the floor), the floor at the start. Reported, not gated: the planner refuses many re-solves on these synthetic crafts with or without the floor, the same as --orbital-entry's L/D x0.92 cases. AFC_XR_CROSS (km, + left), AFC_XR_LD, AFC_XR_MARGIN and AFC_XR_FRACTION (AIM IN CORRIDOR) choose the cases.
///
/// What this does not run: the aim's search and table (OrbitalEntryAim, AimCrossTable) need the game's orbits; the site is placed by the same steps on the same pieces (Start3D, Corridor, BankFor).
/// </summary>
internal static class EntryCrossrangeCheck
{
    static readonly Craft Ship = new("starship-like L/D 0.59", 120_000, 450, 1.2, 0.59);
    const double IfaceAlt = 140_000, IfaceSpeed = 7_430, IfaceGammaDeg = -0.6, IfaceLatDeg = 27, IfaceHeadingDeg = 85;

    public static int Run(bool verbose)
    {
        var cfg = new EntryConfig { DynamicPressureMax = 16_000, LoadFactorMax = 2.5 };
        if (Environment.GetEnvironmentVariable("AFC_XR_MARGIN") is { Length: > 0 } mg)
            cfg.CrossrangeMargin = double.Parse(mg, System.Globalization.CultureInfo.InvariantCulture);
        Console.WriteLine(FormattableString.Invariant($"  CROSSRANGE MARGIN {cfg.CrossrangeMargin:F2}, AIM IN CORRIDOR {AimFraction:F2}"));
        int fails = ReachCheck(cfg);
        double[] crosses = Environment.GetEnvironmentVariable("AFC_XR_CROSS") is { Length: > 0 } list
            ? list.Split(',').Select(x => double.Parse(x, System.Globalization.CultureInfo.InvariantCulture)).ToArray()
            : [250, -350];
        foreach (double ldTruth in Environment.GetEnvironmentVariable("AFC_XR_LD") is { Length: > 0 } lds ? lds.Split(',').Select(x => double.Parse(x, System.Globalization.CultureInfo.InvariantCulture)).ToArray() : new[] { 1.0 })
        {
            Console.WriteLine(FormattableString.Invariant($"  THE FLIGHT: {Ship.Name}, the craft's L/D {ldTruth:F2} of the model's (aimed on the model's, the planner told in the air)"));
            Console.WriteLine("      cross  floor | aimed at the air  long edge | hand-over: down  cross  hdg err   V m/s  h km | at top s  mean|bank|");
            foreach (double x in crosses)
                foreach (bool floor in new[] { false, true })
                    fails += Fly(cfg, x * 1000.0, ldTruth, floor, verbose);
        }
        Console.WriteLine(fails == 0 ? "PASS entry-crossrange" : $"FAIL entry-crossrange ({fails})");
        return fails == 0 ? 0 : 1;
    }

    /// <summary>Where in the corridor the aim puts the site (AIM IN CORRIDOR): AFC_XR_FRACTION, 0.5 by default; 0.75 is where the 2026-12-10 17:45 flight met the air.</summary>
    static double AimFraction => Environment.GetEnvironmentVariable("AFC_XR_FRACTION") is { Length: > 0 } f ? double.Parse(f, System.Globalization.CultureInfo.InvariantCulture) : 0.5;

    static EntryModel Scaled(EntryModel m, double ld) => ld == 1.0 ? m : m.WithScales(1.0, ld);

    static int ReachCheck(EntryConfig cfg)
    {
        Console.WriteLine("  THE REACH: one-sided crossrange from the start of the air, EntryCrossrange.Reach against the 3-D flight at the same bank");
        var nominal = Model(Ship);
        double lat0 = IfaceLatDeg * Math.PI / 180, psi0 = IfaceHeadingDeg * Math.PI / 180, g0 = IfaceGammaDeg * Math.PI / 180;
        if (Start3D(nominal, cfg, R0 + IfaceAlt, 0, lat0, IfaceSpeed, g0, psi0, -1) is not { } s3) { Console.WriteLine("      the coast never meets the air"); return 1; }
        var mS = nominal.WithRotation(Omega, s3.Lat, s3.Psi);
        double ef = EntryPlanner.FinalEnergy(nominal, cfg);
        int fails = 0;
        foreach (int side in new[] { -1, 1 })
        foreach (double b in new[] { 0.0, 10.0, 20.0, 30.0, 45.0, 60.0 })
        {
            var (towardRad, downRad, psiRad) = EntryCrossrange.Reach(mS, cfg, s3.Start.E, s3.Start.X, b, side);
            double crossRad = -side * towardRad;   // + left
            // The truth: from the start state, bank b to that side all the way.
            double rS = s3.Start.X[0] * R0, gS = s3.Start.X[1];
            double vS = EntryDynamics.Speed(s3.Start.E, s3.Start.X[0]) * nominal.SpeedUnit;
            double[] y = [rS, s3.Lon, s3.Lat, vS, gS, s3.Psi];
            double3 up0 = Up(s3.Lat, s3.Lon), h0 = North(s3.Lat, s3.Lon) * Math.Cos(s3.Psi) + East(s3.Lon) * Math.Sin(s3.Psi);
            double3 left0 = double3.Cross(up0, h0);
            FlyConstant(y, side * b * Math.PI / 180, nominal, ef, cfg);
            double3 upF = Up(y[2], y[1]);
            double flownCross = Math.Asin(Math.Clamp(double3.Dot(upF, left0), -1, 1)) * R0;
            double flownDown = Math.Atan2(double3.Dot(upF, h0), double3.Dot(upF, up0)) * R0;
            double err = crossRad * R0 - flownCross;
            bool ok = Math.Abs(err) <= Math.Max(0.15 * Math.Abs(flownCross), 20_000);
            if (!ok) fails++;
            Console.WriteLine(FormattableString.Invariant(
                $"      {(side < 0 ? "left " : "right")} bank {b,4:F0}: reach {crossRad * R0 / 1000,6:F0} km across, {downRad * R0 / 1000,6:F0} down, heading {psiRad * 180 / Math.PI,5:F1} deg | flown {flownCross / 1000,6:F0} across, {flownDown / 1000,6:F0} down, h {(y[0] - R0) / 1000,5:F1} km{(ok ? "" : "  FAIL")}"));
        }
        foreach (int side in new[] { -1, 1 })
        {
            var (peakM, peakB) = EntryCrossrange.PeakReach(mS, cfg, s3.Start.E, s3.Start.X, -side);
            Console.WriteLine(FormattableString.Invariant($"      the most to the {(side < 0 ? "left " : "right")}: {peakM / 1000:F0} km at {peakB:F0} deg (EntryCrossrange.PeakReach, the aim's limit over AIM CROSSRANGE MARGIN)"));
        }
        return fails;
    }

    /// <summary>The truth at one bank (+ right) until the hand-over energy or the ground floor.</summary>
    static void FlyConstant(double[] y, double bankRad, EntryModel m, double ef, EntryConfig cfg)
    {
        var k1 = new double[6]; var k2 = new double[6]; var k3 = new double[6]; var k4 = new double[6]; var yt = new double[6];
        const double dt = 0.5;
        for (double t = 0; t < 6_000; t += dt)
        {
            double e = EntryDynamics.Energy(y[0] / R0, y[3] / m.SpeedUnit);
            if (e >= ef || y[0] - R0 < cfg.AltitudeFloor) return;
            Step(y, bankRad, m, dt, k1, k2, k3, k4, yt);
        }
    }

    static void Step(double[] y, double bank, EntryModel m, double dt, double[] k1, double[] k2, double[] k3, double[] k4, double[] yt)
    {
        Truth(y, bank, m, k1);
        for (int j = 0; j < 6; j++) yt[j] = y[j] + 0.5 * dt * k1[j];
        Truth(yt, bank, m, k2);
        for (int j = 0; j < 6; j++) yt[j] = y[j] + 0.5 * dt * k2[j];
        Truth(yt, bank, m, k3);
        for (int j = 0; j < 6; j++) yt[j] = y[j] + dt * k3[j];
        Truth(yt, bank, m, k4);
        for (int j = 0; j < 6; j++) y[j] += dt / 6 * (k1[j] + 2 * k2[j] + 2 * k3[j] + k4[j]);
    }

    static int Fly(EntryConfig baseCfg, double crossM, double ldTruth, bool floor, bool verbose)
    {
        var cfg = baseCfg.Clone();
        cfg.CrossrangeMargin = floor ? baseCfg.CrossrangeMargin : 0.0;
        var nominal = Model(Ship);
        var truth = Scaled(nominal, ldTruth);
        double lat0 = IfaceLatDeg * Math.PI / 180, psi0 = IfaceHeadingDeg * Math.PI / 180, g0 = IfaceGammaDeg * Math.PI / 180;
        double r0 = R0 + IfaceAlt;

        // ---- the site where the aim puts it, on the model's L/D ----
        int side = crossM >= 0 ? -1 : 1;
        double tLat = 0, tLon = 0, aimDown = 0, longAt = 0, floorDeg = 0;
        for (int pass = 0; pass < 2; pass++)
        {
            if (Start3D(nominal, cfg, r0, 0, lat0, IfaceSpeed, g0, psi0, side) is not { } s3) { Console.WriteLine("      the 3-D coast never meets the air"); return 1; }
            double3 ups = Up(s3.Lat, s3.Lon), hs = North(s3.Lat, s3.Lon) * Math.Cos(s3.Psi) + East(s3.Lon) * Math.Sin(s3.Psi);
            double3 ls = double3.Cross(ups, hs);
            var mS = nominal.WithRotation(Omega, s3.Lat, s3.Psi);
            var (sh, lo) = EntryPlanner.Corridor(mS, cfg, s3.Start.E, s3.Start.X);
            longAt = lo;
            floorDeg = 0;
            if (floor)
            {
                var need = EntryCrossrange.BankFor(mS, cfg, s3.Start.E, s3.Start.X, crossM);
                floorDeg = need.BankDeg;
                var at = cfg.Clone();
                at.CrossrangeBankDeg = floorDeg;
                longAt = Math.Min(EntryPlanner.Corridor(mS, at, s3.Start.E, s3.Start.X).LongM, lo);
            }
            double a = (sh + AimFraction * (longAt - sh)) / R0, x = crossM / R0;
            aimDown = a * R0;
            double3 site = (ups * Math.Cos(a) + hs * Math.Sin(a)) * Math.Cos(x) + ls * Math.Sin(x);
            tLat = Math.Asin(Math.Clamp(site.Z, -1, 1)); tLon = Math.Atan2(site.Y, site.X);
            int atTop = Geometry(lat0, 0, psi0, tLat, tLon).HeadingErr > 0 ? -1 : 1;
            if (atTop == side) break;
            side = atTop;
        }

        // ---- the flight ----
        double[] y = [r0, 0, lat0, IfaceSpeed, g0, psi0];
        var planner = new EntryPlanner();
        var tracker = new EntryTracker(cfg);
        EntryPlan? plan = null;
        double ef = EntryPlanner.FinalEnergy(nominal, cfg);
        double dt = 0.5, t = 0, nextSolve = 0, atTopS = 0, bankSum = 0, bankN = 0;
        int solves = 0, refused = 0;
        var k1 = new double[6]; var k2 = new double[6]; var k3 = new double[6]; var k4 = new double[6]; var yt = new double[6];
        while (t < 6_000)
        {
            double h = y[0] - R0, vel = y[3];
            double rN = y[0] / R0, vN = vel / nominal.SpeedUnit;
            double e = EntryDynamics.Energy(rN, vN);
            if (e >= ef || h < 5_000) break;
            var geo = Geometry(y[2], y[1], y[5], tLat, tLon);
            double drag = truth.DragAccel(h, vel);
            bool inAir = drag >= cfg.PlanStartDrag;
            // The planner learns the craft's L/D in the air (the L/D scale); before it, the model's.
            var known = inAir ? Scaled(nominal, ldTruth) : nominal;
            if (t >= nextSolve)
            {
                double e0; double[] x0; double cross;
                EntryModel mPlan;
                if (inAir) { e0 = e; x0 = [rN, y[4], geo.Down]; cross = geo.Cross * R0; mPlan = known.WithRotation(Omega, y[2], y[5]); }
                else if (Start3D(known, cfg, y[0], y[1], y[2], vel, y[4], y[5], tracker.Side != 0 ? tracker.Side : (geo.HeadingErr > 0 ? -1 : 1)) is { } s3)
                {
                    var g3 = Geometry(s3.Lat, s3.Lon, s3.Psi, tLat, tLon);
                    e0 = s3.Start.E;
                    x0 = [s3.Start.X[0], s3.Start.X[1], g3.Down < -0.5 * Math.PI ? g3.Down + 2 * Math.PI : g3.Down];
                    cross = g3.Cross * R0;
                    mPlan = known.WithRotation(Omega, s3.Lat, s3.Psi);
                }
                else break;
                var c = cfg.Clone();
                if (cfg.CrossrangeMargin > 0) c.CrossrangeBankDeg = EntryCrossrange.BankFor(mPlan, c, e0, x0, cross).BankDeg;
                var res = planner.Solve(mPlan, c, e0, x0, plan);
                solves++;
                if (res.Plan == null || !res.Plan.Converged)
                {
                    refused++;
                    if (verbose && refused % 10 == 1)
                        Console.WriteLine(FormattableString.Invariant($"        REFUSED at t {t:F0}: {res.Why}; miss {(res.Plan?.TerminalRangeErrorM ?? double.NaN) / 1000:F1} km, defect {res.Plan?.MaxDefect ?? double.NaN:F3}, from {x0[2] * R0 / 1000:F0} km, corridor {(res.Plan?.RangeShortM[0] ?? double.NaN) / 1000:F0}-{(res.Plan?.RangeLongM[0] ?? double.NaN) / 1000:F0}, floor {c.CrossrangeBankDeg:F1}"));
                }
                if (res.Plan != null && (res.Plan.Converged || plan == null)) plan = res.Plan;
                nextSolve = t + (inAir ? 5.0 : 30.0);
            }
            var outp = tracker.Update(new EntryTracker.Input(dt, e, drag, vel * Math.Sin(y[4]), truth.Ld(truth.Mach(h, vel)), Hs, geo.HeadingErr, vN, plan, h < Top, 3.0));
            if (outp.Phase == EntryTracker.Phase.Tracking)
            {
                if (outp.LiftUpLimit) atTopS += dt;
                bankSum += Math.Abs(outp.BankDeg); bankN++;
            }
            Step(y, outp.BankDeg * Math.PI / 180, truth, dt, k1, k2, k3, k4, yt);
            t += dt;
            if (verbose && ((int)(t / dt)) % 120 == 0)
                Console.WriteLine($"        t {t,5:F0}  h {h / 1000,5:F1}  V {vel,5:F0}  bank {outp.BankDeg,6:F1} floor {plan?.CrossrangeBankDeg ?? 0,5:F1}  down {geo.Down * R0 / 1000,6:F0}  x {geo.Cross * R0 / 1000,6:F1}  hdg {geo.HeadingErr * 180 / Math.PI,6:F1}  {outp.Status}");
        }
        var end = Geometry(y[2], y[1], y[5], tLat, tLon);
        Console.WriteLine(FormattableString.Invariant(
            $"      {crossM / 1000,5:F0} {(floor ? FormattableString.Invariant($"{floorDeg,5:F1}") : "  off")} | {aimDown / 1000,16:F0} {longAt / 1000,10:F0} | {end.Down * R0 / 1000,15:F1} {end.Cross * R0 / 1000,6:F1} {end.HeadingErr * 180 / Math.PI,8:F1} {y[3],7:F0} {(y[0] - R0) / 1000,5:F1} | {atTopS,8:F0} {(bankN > 0 ? bankSum / bankN : 0),10:F1}  ({refused}/{solves} refused)"));
        // Not gated: on these synthetic crafts the planner refuses many re-solves with or without the floor (converged, the terminal range 30-140 km off: the same as --orbital-entry's L/D x0.92 failures), so a miss here is as often a stale plan's as the floor's.
        return 0;
    }
}
