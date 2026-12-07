using AdvancedFlightComputer.Guidance.Scvx.OrbitalEntry;


/// <summary>
/// --orbital-entry-cross: the aimed deorbit's prediction of the start of the air against a flight on a TURNING planet, with the site set off the ground track by 0 to 500 km.
///
/// The aim (Modes/OrbitalEntryAim.cs) measures the site from the entry interface: its range along the ground track there and its crossrange, on the great circle the craft is heading along at that moment. It then takes the coast's own along-track range off that range (EntryPlanner.PredictStart, a 2-D coast with the turning body's terms at the interface's latitude and heading) and calls what is left the site's range at the start of the air, the range the entry plans from. Here the same steps are run from one interface state, the site is put where the aim would put it (at mid-corridor, and crossrange off to the left), and a 3-D point mass flies the coast and the entry over a turning, spherical Earth with the planner and tracker in the loop, as the flight does: the range to go is the along-track one, and the heading error the bearing off the ground track.
///
/// Reported per crossrange: the site's range and crossrange at the start of the air as the aim predicted and as flown, whether the flown start was inside the corridor, and the miss at the hand-over (range, crossrange, speed and height). Not gated by default: a tool to see what the aim gets wrong.
/// </summary>
internal static class OrbitalEntryCrossCheck
{
    const double R0 = 6_371_000.0;
    const double Mu = 3.986004418e14;
    const double Omega = 7.2921159e-5;
    const double Rho0 = 1.225, Hs = 7_200.0, Top = 140_000.0, A0 = 340.0;

    sealed record Craft(string Name, double Mass, double Area, double Cd, double Ld);

    static readonly Craft[] Crafts =
    [
        new("starship-like L/D 0.59", 120_000, 450, 1.2, 0.59),
        new("belly-flop L/D 0.35", 100_000, 420, 1.15, 0.35),
    ];

    static EntryModel Model(Craft c) => new()
    {
        BodyRadius = R0, Mu = Mu,
        Density = h => Rho0 * Math.Exp(-h / Hs),
        SpeedOfSound = _ => A0,
        AtmosphereTop = Top,
        DragCoefficient = _ => c.Cd,
        LiftToDrag = _ => c.Ld,
        Mass = c.Mass, ReferenceArea = c.Area,
    };

    /// <summary>One interface state: height, speed over the ground, flight-path angle, latitude, heading from north (deg).</summary>
    sealed record Interface(string Name, double AltM, double SpeedMs, double GammaDeg, double LatDeg, double HeadingDeg);

    static readonly Interface[] Interfaces =
    [
        // As the 2026-12-06 flights: a 28 deg orbit, the interface near the equator heading north-east, and near the top of the orbit heading east.
        new("lat 5 heading 62", 140_000, 7_430, -0.6, 5, 62),
        new("lat 27 heading 85", 140_000, 7_430, -0.6, 27, 85),
    ];

    static readonly double[] CrossKm = [0, 100, 200, 300, 500, -300];

    public static int Run(bool verbose)
    {
        var cfg = new EntryConfig { DynamicPressureMax = 16_000, LoadFactorMax = 2.5 };
        bool quick = Environment.GetEnvironmentVariable("AFC_CROSS_QUICK") is { Length: > 0 };
        int fails = 0;
        foreach (bool aim3D in new[] { false, true })
        {
            Console.WriteLine(aim3D
                ? "  THE AIM IN 3-D (EntryPlanner.PredictStart3D): the site at mid-corridor and the crossrange measured where the plan takes hold"
                : "  THE AIM AS IT WAS (2-D coast from the interface): the site at mid-corridor and the crossrange measured at the interface");
            foreach (var c in Crafts)
                foreach (var i in Interfaces)
                {
                    Console.WriteLine($"  {c.Name}, interface {i.Name} ({i.AltM / 1000:F0} km, {i.SpeedMs:F0} m/s over the ground, {i.GammaDeg:F1} deg):");
                    Console.WriteLine("      cross | aimed at the air: range  cross | flown at the air: range  cross  in corridor | hand-over: range  cross  V m/s  h km | worst bank");
                    foreach (double x in quick ? [0.0, 300.0] : CrossKm)
                        fails += Fly(c, i, cfg, x * 1000.0, aim3D, verbose);
                }
        }
        // Gated: the 3-D aim's start of the air must be where it was aimed, to 25 km (the check's gate) in range and crossrange.
        Console.WriteLine(fails == 0 ? "PASS orbital-entry-cross" : $"FAIL orbital-entry-cross ({fails})");
        return fails == 0 ? 0 : 1;
    }

    // ---- the aim's steps, from the interface ----

    static double3 Up(double lat, double lon) => new(Math.Cos(lat) * Math.Cos(lon), Math.Cos(lat) * Math.Sin(lon), Math.Sin(lat));
    static double3 East(double lon) => new(-Math.Sin(lon), Math.Cos(lon), 0);
    static double3 North(double lat, double lon) => new(-Math.Sin(lat) * Math.Cos(lon), -Math.Sin(lat) * Math.Sin(lon), Math.Cos(lat));

    readonly record struct double3(double X, double Y, double Z)
    {
        public static double3 operator +(double3 a, double3 b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
        public static double3 operator *(double3 a, double k) => new(a.X * k, a.Y * k, a.Z * k);
        public static double Dot(double3 a, double3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
        public static double3 Cross(double3 a, double3 b) => new(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
    }

    /// <summary>The site's range along the ground track (signed, rad), its crossrange (+ left, rad), the heading error (+ left, rad) and the great circle (rad), as the flight measures them.</summary>
    static (double Down, double Cross, double HeadingErr, double Great) Geometry(double lat, double lon, double psi, double tLat, double tLon)
    {
        double cosS = Math.Sin(lat) * Math.Sin(tLat) + Math.Cos(lat) * Math.Cos(tLat) * Math.Cos(tLon - lon);
        double s = Math.Acos(Math.Clamp(cosS, -1, 1));
        double bearing = Math.Atan2(Math.Sin(tLon - lon) * Math.Cos(tLat),
                                    Math.Cos(lat) * Math.Sin(tLat) - Math.Sin(lat) * Math.Cos(tLat) * Math.Cos(tLon - lon));
        double he = Math.IEEERemainder(psi - bearing, 2 * Math.PI);
        double down = Math.Atan2(Math.Sin(s) * Math.Cos(he), Math.Cos(s));
        double cross = Math.Asin(Math.Clamp(Math.Sin(s) * Math.Sin(he), -1, 1));
        return (down, cross, he, s);
    }

    // ---- the truth: a point mass over a turning sphere (Lu 2008 Eqs. 1-6), speed over the ground ----

    /// <summary>y = r, lon, lat, V, gamma, psi (from north, clockwise).</summary>
    static void Truth(double[] y, double bankRad, EntryModel m, double[] dy)
    {
        double r = y[0], lat = y[2], v = Math.Max(y[3], 1.0), g = y[4], psi = y[5];
        double h = r - R0;
        double d = m.DragAccel(h, v);
        double l = d * m.Ld(m.Mach(h, v));
        double grav = Mu / (r * r);
        double cl = Math.Cos(lat), sl = Math.Sin(lat), cg = Math.Cos(g), sg = Math.Sin(g), cp = Math.Cos(psi), sp = Math.Sin(psi);
        dy[0] = v * sg;
        dy[1] = v * cg * sp / (r * cl);
        dy[2] = v * cg * cp / r;
        dy[3] = -d - grav * sg + Omega * Omega * r * cl * (sg * cl - cg * sl * cp);
        dy[4] = (l * Math.Cos(bankRad) + (v * v / r - grav) * cg) / v + 2 * Omega * cl * sp
              + Omega * Omega * r * cl * (cg * cl + sg * cp * sl) / v;
        dy[5] = (l * Math.Sin(bankRad) / cg + v * v / r * cg * sp * Math.Tan(lat)) / v - 2 * Omega * (Math.Tan(g) * cp * cl - sl)
              + Omega * Omega * r / (v * cg) * sp * sl * cl;
    }

    static int Fly(Craft c, Interface i, EntryConfig cfg, double crossM, bool aim3D, bool verbose)
    {
        var nominal = Model(c);
        double lat0 = i.LatDeg * Math.PI / 180, psi0 = i.HeadingDeg * Math.PI / 180, g0 = i.GammaDeg * Math.PI / 180;
        double r0 = R0 + i.AltM;

        // ---- 2. the corridor from one predicted start, as SearchAimedDeparture ----
        var rot0 = nominal.WithRotation(Omega, lat0, psi0);
        var coast = EntryPlanner.PredictStart(rot0, cfg, r0, i.SpeedMs, g0, 0.0);
        if (coast == null) { Console.WriteLine("      the coast never meets the air"); return 1; }
        double coastRad = -coast.Value.X[EntryDynamics.IS];
        var (shortM, longM) = EntryPlanner.Corridor(rot0, cfg, coast.Value.E, coast.Value.X);
        double targetM = 0.5 * (shortM + longM);

        // ---- 3. the site where the aim puts it ----
        double3 up = Up(lat0, 0), head = North(lat0, 0) * Math.Cos(psi0) + East(0) * Math.Sin(psi0);
        double3 left = double3.Cross(up, head);
        double tLat, tLon;
        double aimDownM, aimCrossM;
        if (!aim3D)
        {
            // As it was: target + the 2-D coast's range along the interface's ground track, crossM to the left of it there.
            double a = coastRad + targetM / R0, x = crossM / R0;
            double3 site = (up * Math.Cos(a) + head * Math.Sin(a)) * Math.Cos(x) + left * Math.Sin(x);
            tLat = Math.Asin(Math.Clamp(site.Z, -1, 1)); tLon = Math.Atan2(site.Y, site.X);
            var check = Geometry(lat0, 0, psi0, tLat, tLon);
            aimDownM = (check.Down - coastRad) * R0;
            aimCrossM = check.Cross * R0;
        }
        else
        {
            // In 3-D: the coast flown in inertial axes to where the plan takes hold, the corridor from there, and the site at mid-corridor ahead of that point and crossM to the left of its ground track. The coast's bank goes to the side the tracker will choose, the site's side at the top of the air: tried left for a site to the left, and again the other way if the site then lies on the other side there.
            int side = crossM >= 0 ? -1 : 1;
            tLat = tLon = 0;
            (double Down, double Cross, double HeadingErr, double Great) check = default;
            for (int pass = 0; pass < 2; pass++)
            {
                double3 vRel = (head * Math.Cos(g0) + up * Math.Sin(g0)) * i.SpeedMs;
                double3 rIn = up * r0;
                double3 w = new(0, 0, Omega);
                double3 vIn = vRel + double3.Cross(w, rIn);
                var s3 = EntryPlanner.PredictStart3D(nominal, cfg, [rIn.X, rIn.Y, rIn.Z], [vIn.X, vIn.Y, vIn.Z], [0, 0, Omega], side);
                if (s3 == null) { Console.WriteLine("      the 3-D coast never meets the air"); return 1; }
                // Into the turning frame at that time: the body has turned Omega t about +Z.
                double turn = -Omega * s3.Value.SecondsAhead;
                double3 Rot(double3 v) => new(v.X * Math.Cos(turn) - v.Y * Math.Sin(turn), v.X * Math.Sin(turn) + v.Y * Math.Cos(turn), v.Z);
                double3 rs = Rot(new double3(s3.Value.Position[0], s3.Value.Position[1], s3.Value.Position[2]));
                double3 vsIn = Rot(new double3(s3.Value.Velocity[0], s3.Value.Velocity[1], s3.Value.Velocity[2]));
                double3 vsRel = vsIn + double3.Cross(w, rs) * -1.0;
                double rsLen = Math.Sqrt(double3.Dot(rs, rs));
                double3 ups = rs * (1.0 / rsLen);
                double3 hs = vsRel + ups * -double3.Dot(vsRel, ups);
                hs = hs * (1.0 / Math.Sqrt(double3.Dot(hs, hs)));
                double3 ls = double3.Cross(ups, hs);
                double latS = Math.Asin(ups.Z), lonS = Math.Atan2(ups.Y, ups.X);
                double psiS = Math.Atan2(double3.Dot(hs, East(lonS)), double3.Dot(hs, North(latS, lonS)));
                var mS = nominal.WithRotation(Omega, latS, psiS);
                var (sh, lo) = EntryPlanner.Corridor(mS, cfg, s3.Value.E, s3.Value.X);
                double a = 0.5 * (sh + lo) / R0, x = crossM / R0;
                double3 site = (ups * Math.Cos(a) + hs * Math.Sin(a)) * Math.Cos(x) + ls * Math.Sin(x);
                tLat = Math.Asin(Math.Clamp(site.Z, -1, 1)); tLon = Math.Atan2(site.Y, site.X);
                check = Geometry(latS, lonS, psiS, tLat, tLon);
                int atTop = Geometry(lat0, 0, psi0, tLat, tLon).HeadingErr > 0 ? -1 : 1;
                if (atTop == side) break;
                side = atTop;
            }
            aimDownM = check.Down * R0;
            aimCrossM = check.Cross * R0;
        }

        // ---- the flight ----
        double[] y = [r0, 0, lat0, i.SpeedMs, g0, psi0];
        var planner = new EntryPlanner();
        var tracker = new EntryTracker(cfg);
        EntryPlan? plan = null;
        double ef = EntryPlanner.FinalEnergy(nominal, cfg);
        double dt = 0.5, t = 0, nextSolve = 0;
        bool startSeen = false;
        double startDown = double.NaN, startCross = double.NaN, startShort = double.NaN, startLong = double.NaN;
        double worstBank = 0, startT = double.NaN, startH = double.NaN, startG = double.NaN, startArc = double.NaN;
        var k1 = new double[6]; var k2 = new double[6]; var k3 = new double[6]; var k4 = new double[6]; var yt = new double[6];
        while (t < 6_000)
        {
            double h = y[0] - R0, vel = y[3];
            double rN = y[0] / R0, vN = vel / nominal.SpeedUnit;
            double e = EntryDynamics.Energy(rN, vN);
            if (e >= ef || h < 5_000) break;
            var geo = Geometry(y[2], y[1], y[5], tLat, tLon);
            double drag = nominal.DragAccel(h, vel);
            var m = nominal.WithRotation(Omega, y[2], y[5]);
            if (!startSeen && drag >= cfg.PlanStartDrag)
            {
                startSeen = true;
                startDown = geo.Down * R0;
                startT = t; startH = h; startG = y[4];
                double cosA = Math.Sin(lat0) * Math.Sin(y[2]) + Math.Cos(lat0) * Math.Cos(y[2]) * Math.Cos(y[1]);
                startArc = Math.Acos(Math.Clamp(cosA, -1, 1)) * R0;
                startCross = geo.Cross * R0;
                (startShort, startLong) = EntryPlanner.Corridor(m, cfg, e, [rN, y[4], geo.Down]);
            }
            if (t >= nextSolve)
            {
                double e0; double[] x0;
                if (drag >= cfg.PlanStartDrag) { e0 = e; x0 = [rN, y[4], geo.Down]; }
                else
                {
                    var st = EntryPlanner.PredictStart(m, cfg, y[0], vel, y[4], geo.Down);
                    if (st == null) break;
                    e0 = st.Value.E; x0 = st.Value.X;
                }
                var res = planner.Solve(m, cfg, e0, x0, plan);
                if (res.Plan != null && res.Plan.Converged) plan = res.Plan;
                nextSolve = t + (drag >= cfg.PlanStartDrag ? 5.0 : 30.0);
            }
            var outp = tracker.Update(new EntryTracker.Input(dt, e, drag, vel * Math.Sin(y[4]), nominal.Ld(nominal.Mach(h, vel)), Hs, geo.HeadingErr, vN, plan, h < Top, 3.0));
            if (outp.Phase == EntryTracker.Phase.Tracking) worstBank = Math.Max(worstBank, Math.Abs(outp.BankDeg));
            double bank = outp.BankDeg * Math.PI / 180;
            if (Environment.GetEnvironmentVariable("AFC_CROSS_FIXED_COAST") is { Length: > 0 } && !startSeen) bank = (crossM >= 0 ? -1 : 1) * cfg.PreStartBankDeg * Math.PI / 180;
            Truth(y, bank, nominal, k1);
            for (int j = 0; j < 6; j++) yt[j] = y[j] + 0.5 * dt * k1[j];
            Truth(yt, bank, nominal, k2);
            for (int j = 0; j < 6; j++) yt[j] = y[j] + 0.5 * dt * k2[j];
            Truth(yt, bank, nominal, k3);
            for (int j = 0; j < 6; j++) yt[j] = y[j] + dt * k3[j];
            Truth(yt, bank, nominal, k4);
            for (int j = 0; j < 6; j++) y[j] += dt / 6 * (k1[j] + 2 * k2[j] + 2 * k3[j] + k4[j]);
            t += dt;
            if (verbose && ((int)(t / dt)) % 120 == 0)
                Console.WriteLine($"        t {t,5:F0}  h {h / 1000,5:F1}  V {vel,5:F0}  D {drag,5:F2}  bank {outp.BankDeg,6:F1}  down {geo.Down * R0 / 1000,6:F0}  x {geo.Cross * R0 / 1000,6:F1}  hdg {geo.HeadingErr * 180 / Math.PI,6:F1}  {outp.Status}");
        }
        var end = Geometry(y[2], y[1], y[5], tLat, tLon);
        if (verbose) Console.WriteLine(FormattableString.Invariant($"        coast predicted {coastRad * R0 / 1000:F0} km in {coast.Value.SecondsAhead:F0} s (start h {(coast.Value.X[0] - 1) * R0 / 1000:F1} km, gamma {coast.Value.X[1] * 180 / Math.PI:F2}); flown start at t {startT:F0} s, h {startH / 1000:F1} km, gamma {startG * 180 / Math.PI:F2}, flown over the ground {startArc / 1000:F0} km"));
        string inside = !startSeen ? "never" : startDown < startShort ? $"HIGH {(startShort - startDown) / 1000:F0} km" : startDown > startLong ? $"LOW {(startDown - startLong) / 1000:F0} km" : "yes";
        Console.WriteLine(FormattableString.Invariant(
            $"      {crossM / 1000,5:F0} | {aimDownM / 1000,22:F0} {aimCrossM / 1000,6:F0} | {startDown / 1000,23:F0} {startCross / 1000,6:F0} {inside,12} | {end.Down * R0 / 1000,16:F1} {end.Cross * R0 / 1000,6:F1} {y[3],6:F0} {(y[0] - R0) / 1000,5:F1} | {worstBank,5:F0}"));
        bool ok = !aim3D || (startSeen && Math.Abs(startDown - aimDownM) < 25_000 && Math.Abs(startCross - aimCrossM) < 25_000);
        return ok ? 0 : 1;
    }
}
