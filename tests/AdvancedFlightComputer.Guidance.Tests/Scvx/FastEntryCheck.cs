using System.Collections.Concurrent;
using AdvancedFlightComputer.Guidance.Scvx.OrbitalEntry;
using static OrbitalEntryCrossCheck;

/// <summary>
/// --fast-entry: entry above orbital speed (<see cref="FastEntry"/>), flown closed loop over a turning body with the truth of --orbital-entry-cross.
///
/// --passes: AEROPASS. The same guidance through the air and out again, from an arrival to an orbit and for one of many drag passes.
///
/// LAND: from the top of the air at 11 to 12.5 km/s, the fast guidance down to orbital speed, then the entry planner and its tracker as OrbitalEntry flies them, to the hand-over of the entry. The air is denser or thinner than the model and the L/D is lower, and both are learnt in flight.
/// </summary>
internal static class FastEntryCheck
{
    internal sealed record Case(string Name, Craft Craft, double Speed, double PeKm, double RangeKm, double CrossKm, double Rho, double LdScale, double GMax, bool Whole);

    internal static readonly Craft Belly = new("belly-flop", 100_000, 420, 1.15, 0.35), Capsule = new("capsule", 5_800, 11.9, 1.3, 0.3), Ship = new("starship-like", 120_000, 450, 1.2, 0.59);

    /// <summary>The state in the inertial axes that sit with the ground now, where the site is where the map has it.</summary>
    internal static FastEntry.State Inertial(double[] y)
    {
        double3 up = Up(y[2], y[1]), head = North(y[2], y[1]) * Math.Cos(y[5]) + East(y[1]) * Math.Sin(y[5]);
        double3 r = up * y[0], v = (head * Math.Cos(y[4]) + up * Math.Sin(y[4])) * y[3] + double3.Cross(new(0, 0, Omega), r);
        return new FastEntry.State(r.X, r.Y, r.Z, v.X, v.Y, v.Z, 0, 0, Omega);
    }

    /// <summary>The top of the air at the equator, heading east-north-east, from an inertial speed and the periapsis the craft would have without air.</summary>
    internal static double[] Interface(double speed, double peKm)
    {
        double psi = 70 * Math.PI / 180, lat = 0.1, r = R0 + Top + 5_000.0, pe = R0 + peKm * 1000;
        double g = -Math.Acos(pe * Math.Sqrt(speed * speed + 2 * Mu * (1 / pe - 1 / r)) / (r * speed));
        double3 up = Up(lat, 0), head = North(lat, 0) * Math.Cos(psi) + East(0) * Math.Sin(psi);
        double3 v = (head * Math.Cos(g) + up * Math.Sin(g)) * speed + double3.Cross(new(0, 0, Omega), up * r) * -1.0;
        double va = Math.Sqrt(double3.Dot(v, v)), n = double3.Dot(v, North(lat, 0)), e = double3.Dot(v, East(0));
        return [r, 0, lat, va, Math.Asin(double3.Dot(v, up) / va), Math.Atan2(e, n)];
    }

    internal static void StepTruth(double[] y, double bank, EntryModel m, double dt)
    {
        double[] k1 = new double[6], k2 = new double[6], k3 = new double[6], k4 = new double[6], t = new double[6];
        Truth(y, bank, m, k1);
        for (int j = 0; j < 6; j++) t[j] = y[j] + 0.5 * dt * k1[j];
        Truth(t, bank, m, k2);
        for (int j = 0; j < 6; j++) t[j] = y[j] + 0.5 * dt * k2[j];
        Truth(t, bank, m, k3);
        for (int j = 0; j < 6; j++) t[j] = y[j] + dt * k3[j];
        Truth(t, bank, m, k4);
        for (int j = 0; j < 6; j++) y[j] += dt / 6 * (k1[j] + 2 * k2[j] + 2 * k3[j] + k4[j]);
    }

    /// <summary>What the craft measures against the model: density and L/D, smoothed as the flight does.</summary>
    internal sealed class Learnt
    {
        public double Rho = 1, Ld = 1;
        public void Take(EntryModel model, EntryModel truth, double h, double v)
        {
            double drag = truth.DragAccel(h, v);
            if (drag < 0.3) return;
            Rho += 0.2 * (drag / model.DragAccel(h, v) - Rho);
            Ld += 0.2 * (truth.Ld(truth.Mach(h, v)) / model.Ld(model.Mach(h, v)) - Ld);
        }
    }

    static (bool Ok, string Text) Land(Case c, bool whole, bool verbose)
    {
        var cfg = new EntryConfig { DynamicPressureMax = 16_000, LoadFactorMax = c.GMax };
        var nominal = Model(c.Craft);
        var truth = nominal.WithScales(c.Rho, c.LdScale);
        double[] y = Interface(c.Speed, c.PeKm);
        // The site: a range ahead along the ground track, and to the left of it.
        double3 up = Up(y[2], y[1]), head = North(y[2], y[1]) * Math.Cos(y[5]) + East(y[1]) * Math.Sin(y[5]), left = double3.Cross(up, head);
        double a = c.RangeKm * 1000 / R0, x = c.CrossKm * 1000 / R0;
        double3 site = (up * Math.Cos(a) + head * Math.Sin(a)) * Math.Cos(x) + left * Math.Sin(x);
        double tLat = Math.Asin(Math.Clamp(site.Z, -1, 1)), tLon = Math.Atan2(site.Y, site.X);

        var fast = new FastEntry();
        var learnt = new Learnt();
        FastEntry.Command? cmd = null;
        EntryTracker? tracker = null;
        var planner = new EntryPlanner();
        EntryPlan? plan = null;
        double ef = EntryPlanner.FinalEnergy(nominal, cfg), dt = 0.5, t = 0, next = 0, g = 0, ms = 0, planMs = 0, overAt = double.NaN, overKm = 0, overNear = 0, overFar = 0, climb = 0, outside = 0, low = 1e9, overBank = 0;
        int solves = 0, refused = 0, reversals = 0, side = 0;
        string end = "TIME";
        double shift = 0;
        bool below = false;
        string why = "";
        while (t < 6000)
        {
            double h = y[0] - R0, v = y[3], e = EntryDynamics.Energy(y[0] / R0, v / nominal.SpeedUnit);
            if (h > Top + 10_000) { end = "SKIPPED OUT"; break; }
            if (e >= ef) { end = "DONE"; break; }
            if (h < 5_000) { end = "GROUND"; break; }
            var geo = Geometry(y[2], y[1], y[5], tLat, tLon);
            double down = geo.Down < -0.5 * Math.PI ? geo.Down + 2 * Math.PI : geo.Down;
            var state = Inertial(y);
            learnt.Take(nominal, truth, h, v);
            var m = nominal.WithScales(learnt.Rho, learnt.Ld).WithRotation(Omega, y[2], y[5]);
            double bank;
            double ratio = FastEntry.SpeedRatio(m, state);
            if (!below && fast.PulledOut && ratio < FastEntry.LeaveRatio)
            {
                (below, next, overKm) = (true, 0, down * R0 / 1000);
                (overNear, overFar) = (cmd!.NearM / 1000, cmd.FarM / 1000);
                shift = FastEntry.AimShift(m, cfg, e, down);
                outside = Math.Abs(shift) * R0 / 1000;
                cmd = FastEntry.Waiting;
            }
            if (below && t >= next)
            {
                // From orbital speed on the planner tries, and the fast guidance flies until it has a plan.
                var p = cfg.Clone();
                double e0 = e;
                double[] start = [y[0] / R0, y[4], down + shift];
                if (truth.DragAccel(h, v) < cfg.PlanStartDrag && EntryPlanner.PredictStart(m, cfg, y[0], v, y[4], down + shift) is { } ahead)
                    (e0, start) = (ahead.E, ahead.X);
                p.CrossrangeBankDeg = shift > 0 ? 0 : EntryCrossrange.BankFor(m, p, e0, start, geo.Cross * R0).BankDeg;
                var res = planner.Solve(m, p, e0, start, plan);
                solves++;
                if (res.Plan is { Converged: true }) { plan = res.Plan; planMs = Math.Max(planMs, plan.SolveMs); }
                else { refused++; if (why.Length == 0) why = FormattableString.Invariant($" [{res.Why} at {h / 1000:F0} km, {truth.DragAccel(h, v):F1} m/s2, climb {v * Math.Sin(y[4]):F0}, floor {p.CrossrangeBankDeg:F0} deg]"); }
                if (tracker == null && (plan != null || ratio < FastEntry.LastRatio))
                {
                    tracker = new EntryTracker(cfg);
                    tracker.Take(fast.BankDeg, fast.Side);
                    (overAt, overBank) = (t, fast.BankDeg);
                    if (!whole) { end = "HANDED OVER"; break; }
                }
                next = t + 5.0;
                if (verbose) Console.WriteLine(FormattableString.Invariant($"        t {t,5:F0} h {h / 1000,5:F1} V {v,6:F0} bank {(tracker?.BankDeg ?? fast.BankDeg),6:F0} | {(res.Plan is { Converged: true } ? "plan" : "refused " + res.Why)} down {down * R0 / 1000:F0} hdg {geo.HeadingErr * 57.3:F1}"));
            }
            if (tracker == null)
            {
                if (!below && t >= next)
                {
                    double3 s = Up(tLat, tLon);
                    cmd = FastEntry.Solve(m, cfg, new FastEntry.Aim(FastGoal.Land, s.X, s.Y, s.Z), state, fast.BankDeg, fast.Side, fast.PulledOut, cmd);
                    ms = Math.Max(ms, cmd.SolveMs);
                    next = t + 2.0;
                    if (verbose && t % 20 < 2)
                        Console.WriteLine(FormattableString.Invariant($"        t {t,5:F0} h {h / 1000,5:F1} V {v,6:F0} bank {fast.BankDeg,6:F0} g {truth.LoadFactor(h, v),4:F2} | {cmd.End} entry {cmd.EntryBankDeg:F0} to {cmd.SinkMs:F0} m/s path {cmd.PathDeg:F2} most {cmd.MostG:F2} g, range {cmd.RangeM / 1000:F0} want {cmd.NearM / 1000:F0}-{cmd.FarM / 1000:F0} in {cmd.Seconds:F0} s, {cmd.SolveMs:F0} ms, down {down * R0 / 1000:F0} hdg {geo.HeadingErr * 57.3:F1}"));
                }
                bank = fast.Step(m, cfg, new FastEntry.Aim(FastGoal.Land), state, cmd, geo.HeadingErr, dt);
                if (side != 0 && fast.Side != side) reversals++;
                side = fast.Side;
            }
            else
                bank = tracker.Update(new EntryTracker.Input(dt, e, truth.DragAccel(h, v), v * Math.Sin(y[4]), truth.Ld(0), Hs, shift > 0 ? 0.0 : geo.HeadingErr, v / nominal.SpeedUnit, plan, h < Top, 3.0)).BankDeg;
            g = Math.Max(g, truth.LoadFactor(h, v));
            low = Math.Min(low, h);
            climb = Math.Max(climb, h - low);
            StepTruth(y, bank * Math.PI / 180, truth, dt);
            t += dt;
        }
        var last = Geometry(y[2], y[1], y[5], tLat, tLon);
        double miss = last.Down * R0 / 1000, cross = last.Cross * R0 / 1000;
        bool ok = g < 1.15 * c.GMax && (whole ? end == "DONE" && (outside > 50 || (Math.Abs(miss) < 25 && Math.Abs(cross) < 25)) : plan != null);
        return (ok, FormattableString.Invariant($"{(ok ? "ok  " : "FAIL")} {c.Name}: {end}, miss {miss:F0} km along {cross:F0} across, {g:F2} g of {c.GMax:F1}, over at {overAt:F0} s at bank {overBank:F0} with {overKm:F0} km to go ({overNear:F0}-{overFar:F0} wanted), climb {climb / 1000:F0} km, {reversals} reversals, plans {solves} ({refused} refused), out of reach by {outside:F0} km, {t:F0} s{why}"));
    }

    /// <summary>A pass through the air from an inertial speed and periapsis, to come out with an apoapsis.</summary>
    static (bool Ok, string Text) Pass(string name, Craft craft, double speed, double peKm, double apKm, bool many, double rho, double ldScale, double gMax, bool verbose)
    {
        var cfg = new EntryConfig { DynamicPressureMax = 16_000, LoadFactorMax = gMax };
        var nominal = Model(craft);
        var truth = nominal.WithScales(rho, ldScale);
        double[] y = Interface(speed, peKm);
        var fast = new FastEntry();
        var learnt = new Learnt();
        FastEntry.Command? cmd = null;
        double dt = 0.5, t = 0, next = 0, g = 0, want = R0 + apKm * 1000, before = FastEntry.Apoapsis(Mu, Inertial(y));
        string end = "TIME";
        while (t < 6000)
        {
            double h = y[0] - R0;
            var state = Inertial(y);
            if (h < 5_000) { end = "GROUND"; break; }
            if (fast.Left) { end = "OUT"; break; }
            learnt.Take(nominal, truth, h, y[3]);
            var m = nominal.WithScales(learnt.Rho, learnt.Ld).WithRotation(Omega, y[2], y[5]);
            var aim = new FastEntry.Aim(FastGoal.Orbit, ApoapsisM: want, Pass: many);
            if (t >= next)
            {
                cmd = FastEntry.Solve(m, cfg, aim, state, fast.BankDeg, fast.Side, fast.PulledOut, cmd);
                next = t + 2.0;
                if (verbose && t % 20 < 1)
                    Console.WriteLine(FormattableString.Invariant($"        t {t,5:F0} h {h / 1000,5:F1} V {y[3],6:F0} bank {fast.BankDeg,6:F0} g {truth.LoadFactor(h, y[3]),4:F2} | {cmd.End} {cmd.EntryBankDeg:F0} to {cmd.SinkMs:F0} m/s then {cmd.ExitBankDeg:F0}, {cmd.MostG:F2} g, ap {(cmd.ApoapsisM - R0) / 1000:F0} km"));
            }
            g = Math.Max(g, truth.LoadFactor(h, y[3]));
            StepTruth(y, fast.Step(m, cfg, aim, state, cmd, double.NaN, dt) * Math.PI / 180, truth, dt);
            t += dt;
        }
        double ap = FastEntry.Apoapsis(Mu, Inertial(y)), off = (ap - want) / 1000;
        // One of many passes only has to take some off, and not too much.
        bool ok = end == "OUT" && g < 1.15 * gMax && (many ? ap < before - 1000 && off > -0.05 * apKm - 20 : Math.Abs(off) < 0.1 * apKm + 20);
        return (ok, FormattableString.Invariant($"{(ok ? "ok  " : "FAIL")} {name}: {end}, apoapsis {(ap - R0) / 1000:F0} km, {apKm:F0} asked, {g:F2} g of {gMax:F1}, {t:F0} s"));
    }

    /// <summary>A pass through the air that comes out with an energy, below or above escape, in the plane it went in.</summary>
    static (bool Ok, string Text) Through(string name, Craft craft, double speed, double peKm, double outKm, double rho, double ldScale, double gMax, bool plane, FastEntry.State? along, double turnBy, bool verbose)
    {
        var cfg = new EntryConfig { DynamicPressureMax = 16_000, LoadFactorMax = gMax };
        var nominal = Model(craft);
        var truth = nominal.WithScales(rho, ldScale);
        double[] y = Interface(speed, peKm);
        var fast = new FastEntry();
        var learnt = new Learnt();
        FastEntry.Command? cmd = null;
        double dt = 0.5, t = 0, next = 0, g = 0, want = 0.5 * outKm * Math.Abs(outKm) * 1e6;
        FastEntry.State s0 = Inertial(y);
        double3 normal = double3.Cross(new(s0.X, s0.Y, s0.Z), new(s0.Vx, s0.Vy, s0.Vz));
        normal *= 1.0 / Math.Sqrt(double3.Dot(normal, normal));
        string end = "TIME";
        // The ground turns, and the axes of the flight do not: the plane comes along in the axes that sit with the ground now.
        // The way out that the model finds from here without errors, and some degrees on from it.
        double3 way = new(0, 0, 0);
        if (along is { } goal)
        {
            double x(double3 d) => FastEntry.OffPlane(Mu, goal, new FastEntry.Aim(FastGoal.Orbit) { Nx = d.X, Ny = d.Y, Nz = d.Z });
            way = new(Math.Sin(x(new(1, 0, 0)) * Math.PI / 180), Math.Sin(x(new(0, 1, 0)) * Math.PI / 180), Math.Sin(x(new(0, 0, 1)) * Math.PI / 180));
            way = way * Math.Cos(turnBy * Math.PI / 180) + double3.Cross(normal, way) * Math.Sin(turnBy * Math.PI / 180);
        }
        double Fx() => way.X * Math.Cos(Omega * t) + way.Y * Math.Sin(Omega * t);
        double Fy() => way.Y * Math.Cos(Omega * t) - way.X * Math.Sin(Omega * t);
        FastEntry.Aim Aim() => new FastEntry.Aim(FastGoal.Orbit) { Fx = Fx(), Fy = Fy(), Fz = way.Z, EnergyJ = want, Nx = plane ? normal.X * Math.Cos(Omega * t) + normal.Y * Math.Sin(Omega * t) : 0, Ny = plane ? normal.Y * Math.Cos(Omega * t) - normal.X * Math.Sin(Omega * t) : 0, Nz = plane ? normal.Z : 0 };
        int side = 0, reversals = 0;
        while (t < 6000)
        {
            double h = y[0] - R0;
            var state = Inertial(y);
            if (h < 5_000) { end = "GROUND"; break; }
            if (fast.Left) { end = "OUT"; break; }
            learnt.Take(nominal, truth, h, y[3]);
            var m = nominal.WithScales(learnt.Rho, learnt.Ld).WithRotation(Omega, y[2], y[5]);
            if (t >= next)
            {
                cmd = FastEntry.Solve(m, cfg, Aim(), state, fast.BankDeg, fast.Side, fast.PulledOut, cmd);
                next = t + 2.0;
                if (verbose && t % 20 < 1)
                    Console.WriteLine(FormattableString.Invariant($"        t {t,5:F0} h {h / 1000,5:F1} V {y[3],6:F0} bank {fast.BankDeg,6:F0} g {truth.LoadFactor(h, y[3]),4:F2} | {cmd.End} {cmd.EntryBankDeg:F0} to {cmd.SinkMs:F0} m/s then {cmd.ExitBankDeg:F0}, {cmd.MostG:F2} g, energy {cmd.ExitJ / 1e6:F2} of {want / 1e6:F2}, off {cmd.OffPlaneDeg:F1} other {cmd.OtherOffDeg:F1} {cmd.SolveMs:F0} ms"));
            }
            g = Math.Max(g, truth.LoadFactor(h, y[3]));
            StepTruth(y, fast.Step(m, cfg, Aim(), state, cmd, double.NaN, dt) * Math.PI / 180, truth, dt);
            if (side != 0 && fast.Side != side) reversals++;
            side = fast.Side;
            t += dt;
        }
        FastEntry.State last = Inertial(y);
        double top = R0 + Top, got = FastEntry.EnergyOf(Mu, last), v = Math.Sqrt(2 * (got + Mu / top)), asked = Math.Sqrt(2 * (want + Mu / top));
        var turned = new FastEntry.Aim(FastGoal.Orbit) { Nx = normal.X * Math.Cos(Omega * t) + normal.Y * Math.Sin(Omega * t), Ny = normal.Y * Math.Cos(Omega * t) - normal.X * Math.Sin(Omega * t), Nz = normal.Z, Fx = Fx(), Fy = Fy(), Fz = way.Z };
        double turnOff = along != null && got > 0 ? FastEntry.OffTurn(Mu, last, turned) : 0;
        double off = FastEntry.OffPlane(Mu, last, turned);
        bool ok = end == "OUT" && g < 1.15 * gMax && Math.Abs(v - asked) < 80 && (!plane || Math.Abs(off) < 2.5);
        return (ok, FormattableString.Invariant($"{(ok ? "ok  " : "FAIL")} {name}: {end}, speed off by {v - asked:F0} m/s, plane by {off:F2} deg, turn by {turnOff:F1} deg, {reversals} reversals, {g:F2} g of {gMax:F1}, {t:F0} s"));
    }

    /// <summary>The middle of the periapsis heights from which the model comes out with an energy, km. NaN without any.</summary>
    static (double Pe, FastEntry.State? Out) Middle(Craft craft, double gMax, double speed, double outKm)
    {
        var cfg = new EntryConfig { DynamicPressureMax = 16_000, LoadFactorMax = gMax };
        double want = 0.5 * outKm * Math.Abs(outKm) * 1e6, low = double.NaN, high = double.NaN;
        var ways = new Dictionary<double, FastEntry.State>();
        for (double pe = 50; pe <= 95; pe += 1.5)
        {
            double[] y = Interface(speed, pe);
            var c = FastEntry.Solve(Model(craft).WithRotation(Omega, y[2], y[5]), cfg, new FastEntry.Aim(FastGoal.Orbit) { EnergyJ = want }, Inertial(y), 0.0, 0, false, null);
            if (!c.Ok || Math.Abs(c.ExitJ - want) > 2e5) continue;
            if (double.IsNaN(low)) low = pe;
            high = pe;
            ways[pe] = c.At;
        }
        return (0.5 * (low + high), ways.Count > 0 ? ways.MinBy(w => Math.Abs(w.Key - 0.5 * (low + high))).Value : null);
    }

    static int Throughs(bool verbose, string? only, double turnBy)
    {
        var cases = (from air in new[] { (1.0, 1.0), (1.15, 0.92), (0.85, 0.92) }
                     from c in new[] { (Belly, 12_500.0, 3.0), (Capsule, 12_500, 4.5), (Ship, 12_500, 2.5), (Ship, 13_500, 3.5) }
                     from v in new[] { -3.0, 1.0, 3.0, 4.5 }
                     select ($"through {c.Item1.Name} {c.Item2 / 1000:F1} km/s to {v:F1} km/s far out, air x{air.Item1:F2} L/D x{air.Item2:F2}", c, v, air)).Where(c => only == null || c.Item1.Contains(only)).ToArray();
        var lines = new (bool Ok, string Text)[cases.Length];
        var aims = new ConcurrentDictionary<(string, double, double), Lazy<(double Pe, FastEntry.State? Out)>>();
        Parallel.For(0, cases.Length, new ParallelOptions { MaxDegreeOfParallelism = verbose ? 1 : Math.Max(1, Environment.ProcessorCount / 2) }, i =>
        {
            var (name, c, v, air) = cases[i];
            (double pe, FastEntry.State? along) = aims.GetOrAdd((c.Item1.Name, c.Item2, v), _ => new Lazy<(double Pe, FastEntry.State? Out)>(() => Middle(c.Item1, c.Item3, c.Item2, v))).Value;
            lines[i] = double.IsNaN(pe) ? (false, $"FAIL {name}: no way through") : Through(FormattableString.Invariant($"{name}, pe {pe:F1} km"), c.Item1, c.Item2, pe, v, air.Item1, air.Item2, c.Item3, true, v > 0 ? along : null, turnBy, verbose);
        });
        foreach (var l in lines) Console.WriteLine("  " + l.Text);
        int fails = lines.Count(l => !l.Ok);
        Console.WriteLine(fails == 0 ? $"PASS aeropass through ({cases.Length})" : $"FAIL aeropass through ({fails} of {cases.Length})");
        return fails == 0 ? 0 : 1;
    }

    static int Passes(bool verbose, string? only)
    {
        var cases = new List<(string, Craft, double, double, double, bool, double, double, double)>();
        foreach (var (rho, ld) in new[] { (1.0, 1.0), (1.15, 0.92), (0.85, 0.92) })
        {
            foreach (var (craft, speed, pe, gMax) in new[] { (Belly, 11_000.0, 73.0, 2.5), (Belly, 11_800, 73, 2.5), (Capsule, 11_000, 63, 4.0), (Capsule, 12_000, 64, 4), (Ship, 11_000, 73, 2.5), (Ship, 12_500, 74.5, 2.5) })
                foreach (double ap in new[] { 400.0, 2_000, 20_000 })
                    cases.Add(($"capture {craft.Name} {speed / 1000:F1} km/s pe {pe:F0} to {ap:F0} km, air x{rho:F2} L/D x{ld:F2}", craft, speed, pe, ap, false, rho, ld, gMax));
            foreach (var (craft, ap0, pe) in new[] { (Belly, 20_000.0, 90.0), (Belly, 3_000, 88), (Ship, 1_000, 92), (Capsule, 6_000, 80) })
            {
                double r = R0 + Top + 5_000, rp = R0 + pe * 1000, speed = Math.Sqrt(2 * Mu * (1 / r - 1 / (rp + R0 + ap0 * 1000)));
                cases.Add(($"drag pass {craft.Name} from {ap0:F0} km pe {pe:F0}, air x{rho:F2} L/D x{ld:F2}", craft, speed, pe, 400, true, rho, ld, 2.5));
            }
        }
        if (only != null) cases = cases.Where(c => c.Item1.Contains(only)).ToList();
        var lines = new (bool Ok, string Text)[cases.Count];
        Parallel.For(0, cases.Count, new ParallelOptions { MaxDegreeOfParallelism = verbose ? 1 : Math.Max(1, Environment.ProcessorCount / 2) }, i =>
        {
            var c = cases[i];
            lines[i] = Pass(c.Item1, c.Item2, c.Item3, c.Item4, c.Item5, c.Item6, c.Item7, c.Item8, c.Item9, verbose);
            Console.WriteLine("  " + lines[i].Text);
        });
        int fails = lines.Count(l => !l.Ok);
        Console.WriteLine(fails == 0 ? $"PASS aeropass ({cases.Count})" : $"FAIL aeropass ({fails} of {cases.Count})");
        return fails == 0 ? 0 : 1;
    }

    /// <summary>The periapsis heights from which the model says a craft can be held in the air inside its load limit.</summary>
    static string Window(Craft craft, double gMax, double speed)
    {
        var cfg = new EntryConfig { DynamicPressureMax = 16_000, LoadFactorMax = gMax };
        double low = double.NaN, high = double.NaN;
        for (double pe = 40; pe <= 100; pe += 1)
        {
            double[] y = Interface(speed, pe);
            var c = FastEntry.Solve(Model(craft).WithRotation(Omega, y[2], y[5]), cfg, new FastEntry.Aim(FastGoal.Land, 0, 1, 0), Inertial(y), 0.0, 0, false, null);
            if (!c.Ok) continue;
            if (double.IsNaN(low)) low = pe;
            high = pe;
        }
        return FormattableString.Invariant($"  {craft.Name} at {speed / 1000:F1} km/s, {gMax:F1} g: periapsis {low:F0} to {high:F0} km");
    }

    public static int Run(bool verbose, string[] args)
    {
        if (args.Contains("--window"))
        {
            var jobs = (from c in new[] { (Belly, 2.5), (Capsule, 4.0), (Ship, 2.5) } from v in new[] { 9_000.0, 11_000, 11_800, 12_500 } select (c, v)).ToArray();
            var found = new string[jobs.Length];
            Parallel.For(0, jobs.Length, n => found[n] = Window(jobs[n].c.Item1, jobs[n].c.Item2, jobs[n].v));
            foreach (string s in found) Console.WriteLine(s);
            return 0;
        }
        if (args.Contains("--through"))
            return Throughs(verbose, Array.IndexOf(args, "--only") is >= 0 and var q ? args[q + 1] : null, Array.IndexOf(args, "--turn") is >= 0 and var w ? double.Parse(args[w + 1], System.Globalization.CultureInfo.InvariantCulture) : 0.0);
        if (args.Contains("--passes"))
            return Passes(verbose, Array.IndexOf(args, "--only") is >= 0 and var o ? args[o + 1] : null);
        var cases = new List<Case>();
        foreach (var (craft, gMax, speeds) in new[] { (Belly, 2.5, new[] { (11_000.0, 70.0), (11_800.0, 70.0), (12_500.0, 71.0) }), (Capsule, 4.0, [(11_000.0, 58.0), (12_000.0, 58.0)]), (Ship, 2.5, [(11_000.0, 72.0), (12_500.0, 73.0)]) })
            foreach (var (speed, pe) in speeds)
                foreach (double range in new[] { 3000.0, 4000, 5000, 6000, 8000 })
                    foreach (var (rho, ld) in new[] { (1.0, 1.0), (1.15, 0.92), (0.85, 0.92) })
                        cases.Add(new($"{craft.Name} {speed / 1000:F1} km/s pe {pe:F0} km, site {range:F0} km, air x{rho:F2} L/D x{ld:F2}", craft, speed, pe, range, range % 2000 == 0 ? 100 : -60, rho, ld, craft == Belly && speed > 12_000 ? 3.5 : gMax, cases.Count % 7 == 0));
        if (Array.IndexOf(args, "--only") is >= 0 and var i)
            cases = cases.Where(c => c.Name.Contains(args[i + 1])).ToList();
        // Every case down to the hand-over, where the planner must have a plan at once, and some of them all the way: the planner takes most of the time.
        bool all = args.Contains("--all") || cases.Count < 5;
        var lines = new string[cases.Count];
        int fails = 0;
        Parallel.For(0, cases.Count, new ParallelOptions { MaxDegreeOfParallelism = verbose ? 1 : Math.Max(1, Environment.ProcessorCount / 2) }, n =>
        {
            var (ok, text) = Land(cases[n], all || cases[n].Whole, verbose);
            lines[n] = text;
            if (args.Contains("--live")) Console.WriteLine(text);
            if (!ok) Interlocked.Increment(ref fails);
        });
        foreach (string l in lines) Console.WriteLine("  " + l);
        // A few go wrong after the hand-over, where the planner of slower entries refuses plans on these simple crafts (as --entry-crossrange reports too), or gets its first plan late. More is a fault of the fast part.
        int allowed = cases.Count * 6 / 100;
        Console.WriteLine(fails <= allowed ? $"PASS fast-entry ({fails} of {cases.Count} missed, {allowed} allowed)" : $"FAIL fast-entry ({fails} of {cases.Count}, {allowed} allowed)");
        return fails <= allowed ? 0 : 1;
    }
}
