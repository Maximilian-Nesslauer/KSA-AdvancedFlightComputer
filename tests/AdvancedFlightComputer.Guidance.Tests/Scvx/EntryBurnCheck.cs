using AdvancedFlightComputer.Guidance.Numerics;
using AdvancedFlightComputer.Guidance.Numerics.Flight;
using AdvancedFlightComputer.Guidance.Scvx.Ascent;

/// <summary>
/// The entry's loads and the entry burn (#170).
///   - The tracker: the peaks it reads at the predictor's own steps agree with a fine-step reference, and the interface it reports is where the dynamic pressure is the one asked for.
///   - The burn: sized to bring the peak under a limit it lands just under it; fired along the slowing null direction it moves the impact far less than the same burn retrograde.
///   - The reserve: a booster over its limit keeps propellant for the burn, priced as the oracle says, and a plan made with the limit reports the burn and pays for it in orbit.
/// </summary>
internal static class EntryBurnCheck
{
    private const double Mu = 3.986004418e14;
    private const double R = 6371000.0;
    private const double Omega = 7.2921159e-5;
    private static int _fails;

    private static void Check(string name, bool ok, string detail = "")
    {
        Console.WriteLine($"  {(ok ? "PASS" : "FAIL")}  {name,-72} {detail}");
        if (!ok) _fails++;
    }

    internal static int Run(bool verbose)
    {
        _fails = 0;
        Console.WriteLine("ENTRY BURN: the entry's loads, and the burn that keeps them under their limits without moving the impact");

        var sys = new DragCoastSystem
        {
            Mu = Mu,
            OmegaZ = Omega,
            MeanRadius = R,
            AreaOverMass = 63.6 / 250000.0,
            Alpha = 0.0,
            Table = new AeroTable(),
            Atmosphere = ExponentialAtmosphere.Earth,
        };
        // A heavy booster after its boostback: 110 km up, coming down steeply at about 2 km/s.
        double[] x0 = [R + 110000.0, 0.0, 0.0, -1400.0, 1300.0, 200.0];
        Dual[] scratch = new Dual[ImpactPredictor.ScratchLength];
        Dual[] x = new Dual[ImpactPredictor.N];

        ImpactPrediction Fly(double[] s, ImpactOptions o)
        {
            for (int i = 0; i < ImpactPredictor.N; i++)
                x[i] = new Dual(s[i]);
            return ImpactPredictor.Predict(in sys, x, in o, scratch, default);
        }

        var opt = ImpactOptions.Default(R);
        opt.PathStride = 0;
        opt.TrackLoads = true;
        opt.InterfaceQPa = 500.0;
        ImpactPrediction p = Fly(x0, opt);
        EntryLoads l = p.Loads;
        Console.WriteLine(FormattableString.Invariant($"  peaks: {l.PeakAeroAccel / 9.80665:F2} g, {l.PeakQPa / 1000.0:F1} kPa at {l.PeakQAltitudeM / 1000.0:F1} km, {l.PeakHeatFluxWm2 / 1000.0:F0} kW/m2; interface T+{l.InterfaceTime:F1} s"));
        Check("tracked and lands", p.Hit && l.Tracked && l.PeakQPa > 0.0 && l.PeakAeroAccel > 0.0 && l.PeakHeatFluxWm2 > 0.0, p.Status.ToString());

        var fine = opt;
        fine.StepAir = 0.02;
        fine.StepVacuum = 0.5;
        fine.MaxSteps = 2_000_000;
        EntryLoads f = Fly(x0, fine).Loads;
        Check("peak q against a fine-step reference", Math.Abs(l.PeakQPa / f.PeakQPa - 1.0) < 0.01, FormattableString.Invariant($"{l.PeakQPa:F0} against {f.PeakQPa:F0} Pa"));
        Check("peak aero acceleration against it", Math.Abs(l.PeakAeroAccel / f.PeakAeroAccel - 1.0) < 0.01, FormattableString.Invariant($"{l.PeakAeroAccel:F3} against {f.PeakAeroAccel:F3} m/s2"));
        Check("peak heat flux against it", Math.Abs(l.PeakHeatFluxWm2 / f.PeakHeatFluxWm2 - 1.0) < 0.01, FormattableString.Invariant($"{l.PeakHeatFluxWm2:F0} against {f.PeakHeatFluxWm2:F0} W/m2"));

        double ivx = l.InterfaceVx + Omega * l.InterfaceRy, ivy = l.InterfaceVy - Omega * l.InterfaceRx, ivz = l.InterfaceVz;
        double ialt = Math.Sqrt(l.InterfaceRx * l.InterfaceRx + l.InterfaceRy * l.InterfaceRy + l.InterfaceRz * l.InterfaceRz) - R;
        double iq = 0.5 * sys.Atmosphere.Density(ialt) * (ivx * ivx + ivy * ivy + ivz * ivz);
        Check("the interface is where q is 500 Pa", l.InterfaceReached && Math.Abs(iq / 500.0 - 1.0) < 0.05, FormattableString.Invariant($"{iq:F0} Pa at {ialt / 1000.0:F1} km"));

        // ---- the burn, at the interface.
        double[] xi = [l.InterfaceRx, l.InterfaceRy, l.InterfaceRz, l.InterfaceVx, l.InterfaceVy, l.InterfaceVz];
        var limits = new EntryLimits(double.PositiveInfinity, 0.6 * l.PeakAeroAccel, double.PositiveInfinity);
        Span<double> n = stackalloc double[3];
        double none = EntryBurn.Size(in sys, xi, opt, scratch, new EntryLimits(double.PositiveInfinity, 2.0 * l.PeakAeroAccel, double.PositiveInfinity), 2500.0, n, out _, out _);
        Check("no burn under the limit", none == 0.0, $"{none} m/s");
        double dv = EntryBurn.Size(in sys, xi, opt, scratch, limits, 2500.0, n, out EntryLoads before, out EntryLoads after);
        double ratio = limits.Ratio(in after);
        Console.WriteLine(FormattableString.Invariant($"  burn for 0.6 of the peak g: {dv:F1} m/s, peak {after.PeakAeroAccel / 9.80665:F2} g after ({ratio:F4} of the limit)"));
        Check("a burn is sized", dv > 0.0 && double.IsFinite(dv), $"{dv} m/s");
        Check("it lands just under the limit", ratio <= 1.0 && ratio > 0.99, FormattableString.Invariant($"{ratio:F4}"));
        Check("and the peaks before are the coast's", Math.Abs(before.PeakAeroAccel / l.PeakAeroAccel - 1.0) < 0.01, FormattableString.Invariant($"{before.PeakAeroAccel:F2} against {l.PeakAeroAccel:F2}"));

        // ---- from the apex: the flight's glide sizes long before the interface, from a booster still near the top of its arc.
        {
            double[] apex = [R + 140000.0, 0.0, 0.0, -150.0, -1250.0 + Omega * (R + 140000.0), 0.0];
            ImpactPrediction pa = Fly(apex, opt);
            EntryLoads la = pa.Loads;
            var lim = new EntryLimits(double.PositiveInfinity, 0.6 * la.PeakAeroAccel, double.PositiveInfinity);
            Span<double> na = stackalloc double[3];
            double fromApex = EntryBurn.Size(in sys, apex, opt, scratch, lim, 2500.0, na, out _, out _);
            double[] ia = [la.InterfaceRx, la.InterfaceRy, la.InterfaceRz, la.InterfaceVx, la.InterfaceVy, la.InterfaceVz];
            double atInterface = EntryBurn.Size(in sys, ia, opt, scratch, lim, 2500.0, na, out _, out EntryLoads afterA);
            Console.WriteLine(FormattableString.Invariant($"  from the apex: peak {la.PeakAeroAccel / 9.80665:F2} g; sized there {fromApex:F1} m/s, at its interface {atInterface:F1} m/s ({lim.Ratio(afterA):F4} of the limit)"));
            Check("sized at the interface of a coast from the apex", atInterface > 0.0 && double.IsFinite(atInterface) && lim.Ratio(afterA) <= 1.0, FormattableString.Invariant($"{atInterface:F1} m/s"));
        }

        var noLoads = opt;
        noLoads.TrackLoads = false;
        ImpactPrediction at = Fly(xi, noLoads);
        double[] held = (double[])xi.Clone();
        held[3] += dv * n[0]; held[4] += dv * n[1]; held[5] += dv * n[2];
        ImpactPrediction ph = Fly(held, noLoads);
        double sp = Math.Sqrt(xi[3] * xi[3] + xi[4] * xi[4] + xi[5] * xi[5]);
        double[] retro = (double[])xi.Clone();
        for (int i = 0; i < 3; i++)
            retro[3 + i] -= dv * xi[3 + i] / sp;
        ImpactPrediction pr = Fly(retro, noLoads);
        double movedHeld = Ground(at, ph), movedRetro = Ground(at, pr);
        Console.WriteLine(FormattableString.Invariant($"  impact moved {movedHeld:F0} m along the null direction, {movedRetro:F0} m retrograde"));
        Check("the null-direction burn holds the impact", ph.Hit && pr.Hit && movedHeld < 0.1 * movedRetro, FormattableString.Invariant($"{movedHeld:F0} m against {movedRetro:F0} m"));

        // ---- the reserve.
        AscentProblem baseP = AscentAoaCheck.Problem(AscentAoaCheck.Table(attitude: true));
        AscentStage b = baseP.Stages[0];
        double rn = Math.Sqrt(baseP.R0[0] * baseP.R0[0] + baseP.R0[1] * baseP.R0[1] + baseP.R0[2] * baseP.R0[2]);
        var air = (KsaAscentAtmosphere)baseP.Atmosphere;
        AscentRecovery Rec(EntryLimits lim) => new()
        {
            Stage = 0,
            InitialReserveKg = 0.0,
            BoosterDryKg = b.JettisonMass,
            ExhaustVelocity = b.Thrust / b.MassFlow,
            SiteCci = [baseP.R0[0] / rn * baseP.BodyRadius, baseP.R0[1] / rn * baseP.BodyRadius, baseP.R0[2] / rn * baseP.BodyRadius],
            ReferenceArea = AscentAoaCheck.DragArea,
            Drag = air.Table!,
            Air = air.Atmosphere,
            EntryLimits = lim,
        };
        AscentProblem plainP = baseP.WithRecovery(Rec(EntryLimits.None));
        AscentSolution plain = AscentScvx.Solve(plainP);
        Check("plain plan usable", plain.Usable, plain.Message);
        if (!plain.Usable)
            return Done();
        int k = Array.LastIndexOf(plain.NodeStage, 0);
        double[] rs = plain.Position.AsSpan(k * 3, 3).ToArray(), vs = plain.Velocity.AsSpan(k * 3, 3).ToArray();
        double ts = plain.Time[k];

        var judge = new BoostbackOracle(plainP, Rec(new EntryLimits(double.PositiveInfinity, 1e9, double.PositiveInfinity)));
        BoostbackOracle.Need seen = judge.Evaluate(rs, vs, ts, null, gradient: false);
        Console.WriteLine(FormattableString.Invariant($"  the plan's booster: boostback {seen.BoostbackDv:F0} m/s, entry peaks {seen.EntryBefore.PeakAeroAccel / 9.80665:F2} g, {seen.EntryBefore.PeakQPa / 1000.0:F1} kPa"));
        Check("judged with no burn under a high limit", seen.Ok && seen.EntryDv == 0.0 && seen.EntryBefore.Tracked && seen.EntryBefore.PeakAeroAccel > 0.0, $"{seen.EntryDv} m/s");
        if (!seen.Ok || !(seen.EntryBefore.PeakAeroAccel > 0.0))
            return Done();

        var tight = new EntryLimits(double.PositiveInfinity, 0.7 * seen.EntryBefore.PeakAeroAccel, double.PositiveInfinity);
        var oracle = new BoostbackOracle(plainP, Rec(tight));
        BoostbackOracle.Need need = oracle.Evaluate(rs, vs, ts, null, gradient: true);
        Console.WriteLine(FormattableString.Invariant($"  at 0.7 of that peak: entry {need.EntryDv:F1} m/s, needs {need.RequiredKg:F0} kg against {seen.RequiredKg:F0} kg; peak after {need.EntryAfter.PeakAeroAccel / 9.80665:F2} g {need.EntryNote}"));
        Check("an entry burn is kept", need.Ok && need.EntryDv > 0.0, $"{need.EntryDv} m/s");
        Check("priced on top of the boostback and landing", Math.Abs(need.RequiredKg - oracle.RequiredKg(need.BoostbackDv, need.EntryDv)) < 1e-6 && need.RequiredKg > seen.RequiredKg,
            FormattableString.Invariant($"{need.RequiredKg:F1} kg"));
        Check("the same boostback", Math.Abs(need.BoostbackDv - seen.BoostbackDv) < 0.5, FormattableString.Invariant($"{need.BoostbackDv:F1} against {seen.BoostbackDv:F1} m/s"));
        Check("with the peak brought under", tight.Ratio(need.EntryAfter) <= 1.0, FormattableString.Invariant($"{tight.Ratio(need.EntryAfter):F4}"));
        bool finite = need.GradPosition.All(double.IsFinite) && need.GradVelocity.All(double.IsFinite) && double.IsFinite(need.GradTime);
        BoostbackOracle.Need without = new BoostbackOracle(plainP, Rec(EntryLimits.None)).Evaluate(rs, vs, ts, null, gradient: true);
        double gv = Norm(need.GradVelocity), gv0 = Norm(without.GradVelocity);
        Check("its slopes are finite and steeper than without it", finite && gv > gv0, FormattableString.Invariant($"|dR/dv| {gv:F1} against {gv0:F1} kg per m/s"));

        AscentProblem entryP = baseP.WithRecovery(Rec(tight));
        AscentSolution withEntry = AscentScvx.Solve(entryP);
        Console.WriteLine(FormattableString.Invariant($"  planned with it: {withEntry.Message}, {withEntry.FinalMass / 1000.0:F2} t to orbit against {plain.FinalMass / 1000.0:F2}, keeps {withEntry.RecoveryReserveKg:F0} kg against {plain.RecoveryReserveKg:F0}, entry {withEntry.EntryDv:F0} m/s"));
        Check("the plan with the limit is usable", withEntry.Usable, withEntry.Message);
        // The plan may keep less than without the limit: it reshapes the climb so the booster separates where a smaller entry burn will do, and pays for that in orbit.
        Check("and reports the burn, paid for in orbit", withEntry.EntryDv > 0.0 && withEntry.FinalMass < plain.FinalMass,
            FormattableString.Invariant($"{withEntry.EntryDv:F0} m/s, {withEntry.FinalMass:F0} against {plain.FinalMass:F0} kg"));
        Check("its reserve covers its need", withEntry.RecoveryReserveKg >= withEntry.RecoveryRequiredKg - 1.0,
            FormattableString.Invariant($"{withEntry.RecoveryReserveKg:F0} against {withEntry.RecoveryRequiredKg:F0} kg"));
        return Done();
    }

    private static int Done()
    {
        Console.WriteLine(_fails == 0 ? "  all entry burn checks pass" : $"  {_fails} entry burn check(s) FAILED");
        return _fails == 0 ? 0 : 1;
    }

    private static double Ground(in ImpactPrediction a, in ImpactPrediction b)
    {
        double dx = a.Fx.V - b.Fx.V, dy = a.Fy.V - b.Fy.V, dz = a.Fz.V - b.Fz.V;
        return Math.Sqrt(dx * dx + dy * dy + dz * dz);
    }

    private static double Norm(double[] g) => Math.Sqrt(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
}
