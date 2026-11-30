using System.Globalization;
using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// --catch-twist: THE CATCH TWIST PRICE (Scvx6DofConfig.CatchTwistWeight) on touchdown plans from the 2026-11-29 13:20-13:36 catches' own states, on --catch's
/// Starship-like model and tower fixture, with the roll the flights had (the RCS's 150 kN m about the long axis; --catch's model has 30 kN m).
///  WHY. Those four catches held the pins on the catch's line only at the plan's end. Every plan grew a twist mid-plan and gave it back at the end (13:24's plan at
///  74178.1: +18 to +43 deg and back), the flight followed its plan within 0.2 deg, and the pins came to the rails 8-17 deg off the line until the last 0.1-0.3 m.
/// Each case is planned with the price off (as flown) and on (CatchAimRules.TwistPricePerDeg2S, or --twist-weight w), the end heading chosen as CatchTerminalYaw does
/// (CatchAimRules.NearestLineYaw from the pins' heading, the pins along the rails: site north).
///  1. The four hand-overs (cycle.csv's first row, belly first at 550-560 m, a coast and the flip): with the price, converged, the corridor met as --catch samples it,
///     and the planned twist at most TwistAfterFlipMaxDeg on the burn once the tilt is under 30 deg.
///  2. Two states in the flip as flown (13:24 at 74177.43, tilt 24 deg and 18.5 deg of twist; 13:28 at 74179.06, tilt 37 and -15.4), a burn from there: with the
///     price, the planned twist at most TwistAfterFlipMaxDeg from TwistSettleS into the plan on.
///  3. The subproblem's own twist entries (Scvx6DofSubproblemScs: P's 2x2 blocks on q_w, q_z and c's on the burn's and the coast's seconds), priced at two points
///     off the last assembly's reference, change by what the merit's model of the price (Scvx6DofSolver.CatchTwistModelCost) says: a sign or scale error in P or in
///     the durations' price shows here, not only in how fast the twist comes down.
/// The twist is CatchTwistDeg, the priced measure: 2 asin |tau|, the twist itself once upright and cos(a/2) of it in the flip (a, the pitch about the pins). It is the
/// twist about the end's vertical alone and is zero for a turn about any horizontal axis, so it is not the pins' heading in a tilted craft. That is reported beside it
/// as "pins": CatchAimRules.LineTwistDeg(BodyXHeading(q), the catch's line), what the stall cut and the tower measure, modulo 180 (NaN-free only while the pins are
/// within about 78 deg of level). Both are held to TwistAfterFlipMaxDeg over the same stretch of the plan (check 1 and 2).
/// </summary>
internal static partial class CatchCorridorCheck
{
    private const double TwistAfterFlipMaxDeg = 5.0, TwistSettleS = 2.0, TwistRcsRollNm = 1.5e5;

    private sealed record TwistCase(string Name, double[] X0, double Coast, double Burn, int Nodes, int CoastIntervals);

    internal static int Twist(bool verbose)
    {
        _verbose = verbose;
        double weight = Arg("--twist-weight", CatchAimRules.TwistPricePerDeg2S);
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"CATCH TWIST: the pins on the catch's line through the plan, priced at {weight:G4} per deg^2 s on the burn (a quarter on the coast), on the 2026-11-29 catches' states"));
        Dynamics6Dof.Params dyn = Params(TwistRcsRollNm);

        // cycle.csv rows: rx, ry, alt (z), vx, vy, vz, qw, qx, qy, qz, wx, wy, wz, mass (site frame, the catch point the origin). Coast and burn from the plans published there.
        TwistCase[] handovers =
        [
            new("13:20 hand-over (74170.14)", [2.12397, -2.75868, 550.906, -0.352472, 0.00604761, -45.4256, 0.493945, -0.508906, 0.503245, -0.493738, -0.00140227, 0.00106713, -0.00175593, 106224], 8.2, 9.7, 25, 10),
            new("13:24 hand-over (74168.29)", [-6.74375, -5.98118, 561.161, 0.121503, -0.235914, -46.47, 0.507681, -0.48483, 0.538987, -0.465502, 0.0346655, 0.0042755, -0.02816, 105231], 7.3, 11.2, 25, 10),
            new("13:28 hand-over (74169.97)", [-5.84834, -4.74835, 559.823, 0.156598, 0.0390922, -46.1267, 0.487868, -0.511764, 0.509069, -0.490847, 0.00195685, 0.00317467, -0.010997, 105697], 8.2, 9.7, 25, 10),
            new("13:36 hand-over (74169.92)", [-6.35741, -7.0467, 559.155, 0.205055, 0.161383, -46.0737, 0.503873, -0.521865, 0.496097, -0.477134, 7.06139e-05, 0.00161901, -0.000263097, 106101], 8.2, 9.6, 25, 10),
        ];
        TwistCase[] inFlip =
        [
            new("13:24 in the flip (74177.43, tilt 24, twist +18.5)", [-3.23779, -13.4272, 152.858, 5.34411, -0.675436, -39.2517, 0.786834, -0.195699, 0.0754631, -0.58043, 0.251337, -0.177658, -0.0750162, 103756], 0.0, 8.5, 25, 0),
            new("13:28 in the flip (74179.06, tilt 37, twist -15.4)", [-8.102, -0.0951746, 149.327, 4.9925, 2.0739, -41.2491, 0.556159, -0.244643, 0.198503, -0.769047, 0.260911, 0.179702, 0.0956674, 104533], 0.0, 9.3, 25, 0),
        ];

        bool ok = true;
        string[] argv = Environment.GetCommandLineArgs();
        int only = Array.IndexOf(argv, "--case") is int ci && ci >= 0 && ci + 1 < argv.Length ? int.Parse(argv[ci + 1], CultureInfo.InvariantCulture) : -1;
        TwistCase[] all = [.. handovers, .. inFlip];
        for (int i = 0; i < all.Length; i++)
        {
            if (only >= 0 && i != only)
                continue;
            TwistCase c = all[i];
            bool flip = i >= handovers.Length;
            double[] xf = TwistTarget(c.X0);
            Console.WriteLine();
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture, $"  {c.Name}: end heading {Math.Atan2(xf[9], xf[6]) * 360.0 / Math.PI:F1} deg, twist now {Scvx6DofConfig.CatchTwistDeg(xf.AsSpan(6, 4), c.X0.AsSpan(6, 4)):F1} deg"));
            // Refined on the flight's own virtual-control scales (5 m, 5 m/s, 0.005 a quaternion component, 0.01 rad/s, 0.5 % of the mass: Ksa6DofSetup), not --catch's
            // loose attitude: on XScale's 1 a plan could turn its attitude on virtual control, which the flight's gate refuses.
            double[] vc = [5, 5, 5, 5, 5, 5, 0.005, 0.005, 0.005, 0.005, 0.01, 0.01, 0.01, Scvx6DofConfig.CatchMassVirtualControlShare * c.X0[13]];
            Result off = Solve(dyn, c.X0, c.Coast, c.Burn, c.Nodes, c.CoastIntervals, Spec(), 0.0, xfIn: xf, rcsRollNm: TwistRcsRollNm, refinedVc: vc);
            Result on = Solve(dyn, c.X0, c.Coast, c.Burn, c.Nodes, c.CoastIntervals, Spec(), 0.0, keep: true, xfIn: xf, twistWeight: weight, rcsRollNm: TwistRcsRollNm, refinedVc: vc);
            Print("price off", off);
            Print("price on", on);
            TwistProfile pOff = Profile(off, xf, c), pOn = Profile(on, xf, c);
            PrintProfile("off", pOff, flip);
            PrintProfile("on", pOn, flip);

            bool converged = on.Converged;
            bool met = on.FunnelOverM <= 0.25 && on.HullPenetrationM <= 0.0 && on.CaptureOverM <= 0.0;
            double held = flip ? pOn.AfterSettleDeg : pOn.UprightBurnDeg;
            bool aligned = held <= TwistAfterFlipMaxDeg;
            double pinsHeld = flip ? pOn.PinsAfterSettleDeg : pOn.PinsUprightBurnDeg;
            bool pinsAligned = pinsHeld <= TwistAfterFlipMaxDeg;
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"      {(converged ? "PASS" : "FAIL")} converged with the price ({on.Iterations} iterations, {on.RejectedRho} rejected against {off.RejectedRho} without)"));
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"      {(met ? "PASS" : "FAIL")} corridor sampled with the price: funnel +{Math.Max(on.FunnelOverM, 0):F2} m, capture +{Math.Max(on.CaptureOverM, 0):F2} m, hull into boxes {Math.Max(on.HullPenetrationM, 0):F2} m"));
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"      {(aligned ? "PASS" : "FAIL")} twist {(flip ? $"from {TwistSettleS:F0} s on" : "on the burn under 30 deg of tilt")} at most {held:F1} deg (limit {TwistAfterFlipMaxDeg:F0}; without the price {(flip ? pOff.AfterSettleDeg : pOff.UprightBurnDeg):F1})"));
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"      {(pinsAligned ? "PASS" : "FAIL")} the pins' heading off the line {(flip ? $"from {TwistSettleS:F0} s on" : "on the burn under 30 deg of tilt")} at most {pinsHeld:F1} deg (limit {TwistAfterFlipMaxDeg:F0}; without the price {(flip ? pOff.PinsAfterSettleDeg : pOff.PinsUprightBurnDeg):F1})"));
            ok &= converged && met && aligned && pinsAligned;

            // 3. The subproblem's twist entries against the merit's model of the price, at the last assembly's reference: two points off it, the same change.
            if (on.Solver is { } s)
            {
                double[] x2 = (double[])s.ReferenceX.Clone();
                double sig2 = s.Sigma, sigC2 = s.CoastSigma;
                // Every node's quaternion moved (unnormalised: the price is linear in q), and both durations stretched.
                double[] x1 = (double[])x2.Clone();
                for (int k = 1; k < c.Nodes; k++)
                    for (int a = 0; a < 4; a++)
                        x1[k * NX + 6 + a] += 0.03 * Math.Sin(1.7 * k + 2.3 * a + 0.4);
                double sig1 = sig2 + 0.4, sigC1 = sigC2 + (c.CoastIntervals > 0 ? 0.3 : 0.0);
                (double a1, double m1) = s.CatchTwistSubproblemCheck(x1, sig1, sigC1);
                (double a2, double m2) = s.CatchTwistSubproblemCheck(x2, sig2, sigC2);
                // The durations alone: the same states, the burn and the coast stretched.
                (double a3, double m3) = s.CatchTwistSubproblemCheck(x2, sig1, sigC1);
                double dA = a1 - a2, dM = m1 - m2, dAt = a3 - a2, dMt = m3 - m2;
                bool same = Math.Abs(dA - dM) <= 1e-7 * Math.Max(1.0, Math.Abs(dM)) && Math.Abs(dAt - dMt) <= 1e-7 * Math.Max(1.0, Math.Abs(dMt))
                            && Math.Abs(dM) > 0.0;
                Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                    $"      {(same ? "PASS" : "FAIL")} the subproblem's twist entries: a step changes them by {dA:G6} (the durations alone {dAt:G6}), the merit's model by {dM:G6} ({dMt:G6})"));
                ok &= same;
                s.Dispose();
            }
        }

        // The price off assembles the problem it did: no P entry is added (Scvx6DofSubproblemScs.AssembleObjective), so --problem-hash's hash is the check there.
        Console.WriteLine();
        Console.WriteLine(ok ? "PASS - the catch twist" : "FAIL - see above");
        return ok ? 0 : 1;
    }

    /// <summary>The plan's end for a catch from <paramref name="x0"/>: upright at the catch's heading nearest the pins' (model +X) heading now, the pins along site north.</summary>
    private static double[] TwistTarget(double[] x0)
    {
        double[] xf = Target(x0);
        double now = CatchAimRules.BodyXHeading(x0[6], x0[7], x0[8], x0[9]);
        CatchAimRules.LineBaseYaw(1.0, 0.0, 0.0, 1.0, out double baseYaw);
        double yaw = CatchAimRules.NearestLineYaw(double.IsFinite(now) ? now : 2.0 * Math.Atan2(x0[9], x0[6]), baseYaw);
        xf[6] = Math.Cos(0.5 * yaw);
        xf[7] = xf[8] = 0.0;
        xf[9] = Math.Sin(0.5 * yaw);
        return xf;
    }

    private sealed class TwistProfile
    {
        public double MaxDeg, UprightBurnDeg, AfterSettleDeg, EndDeg;
        // The pins' own heading off the catch's line (CatchAimRules.LineTwistDeg of BodyXHeading), the same samples: on the burn under 30 deg of tilt, from
        // TwistSettleS on, under 20 deg of tilt, at the end.
        public double PinsUprightBurnDeg, PinsAfterSettleDeg, PinsLow20Deg, PinsEndDeg;
        public string Line = "", PinsLine = "";
    }

    /// <summary>The plan's twist sampled every 0.25 s (slerp between nodes): its largest, on the burn under 30 deg of tilt, from TwistSettleS on, at the end; and a line of it per second.</summary>
    private static TwistProfile Profile(Result r, double[] xf, TwistCase c)
    {
        var p = new TwistProfile();
        CatchAimRules.LineBaseYaw(1.0, 0.0, 0.0, 1.0, out double baseYaw);
        var pinsLine = new System.Text.StringBuilder();
        int n = c.Nodes, ci = c.CoastIntervals;
        double coast = r.Coast, burn = r.Burn, total = coast + burn;
        Span<double> q = stackalloc double[4];
        var line = new System.Text.StringBuilder();
        double nextPrint = 0.0;
        for (double t = 0.0; t <= total + 1e-9; t += 0.25)
        {
            int k;
            double frac;
            if (ci > 0 && t < coast) { double dt = coast / ci; k = Math.Min((int)(t / dt), ci - 1); frac = t / dt - k; }
            else { double dt = burn / (n - 1 - ci); double b = Math.Min((t - coast) / dt, n - 1 - ci - 1e-9); int kb = (int)b; k = ci + kb; frac = b - kb; }
            ColdSeed6Dof.Slerp(r.X.AsSpan(k * NX + 6, 4), r.X.AsSpan((k + 1) * NX + 6, 4), frac, q);
            double twist = Scvx6DofConfig.CatchTwistDeg(xf.AsSpan(6, 4), q);
            double tilt = 2.0 * Math.Asin(Math.Clamp(Math.Sqrt(q[1] * q[1] + q[2] * q[2]) / Math.Sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]), 0, 1)) * 180 / Math.PI;
            double pins = CatchAimRules.LineTwistDeg(CatchAimRules.BodyXHeading(q[0], q[1], q[2], q[3]), baseYaw);
            p.MaxDeg = Math.Max(p.MaxDeg, twist);
            if (t >= coast && tilt < 30.0)
            {
                p.UprightBurnDeg = Math.Max(p.UprightBurnDeg, twist);
                if (double.IsFinite(pins))
                    p.PinsUprightBurnDeg = Math.Max(p.PinsUprightBurnDeg, pins);
            }
            if (t >= TwistSettleS)
            {
                p.AfterSettleDeg = Math.Max(p.AfterSettleDeg, twist);
                if (double.IsFinite(pins))
                    p.PinsAfterSettleDeg = Math.Max(p.PinsAfterSettleDeg, pins);
            }
            if (t >= coast && tilt < 20.0 && double.IsFinite(pins))
                p.PinsLow20Deg = Math.Max(p.PinsLow20Deg, pins);
            p.EndDeg = twist;
            p.PinsEndDeg = pins;
            if (t >= nextPrint - 1e-9)
            {
                line.Append(string.Create(CultureInfo.InvariantCulture, $" {twist:F1}"));
                pinsLine.Append(string.Create(CultureInfo.InvariantCulture, $" {pins:F1}"));
                nextPrint += 1.0;
            }
        }
        p.Line = line.ToString();
        p.PinsLine = pinsLine.ToString();
        return p;
    }

    private static void PrintProfile(string label, TwistProfile p, bool flip)
    {
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"      twist {label,-3}: largest {p.MaxDeg:F1} deg, on the burn under 30 deg tilt {p.UprightBurnDeg:F1}, from {TwistSettleS:F0} s {p.AfterSettleDeg:F1}, end {p.EndDeg:F1}; each second:{p.Line}"));
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"      pins  {label,-3}: on the burn under 30 deg tilt {p.PinsUprightBurnDeg:F1} deg, under 20 deg {p.PinsLow20Deg:F1}, from {TwistSettleS:F0} s {p.PinsAfterSettleDeg:F1}, end {p.PinsEndDeg:F1}; each second:{p.PinsLine}"));
    }
}
