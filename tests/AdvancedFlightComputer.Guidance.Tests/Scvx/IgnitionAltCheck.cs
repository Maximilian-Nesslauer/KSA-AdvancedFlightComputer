using System.Diagnostics;
using System.Globalization;
using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// --ignition-alt (2026-11-30): ALTERNATIVES TO THE FUEL PRICE for a physically decided ignition, on the 2026-11-29 catch tracks (--catch-flown's p2, p3, p6), flown
/// CLOSED LOOP to the end rather than "the craft flies its plan exactly".
/// <para>
/// What is new against --catch-flown:
///  - THE COAST AS FLIGHT HAS IT: every solver built on plain gravity and the learnt bias written into the burn's params afterwards (Ksa6DofGuidance.CommitInputs),
///    so the coast never sees the bias (Scvx6DofSolver._dynCoast, a copy made at the build) unless Scvx6DofSolver.CoastFollowsDyn;
///  - A TRUTH after the hand-over: the craft integrated (RK4, 20 ms) on the plan's own model with the bias in the coast and the burn alike, under the controls of the
///    plan in force, re-solved every 0.1 s from where the truth is, through the ignition and the burn to the catch; the ignition is where the truth lit;
///  - flight's rules after the hand-over: the 1 s ignition lock, NO LATER IGNITION 0.2 s anchored on the earliest promise, NO LATER TOUCHDOWN 0.5 s on a probe's plan,
///    and NO LIGHT ON A POOR PLAN (held while the whole-plan defect is over 1 with more than 2 s of the plan's coast left; released on a plan at 1x or less);
///  - the hand-over by flight's rule on the committed ignition (CatchApproachRules.HandoverDue), else at the track's end (the flights' hand-over state);
///  - every published plan's ignition logged, for the SLIDE (least-squares slope of the promised ignition against the clock: 0 fixed, 1 keeps its lead), and every
///    plan's INTEGRATED PHANTOM (the sum of its interval defects carried to the plan's end: the miss its own controls would make with no virtual control).
/// </para>
/// Variants (--alt-variants a,b,...): B as built; C B with the coast fixed; F the coast fixed and a FEASIBILITY-FIRST IGNITION (the latest coast whose plan is
/// physical over all of it, integrated phantom within the capture band, inside the corridor and over the mass floor, by a 1-D search on the plan's own solver at the
/// tight price, the ignition locked there between searches, no probe, no hold); M C with the plan's thrust ceiling under full before ignition (--alt-share);
/// FM F with that ceiling; P C with the hand-over only on a physical plan; W the fuel price alone in place of the probe (no probe, a stronger fuel weight: not available
/// in this build, so W is C without the probe); FB F with the coast bug left in.
/// <para>
/// FFI ON THE FLIGHT'S OWN CLASSES (ported 2026-11-30): the search is IgnitionSearch.Run, each candidate judged by IgnitionSearch.Judge on the limits flight reads
/// (IgnitionSearch.Limits.For the corridor: the envelope's end speed for the phantom velocity and the end's speed, the funnel's radius for the end's place, the mass
/// floor), the integrated phantom Scvx6DofSolver.IntegratedPhantom; when a search is due, how early a candidate may light, what a landed answer does and when the
/// plan is committed are IgnitionSearchRules' (Due, MinCandidateCoastS, Answer, Committed). Only the candidate's solve is the replay's own (FlightPricing and
/// FlightGate, the mirrors of Ksa6DofGuidance's), the search being instantaneous here: --ffi-budget s stands for the search's wall time at 1x (1 s).
/// </para>
/// </summary>
internal static partial class CatchCorridorCheck
{
    /// <summary>Gravity the replay's solvers are built on, NaN for the params as given (FlownSolver).</summary>
    private static double _altBuildGz = double.NaN;

    private sealed class AltOptions
    {
        public string Name = "B";
        public bool CoastFix;
        public bool Probe = true;
        public bool Hold = true;
        public bool NoLaterIgnition = true;
        public bool Ffi;
        public double PreIgnitionShare = 1.0;
        public bool PhysHandover;
        /// <summary>FS: THE HAND-OVER START (GuidanceWindow.BellyflopForecastOrigin): the standby solves from the track itself (a perfect forecast, body rates zeroed)
        /// ForecastBeforeHandoverS before the ignition-lead hand-over, at that time, until that start is ForecastEndLeadS away; then from the craft as before.</summary>
        public bool Forecast;
        public double ForecastBeforeHandoverS = 2.0, ForecastEndLeadS = 1.0, ForecastMoveS = 0.3;
        // Flight's (IgnitionSearchRules): the period, a candidate's iterations; and the search's wall time at 1x, which sets how early a candidate may light.
        public double FfiPeriodS = IgnitionSearchRules.PeriodS;
        public int FfiIterations = IgnitionSearchRules.IterationsPerTest;
        public double FfiBudgetS = 1.0;
        // P's physical hand-over: the integrated phantom within this band.
        public double PhantomPosM = 2.0, PhantomVelMs = 1.0;

        public static AltOptions Of(string name, double share)
        {
            var o = new AltOptions { Name = name };
            switch (name)
            {
                case "B": break;
                case "C": o.CoastFix = true; break;
                case "W": o.CoastFix = true; o.Probe = false; break;
                case "F": o.CoastFix = true; o.Probe = false; o.Hold = false; o.Ffi = true; break;
                case "FM": o.CoastFix = true; o.Probe = false; o.Hold = false; o.Ffi = true; o.PreIgnitionShare = share; break;
                case "FB": o.CoastFix = false; o.Probe = false; o.Hold = false; o.Ffi = true; break;
                case "FS": o.CoastFix = true; o.Probe = false; o.Hold = false; o.Ffi = true; o.Forecast = true; break;
                case "M": o.CoastFix = true; o.PreIgnitionShare = share; break;
                case "P": o.CoastFix = true; o.PhysHandover = true; break;
                default: throw new ArgumentException("variant " + name);
            }
            return o;
        }
    }

    private sealed class AltResult
    {
        public string Label = "";
        public double HandoverZ = double.NaN, HandoverT = double.NaN;
        public string Reason = "";
        public List<(double T, double Ign)> StandbyIgn = [], FlyIgn = [];
        public double HandoverWhole = double.NaN, HandoverPhantomZ = double.NaN, HandoverPhantomV = double.NaN, HandoverPlanIgnZ = double.NaN, HandoverPlanBurn = double.NaN;
        public double PlanIgnAbsAtHandover = double.NaN;
        public double LitT = double.NaN, LitZ = double.NaN, LitVz = double.NaN;
        public double EndDz = double.NaN, EndLat = double.NaN, EndSpeed = double.NaN, EndVz = double.NaN, BurnS = double.NaN, PropellantLeftKg = double.NaN;
        public bool Caught, RanDry, Crashed;
        public int Probes, ProbesKept, Holds, FfiSearches, FfiTests, FfiFound, FfiLocked, FfiAdopted, Refused, FlyRefused, Solves;
        public double SolveMs, FfiMs, FfiMaxMs;
        public double MaxPhantomZBeforeIgn, MaxPhantomVBeforeIgn;
        public string End = "";
        public List<string> Notes = [];
    }

    // ------------------------------------------------------------------- physics of a plan

    /// <summary>The plan's integrated phantom (Scvx6DofSolver.IntegratedPhantom, flight's): (|position|, |velocity|), and the vertical parts signed.</summary>
    private static (double Pos, double Vel, double Z, double Vz) IntegratedPhantom(Scvx6DofSolver s, double[] state)
    {
        IgnitionSearch.Phantom p = s.IntegratedPhantom(state);
        return (p.PosM, p.VelMs, p.Z, p.Vz);
    }

    /// <summary>The ignition lock, s (Ksa6DofGuidance.IgnitionLockS).</summary>
    private const double AltLockS = 1.0;

    // ------------------------------------------------------------------- the truth

    /// <summary>The plan's controls at tau s after it was published, between its nodes (first-order hold), the last past its end.</summary>
    private static void ControlAt(FlownPlan p, int n, int c, double tau, Span<double> u)
    {
        int nu = p.U.Length / n;
        if (tau <= 0.0) { p.U.AsSpan(0, nu).CopyTo(u); return; }
        double tEnd = NodeTime(n - 1, n, c, p.Coast, p.Sigma);
        if (tau >= tEnd) { p.U.AsSpan((n - 1) * nu, nu).CopyTo(u); return; }
        int j = 0;
        while (j < n - 2 && NodeTime(j + 1, n, c, p.Coast, p.Sigma) <= tau) j++;
        double t0 = NodeTime(j, n, c, p.Coast, p.Sigma), t1 = NodeTime(j + 1, n, c, p.Coast, p.Sigma);
        double f = t1 - t0 > 1e-9 ? Math.Clamp((tau - t0) / (t1 - t0), 0.0, 1.0) : 1.0;
        for (int i = 0; i < nu; i++) u[i] = p.U[j * nu + i] + f * (p.U[(j + 1) * nu + i] - p.U[j * nu + i]);
    }

    /// <summary>The truth on <paramref name="dt"/> s under the plan's controls: engine off until the plan's ignition (and while held), RK4 at 20 ms.</summary>
    private static void TruthStep(double[] x, FlownPlan p, int n, int c, double tau0, double dt, Dynamics6Dof.Params burn, Dynamics6Dof.Params coast, bool allowLight, ref bool lit)
    {
        const double h = 0.02;
        int steps = Math.Max(1, (int)Math.Round(dt / h));
        double hh = dt / steps;
        int nu = p.U.Length / n;
        var u0 = new double[nu]; var um = new double[nu]; var u1 = new double[nu];
        var k1 = new double[NX]; var k2 = new double[NX]; var k3 = new double[NX]; var k4 = new double[NX]; var xt = new double[NX];
        for (int j = 0; j < steps; j++)
        {
            double tau = tau0 + j * hh;
            if (!lit && allowLight && tau >= p.Coast - 1e-9)
                lit = true;
            bool on = lit && x[13] > FlownDryKg;
            Dynamics6Dof.Params pr = on ? burn : coast;
            ControlAt(p, n, c, tau, u0);
            ControlAt(p, n, c, tau + 0.5 * hh, um);
            ControlAt(p, n, c, tau + hh, u1);
            Dynamics6Dof.Eval(x, u0, pr, k1);
            for (int i = 0; i < NX; i++) xt[i] = x[i] + 0.5 * hh * k1[i];
            Dynamics6Dof.Eval(xt, um, pr, k2);
            for (int i = 0; i < NX; i++) xt[i] = x[i] + 0.5 * hh * k2[i];
            Dynamics6Dof.Eval(xt, um, pr, k3);
            for (int i = 0; i < NX; i++) xt[i] = x[i] + hh * k3[i];
            Dynamics6Dof.Eval(xt, u1, pr, k4);
            for (int i = 0; i < NX; i++) x[i] += hh / 6.0 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
            double qn = Math.Sqrt(x[6] * x[6] + x[7] * x[7] + x[8] * x[8] + x[9] * x[9]);
            for (int i = 6; i < 10; i++) x[i] /= qn;
            // The attitude controller: the plan's attitude and rates held exactly (flight's attitude feedback tracks the plan), the translation the truth's own.
            if (TrackAttitude)
                AttitudeAt(p, n, c, tau + hh, x);
        }
    }

    /// <summary>--alt-open-attitude: the truth flies the plan's torques open loop rather than holding its attitude.</summary>
    private static bool TrackAttitude = true;
    private static double TruthErr;
    private static bool FfiDiag;

    /// <summary>The plan's attitude (slerp) and body rates (linear) at tau s after it was published, written into x.</summary>
    private static void AttitudeAt(FlownPlan p, int n, int c, double tau, double[] x)
    {
        double tEnd = NodeTime(n - 1, n, c, p.Coast, p.Sigma);
        tau = Math.Clamp(tau, 0.0, tEnd);
        int j = 0;
        while (j < n - 2 && NodeTime(j + 1, n, c, p.Coast, p.Sigma) <= tau) j++;
        double t0 = NodeTime(j, n, c, p.Coast, p.Sigma), t1 = NodeTime(j + 1, n, c, p.Coast, p.Sigma);
        double f = t1 - t0 > 1e-9 ? Math.Clamp((tau - t0) / (t1 - t0), 0.0, 1.0) : 1.0;
        Span<double> q = stackalloc double[4];
        ColdSeed6Dof.Slerp(p.X.AsSpan(j * NX + 6, 4), p.X.AsSpan((j + 1) * NX + 6, 4), f, q);
        for (int i = 0; i < 4; i++) x[6 + i] = q[i];
        for (int i = 10; i < 13; i++) x[i] = p.X[j * NX + i] + f * (p.X[(j + 1) * NX + i] - p.X[j * NX + i]);
    }

    // ------------------------------------------------------------------- feasibility-first ignition

    /// <summary>
    /// THE LATEST PHYSICAL IGNITION from <paramref name="x0"/>, as flight searches it (Ksa6DofGuidance.SearchIgnition): IgnitionSearch.Run over the coast on the plan's
    /// own solver and problem, each candidate pinned (CoastSigmaFixed), seeded from the last solved plan node for node with the plan's end kept, solved at the tight
    /// price over the whole plan, and judged by IgnitionSearch.Judge on the limits flight reads off the corridor; no candidate sooner than
    /// IgnitionSearchRules.MinCandidateCoastS at the search's wall time (--ffi-budget). The answer is put in as flight puts it (IgnitionSearchRules.Answer): Adopted, the
    /// solver left on the search's plan; LockAt, the ignition to lock (NaN: the lock in force stands); the solver otherwise left on what it had.
    /// </summary>
    private static (FlownPlan? Adopted, double LockAt) FfiSearch(Scvx6DofSolver s, Scvx6DofConfig cfg, FlightPricing pr, double[] x0, double now, FlownPlan cur,
                                                                  AltOptions o, AltResult r, double realNow = double.NaN)
    {
        const int n = ReplayNodes, c = ReplayCoastIntervals;
        var clock = Stopwatch.StartNew();
        // From a forecast start (FS) the plans start at now, ahead of the clock (realNow): candidates' coasts count from now, the answer is put in on the clock.
        if (!double.IsFinite(realNow)) realNow = now;
        double forecastLead = Math.Max(now - realNow, 0.0);
        double elapsed = now - cur.T;
        double endAbs = cur.T + cur.Coast + cur.Sigma;
        double c0 = Math.Max(cur.Coast - elapsed, 0.0);
        double[] xKeep = (double[])s.ReferenceX.Clone(), uKeep = (double[])s.ReferenceU.Clone();
        double sigKeep = s.Sigma, cKeep = s.CoastSigma;
        double? fixedKeep = cfg.CoastSigmaFixed;
        int stageKeep = pr.Stage;
        pr.Stage = FlightPricing.Stages;
        pr.ForceTight = true;
        // The seed for each candidate: the last solved plan, node for node.
        double[] xSeed = (double[])xKeep.Clone(), uSeed = (double[])uKeep.Clone();
        double seedS = sigKeep;
        double[] xf = Target(x0);
        // Flight's limits: the gate's own tolerances (1 m, twice 0.5 m/s) where the corridor states none.
        IgnitionSearch.Limits limits = IgnitionSearch.Limits.For(s.CatchValues, 1.0, 1.0);
        FlownPlan? best = null;
        double[]? bestX = null, bestU = null;
        IgnitionSearch.Candidate Test(double cand)
        {
            double burn = Math.Max(endAbs - now - cand, 0.5 * Math.Max(seedS, 1.0));
            var xs = (double[])xSeed.Clone();
            var us = (double[])uSeed.Clone();
            ColdReferenceShift.Apply(xs, n, burn, x0, c, cand, keepEnd: true);
            cfg.CoastSigmaFixed = cand;
            s.Reseed(x0, xs, us, burn, trustRegion: s.TrustRegionMax, coastSigma: cand);
            pr.Apply(s, n, c, burn + cand, burn, cand);
            s.Solve(o.FfiIterations);
            double gate = FlightGate(s, x0[13], out double[]? st, out string where);
            if (st == null)
                return new IgnitionSearch.Candidate { Coast = cand, Why = "no mass history" };
            // The next candidate starts from this one, whatever it found.
            xSeed = (double[])s.ReferenceX.Clone(); uSeed = (double[])s.ReferenceU.Clone(); seedS = s.Sigma;
            if (!(gate <= 1.0))
                return new IgnitionSearch.Candidate { Coast = cand, Gate = gate, Why = string.Create(CultureInfo.InvariantCulture, $"gate {gate:F2}x on {where}") };
            FlownPlan p = Publish(s, now, st);
            int last = p.X.Length - NX;
            double dx = p.X[last] - xf[0], dy = p.X[last + 1] - xf[1], dz = p.X[last + 2] - xf[2];
            double dvx = p.X[last + 3] - xf[3], dvy = p.X[last + 4] - xf[4], dvz = p.X[last + 5] - xf[5];
            var cd = new IgnitionSearch.Candidate
            {
                Coast = cand, Solved = true, Gate = gate, Burn = p.Sigma, Whole = p.WholeDefect, Phantom = s.IntegratedPhantom(st), Excess = p.Excess,
                EndMassKg = p.EndMass, MassFloorKg = limits.MassFloorKg, EndMissM = Math.Sqrt(dx * dx + dy * dy + dz * dz),
                EndSpeedMissMs = Math.Sqrt(dvx * dvx + dvy * dvy + dvz * dvz), IgnitionHeightM = p.X[c * NX + 2],
            };
            cd = cd with { Why = IgnitionSearch.Judge(cd, limits) };
            if (cd.Physical && (best == null || cand > best.Coast))
            {
                best = p;
                bestX = (double[])s.ReferenceX.Clone();
                bestU = (double[])s.ReferenceU.Clone();
            }
            return cd;
        }
        var options = new IgnitionSearch.Options
        {
            ToleranceS = IgnitionSearchRules.ToleranceS,
            MinCoastS = forecastLead > 0.0 ? Math.Max(IgnitionSearchRules.MinCandidateCoastS(o.FfiBudgetS, 1.0, AltLockS) - forecastLead, 0.5)
                                           : IgnitionSearchRules.MinCandidateCoastS(o.FfiBudgetS, 1.0, AltLockS),
        };
        IgnitionSearch.Result res = IgnitionSearch.Run(c0, Test, options);
        if (FfiDiag)
            foreach (IgnitionSearch.Candidate cd in res.Tried)
                r.Notes.Add("   test " + cd.Text());
        pr.ForceTight = false;
        pr.Stage = stageKeep;
        // The answer as flight puts it in, the search's wall time on (--ffi-budget): what it found, from the plan in hand then.
        double found = res.Found ? now + res.Coast : double.NaN;
        (IgnitionSearchRules.Action action, string why) = IgnitionSearchRules.Answer(found, realNow, realNow + o.FfiBudgetS, cur.T + cur.Coast, AltLockS,
            samePlan: true, underCeiling: true, lockEngaged: false);
        bool adopt = action == IgnitionSearchRules.Action.LockAndAdopt && best != null;
        if (adopt)
        {
            cfg.CoastSigmaFixed = best!.Coast;
            s.Reseed(x0, bestX!, bestU!, best.Sigma, trustRegion: Math.Clamp(s.TrustRegion, 0.05, s.TrustRegionMax), coastSigma: best.Coast);
        }
        else
        {
            cfg.CoastSigmaFixed = fixedKeep;
            s.Reseed(x0, xKeep, uKeep, sigKeep, trustRegion: Math.Clamp(s.TrustRegion, 0.05, s.TrustRegionMax), coastSigma: cKeep);
        }
        double ms = clock.Elapsed.TotalMilliseconds;
        r.FfiSearches++;
        r.FfiTests += res.Tests;
        r.FfiMs += ms;
        r.FfiMaxMs = Math.Max(r.FfiMaxMs, ms);
        if (res.Found) r.FfiFound++;
        if (action != IgnitionSearchRules.Action.Keep) r.FfiLocked++;
        if (adopt) r.FfiAdopted++;
        if (_verbose)
            r.Notes.Add(string.Create(CultureInfo.InvariantCulture,
                $"FFI at t {now:F2} z {x0[2]:F0}: {res.Text()[..Math.Min(res.Text().Length, 160)]} -> {action}{(why.Length > 0 ? " (" + why + ")" : "")}, {ms:F0} ms"));
        return (adopt ? best : null, action == IgnitionSearchRules.Action.Keep ? double.NaN : found);
    }

    // ------------------------------------------------------------------- one flight

    private static AltResult RunAlt(string label, double[][] track, CatchCorridorSpec spec, AltOptions o)
    {
        const int n = ReplayNodes, c = ReplayCoastIntervals;
        Scvx6DofSolver.CoastFollowsDyn = o.CoastFix;
        _flownUprightLow = true;
        _flownFinalBraking = false;
        var r = new AltResult { Label = label };
        double bias = FlownBiasStandby;
        Dynamics6Dof.Params dyn = FlownParams(bias);
        _altBuildGz = -G;
        try
        {
        double[] first = State(track[0]);
        double massFloor = FlownDryKg + 0.01 * (first[13] - FlownDryKg);
        CatchCorridorValues standbyValues = FlownValues(spec, 1.0, massFloor);
        (double coast0, double burn0) = BellyflopSeeds(first, FlownTmax, spec);
        double trackEnd = track[^1][0];
        // FS: the hand-over start, kept and ended as flight keeps it (BellyflopForecastOrigin).
        double fAt = double.NaN;
        bool fEnded = false;
        double ForecastFor(double tNow, double ign)
        {
            if (!o.Forecast || fEnded) return double.NaN;
            double wanted = ign - LeadS - o.ForecastBeforeHandoverS;
            double at = double.IsFinite(fAt) && Math.Abs(wanted - fAt) <= o.ForecastMoveS ? fAt : wanted;
            if (!double.IsFinite(at) || at - tNow < o.ForecastEndLeadS || at >= trackEnd)
            {
                if (double.IsFinite(fAt)) { fEnded = true; r.Notes.Add(string.Create(CultureInfo.InvariantCulture, $"FS ends at t {tNow:F2}")); }
                fAt = double.NaN;
                return double.NaN;
            }
            fAt = at;
            return at;
        }
        double[] ForecastState(double at)
        {
            double[] xf = StateAt(track, at);
            xf[10] = xf[11] = xf[12] = 0.0;
            return xf;
        }
        double t0 = track[0][0];
        double cold0 = ForecastFor(t0, t0 + coast0);
        double coldAt = double.IsFinite(cold0) ? cold0 : t0;
        if (coldAt > t0)
        {
            first = ForecastState(coldAt);
            coast0 = Math.Max(coast0 - (coldAt - t0), 0.5);
        }
        var solveClock = new Stopwatch();
        solveClock.Start();
        var cold = FlownCold(dyn, first, coast0, burn0, n, c, standbyValues, FlownFloorBuilt, path: TrackSeedPath(track, coldAt, coast0, burn0));
        solveClock.Stop();
        using Scvx6DofSolver s = cold.S;
        FlightPricing pricing = cold.P;
        Scvx6DofConfig cfg = cold.Cfg;
        cfg.PlanThrustShare = o.PreIgnitionShare;
        FlownPlan? published = null;
        if (cold.Ok && FlightGate(s, first[13], out double[]? st0, out _) <= 1.0)
            published = Publish(s, coldAt, st0!);
        var margin = new CatchMarginTracker();
        var commit = new CatchIgnitionCommit();
        bool standbyKept = false;
        double endAnchor = double.NaN, ignitionAnchor = double.NaN, sigmaMaxBuilt0 = cfg.SigmaMax, coastMaxBuilt0 = cfg.CoastSigmaMax;
        double probeDoneAt = double.NegativeInfinity, probeTookS = 0.0;
        bool probedOnce = false;
        int seedNext = 0;
        double[] seeds = [8.0, 10.0, 12.0];
        double ffiIgn = double.NaN, ffiAt = double.NegativeInfinity;
        double t = track[0][0], end = track[^1][0], solverT = coldAt;
        while (t < end - 1e-9)
        {
            t = Math.Min(t + 0.2, end);
            double[] x0 = StateAt(track, t);
            // FS: from the track at the hand-over start, at its time (the solver's clock tO), while there is one.
            double tO = t;
            double fs = ForecastFor(t, double.IsFinite(ffiIgn) ? ffiIgn : published != null ? published.T + published.Coast : t + coast0);
            if (double.IsFinite(fs))
            {
                tO = fs;
                x0 = ForecastState(fs);
            }
            double elapsed = tO - solverT;
            double coastOld = s.CoastSigma, burnOld = s.Sigma;
            double coastNew = Math.Max(coastOld - elapsed, 0.0), burnNew = Math.Max(burnOld - Math.Max(elapsed - coastOld, 0.0), 0.15 * burnOld);
            if (standbyKept)
            {
                cfg.SigmaMax = Math.Max(Math.Min(sigmaMaxBuilt0, endAnchor + 0.5 - t - coastNew), cfg.SigmaMin + 1e-3);
                cfg.CoastSigmaMax = Math.Max(Math.Min(coastMaxBuilt0, ignitionAnchor + 0.2 - t), cfg.CoastSigmaMin + 1e-3);
                burnNew = Math.Min(burnNew, cfg.SigmaMax);
                coastNew = Math.Min(coastNew, cfg.CoastSigmaMax);
            }
            if (double.IsFinite(ffiIgn))
            {
                coastNew = Math.Max(ffiIgn - tO, 0.0);
                cfg.CoastSigmaFixed = coastNew;
            }
            var xs = new double[n * NX];
            var us = new double[s.ReferenceU.Length];
            Resample(s.ReferenceX, s.ReferenceU, n, c, coastOld, burnOld, elapsed, coastNew, burnNew, xs, us);
            ColdReferenceShift.Apply(xs, n, burnNew, x0, c, coastNew, keepEnd: true);
            s.Reseed(x0, xs, us, burnNew, trustRegion: Math.Clamp(s.TrustRegion, 0.05, s.TrustRegionMax), coastSigma: coastNew);
            pricing.Apply(s, n, c, burnNew + coastNew, burnNew, coastNew);
            solveClock.Start();
            ScvxStatus status = s.Solve(2);
            solveClock.Stop();
            r.Solves++;
            solverT = tO;
            double gate = FlightGate(s, first[13], out double[]? state, out _);
            bool ok = gate <= 1.0;
            if (ok || status is ScvxStatus.Failed or ScvxStatus.TrustRegionCollapsed)
                pricing.Stage = Math.Clamp(pricing.Stage + (ok ? 1 : -1), 0, FlightPricing.Stages);
            if (ok)
            {
                published = Publish(s, tO, state!);
                if (standbyKept)
                {
                    endAnchor = Math.Min(endAnchor, t + published.Coast + published.Sigma);
                    ignitionAnchor = Math.Min(ignitionAnchor, t + published.Coast);
                }
                r.StandbyIgn.Add((t, tO + published.Coast));
                var ph = IntegratedPhantom(s, state!);
                r.Notes.Add(string.Create(CultureInfo.InvariantCulture, $"sb t {t:F2}{(tO > t ? string.Create(CultureInfo.InvariantCulture, $" (from {tO - t:F1} s ahead)") : "")} z {x0[2]:F0} ign {tO + published.Coast:F2} burn {published.Sigma:F2} whole {published.WholeDefect:F2} phZ {ph.Z:F1} phVz {ph.Vz:F2}"));
            }
            else
                r.Refused++;
            // The catch probe on the standby, as built (GuidanceWindow.TryDispatchStandbyCatchProbe, FinishStandbyCatchProbe).
            if (o.Probe && published != null && !(probedOnce && (published.WholeDefect <= 1.0 || t - probeDoneAt < probeTookS || published.T < probeDoneAt)))
            {
                probedOnce = true;
                var clock = Stopwatch.StartNew();
                double[] seed = [seeds[seedNext++ % seeds.Length]];
                var better = ColdProbe(dyn, x0, t, standbyValues, FlownFloorBuilt, published.EndMass, seed, [0.0], 15,
                                       new ProblemSizing(cfg.SigmaScale, published.Sigma, cfg.XScale), published.WholeDefect);
                probeTookS = clock.Elapsed.TotalSeconds;
                solveClock.Start(); solveClock.Stop();
                r.SolveMs += clock.Elapsed.TotalMilliseconds;
                probeDoneAt = t;
                r.Probes++;
                if (better is { } b)
                {
                    b.S.Dispose();
                    commit.Reset();
                    standbyKept = true;
                    endAnchor = b.Plan.T + b.Plan.Coast + b.Plan.Sigma;
                    ignitionAnchor = b.Plan.T + b.Plan.Coast;
                    s.Reseed(x0, b.Plan.X, b.Plan.U, b.Plan.Sigma, trustRegion: s.TrustRegionMax, coastSigma: b.Plan.Coast);
                    pricing.Stage = 0;
                    if (FlightGate(s, first[13], out double[]? ps, out _) <= 1.0)
                        published = Publish(s, t, ps!);
                    r.ProbesKept++;
                    r.Notes.Add(string.Create(CultureInfo.InvariantCulture, $"sb t {t:F2} z {x0[2]:F0} PROBE KEPT ign {b.Plan.T + b.Plan.Coast:F2} burn {b.Plan.Sigma:F2}"));
                }
            }
            // Feasibility-first ignition on the standby, when flight's rule says it is due (IgnitionSearchRules.Due).
            if (o.Ffi && published != null
                && IgnitionSearchRules.Due(true, true, false, t, ffiAt, false, published.T + published.Coast - t,
                       IgnitionSearchRules.MinCandidateCoastS(o.FfiBudgetS, 1.0, AltLockS), o.FfiPeriodS) == IgnitionSearchRules.Skip.None)
            {
                ffiAt = t;
                (FlownPlan? f, double lockAt) = FfiSearch(s, cfg, pricing, x0, tO, published, o, r, realNow: t);
                if (f != null)
                    published = f;
                if (double.IsFinite(lockAt))
                {
                    ffiIgn = lockAt;
                    r.StandbyIgn.Add((t, ffiIgn));
                }
            }
            // A plan from a forecast start is never handed the craft (SixDofStandbyReady).
            if (published == null || t - published.T > 0.5 || published.T > t + 1e-9)
                continue;
            double ignitionT = published.T + published.Coast;
            margin.Note(CatchApproachRules.MarginReading(published.Excess));
            double turnAway = TurnAway(published.X, n, c, published.Coast, published.Sigma, x0, t);
            double modeEnd = t + Math.Max(x0[2], 0.0) / Math.Max(-x0[5], 1.0);
            commit.Note(published, published.T, ignitionT, CatchApproachRules.CommitWindowLeads * LeadS);
            bool committed = o.Ffi ? IgnitionSearchRules.Committed(ffiIgn) : (commit.Committed || standbyKept);
            if (o.PhysHandover)
            {
                var ph = IntegratedPhantom(s, published.X);
                committed &= published.WholeDefect <= 1.0 && ph.Pos <= o.PhantomPosM && ph.Vel <= o.PhantomVelMs;
            }
            (double due, HandoverReason why) = CatchApproachRules.HandoverDue(t, ignitionT, LeadS, modeEnd, ImpactLeadS, committed ? turnAway : double.PositiveInfinity, true, margin.Low,
                CatchApproachRules.CatchMarginHandoverLeadMaxS, committed);
            if (t >= due)
            {
                r.HandoverT = t;
                r.HandoverZ = x0[2];
                r.Reason = why.ToString();
                break;
            }
        }
        if (published == null)
        {
            r.End = "no standby plan";
            return r;
        }
        if (!double.IsFinite(r.HandoverT))
        {
            r.HandoverT = end;
            r.HandoverZ = State(track[^1])[2];
            r.Reason = "track end (as flown)";
        }
        {
            var ph = IntegratedPhantom(s, published.X);
            r.HandoverWhole = published.WholeDefect;
            r.HandoverPhantomZ = ph.Z;
            r.HandoverPhantomV = ph.Vz;
            r.HandoverPlanIgnZ = published.X[c * NX + 2];
            r.HandoverPlanBurn = published.Sigma;
            r.PlanIgnAbsAtHandover = published.T + published.Coast;
        }

        // ---------------- after the hand-over: the truth, re-solved every 0.1 s
        double now = r.HandoverT;
        double[] x = StateAt(track, now);
        // --truth-err a: the truth's vertical acceleration off what the plans learnt, m/s^2 (+ up: the craft falls slower than planned).
        Dynamics6Dof.Params truthBurn = FlownParams(bias + TruthErr);
        Dynamics6Dof.Params truthCoast = truthBurn.WithEngineOff();
        s.SetCatchValues(FlownValues(spec, 0.0, massFloor));
        FlownPlan flying = published;
        bool lit = false, held = false;
        // NO LATER IGNITION armed at the hand-over on the standby plan's ignition (SixDofStandby.PromoteSixDofStandby).
        double anchor = o.NoLaterIgnition && !o.Ffi ? flying.T + flying.Coast : double.NaN;
        double sigmaMaxBuilt = sigmaMaxBuilt0;
        if (!standbyKept) endAnchor = double.NaN;
        int refusedRun = 0;
        // Flight searches again at once at the hand-over, on the corridor as flown (PromoteSixDofStandby's IgnitionSearchDueNow).
        double ffiFlyAt = double.NaN;
        bool ffiDueNow = true;
        for (int step = 0; step < 900; step++)
        {
            double elapsed = now - flying.T;
            double coastNew = lit ? 0.0 : Math.Max(flying.Coast - elapsed, 0.0);
            double burnNew = Math.Max(flying.T + flying.Coast + flying.Sigma - now - coastNew, 0.3);
            if (o.Ffi && !lit
                && IgnitionSearchRules.Due(true, true, false, now, ffiFlyAt, ffiDueNow, coastNew, IgnitionSearchRules.MinCandidateCoastS(o.FfiBudgetS, 1.0, AltLockS),
                       o.FfiPeriodS) == IgnitionSearchRules.Skip.None)
            {
                ffiFlyAt = now;
                ffiDueNow = false;
                (FlownPlan? f, double lockAt) = FfiSearch(s, cfg, pricing, x, now, flying, o, r);
                if (f != null)
                {
                    flying = f;
                    elapsed = 0.0;
                    coastNew = f.Coast;
                    burnNew = f.Sigma;
                }
                if (double.IsFinite(lockAt))
                {
                    ffiIgn = lockAt;
                    r.FlyIgn.Add((now, ffiIgn));
                }
            }
            if (lit)
                cfg.CoastSigmaFixed = 0.0;
            else if (o.Ffi && double.IsFinite(ffiIgn))
            {
                coastNew = Math.Max(ffiIgn - now, 0.0);
                cfg.CoastSigmaFixed = coastNew;
            }
            else if (!held && coastNew < 1.0)
                cfg.CoastSigmaFixed = coastNew;
            else
            {
                cfg.CoastSigmaFixed = null;
                cfg.CoastSigmaMax = held || !double.IsFinite(anchor) ? 60.0 : Math.Max(anchor + 0.2 - now, cfg.CoastSigmaMin + 1e-3);
                coastNew = Math.Min(coastNew, cfg.CoastSigmaMax);
                if (held) coastNew = Math.Max(coastNew, Math.Min(2.0, ShortSeeds(x).Coast));
            }
            if (!lit && double.IsFinite(endAnchor))
            {
                cfg.SigmaMax = Math.Max(Math.Min(sigmaMaxBuilt, endAnchor + 0.5 - now - coastNew), cfg.SigmaMin + 1e-3);
                burnNew = Math.Min(burnNew, cfg.SigmaMax);
            }
            else
                cfg.SigmaMax = sigmaMaxBuilt;
            cfg.PlanThrustShare = lit ? 1.0 : o.PreIgnitionShare;
            var xs = new double[n * NX];
            var us = new double[flying.U.Length];
            Resample(flying.X, flying.U, n, c, flying.Coast, flying.Sigma, elapsed, coastNew, burnNew, xs, us);
            ColdReferenceShift.Apply(xs, n, burnNew, x, c, coastNew, keepEnd: true);
            bool ok = false;
            for (int attempt = 0; attempt < 2 && !ok; attempt++)
            {
                if (attempt == 1 && refusedRun >= 2)
                    break;
                s.Reseed(x, xs, us, burnNew, trustRegion: attempt == 0 ? 0.05 : s.TrustRegionMax, coastSigma: coastNew);
                pricing.Apply(s, n, c, burnNew + coastNew, burnNew, coastNew);
                solveClock.Start();
                s.Solve(attempt == 0 ? 5 : 15);
                solveClock.Stop();
                r.Solves++;
                ok = FlightGate(s, x[13], out double[]? stF, out _) <= 1.0 && Math.Abs(s.CoastSigma - coastNew) < 10.0;
                if (ok)
                {
                    flying = Publish(s, now, stF!);
                    if (!lit)
                    {
                        if (!held && o.NoLaterIgnition && !o.Ffi)
                            anchor = double.IsFinite(anchor) ? Math.Min(anchor, now + flying.Coast) : now + flying.Coast;
                        if (double.IsFinite(endAnchor))
                            endAnchor = Math.Min(endAnchor, now + flying.Coast + flying.Sigma);
                        r.FlyIgn.Add((now, now + flying.Coast));
                        var ph = IntegratedPhantom(s, stF!);
                        r.MaxPhantomZBeforeIgn = Math.Max(r.MaxPhantomZBeforeIgn, Math.Abs(ph.Z));
                        r.MaxPhantomVBeforeIgn = Math.Max(r.MaxPhantomVBeforeIgn, Math.Abs(ph.Vz));
                        if (_verbose && step % 5 == 0)
                            r.Notes.Add(string.Create(CultureInfo.InvariantCulture, $"fly t {now:F2} z {x[2]:F0} vz {x[5]:F1} ign {now + flying.Coast:F2} burn {flying.Sigma:F2} whole {flying.WholeDefect:F2} phZ {ph.Z:F1} phVz {ph.Vz:F2}{(held ? " HELD" : "")}"));
                    }
                }
            }
            if (_verbose && (!ok || lit) && step % 3 == 0)
            {
                double gg = FlightGate(s, x[13], out _, out string wh);
                r.Notes.Add(string.Create(CultureInfo.InvariantCulture, $"fly t {now:F2} z {x[2]:F1} v ({x[3]:F1},{x[4]:F1},{x[5]:F1}) q ({x[6]:F2},{x[7]:F2},{x[8]:F2},{x[9]:F2}) w ({x[10]:F2},{x[11]:F2},{x[12]:F2}) m {x[13]:F0} {(ok ? "ok" : "REFUSED")} gate {gg:F2} {wh} coast {s.CoastSigma:F2}/{coastNew:F2} burn {s.Sigma:F2}/{burnNew:F2} lit {lit}"));
            }
            if (ok) { refusedRun = 0; pricing.Stage = Math.Min(pricing.Stage + 1, FlightPricing.Stages); }
            else { refusedRun++; r.FlyRefused++; }
            // NO LIGHT ON A POOR PLAN (StepCatchIgnitionHold), after the hand-over, in the coast.
            if (o.Hold && !lit)
            {
                // Flight lets go on the state's own coast (BellyflopBurnSeed), not the plan's: here the short seed's coast from the truth.
                double coastLeft = ShortSeeds(x).Coast;
                if (ok && !held && flying.WholeDefect > 1.0 && coastLeft > 2.0)
                {
                    held = true;
                    anchor = double.NaN;
                    r.Holds++;
                    r.Notes.Add(string.Create(CultureInfo.InvariantCulture, $"fly t {now:F2} z {x[2]:F0} HOLD (whole {flying.WholeDefect:F2})"));
                }
                else if (held && ((ok && flying.WholeDefect <= 1.0) || coastLeft <= 2.0))
                {
                    held = false;
                    r.Notes.Add(string.Create(CultureInfo.InvariantCulture, $"fly t {now:F2} z {x[2]:F0} HOLD ENDED"));
                }
            }
            bool wasLit = lit;
            TruthStep(x, flying, n, c, now - flying.T, 0.1, truthBurn, truthCoast, !held, ref lit);
            now += 0.1;
            if (lit && !wasLit)
            {
                r.LitT = now;
                r.LitZ = x[2];
                r.LitVz = x[5];
            }
            if (x[13] <= FlownDryKg + 1.0 && lit)
                r.RanDry = true;
            double planLeft = flying.T + flying.Coast + flying.Sigma - now;
            bool atTarget = x[2] <= Zf + 0.5;
            if ((lit && planLeft <= 0.15) || atTarget || x[2] < Zf - 30.0)
                break;
        }
        r.EndDz = x[2] - Zf;
        r.EndLat = Math.Sqrt(x[0] * x[0] + x[1] * x[1]);
        r.EndSpeed = Math.Sqrt(x[3] * x[3] + x[4] * x[4] + x[5] * x[5]);
        r.EndVz = x[5];
        r.BurnS = double.IsFinite(r.LitT) ? now - r.LitT : 0.0;
        r.PropellantLeftKg = x[13] - FlownDryKg;
        r.Crashed = !double.IsFinite(r.LitT) || (x[2] <= Zf + 0.5 && r.EndSpeed > 5.0);
        r.Caught = double.IsFinite(r.LitT) && Math.Abs(r.EndDz) <= 3.0 && r.EndLat <= 2.0 && r.EndSpeed <= 2.5;
        r.SolveMs += solveClock.Elapsed.TotalMilliseconds;
        return r;
        }
        finally
        {
            _altBuildGz = double.NaN;
            Scvx6DofSolver.CoastFollowsDyn = false;
        }
    }

    private static (double All, double Last10) Slide(List<(double T, double Ign)> pts)
    {
        static double Fit(IEnumerable<(double T, double Ign)> p)
        {
            var a = p.ToArray();
            if (a.Length < 3) return double.NaN;
            double mt = a.Average(q => q.T), mi = a.Average(q => q.Ign);
            double sxx = a.Sum(q => (q.T - mt) * (q.T - mt)), sxy = a.Sum(q => (q.T - mt) * (q.Ign - mi));
            return sxx > 1e-9 ? sxy / sxx : double.NaN;
        }
        if (pts.Count == 0) return (double.NaN, double.NaN);
        double tl = pts[^1].T;
        return (Fit(pts), Fit(pts.Where(p => p.T >= tl - 10.0)));
    }

    internal static int IgnitionAlt(bool verbose)
    {
        _verbose = verbose;
        string[] argv = Environment.GetCommandLineArgs();
        KsaStarshipCatchFixture.Loaded file = KsaStarshipCatchFixture.Load(KsaStarshipCatchFixture.PathOf(KsaStarshipCatchFixture.FileName20261128));
        KsaStarshipCatchFixture.Placed placed = KsaStarshipCatchFixture.Place(file);
        CatchCorridorSpec spec = placed.Spec;
        int va = Array.IndexOf(argv, "--alt-variants");
        string[] variants = va >= 0 && va + 1 < argv.Length ? argv[va + 1].Split(',') : ["B", "C", "F", "FM"];
        double share = Arg("--alt-share", 0.85);
        int only = Array.IndexOf(argv, "--case") is int ci && ci >= 0 && ci + 1 < argv.Length ? int.Parse(argv[ci + 1], CultureInfo.InvariantCulture) : -1;
        double shift = Arg("--overfly-shift", 0.0);
        TrackAttitude = !argv.Contains("--alt-open-attitude");
        TruthErr = Arg("--truth-err", 0.0);
        FfiDiag = argv.Contains("--ffi-diag");
        var tracks = new (string Name, double[][] Track)[] { ("p2", TrackP2), ("p3", TrackP3), ("p6", TrackP6) };
        Console.WriteLine("IGNITION ALTERNATIVES: the 2026-11-29 catch tracks, closed loop after the hand-over on a truth with the learnt bias in the coast");
        foreach (string v in variants)
        {
            AltOptions o = AltOptions.Of(v, share);
            o.FfiIterations = (int)Arg("--ffi-its", o.FfiIterations);
            o.FfiPeriodS = Arg("--ffi-period", o.FfiPeriodS);
            // The criterion is flight's (IgnitionSearch.Judge: the phantom's velocity, the prototype's --ffi-vel); --ffi-vel is accepted and changes nothing.
            o.FfiBudgetS = Arg("--ffi-budget", o.FfiBudgetS);
            Console.WriteLine();
            Console.WriteLine($"VARIANT {v}: coast fix {o.CoastFix}, probe {o.Probe}, hold {o.Hold}, FFI {o.Ffi}, pre-ignition ceiling {o.PreIgnitionShare:F2}, physical hand-over {o.PhysHandover}");
            for (int i = 0; i < tracks.Length; i++)
            {
                if (only >= 0 && i != only) continue;
                double[][] track = shift != 0.0 ? Translate(tracks[i].Track, -shift * placed.Open[0], -shift * placed.Open[1]) : tracks[i].Track;
                var clock = Stopwatch.StartNew();
                AltResult r = RunAlt(tracks[i].Name, track, spec, o);
                var sb = Slide(r.StandbyIgn);
                var fl = Slide(r.FlyIgn);
                Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                    $"  {v,-2} {r.Label}: hand-over {r.HandoverZ:F0} m ({r.Reason}); plan then: lit {r.HandoverPlanIgnZ:F0} m burn {r.HandoverPlanBurn:F1} s whole {r.HandoverWhole:F2}x phantom z {r.HandoverPhantomZ:+0.0;-0.0} m vz {r.HandoverPhantomV:+0.00;-0.00} m/s | "
                  + $"slide standby {sb.All:+0.00;-0.00} (last10 {sb.Last10:+0.00;-0.00}) flying {fl.All:+0.00;-0.00} | ign moved after hand-over {(double.IsFinite(r.LitT) ? r.LitT - r.PlanIgnAbsAtHandover : double.NaN):+0.0;-0.0} s | "
                  + $"LIT {r.LitZ:F0} m vz {r.LitVz:F1}, burn {r.BurnS:F1} s | END dz {r.EndDz:+0.0;-0.0} m lat {r.EndLat:F1} m speed {r.EndSpeed:F1} m/s, {r.PropellantLeftKg:F0} kg left{(r.RanDry ? " DRY" : "")} -> {(r.Caught ? "CAUGHT" : r.Crashed ? "LOST(crash)" : "LOST")} | "
                  + $"max phantom before ign {r.MaxPhantomZBeforeIgn:F1} m {r.MaxPhantomVBeforeIgn:F2} m/s | probes {r.Probes}/{r.ProbesKept} holds {r.Holds} FFI {r.FfiFound}/{r.FfiSearches} found, {r.FfiLocked} locked, {r.FfiAdopted} adopted ({r.FfiTests} tests, mean {(r.FfiSearches > 0 ? r.FfiMs / r.FfiSearches : 0):F0} ms, max {r.FfiMaxMs:F0} ms) | refused {r.Refused}/{r.FlyRefused} | solve {r.SolveMs / Math.Max(r.Solves, 1):F0} ms/solve, wall {clock.Elapsed.TotalSeconds:F0} s"));
                if (verbose)
                    foreach (string line in r.Notes)
                        Console.WriteLine("        " + line);
            }
        }
        return 0;
    }
}
