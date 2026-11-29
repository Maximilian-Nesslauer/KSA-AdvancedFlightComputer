using System.Globalization;
using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Guidance.Numerics;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// --catch-flown: THE 2026-11-29 CATCH FLIGHTS AS FLOWN (harness 00:17-00:22, p2, p3 and p6 of one build: 0 caught, every one ran its header tank dry), replayed on
/// the numbers the flights planned with, so the offline check shows the failure the flights had before it is asked to show a fix.
/// <para>
/// What is as flown, and what --catch and --catch-replay did not have:
///  - KSAStarship's own catch file and its eight capped boxes as the tower stood (KsaStarshipCatchFixture), the corridor built as CatchApproach builds it (the catch's
///    tilt limit, the approach clearance); its notes are printed, and match the flights' "GROWN 10.5 m TOWARD THE CATCH, NOT 14.0 m" lines;
///  - the plans' own engine: one Raptor at 2.447 MN (cycle.csv capability), the plan's floor 970.4 kN (the plans' thrust at the floor, 0.3965 of full: the whole
///    LandingPlanFloorMargin), the flow fitted through plan.csv (Isp 350 s on the slope, 44.6 kg/s offset), and the learnt acceleration bias folded into gravity as
///    Ksa6DofGuidance.CommitInputs does (0.72 m/s^2 up at the hand-overs, 0.92 at the first refusal);
///  - the flight's PRICING STAGES (Ksa6DofGuidance.ApplyPricing): virtual control on XScale for a cold solve, tightened a stage per accepted re-solve toward the flight's
///    5 m / 5 m/s / 0.005 / 0.01 rad/s / 0.5 % of the mass, loose whatever the stage with 25 s or more to go, the stage alone from 10 s, and the first 3 s at the
///    refined price on a warm re-solve. No switch to the tight price at iteration 8 (--catch's PricingStageAt), which the flight's standby never makes;
///  - the flight's GATE (Ksa6DofGuidance.Finish): the mass-balanced reference, 1 s at full strength, 25x at the last interval; a cold solve ends at its first iterate
///    through it (StepCold), not at SCvx's step tolerance;
///  - the standby as Ksa6DofGuidance.Track runs it (2 iterations a re-solve, every 0.2 s along the logged track, states between the logged ones by Hermite), its cold
///    solve seeded as the flights' were, along bellyflop's path (here the logged track) on the catch's envelope seed (Bellyflop.cs);
///  - the hand-over where the flights' came (cycle.csv row 0; --handover-rule hands over by CatchApproachRules.HandoverDue instead), then THE FLYING LOOP to the
///    ignition: Ksa6DofGuidance.Update every 0.1 s (5 iterations from the warm trust region, the wide retry), the craft flying its published plan exactly, so all that
///    moves the plan is the planner.
/// </para>
/// <para>
/// Two parts. 1. The standby, the hand-over and the flying loop's plan at the ignition. As flown it lights at 485-511 m on a 23 s burn with 0.5-0.7 t over the mass
/// floor (the flights: lit at 532-548 m, 23.8 s, dry 34-78 m above the catch). The standby's own last plan is shorter, and is not the one flown: it is tightened, and
/// brakes on phantom force in its far tail (12.5 m of it at p2's hand-over: --verbose prints each plan's worst defect over every interval). 2. THE LATE RE-SOLVE:
/// p2's last published plan before its refusals (74200.19, 171 m) converged on this model, then re-solved warm from its state 0.78 s on, moved by what the craft
/// really did against the logged plan there (0.6 m/s slower down: the flight's first refusal, on vz at interval 0): at the plan's floor it needs phantom downward
/// force on its first intervals.
/// </para>
/// Knobs, for the A/B of each fix: --floor f (the plan's floor), --bias-up a, --track-dt s, --track-its N, --case N (0 p2, 1 p3, 2 p6), --from-m h (the standby from
/// the first logged state under h), --overfly-shift m (the track moved m toward the catch along the open side: the overfly as flown less m), --handover-rule,
/// --free-seed (the standby's cold seed the free coast), --catch-seed short, --probe-period s / --probe-burns a,b / --probe-coasts a,b / --probe-refine N /
/// --probe-min-coast s (the cold probe in the flying loop), --probe-at-handover (what each probe seed finds there), --families fuekm, --rcs-weight w, --verbose.
/// </summary>
internal static partial class CatchCorridorCheck
{
    // The engine as the 2026-11-29 plans had it.
    private const double FlownTmax = 2.4472e6;
    internal const double FlownFloorBuilt = 970_430.0 / FlownTmax, FlownFloorEngine = 893_900.0 / FlownTmax;
    private const double FlownIsp = 350.0, FlownMdot0 = 44.6;
    private const double FlownBiasStandby = 0.72, FlownBiasLate = 0.916;
    // Dry: the hand-over mass less its propellant (94497 kg, 8336 kg); the floor as CatchApproach sets it, dry plus 1 % of the propellant.
    private const double FlownDryKg = 86_161.0;
    private const double FlownCraftTiltDeg = 120.0;

    private sealed class FlownOptions
    {
        public double Floor = FlownFloorBuilt;
        public double BiasUp = FlownBiasStandby;
        public double TrackDtS = 0.2;
        public int TrackIterations = 2;
        public double FromM = double.PositiveInfinity;
        public double OverflyShiftM;
        // --handover-rule: hand over when the rule says (CatchApproachRules.HandoverDue) rather than where the flight did, at the track's last state.
        public bool ByRule;
        // --free-seed: the standby's cold seed the free coast (ColdSeed6Dof.BuildWithCoast) rather than along bellyflop's path, as flown.
        public bool FreeSeed;
        // --probe-period s: the cold probe in the flying loop while the coast is pending, at the hand-over and every s after (0: none, as flown); --probe-min-coast s: not
        // with less than this to the ignition.
        public double ProbePeriodS;
        public double ProbeMinCoastS = 3.0;
        // --catch-seed short: the standby seeded as the 2026-11-29 diagnosis proposed (ShortSeeds: the landing rule, at most 10 s); as flown the catch's envelope rate (BellyflopSeeds).
        public bool ShortSeed;
        // --probe-burns a,b and --probe-coasts a,b: the probe's seeds (burn s; coast past the rule, s).
        public double[] ProbeBurns = [8.0, 10.0], ProbeCoastsPast = [0.0, 2.0];
        public int ProbeRefine = 40;

        /// <summary>
        /// THIS BUILD, as the flight now flies a catch: the cold probe once in the flying loop at the hand-over (GuidanceWindow.TryDispatchCatchProbe: burns 8 and
        /// 10 s on the coast rule, the cold solve then 15 iterations at the refined price, kept when physical over the whole plan, inside the corridor and heavier), on
        /// the engines' own floor (GuidanceWindow.PlanFloorMarginNow: no margin for a catch).
        /// </summary>
        public static FlownOptions ThisBuild() => new()
        {
            Floor = FlownFloorEngine, ProbePeriodS = 1e9, ProbeBurns = [8.0, 10.0], ProbeCoastsPast = [0.0], ProbeRefine = 15, ProbeMinCoastS = 3.0,
        };

        public static FlownOptions FromArgs()
        {
            var o = new FlownOptions
            {
                Floor = Arg("--floor", FlownFloorBuilt),
                BiasUp = Arg("--bias-up", FlownBiasStandby),
                TrackDtS = Arg("--track-dt", 0.2),
                TrackIterations = (int)Arg("--track-its", 2),
                FromM = Arg("--from-m", double.PositiveInfinity),
                OverflyShiftM = Arg("--overfly-shift", 0.0),
                ByRule = Environment.GetCommandLineArgs().Contains("--handover-rule"),
                FreeSeed = Environment.GetCommandLineArgs().Contains("--free-seed"),
                ProbePeriodS = Arg("--probe-period", 0.0),
                ProbeMinCoastS = Arg("--probe-min-coast", 3.0),
                ProbeBurns = List("--probe-burns", [8.0, 10.0]),
                ProbeCoastsPast = List("--probe-coasts", [0.0, 2.0]),
                ProbeRefine = (int)Arg("--probe-refine", 40),
                ShortSeed = Array.IndexOf(Environment.GetCommandLineArgs(), "--catch-seed") is int si && si >= 0 && si + 1 < Environment.GetCommandLineArgs().Length && Environment.GetCommandLineArgs()[si + 1] == "short",
            };
            return o;
        }
    }

    private static double[] List(string flag, double[] dflt)
    {
        string[] a = Environment.GetCommandLineArgs();
        int at = Array.IndexOf(a, flag);
        return at >= 0 && at + 1 < a.Length ? a[at + 1].Split(',').Select(v => double.Parse(v, CultureInfo.InvariantCulture)).ToArray() : dflt;
    }

    /// <summary>The seeds the 2026-11-29 diagnosis proposed for a catch (an experiment, refuted here): bellyflop's landing rule, the burn at most 10 s, and the coast to it.</summary>
    private static (double Coast, double Burn) ShortSeeds(double[] x)
    {
        const double flip = 6.0, minSeed = 2.0;
        double speed = Math.Sqrt(x[3] * x[3] + x[4] * x[4] + x[5] * x[5]);
        double accel = FlownTmax / x[13];
        double decel = Math.Max(0.7 * accel - G, 0.3 * (accel - G));
        double burn = Math.Min(Math.Max(speed / decel, minSeed) + flip, 10.0);
        double sink = Math.Max(-x[5], 1.0);
        return (Math.Max((x[2] - sink * flip - 0.5 * speed * (burn - flip)) / sink, 0.0), burn);
    }

    /// <summary>The flight's model: the --catch Starship with the plans' flow and the bias folded into gravity.</summary>
    private static Dynamics6Dof.Params FlownParams(double biasUp)
    {
        Dynamics6Dof.Params p = Params();
        p.Isp = FlownIsp;
        p.MassFlowOffset = FlownMdot0;
        p.Gz = -G + biasUp;
        return p;
    }

    /// <summary>The corridor as CatchApproach.CatchCorridorNow builds it for this craft.</summary>
    private static CatchCorridorValues FlownValues(CatchCorridorSpec spec, double tighten, double massFloor, List<string>? notes = null)
        => Families(CatchCorridorBuilder.Build(spec, Hull, Zf, FlownCraftTiltDeg, tighten, massFloor, notes, CatchAimRules.ApproachClearanceM));

    // ------------------------------------------------------------------- the flight's pricing and gate

    /// <summary>Ksa6DofGuidance's virtual-control pricing: the stage, the horizon, the near term (ApplyPricing).</summary>
    private sealed class FlightPricing
    {
        public const int Stages = 4;
        public const double LooseAboveS = 25.0, TightBelowS = 10.0, NearS = 3.0;
        private readonly double[] _loose, _tight;
        public int Stage;
        /// <summary>Priced as if near the end whatever the horizon (an experiment: what the plan is when it cannot lean on virtual control anywhere).</summary>
        public bool ForceTight;

        public FlightPricing(Scvx6DofConfig cfg, double buildMass, bool massFloor)
        {
            _loose = (double[])cfg.XScale.Clone();
            // Ksa6DofSetup's VirtualControlScale: 5 m, 5 m/s, 0.005, 0.01 rad/s, and a catch's mass on its own share.
            _tight = [5, 5, 5, 5, 5, 5, 0.005, 0.005, 0.005, 0.005, 0.01, 0.01, 0.01, massFloor ? Scvx6DofConfig.CatchMassVirtualControlShare * buildMass : 0.0];
        }

        public void Apply(Scvx6DofSolver s, int n, int c, double timeToGo, double sigma, double coast)
        {
            double near = 1.0;
            if (timeToGo > TightBelowS)
                near = timeToGo >= LooseAboveS ? 0.0 : (LooseAboveS - timeToGo) / (LooseAboveS - TightBelowS);
            if (ForceTight)
                near = 1.0;
            double f = Math.Min((double)Stage / Stages, near);
            var scale = new double[NX];
            for (int i = 0; i < NX; i++)
            {
                double tight = _tight[i], loose = _loose[i];
                scale[i] = tight > 0.0 && loose > tight ? loose * Math.Pow(tight / loose, f) : tight;
            }
            int nearIntervals = 0;
            if (Stage > 0)
            {
                int burnIntervals = n - 1 - c;
                while (nearIntervals < n - 1)
                {
                    int k = nearIntervals;
                    double t = k < c ? k * coast / Math.Max(c, 1) : coast + (k - c) * sigma / Math.Max(burnIntervals, 1);
                    if (t >= NearS)
                        break;
                    nearIntervals++;
                }
            }
            double[]? nearScale = null;
            if (nearIntervals > 0)
            {
                nearScale = new double[NX];
                for (int i = 0; i < NX; i++)
                    nearScale[i] = _tight[i] > 0.0 ? Math.Min(_tight[i], scale[i] > 0.0 ? scale[i] : _tight[i]) : 0.0;
            }
            s.SetVirtualControlScale(scale, nearScale, nearIntervals);
        }
    }

    /// <summary>Ksa6DofGuidance.Finish's gate on the solver's reference: mass balanced, 1 s at full strength, 25x at the last interval. +infinity without one.</summary>
    private static double FlightGate(Scvx6DofSolver s, double buildMass, out double[]? state, out string where)
    {
        state = s.CopyReferenceWithMassBalance();
        where = "";
        if (state == null)
            return double.PositiveInfinity;
        int n = s.ReferenceX.Length / NX, commit = 0;
        while (commit < n - 1 && s.NodeTime(commit + 1) <= 1.0)
            commit++;
        double g = s.WeightedDefect(state, GateTolerance(buildMass), commit, 25.0, out int ch, out int node, out double raw, 0.0, 1.0, 0.0);
        where = string.Create(CultureInfo.InvariantCulture, $"{Scvx6DofSolver.ChannelName(ch)} {raw:G3} at interval {node}");
        return g;
    }

    /// <summary>The plan's worst defect with no far slack: how much phantom force the whole plan carries, as a multiple of the gate's tolerances, and where.</summary>
    private static string RawDefect(Scvx6DofSolver s, double[]? state, double buildMass)
    {
        if (state == null)
            return "-";
        double g = s.WeightedDefect(state, GateTolerance(buildMass), s.ReferenceX.Length / NX - 2, 1.0, out int ch, out int node, out double raw);
        return string.Create(CultureInfo.InvariantCulture, $"{g:F1}x ({Scvx6DofSolver.ChannelName(ch)} {raw:G3} at {node})");
    }

    /// <summary>A published standby plan: the gated reference as Finish keeps it.</summary>
    private sealed record FlownPlan(double T, double[] X, double[] U, double Sigma, double Coast, CatchExcess Excess)
    {
        public double EndMass => X[^1];
    }

    /// <summary>
    /// The flight's cold seed for a standby with a coast (Bellyflop.BellyflopSeedPath, "STANDBY COAST SEEDED ALONG ENTRY'S PLAN"): the coast along bellyflop's path, here
    /// the logged track itself (held at its last state past the hand-over), nose as flown; then the braking burn from the ignition state, v_i (1 - f) along the
    /// velocity, the thrust against it at the craft's weight plus the braking.
    /// </summary>
    private static SeedPath TrackSeedPath(double[][] track, double now, double coast, double burn)
    {
        double end = track[^1][0];
        double[] xi = StateAt(track, Math.Min(now + coast, end));
        double vi = Math.Sqrt(xi[3] * xi[3] + xi[4] * xi[4] + xi[5] * xi[5]);
        double mass = xi[13];
        return (int phase, double f, Span<double> rv, Span<double> axis, out double thrustN) =>
        {
            thrustN = 0.0;
            if (phase == 0)
            {
                double[] x = StateAt(track, Math.Min(now + f * coast, end));
                for (int i = 0; i < 6; i++) rv[i] = x[i];
                double qw = x[6], qx = x[7], qy = x[8], qz = x[9];
                axis[0] = 2 * (qx * qz + qw * qy);
                axis[1] = 2 * (qy * qz - qw * qx);
                axis[2] = 1 - 2 * (qx * qx + qy * qy);
                return true;
            }
            double g = 1.0 - f, sb = burn * (f - 0.5 * f * f);
            for (int i = 0; i < 3; i++)
            {
                rv[i] = xi[i] + xi[3 + i] * sb;
                rv[3 + i] = xi[3 + i] * g;
            }
            if (vi > 1e-3)
                for (int i = 0; i < 3; i++) axis[i] = -xi[3 + i] / vi;
            else
            {
                axis[0] = 0; axis[1] = 0; axis[2] = 1;
            }
            thrustN = mass * (vi / burn + G);
            return true;
        };
    }

    private static Scvx6DofSolver FlownSolver(Dynamics6Dof.Params dyn, double[] x0, double coast, double burn, int n, int c, CatchCorridorValues? values, double floor,
                                              out Scvx6DofConfig cfg, double[]? xSeed = null, double[]? uSeed = null, SeedPath? path = null)
    {
        double[] xf = Target(x0);
        cfg = Config(x0, xf, n, c, burn, values != null ? CatchCorridorLayout.Of(values) : null, FlownTmax, floor);
        var s = new Scvx6DofSolver(cfg, dyn)
        {
            SubproblemEps = Scvx6DofSolver.RealTimeEpsFor(dyn, n),
            MaxSubproblemIterations = 20000,
            EscalatedSubproblemIterations = 40000,
        };
        double[] xs, us;
        if (xSeed != null && uSeed != null)
        {
            xs = xSeed;
            us = uSeed;
        }
        else if (c > 0 && path != null)
            ColdSeed6Dof.BuildAlongPath(x0, xf, coast, burn, n, c, cfg, dyn, path, out xs, out us);
        else if (c > 0)
            ColdSeed6Dof.BuildWithCoast(x0, xf, coast, burn, n, c, cfg, dyn, out xs, out us);
        else
            ColdSeed6Dof.Build(x0, xf, burn, n, cfg, dyn, out xs, out us);
        s.Initialize(x0, xf, xs, us, burn, trustRegion: s.TrustRegionMax, coastSigmaSeed: coast);
        s.SetCatchValues(values);
        return s;
    }

    /// <summary>A cold solve as the flight's standby runs it (StepCold): stage 0, the warm gate after every iteration, at most <paramref name="maxIterations"/>.</summary>
    private static (Scvx6DofSolver S, FlightPricing P, Scvx6DofConfig Cfg, bool Ok, int Iterations) FlownCold(
        Dynamics6Dof.Params dyn, double[] x0, double coast, double burn, int n, int c, CatchCorridorValues? values, double floor, int maxIterations = 40, SeedPath? path = null)
    {
        Scvx6DofSolver s = FlownSolver(dyn, x0, coast, burn, n, c, values, floor, out Scvx6DofConfig cfg, path: path);
        var pricing = new FlightPricing(cfg, x0[13], values is { MassFloorKg: > 0.0 });
        pricing.Apply(s, n, c, burn + coast, burn, coast);
        for (int i = 0; i < maxIterations; i++)
        {
            ScvxIteration it = s.Iterate();
            if (it.Accepted && FlightGate(s, x0[13], out _, out _) <= 1.0)
                return (s, pricing, cfg, true, i + 1);
            if (!it.Solved && s.TrustRegion <= s.TrustRegionMin * 1.001)
                break;
        }
        return (s, pricing, cfg, false, maxIterations);
    }

    private static FlownPlan Publish(Scvx6DofSolver s, double t, double[] state)
        => new(t, state, (double[])s.ReferenceU.Clone(), s.Sigma, s.CoastSigma, s.CatchExcessOf(state));

    /// <summary>The logged state at sim time t, between two logged rows (Hermite in position, slerp in attitude, linear in rates and mass).</summary>
    private static double[] StateAt(double[][] track, double t)
    {
        int j = 0;
        while (j < track.Length - 2 && track[j + 1][0] <= t) j++;
        double[] a = State(track[j]), b = State(track[j + 1]);
        double dt = track[j + 1][0] - track[j][0];
        double f = dt > 1e-9 ? Math.Clamp((t - track[j][0]) / dt, 0.0, 1.0) : 0.0;
        var both = new double[2 * NX];
        a.CopyTo(both, 0);
        b.CopyTo(both, NX);
        var x = new double[NX];
        Span<double> p = stackalloc double[3];
        Span<double> v = stackalloc double[3];
        Span<double> q = stackalloc double[4];
        PlanStateInterpolation.SamplePositionVelocity(both, 0, 1, f, dt, p, v);
        ColdSeed6Dof.Slerp(both.AsSpan(6, 4), both.AsSpan(NX + 6, 4), f, q);
        p.CopyTo(x.AsSpan(0, 3));
        v.CopyTo(x.AsSpan(3, 3));
        q.CopyTo(x.AsSpan(6, 4));
        for (int i = 10; i < NX; i++) x[i] = a[i] + f * (b[i] - a[i]);
        return x;
    }

    private sealed class FlownResult
    {
        public string Label = "";
        public double HandoverT = double.NaN, HandoverZ = double.NaN, DueZ = double.NaN;
        public string Reason = "never", DueReason = "";
        public int Tracks, Refused, Probes, ProbesKept, ProbeIterations;
        public double StandbyBurn, StandbyCoast, StandbyIgnitionZ, StandbyPropellant, StandbySpare;
        public bool FlownOk;
        public int FlyingSolves, FlyingRefused;
        public double LockedAtT = double.NaN, IgnitionActualZ = double.NaN;
        public double FlownBurn, FlownCoast, FlownIgnitionZ, FlownPropellant, FlownSpare, FlownGate;
        public double FunnelOverM, CaptureOverM, HullIntoBoxesM, UprightOverDeg;
        public string HullBox = "";
        public double MarginWorst;
        public string MarginFamily = "";
        public List<string> Steps = [];
    }

    /// <summary>
    /// One standby along a logged track, as the flight's: a cold solve at its first state, then Track every TrackDtS to the hand-over, then the flown plan.
    /// <paramref name="probe"/>, when set, is offered the standby every step and may replace its plan (a fix's A/B; null as built).
    /// </summary>
    private static FlownResult RunFlownStandby(string label, double[][] track, CatchCorridorSpec spec, double[] open, FlownOptions o,
                                               Func<double[], double, CatchCorridorValues, FlownPlan, (double[] X, double[] U, double Sigma, double Coast)?>? probe = null,
                                               Func<double[], double, CatchCorridorSpec, (double Coast, double Burn)>? seeds = null)
    {
        const int n = ReplayNodes, c = ReplayCoastIntervals;
        var r = new FlownResult { Label = label };
        Dynamics6Dof.Params dyn = FlownParams(o.BiasUp);
        int start = Array.FindIndex(track, row => row[3] <= o.FromM);
        track = track[Math.Max(start, 0)..];
        double[] first = State(track[0]);
        double massFloor = FlownDryKg + 0.01 * (first[13] - FlownDryKg);
        CatchCorridorValues standbyValues = FlownValues(spec, 1.0, massFloor);
        seeds ??= o.ShortSeed
            ? (x, _, _) => ShortSeeds(x)
            : (x, _, sp) => BellyflopSeeds(x, FlownTmax, sp);
        (double coast0, double burn0) = seeds(first, track[0][0], spec);
        var cold = FlownCold(dyn, first, coast0, burn0, n, c, standbyValues, o.Floor, path: o.FreeSeed ? null : TrackSeedPath(track, track[0][0], coast0, burn0));
        using Scvx6DofSolver s = cold.S;
        FlightPricing pricing = cold.P;
        r.Steps.Add(string.Create(CultureInfo.InvariantCulture,
            $"cold at {first[2]:F0} m from coast {coast0:F1} s / burn {burn0:F1} s: {(cold.Ok ? "through the gate" : "NOT through the gate")} in {cold.Iterations}, coast {s.CoastSigma:F2} burn {s.Sigma:F2}"));
        FlownPlan? published = null;
        if (cold.Ok && FlightGate(s, first[13], out double[]? st0, out _) <= 1.0)
            published = Publish(s, track[0][0], st0!);
        var margin = new CatchMarginTracker();
        double t = track[0][0], end = track[^1][0];
        double solverT = t;
        double probeLast = double.NegativeInfinity;
        while (t < end - 1e-9)
        {
            t = Math.Min(t + o.TrackDtS, end);
            double[] x0 = StateAt(track, t);
            // Track: the reference resampled on, shifted onto the state (keepEnd), a few iterations, published through the gate.
            double elapsed = t - solverT;
            double coastOld = s.CoastSigma, burnOld = s.Sigma;
            double coastNew = Math.Max(coastOld - elapsed, 0.0), burnNew = Math.Max(burnOld - Math.Max(elapsed - coastOld, 0.0), 0.15 * burnOld);
            var xs = new double[n * NX];
            var us = new double[s.ReferenceU.Length];
            Resample(s.ReferenceX, s.ReferenceU, n, c, coastOld, burnOld, elapsed, coastNew, burnNew, xs, us);
            ColdReferenceShift.Apply(xs, n, burnNew, x0, c, coastNew, keepEnd: true);
            s.Reseed(x0, xs, us, burnNew, trustRegion: Math.Clamp(s.TrustRegion, 0.05, s.TrustRegionMax), coastSigma: coastNew);
            pricing.Apply(s, n, c, burnNew + coastNew, burnNew, coastNew);
            ScvxStatus status = s.Solve(o.TrackIterations);
            solverT = t;
            r.Tracks++;
            double gate = FlightGate(s, first[13], out double[]? state, out _);
            bool ok = gate <= 1.0;
            // Track: a stage up for a plan through the gate, down for a solve that failed (not for a gate refusal).
            if (ok || status is ScvxStatus.Failed or ScvxStatus.TrustRegionCollapsed)
                pricing.Stage = Math.Clamp(pricing.Stage + (ok ? 1 : -1), 0, FlightPricing.Stages);
            if (ok)
                published = Publish(s, t, state!);
            else
                r.Refused++;
            if (probe != null && published != null)
            {
                var better = probe(x0, t, standbyValues, published);
                if (better is { } b)
                {
                    s.Reseed(x0, b.X, b.U, b.Sigma, trustRegion: s.TrustRegionMax, coastSigma: b.Coast);
                    pricing.Stage = 0;
                    if (FlightGate(s, first[13], out double[]? ps, out _) <= 1.0)
                        published = Publish(s, t, ps!);
                    r.ProbesKept++;
                }
            }
            if (published == null || t - published.T > 0.5)
                continue;
            // The hand-over rule on the published plan (Bellyflop.StepBellyflopTouchdown).
            double ignitionT = published.T + published.Coast;
            margin.Note(published.Excess.Worst);
            double turnAway = TurnAway(published.X, n, c, published.Coast, published.Sigma, x0, t);
            double modeEnd = t + Math.Max(x0[2], 0.0) / Math.Max(-x0[5], 1.0);
            (double due, HandoverReason why) = CatchApproachRules.HandoverDue(t, ignitionT, LeadS, modeEnd, ImpactLeadS, turnAway, true, margin.Low);
            if (_verbose && r.Tracks % 10 == 0)
                r.Steps.Add(string.Create(CultureInfo.InvariantCulture,
                    $"t {t:F2} z {x0[2],5:F0}: plan defect {RawDefect(s, s.CopyReferenceWithMassBalance(), first[13])}, {(ok ? "published" : "refused ")} coast {published.Coast,5:F2} burn {published.Sigma,5:F2} lit at {published.X[c * NX + 2],5:F0} m, end {published.EndMass:F0} kg ({published.EndMass - massFloor:+0;-0} over the floor), stage {pricing.Stage}, due {due - t:+0.0;-0.0} s"));
            if (t >= due && !double.IsFinite(r.DueZ))
            {
                r.DueZ = x0[2];
                r.DueReason = why.ToString();
                if (o.ByRule)
                {
                    r.HandoverT = t;
                    r.HandoverZ = x0[2];
                    r.Reason = why.ToString();
                    break;
                }
            }
        }
        // As flown: the hand-over where the flight's came, the track's last state (cycle.csv row 0), with the plan the standby has then.
        if (!o.ByRule && published != null)
        {
            r.HandoverT = end;
            r.HandoverZ = State(track[^1])[2];
            r.Reason = "as flown";
        }
        if (published == null || !double.IsFinite(r.HandoverT))
            return r;
        r.StandbyBurn = published.Sigma;
        r.StandbyCoast = published.Coast;
        r.StandbyIgnitionZ = published.X[c * NX + 2];
        r.StandbyPropellant = published.X[13] - published.EndMass;
        r.StandbySpare = published.EndMass - massFloor;

        // Engaged: the flown corridor, and the flying loop's warm re-solves (Ksa6DofGuidance.Update) every 0.1 s from the craft on its plan, to the ignition: the plan
        // resampled onto the shortened coast and shifted onto the state, 5 iterations from the warm trust region, the wide retry once after a refusal, published
        // through the gate. The craft flies the published plan exactly, so all that moves the plan is the planner.
        double[] xh = StateAt(track, r.HandoverT);
        if (Environment.GetCommandLineArgs().Contains("--probe-at-handover"))
            ProbeReport(dyn, xh, FlownValues(spec, 0.0, massFloor), o.Floor, r, massFloor);
        s.SetCatchValues(FlownValues(spec, 0.0, massFloor));
        FlownPlan flying = published;
        double now = r.HandoverT;
        double[] xNow = xh;
        int refusedRun = 0;
        double probeAt = now;
        CatchCorridorValues flownValues = FlownValues(spec, 0.0, massFloor);
        for (int step = 0; step < 400; step++)
        {
            if (o.ProbePeriodS > 0.0 && now >= probeAt - 1e-9 && flying.Coast - (now - flying.T) > o.ProbeMinCoastS)
            {
                probeAt = now + o.ProbePeriodS;
                double e0 = now - flying.T;
                var xsP = new double[n * NX];
                var usP = new double[flying.U.Length];
                Resample(flying.X, flying.U, n, c, flying.Coast, flying.Sigma, e0, Math.Max(flying.Coast - e0, 0.0), flying.Sigma, xsP, usP);
                ProbeIterations = 0;
                FlownPlan? better = ColdProbe(dyn, xsP[..NX], now, flownValues, o.Floor, flying.EndMass, o.ProbeBurns, o.ProbeCoastsPast, o.ProbeRefine);
                r.ProbeIterations += ProbeIterations;
                if (_verbose)
                    r.Steps.Add(string.Create(CultureInfo.InvariantCulture, $"probe at {xsP[2]:F0} m: {ProbeIterations} iterations, {(better != null ? $"kept: coast {better.Coast:F2} burn {better.Sigma:F2}, end {better.EndMass - flying.EndMass:+0;-0} kg on the plan flown" : "none better")}"));
                r.Probes++;
                if (better != null)
                {
                    r.ProbesKept++;
                    flying = better;
                    s.SetCatchValues(flownValues);
                }
            }
            double elapsed = now - flying.T;
            double coastNew = Math.Max(flying.Coast - elapsed, 0.0);
            if (coastNew < 1.0 && !double.IsFinite(r.LockedAtT))
                r.LockedAtT = now;
            double burnNew = flying.Sigma - Math.Max(elapsed - flying.Coast, 0.0);
            var xs = new double[n * NX];
            var us = new double[flying.U.Length];
            Resample(flying.X, flying.U, n, c, flying.Coast, flying.Sigma, elapsed, coastNew, burnNew, xs, us);
            xNow = xs[..NX];
            ColdReferenceShift.Apply(xs, n, burnNew, xNow, c, coastNew, keepEnd: true);
            bool done = coastNew <= 0.0;
            bool ok = false;
            for (int attempt = 0; attempt < 2 && !ok; attempt++)
            {
                if (attempt == 1 && refusedRun >= 2)
                    break;
                s.Reseed(xNow, xs, us, burnNew, trustRegion: attempt == 0 ? 0.05 : s.TrustRegionMax, coastSigma: coastNew);
                pricing.Apply(s, n, c, burnNew + coastNew, burnNew, coastNew);
                s.Solve(attempt == 0 ? 5 : 15);
                ok = FlightGate(s, xh[13], out double[]? stF, out _) <= 1.0 && Math.Abs(s.CoastSigma - coastNew) < 10.0;
                if (ok)
                    flying = Publish(s, now, stF!);
            }
            r.FlyingSolves++;
            if (ok)
            {
                refusedRun = 0;
                pricing.Stage = Math.Min(pricing.Stage + 1, FlightPricing.Stages);
            }
            else
            {
                refusedRun++;
                r.FlyingRefused++;
            }
            if (_verbose && step % 5 == 0)
                r.Steps.Add(string.Create(CultureInfo.InvariantCulture,
                    $"flying t {now:F2} z {xNow[2],5:F0}: {(ok ? "published" : "refused ")} coast {flying.Coast,5:F2} burn {flying.Sigma,5:F2} lit at {flying.X[c * NX + 2],5:F0} m, end {flying.EndMass:F0} kg ({flying.EndMass - massFloor:+0;-0} over the floor), plan defect {RawDefect(s, s.CopyReferenceWithMassBalance(), xh[13])}"));
            if (done)
                break;
            now += 0.1;
        }
        r.FlownOk = r.FlyingSolves > r.FlyingRefused;
        r.FlownGate = FlightGate(s, xh[13], out _, out _);
        r.IgnitionActualZ = xNow[2];
        s.Reseed(xNow, (double[])flying.X.Clone(), (double[])flying.U.Clone(), flying.Sigma, coastSigma: flying.Coast);
        double[] xp = flying.X;
        r.FlownBurn = flying.Sigma;
        r.FlownCoast = flying.Coast;
        r.FlownIgnitionZ = xp[c * NX + 2];
        r.FlownPropellant = xp[13] - xp[^1];
        r.FlownSpare = xp[^1] - massFloor;
        CatchExcess e = s.CatchExcessOf(xp);
        r.MarginWorst = e.Worst;
        r.MarginFamily = e.Family;
        var sampled = new Result();
        Sample(xp, n, c, flying.Coast, flying.Sigma, spec, open, sampled, xNow);
        r.FunnelOverM = sampled.FunnelOverM;
        r.CaptureOverM = sampled.CaptureOverM;
        r.HullIntoBoxesM = sampled.HullPenetrationM;
        r.HullBox = sampled.HullPenetrationM > 0.0 ? sampled.HullBox : "";
        r.UprightOverDeg = sampled.UprightOverDeg;
        return r;
    }

    /// <summary>The probe seeds (burn 8, 10 s x coast rule, rule + 2 s) cold from a state, each converged on, then refined at the tight price: what each finds.</summary>
    private static void ProbeReport(Dynamics6Dof.Params dyn, double[] x0, CatchCorridorValues values, double floor, FlownResult r, double massFloor)
    {
        const int n = ReplayNodes, c = ReplayCoastIntervals;
        double sk = Math.Max(-x0[5], 1.0), sp = Math.Sqrt(x0[3] * x0[3] + x0[4] * x0[4] + x0[5] * x0[5]);
        foreach (double burn in new[] { 8.0, 10.0, 15.0 })
            foreach (double dc in new[] { 0.0, 2.0 })
            {
                double coast = Math.Max((x0[2] - Zf - sk * 6.0 - 0.5 * sp * (burn - 6.0)) / sk + dc, 0.5);
                var cold = FlownCold(dyn, x0, coast, burn, n, c, values, floor);
                using Scvx6DofSolver s = cold.S;
                string first = string.Create(CultureInfo.InvariantCulture, $"cold {(cold.Ok ? "ok" : "NOT")} in {cold.Iterations}: coast {s.CoastSigma:F2} burn {s.Sigma:F2} lit {s.ReferenceX[c * NX + 2]:F0} m end {(s.CopyReferenceWithMassBalance() ?? s.ReferenceX)[^1] - massFloor:+0;-0} defect {RawDefect(s, s.CopyReferenceWithMassBalance(), x0[13])}");
                cold.P.Stage = FlightPricing.Stages;
                cold.P.ForceTight = true;
                for (int i = 0; i < 40; i++)
                {
                    cold.P.Apply(s, n, c, s.Sigma + s.CoastSigma, s.Sigma, s.CoastSigma);
                    ScvxIteration it = s.Iterate();
                    if (it.Accepted && it.Step < s.StepTolerance)
                        break;
                }
                double[]? st = s.CopyReferenceWithMassBalance();
                r.Steps.Add(string.Create(CultureInfo.InvariantCulture,
                    $"probe burn {burn:F0} coast {coast:F1}: {first}; refined tight: coast {s.CoastSigma:F2} burn {s.Sigma:F2} lit {s.ReferenceX[c * NX + 2]:F0} m end {(st ?? s.ReferenceX)[^1] - massFloor:+0;-0} kg over the floor, gate {FlightGate(s, x0[13], out _, out _):F2}x, defect {RawDefect(s, st, x0[13])}"));
            }
    }

    /// <summary>
    /// THE COLD PROBE: from <paramref name="x0"/>, cold solves from each burn seed with the coast rule and each coast past it, each refined at the tight price (at most
    /// <paramref name="refine"/> iterations, to its step tolerance); the heaviest whose whole plan is physical (no far slack), through the gate and inside the corridor as
    /// flown, if it ends heavier than <paramref name="incumbentEnd"/>. GuidanceWindow.TryDispatchCatchProbe and Ksa6DofGuidance.ProbeCold in flight.
    /// </summary>
    private static int ProbeIterations;

    private static FlownPlan? ColdProbe(Dynamics6Dof.Params dyn, double[] x0, double t, CatchCorridorValues values, double floor, double incumbentEnd, double[] burns, double[] coastsPast, int refine)
    {
        const int n = ReplayNodes, c = ReplayCoastIntervals;
        double sk = Math.Max(-x0[5], 1.0), sp = Math.Sqrt(x0[3] * x0[3] + x0[4] * x0[4] + x0[5] * x0[5]);
        FlownPlan? best = null;
        foreach (double burn in burns)
            foreach (double dc in coastsPast)
            {
                double coast = Math.Max((x0[2] - Zf - sk * 6.0 - 0.5 * sp * (burn - 6.0)) / sk + dc, 0.5);
                var cold = FlownCold(dyn, x0, coast, burn, n, c, values, floor);
                using Scvx6DofSolver s = cold.S;
                if (!cold.Ok)
                    continue;
                cold.P.Stage = FlightPricing.Stages;
                cold.P.ForceTight = true;
                ProbeIterations += cold.Iterations;
                for (int i = 0; i < refine; i++)
                {
                    cold.P.Apply(s, n, c, s.Sigma + s.CoastSigma, s.Sigma, s.CoastSigma);
                    ScvxIteration it = s.Iterate();
                    ProbeIterations++;
                    if (it.Accepted && it.Step < s.StepTolerance)
                        break;
                }
                double gate = FlightGate(s, x0[13], out double[]? st, out _);
                if (st == null || !(gate <= 1.0) || !(s.WeightedDefect(st, GateTolerance(x0[13]), n - 2, 1.0, out _, out _, out _) <= 1.0))
                    continue;
                FlownPlan p = Publish(s, t, st);
                if (_verbose)
                    Console.WriteLine(string.Create(CultureInfo.InvariantCulture, $"        probe seed {burn:F0}/{dc:F0}: burn {p.Sigma:F2} coast {p.Coast:F2} end {p.EndMass - incumbentEnd:+0;-0}; excess {p.Excess.Family} {p.Excess.Worst:F2} at node {p.Excess.Node}: funnel {p.Excess.FunnelM:F2} m, boxes {p.Excess.KeepOutM:F2} m, tilt {p.Excess.UprightDeg:F2} deg, sink {p.Excess.EnvelopeMs:F2} m/s"));
                // Kept only inside the corridor as flown: no family past its floor (Scvx6DofSolver.CatchExcessOf), as GuidanceWindow.TryDispatchCatchProbe.
                if (p.Excess.Worst <= 0.0 && p.EndMass > Math.Max(incumbentEnd, best?.EndMass ?? double.NegativeInfinity))
                    best = p;
            }
        return best;
    }

    private static void PrintFlown(FlownResult r)
    {
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"    {r.Label,-14} hand-over {(double.IsFinite(r.HandoverT) ? $"at {r.HandoverZ:F0} m ({r.Reason})" : "NEVER")}, the rule due {(double.IsFinite(r.DueZ) ? $"at {r.DueZ:F0} m ({r.DueReason})" : "not before")}; {r.Tracks} re-solves, {r.Refused} refused{(r.Probes > 0 ? $", {r.Probes} probes ({r.ProbeIterations} iterations), {r.ProbesKept} kept" : "")}"));
        if (!double.IsFinite(r.HandoverT))
        {
            foreach (string line in r.Steps)
                Console.WriteLine("        " + line);
            return;
        }
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"      standby plan: ignition in {r.StandbyCoast:F2} s at {r.StandbyIgnitionZ:F0} m, burn {r.StandbyBurn:F2} s, {r.StandbyPropellant:F0} kg, {r.StandbySpare:+0;-0} kg over the mass floor"));
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"      flying loop to the ignition: {r.FlyingSolves} re-solves, {r.FlyingRefused} refused; lit at {r.IgnitionActualZ:F0} m, the plan then: burn {r.FlownBurn:F2} s, {r.FlownPropellant:F0} kg, {r.FlownSpare:+0;-0} kg over the mass floor; funnel {Plus(r.FunnelOverM)} m, capture {Plus(r.CaptureOverM)} m, hull into boxes {Plus(r.HullIntoBoxesM)} m{(r.HullBox.Length > 0 ? $" ({r.HullBox})" : "")}, tilt over the window {Plus(r.UprightOverDeg)} deg; margin {r.MarginWorst:F2} {r.MarginFamily}"));
        if (_verbose)
            foreach (string line in r.Steps)
                Console.WriteLine("        " + line);
    }

    // ------------------------------------------------------------------- the late re-solve

    /// <summary>
    /// THE LATE RE-SOLVE on this model's own plan: p2's last published plan before its refusals (74200.23, 171 m) converged here from its own start and seed (the
    /// logged plan's dynamics are the flight's, with its flaps and inertia, which this model does not have), then re-solved warm, as Ksa6DofGuidance.Update does, from
    /// that plan's state 0.74 s on moved by what the craft really did against the logged plan there (the first refused state, 74200.97: 0.5 m/s slower down, the
    /// flight's refused vz defect): resampled, shifted with the end kept, 3 iterations from the warm trust region, then the wide retry, on the flown corridor at the
    /// refined price. Its gate, and the converged plan's end against the mass floor (the flight's: 0.94 t under).
    /// </summary>
    private static (double Gate, string Where, double PlanSpare, double PlanGate, double DeltaVz) LateResolve(CatchCorridorSpec spec, double floor, double biasUp)
    {
        const int n = ReplayNodes, c = LateP2CoastIntervals;
        Dynamics6Dof.Params dyn = FlownParams(biasUp);
        double massFloor = FlownDryKg + 0.01 * (94_497.4 - FlownDryKg);
        CatchCorridorValues values = FlownValues(spec, 0.0, massFloor);
        const int nu = 7;
        var xLog = new double[n * NX];
        var uLog = new double[n * nu];
        for (int k = 0; k < n; k++)
        {
            double[] row = LateP2Plan[k];
            for (int i = 0; i < NX; i++) xLog[k * NX + i] = row[i];
            for (int i = 0; i < nu; i++) uLog[k * nu + i] = row[NX + i];
        }
        double elapsed = LateP2StateT - LateP2PlanT;
        double sigma0 = LateP2PlanSigma;
        double[] x170 = xLog[..NX];
        // The plan here: converged on this model from its own braking seed over the logged burn (engine lit: no coast), rough for 8 iterations, then at the refined price.
        Scvx6DofSolver s = FlownSolver(dyn, x170, 0.0, sigma0, n, c, values, floor, out Scvx6DofConfig cfg);
        using (s)
        {
            var pricing = new FlightPricing(cfg, x170[13], true);
            double planGate = double.PositiveInfinity;
            for (int i = 0; i < 80; i++)
            {
                pricing.Stage = i < 8 ? 0 : FlightPricing.Stages;
                pricing.Apply(s, n, c, s.Sigma, s.Sigma, 0.0);
                ScvxIteration it = s.Iterate();
                if (_verbose)
                    Console.WriteLine(string.Create(CultureInfo.InvariantCulture, $"        late plan {i,2}: solved {it.Solved} accepted {it.Accepted} trust {it.TrustRegion:G3} burn {s.Sigma:F2} defect {it.DefectNorm:G3} {(it.Solved ? "" : s.LastFailureReason)}"));
                if (it.Accepted)
                    planGate = FlightGate(s, x170[13], out _, out _);
                if (it.Accepted && it.Step < s.StepTolerance && planGate <= 1.0)
                    break;
                if (!it.Solved && s.TrustRegion <= s.TrustRegionMin * 1.001)
                    break;
            }
            double[] plan = s.CopyReferenceWithMassBalance() ?? (double[])s.ReferenceX.Clone();
            double[] planU = (double[])s.ReferenceU.Clone();
            double sigma = s.Sigma;
            double planSpare = plan[n * NX - 1] - massFloor;
            // Where the craft was against the logged plan 0.74 s on, put on this plan at the same time.
            var xs = new double[n * NX];
            var us = new double[n * nu];
            Resample(xLog, uLog, n, c, 0.0, sigma0, elapsed, 0.0, sigma0 - elapsed, xs, us);
            var delta = new double[NX];
            for (int i = 0; i < 6; i++) delta[i] = LateP2State[i] - xs[i];
            delta[13] = LateP2State[13] - xs[13];
            double sigmaNew = sigma - elapsed;
            Resample(plan, planU, n, c, 0.0, sigma, elapsed, 0.0, sigmaNew, xs, us);
            double[] x0 = xs[..NX];
            for (int i = 0; i < 6; i++) x0[i] += delta[i];
            ColdReferenceShift.Apply(xs, n, sigmaNew, x0, c, 0.0, keepEnd: true);
            s.Reseed(x0, xs, us, sigmaNew, trustRegion: 0.05, coastSigma: 0.0);
            pricing.Apply(s, n, c, sigmaNew, sigmaNew, 0.0);
            s.Solve(3);
            double gate = FlightGate(s, x0[13], out _, out string where);
            if (!(gate <= 1.0))
            {
                // The wide retry (Update's FellBack).
                s.Reseed(x0, xs, us, sigmaNew, trustRegion: s.TrustRegionMax, coastSigma: 0.0);
                pricing.Apply(s, n, c, sigmaNew, sigmaNew, 0.0);
                s.Solve(9);
                gate = FlightGate(s, x0[13], out _, out where);
            }
            return (gate, where, planSpare, planGate, delta[5]);
        }
    }

    // ------------------------------------------------------------------- the check

    /// <summary>The knobs that make a run of --catch-flown a one-off A/B: with any of them it runs once, as flown with the knobs, and holds nothing.</summary>
    private static readonly string[] FlownKnobs =
    [
        "--floor", "--bias-up", "--track-dt", "--track-its", "--from-m", "--overfly-shift", "--handover-rule", "--free-seed", "--probe-period", "--probe-burns",
        "--probe-coasts", "--probe-refine", "--probe-min-coast", "--catch-seed", "--families", "--rcs-weight", "--probe-at-handover",
    ];

    internal static int Flown(bool verbose)
    {
        _verbose = verbose;
        string[] argv = Environment.GetCommandLineArgs();
        Console.WriteLine("CATCH FLOWN: the 2026-11-29 catch flights (00:21 p2, p3, p6) on the numbers they planned with");
        KsaStarshipCatchFixture.Loaded file = KsaStarshipCatchFixture.Load();
        KsaStarshipCatchFixture.Placed placed = KsaStarshipCatchFixture.Place(file);
        CatchCorridorSpec spec = placed.Spec;
        var notes = new List<string>();
        FlownValues(spec, 0.0, 0.0, notes);
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"  {spec.Boxes.Length} boxes from KSAStarship's file; Tmax {FlownTmax / 1e3:F0} kN, the plans' floor {FlownFloorBuilt:F4} ({FlownFloorBuilt * FlownTmax / 1e3:F0} kN), the engine's {FlownFloorEngine:F4} ({FlownFloorEngine * FlownTmax / 1e3:F0} kN), Isp {FlownIsp:F0} s + {FlownMdot0:F1} kg/s"));
        foreach (string note in notes.Distinct())
            Console.WriteLine("    corridor note: " + note);
        if (argv.Any(a => FlownKnobs.Contains(a)))
        {
            Console.WriteLine();
            Console.WriteLine("AS FLOWN WITH THE KNOBS GIVEN (an A/B; nothing held)");
            FlownRun(spec, placed.Open, FlownOptions.FromArgs(), out _, out _);
            return 0;
        }

        Console.WriteLine();
        Console.WriteLine("AS FLOWN on 2026-11-29 (no probe, the plans' floor)");
        FlownRun(spec, placed.Open, new FlownOptions(), out List<FlownResult> asFlown, out double lateAsFlown);
        bool reproduced = asFlown.Count > 0 && asFlown.All(r => double.IsFinite(r.HandoverT) && r.FlownIgnitionZ > 450.0 && r.FlownBurn > 20.0 && r.FlownSpare < 1000.0);
        Console.WriteLine(reproduced
            ? "      REPRODUCED: every flying loop lights above 450 m on a burn over 20 s with under 1 t over the mass floor, as the flights did"
            : "      NOT REPRODUCED: a flying loop lit at or under 450 m, on a burn of 20 s or less, or with 1 t or more over the mass floor");
        bool lateReproduced = lateAsFlown >= 0.5;
        Console.WriteLine(lateReproduced
            ? "      REPRODUCED: the late re-solve needs half its gate or more of phantom force, as the flight's refusals did"
            : "      NOT REPRODUCED: the late re-solve needs under half its gate of phantom force");

        Console.WriteLine();
        Console.WriteLine("THIS BUILD (the catch probe in the flying loop, the engines' own floor)");
        FlownRun(spec, placed.Open, FlownOptions.ThisBuild(), out List<FlownResult> now, out double lateNow);
        // Held: every flying loop lights at or under 450 m, on a burn of 17 s or less, with 2 t or more over the mass floor, inside the funnel (1 m) and out of the boxes.
        bool fixedBurn = now.Count > 0 && now.All(r => double.IsFinite(r.HandoverT) && r.FlownIgnitionZ <= 450.0 && r.FlownBurn <= 17.0 && r.FlownSpare >= 2000.0
                                                       && r.FunnelOverM <= 1.0 && r.HullIntoBoxesM <= 0.0);
        Console.WriteLine(fixedBurn
            ? "      PASS every flying loop lights at or under 450 m on a burn of 17 s or less with 2 t or more over the mass floor, in the funnel and out of the boxes"
            : "      FAIL a flying loop lit over 450 m, burned over 17 s, kept under 2 t over the mass floor, or left the funnel or entered a box");
        // Held: the late re-solve from the slower craft needs under half its gate of phantom force.
        bool fixedLate = lateNow <= 0.5;
        Console.WriteLine(fixedLate
            ? "      PASS the late re-solve from the craft 0.6 m/s slower than its plan needs under half its gate of phantom force"
            : "      FAIL the late re-solve still needs half its gate or more of phantom force");
        Console.WriteLine();
        bool ok = reproduced && lateReproduced && fixedBurn && fixedLate;
        Console.WriteLine(ok ? "PASS - the 2026-11-29 catches' failures reproduced, and this build's fix holds on them" : "FAIL - see above");
        return ok ? 0 : 1;
    }

    /// <summary>Both parts of --catch-flown with one set of options: the flying loops' results, and the late re-solve's gate.</summary>
    private static void FlownRun(CatchCorridorSpec spec, double[] open, FlownOptions o, out List<FlownResult> results, out double lateGate)
    {
        string probe = o.ProbePeriodS > 0.0
            ? string.Create(CultureInfo.InvariantCulture, $"; the cold probe from burns of {string.Join(", ", o.ProbeBurns)} s at the coast rule + {string.Join(", ", o.ProbeCoastsPast)} s, refined {o.ProbeRefine} iterations, {(o.ProbePeriodS >= 1e6 ? "once" : $"every {o.ProbePeriodS:F1} s")}")
            : "";
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"  plan floor {o.Floor:F4}, bias up {o.BiasUp:F2} m/s^2, the standby re-solved every {o.TrackDtS:F2} s x {o.TrackIterations} iterations{probe}"));
        var tracks = new (string Name, double[][] Track)[] { ("p2 00:21", TrackP2), ("p3 00:21", TrackP3), ("p6 00:22", TrackP6) };
        string[] argv = Environment.GetCommandLineArgs();
        int only = Array.IndexOf(argv, "--case") is int ci && ci >= 0 && ci + 1 < argv.Length ? int.Parse(argv[ci + 1], CultureInfo.InvariantCulture) : -1;
        Console.WriteLine("  1. the standby, the hand-over and the flying loop to the ignition (the flights: hand-over at 698-750 m, lit at 532-548 m, burned 23.8 s, ran dry 34-78 m above the catch)");
        results = [];
        for (int i = 0; i < tracks.Length; i++)
        {
            if (only >= 0 && i != only)
                continue;
            double[][] track = o.OverflyShiftM != 0.0 ? Translate(tracks[i].Track, -o.OverflyShiftM * open[0], -o.OverflyShiftM * open[1]) : tracks[i].Track;
            FlownResult r = RunFlownStandby(tracks[i].Name, track, spec, open, o);
            PrintFlown(r);
            results.Add(r);
        }
        Console.WriteLine("  2. the late re-solve: p2's plan of 74200.19 (171 m) re-solved from its first refused state (74200.97, 157 m, 17.8 m/s down)");
        (double gate, string where, double spare, double planGate, double dvz) = LateResolve(spec, o.Floor, FlownBiasLate);
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"      floor {o.Floor:F4}: the plan from 171 m ends {spare:+0;-0} kg over the mass floor (gate {planGate:F2}x); re-solved from the craft {dvz:+0.00;-0.00} m/s off it in vz: gate {gate:F2}x ({where}){(gate > 1.0 ? ": REFUSED" : ": through")}"));
        lateGate = gate;
    }
}
