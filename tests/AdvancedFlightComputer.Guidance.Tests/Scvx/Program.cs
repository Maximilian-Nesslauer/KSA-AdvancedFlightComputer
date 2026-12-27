using System.Globalization;
using AdvancedFlightComputer.Guidance.Conic;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

// Validates Scvx.Core's forward-mode AD against JAX.
//
// python_ref/dyn_ref.py evaluates the same dynamics with jax.jacobian at a set
// of test points and writes f, A and B per case; this diffs the C# results
// against them. Agreement to machine precision means the hand-written
// derivative rules and the state/control layout are both right.
//
//   usage: Scvx.Console [path/to/dyn_ref.csv] [--verbose]

const int NX = Dynamics6Dof.NX;
const int NU = Dynamics6Dof.NUBase;
// The Python references' control count: u = (tdx, tdy, T, tau_roll), from before the RCS controls (Dynamics6Dof.IRCS). Their RCS controls are zero, so the references are read into the wider layout with zeros there, and compared on their own four.
const int RefNU = 4;
const int RowLen = NX + RefNU + NX + NX * NX + NX * RefNU;

bool verbose = args.Contains("--verbose");

// The SCvx conic backend for every check below: --backend scs|clarabel (default: the mod's default, Clarabel).
// --ir turns Clarabel's iterative refinement back on, --fresh builds a new Clarabel solver every solve instead of updating one in place, --eq N sets its equilibration iterations.
{
    int at = Array.IndexOf(args, "--backend");
    if (at >= 0 && at + 1 < args.Length)
        ScvxConic.Backend = args[at + 1].Equals("scs", StringComparison.OrdinalIgnoreCase) ? ScvxConicBackend.Scs : ScvxConicBackend.Clarabel;
    if (args.Contains("--ir")) ClarabelWorkspace.IterativeRefinementDefault = true;
    if (args.Contains("--fresh")) ClarabelWorkspace.Persistent = false;
    int eq = Array.IndexOf(args, "--eq");
    if (eq >= 0 && eq + 1 < args.Length) ClarabelWorkspace.EquilibrateMaxIter = uint.Parse(args[eq + 1], CultureInfo.InvariantCulture);
    Console.Error.WriteLine($"[backend {ScvxConic.Backend}" + (ScvxConic.Backend == ScvxConicBackend.Clarabel
        ? $" ir={ClarabelWorkspace.IterativeRefinementDefault} persistent={ClarabelWorkspace.Persistent} eq={ClarabelWorkspace.EquilibrateMaxIter?.ToString() ?? "default"}]" : "]"));
    AppDomain.CurrentDomain.ProcessExit += (_, _) =>
    {
        if (ClarabelWorkspace.TotalCalls > 0)
            Console.Error.WriteLine($"[clarabel {ClarabelWorkspace.TotalCalls} solves, {ClarabelWorkspace.TotalRebuilds} rebuilds, " +
                $"{(double)ClarabelWorkspace.TotalIpmIterations / ClarabelWorkspace.TotalCalls:F1} ipm/solve, " +
                $"p50 {ClarabelWorkspace.SolveMsPercentile(0.5):F2} p95 {ClarabelWorkspace.SolveMsPercentile(0.95):F2} max {ClarabelWorkspace.SolveMsPercentile(1.0):F2} ms, " +
                $"setup {ClarabelWorkspace.TotalSetupMs:F0} solve {ClarabelWorkspace.TotalSolveMs:F0} ms, IR fallbacks {ClarabelWorkspace.TotalRefinementFallbacks}]");
        if (ScsWorkspace.TotalCalls > 0)
            Console.Error.WriteLine($"[scs {ScsWorkspace.TotalCalls} solves, {(double)ScsWorkspace.TotalAdmmIterations / ScsWorkspace.TotalCalls:F0} admm/solve, " +
                $"p50 {ScsWorkspace.SolveMsPercentile(0.5):F2} p95 {ScsWorkspace.SolveMsPercentile(0.95):F2} max {ScsWorkspace.SolveMsPercentile(1.0):F2} ms, " +
                $"total {ScsWorkspace.TotalInitMs + ScsWorkspace.TotalSolveMs + ScsWorkspace.TotalFinishMs:F0} ms]");
    };
}

if (args.Contains("--clarabel-workspace"))
    return ClarabelWorkspaceCheck.Run();

if (args.Contains("--warm-bench"))
    return WarmBenchCheck();

if (args.Contains("--standby"))
{
    StandbyTrackCheck.Verbose = verbose;
    StandbyTrackCheck.Slow = args.Contains("--slow");
    return StandbyTrackCheck.Run();
}

if (args.Contains("--cold-shift"))
    return ColdReferenceShiftCheck.Run();

if (args.Contains("--roll-free-landing"))
    return RollFreeLandingCheck.Run(args);

if (args.Contains("--handover"))
{
    BrakingHandoverCheck.Verbose = verbose;
    return BrakingHandoverCheck.Run(args);
}

if (args.Contains("--hermite"))
    return PlanStateInterpolationCheck.Run();

if (args.Contains("--glide-funnel"))
    return PathShaping.Check();

if (args.Contains("--touchdown"))
    return TouchdownContactCheck.Run();

if (args.Contains("--slope"))
    return SiteSlopeCheck.Run();

if (args.Contains("--3dof-model"))
    return ThreeDofModelCheck.Run();

if (args.Contains("--3dof-far"))
{
    ThreeDofFarCheck.Sweep = args.Contains("--sweep");
    ThreeDofFarCheck.OldRule = args.Contains("--old-rule");
    int nodesAt = Array.IndexOf(args, "--nodes"), glideAt = Array.IndexOf(args, "--glide");
    if (nodesAt >= 0) ThreeDofFarCheck.Nodes = int.Parse(args[nodesAt + 1], CultureInfo.InvariantCulture);
    if (glideAt >= 0) ThreeDofFarCheck.GlideIntervals = int.Parse(args[glideAt + 1], CultureInfo.InvariantCulture);
    double FarNum(string name, double fallback) => Array.IndexOf(args, name) is int at && at >= 0 && at + 1 < args.Length ? double.Parse(args[at + 1], CultureInfo.InvariantCulture) : fallback;
    ThreeDofFarCheck.CatchGate = args.Contains("--catch-gate");
    ThreeDofFarCheck.GateWeight = FarNum("--gate-w", 1e3);
    ThreeDofFarCheck.LateAoa = FarNum("--late-aoa", 0.0);
    ThreeDofFarCheck.AlphaMax = FarNum("--alpha-max", 15.0);
    ThreeDofFarCheck.LiftScale = FarNum("--lift-scale", 1.0);
    return ThreeDofFarCheck.Run();
}

if (args.Contains("--6dof-lift"))
    return SixDofLiftCheck.Run(verbose);

if (args.Contains("--booster-spiral"))
    return BoosterSpiralCheck.Run(verbose);

if (args.Contains("--6dof-coast"))
    return SixDofCoastCheck.Run(verbose);

// --coast-path: the coast priced against the path the craft flies (Scvx6DofConfig.CoastPathWeight, AFC_X_COAST_ON_PATH): it moves toward it, and merit and subproblem agree.
if (args.Contains("--coast-path"))
    return CoastPathCheck.Run(verbose);

if (args.Contains("--6dof-rcs"))
    return SixDofRcsCheck.Run(verbose);

if (args.Contains("--aero-alloc"))
    return AeroAllocatorCheck.Run(verbose);

if (args.Contains("--6dof-fins"))
    return SixDofFinCheck.Run(verbose);
if (args.Contains("--6dof-blend"))
    return SixDofTableBlendCheck.Run(verbose);
if (args.Contains("--6dof-thrust-moment"))
    return SixDofThrustMomentCheck.Run(verbose);
if (args.Contains("--6dof-aero"))
    return SixDofAeroCheck.Run(verbose);

if (args.Contains("--catch-descent"))
    return CatchDescentCheck.Run();

if (args.Contains("--catch-ceiling"))
    return CatchCorridorCheck.RunCatchCeiling(args.Contains("--old-rule"));

if (args.Contains("--bellyflop-axes"))
    return BellyflopCheck.AttitudeRoundTripCheck();

if (args.Contains("--bellyflop"))
    return BellyflopCheck.Run(verbose);

if (args.Contains("--rcs-refusal"))
    return RcsRefusalCheck.Run();

if (args.Contains("--phase-plane"))
    return PhasePlaneCheck.Run();

if (args.Contains("--aero-com-move"))
    return AeroComMoveCheck.Run();

if (args.Contains("--aero-sweep-grids"))
    return AeroSweepGridsCheck.Run();

if (args.Contains("--orbital-entry-cross"))
    return OrbitalEntryCrossCheck.Run(verbose);

if (args.Contains("--fast-entry"))
    return FastEntryCheck.Run(verbose, args);

if (args.Contains("--entry-crossrange"))
    return EntryCrossrangeCheck.Run(verbose);

if (args.Contains("--entry-ld-scale"))
    return EntryLdScaleCheck.Run(args);

if (args.Contains("--orbital-entry-gains"))
    return OrbitalEntryCheck.SweepGains();

if (args.Contains("--orbital-entry"))
    return OrbitalEntryCheck.Run(verbose);

if (args.Contains("--3dof-mpc"))
    return ThreeDofMpcCheck.Run(verbose);

if (args.Contains("--3dof-ksa") && args.Contains("--funnel-sweep"))
    return ThreeDofKsaCheck.FunnelSweep();
if (args.Contains("--3dof-ksa") && args.Contains("--gate-sweep"))
    return ThreeDofKsaCheck.GateSweep();

if (args.Contains("--3dof-ksa"))
    return ThreeDofKsaCheck.Run(verbose);

if (args.Contains("--3dof"))
    return ThreeDofCheck.Run(verbose);

// --sub-scs: validate the cone-problem assembly by solving the same SCvx
// subproblem CVXPY solved in python_ref/sub_ref.py and diffing the trajectory.
if (args.Contains("--sub-scs"))
    return SubproblemCheckScs(verbose);

// --loop: run the full SCvx loop and compare the converged trajectory against
// python_ref/loop_ref.py.
if (args.Length == 0 || args.Contains("--help") || args.Contains("-h"))
{
    Console.WriteLine("""
        Scvx.Console - headless validation and measurement for the 6-DOF SCvx solver.

        CORRECTNESS - these should always pass
          --fd            forward-mode AD Jacobians against the JAX reference
          --aero-com-move aero moments moved to a new centre of mass (the sweep cache) against moments taken there
          --aero-sweep-grids the aero sweep's coarse grids against its fine ones, the Mach-row test, coarse interpolation
          --sub-scs       one subproblem against the reference solution
          --loop          the full SCvx loop against the reference trajectory
          --scs-layout    P/Invoke struct layouts against the native SCS build
          --aero          tabulated Cd(Mach, alpha) and its slopes under forward-mode AD
          --impact        RK4 impact prediction: convergence, and d(impact)/d(x0)
          --shoot         direct shooting on a boostback burn: is there an optimal pitch
          --ascent        the convex ascent against launch3dof.py's Saturn V result
          --ascent-solids solid motors' thrust curves, pinned burns and a core throttled to outlast its boosters
          --ascent-glimit a thrust acceleration limit that binds, one that does not, and which stages take it
          --ascent-aoa    drag that grows with the angle of attack, as KSA's does, on 2stage_new
          --ascent-lift   the full aero force (lift, side force) from a nose-first body-axis table, on 2stage_new
          --ascent-recovery the booster reserve chosen by the solve, held to what the booster needs to come home
          --entry-burn    the entry's loads and the impact-holding entry burn the booster reserve keeps (#170)
          --ascent-booster-return each booster's way down from the plan, and the optimal return (a drone ship)
          --ascent-side-boosters a reserve kept in side boosters beside a core on one throttle, the core's share carried on
          --ascent-qceiling the relaxed max q a planner retries at stays under the break-up dynamic pressure
          --ascent-high-twr high-TWR trust scaling, s_g backoff merit, coast stages, persistent Clarabel, turned BodyForce
          --3dof          the 3-DOF glide-and-burn loop against 3dof.py's result
          --3dof-model    the KSA point-mass model: AD slopes, the rotating frame against CCI, lift and thrust
          --3dof-ksa      glide-and-burn and burn-only solves of a returning booster on the KSA model
          --3dof-mpc      the glide-and-burn guidance flown closed loop against dispersed drag, lift, thrust and attitude lag
          --6dof-aero     touchdown guidance's body-axis force and moment: slopes, agreement, a landing against a steady moment
          --6dof-lift     touchdown guidance from logged hand-overs in pre-5901 and 5901 air: convergence and a closed-loop landing
          --6dof-coast    touchdown guidance taking the craft in the glide, a coast before a burn with the ignition time free, against taking the burn at ignition
          --6dof-rcs      the RCS torque allocator on a booster's layout, and the logged fast hand-over planned with gimbals alone and with RCS
          --aero-alloc    the aero torque allocator on four fins in a cross that stall past 15 deg: reach, demands in and out of reach, axis priorities
          --boostback-replay <file> [--delay s] [--min-pitch deg]  the booster's own burn planner from where the plan separates it
          --ascent-replay <file> [--stages N] [--qmax kPa] [--qamax Pa.rad] [--floor f] [--hold i,j]
                          solve an ascent problem the game dumped, with the full trace

        BEHAVIOUR - properties the guidance depends on
          --path          path constraints bind, and stay solvable when violated
          --catch         the catch corridor (funnel, upright window, keep-out boxes, envelope, mass floor) on the 2026-11-28 Starship hand-overs
          --catch-ceiling a standby re-solves the plan its ignition search hands it, the two on one thrust ceiling (--old-rule: each on its own, fails)
          --catch-replay  the 2026-11-28 catch flights' standby tracks through the old and new hand-over, on KSAStarship's catch file (--case N, --catch-file path)
          --catch-flown   the 2026-11-29 catch flights replayed on the numbers they planned with: the standby to the hand-over, the flown plan, the late refusal
          --catch-late-tilt  this build's catch approach (open funnel, late tilt price, no braking cap) against the 13:20-13:36 one, closed loop from their hand-overs and 13:36's hold (--file-now, --file-flown, --starts)
          --catch-stall   the 2026-11-29 catch standbys that never published (04:08 p2, 03:58 p6): their cold solves under the restart rule as flown and this build's
          --problem-hash  a landing that is not a catch assembles bit for bit the problem it did before the catch corridor (--print: the hashes)
          --gates         node-ladder transitions carry the plan across
          --defect        defect gate vs range and node count
          --spiral        reproduce a logged engage state offline
          --seed          cold-start seed: straight line vs 3-DOF G-FOLD
          --spread        spread the cold solve across frames while the vehicle falls
          --cold-shift    preserve the cold reference dynamics when the craft moves
          --handover      the cold solve at a braking-burn hand-over, as logged and with the braking seed
          --roll-free-landing  the plan and the flying loop for a craft whose gimbals give no roll torque
          --hermite       sample plan position and velocity for warm re-solves
          --touchdown     the first contact on ground that is not level, against logged landings
          --slope         the ground slope of a site, the tip-over limit of a craft, the search for flatter ground
          --soft          soft terminal position: unreachable target still yields a plan

        MEASUREMENT - closed-loop MPC with injected dispersions
          --warm-bench          30 warm MPC single-iteration perturbations at N = 15, 25, 50
          --mpc                 sweep configurations
          --mpc --split         where solve time goes, and its distribution
          --mpc --tail          tolerance and Anderson memory against the tail
          --mpc --budget        SCvx iterations per cycle
          --mpc --trunc         truncation handling
          --mpc --grav          gravity vs thrust margin, at dynamic similarity
          --nodes               node count vs altitude: defect and solve time

        RECEDING HORIZON AND TUNING
          --rh [--cadence]      receding-horizon behaviour; cadence sweep
          --scale --cond        problem scaling and conditioning
          --arc --roll          trajectory smoothness diagnostics
          --ablate --fixed      objective-term ablation; fixed burn time
          --body                the same descent on different worlds

        OPTIONS
          --verbose             per-iteration trace
          --eps <value>         subproblem tolerance
          --no-warm             disable warm starting
        """);
    return 0;
}

if (args.Contains("--soft"))
{
    return SoftTerminalCheck.Run();
}

if (args.Contains("--spread"))
{
    return SpreadCheck.Run();
}

if (args.Contains("--coldn"))
{
    return ColdNodeCheck.Run();
}

if (args.Contains("--quat"))
{
    return QuaternionBranchCheck.Run();
}

if (args.Contains("--snapshot"))
{
    return SnapshotCheck.Run();
}

if (args.Contains("--thread"))
{
    return ThreadCheck.Run();
}

if (args.Contains("--seed"))
{
    return SeedCheck.Run();
}

if (args.Contains("--nodes"))
{
    return NodeSweep.Run();
}

if (args.Contains("--spiral"))
{
    return SpiralCheck.Run();
}

if (args.Contains("--defect"))
{
    return DefectCheck.Run();
}

if (args.Contains("--impact"))
{
    return ImpactCheck.Run();
}

if (args.Contains("--boostback-replay"))
{
    int at = Array.IndexOf(args, "--boostback-replay");
    return BoostbackFromPlanCheck.Run(at + 1 < args.Length ? args[at + 1] : "", args);
}

if (args.Contains("--ascent-replay"))
{
    int at = Array.IndexOf(args, "--ascent-replay");
    return AscentCheck.Replay(at + 1 < args.Length ? args[at + 1] : "", args);
}

if (args.Contains("--ascent-recovery"))
{
    return AscentRecoveryCheck.Run(verbose);
}

if (args.Contains("--entry-burn"))
{
    return EntryBurnCheck.Run(verbose);
}

if (args.Contains("--ascent-booster-return"))
{
    return AscentBoosterReturnCheck.Run(verbose);
}

if (args.Contains("--ascent-side-boosters"))
{
    return AscentSideBoosterCheck.Run(verbose);
}

if (args.Contains("--ascent-lift"))
{
    return AscentLiftCheck.Run(verbose);
}

if (args.Contains("--ascent-aoa"))
{
    return AscentAoaCheck.Run(verbose);
}

if (args.Contains("--ascent-glimit"))
{
    return AscentGLimitCheck.Run(verbose);
}

if (args.Contains("--ascent-solids"))
{
    return AscentSolidCheck.Run(verbose);
}

if (args.Contains("--ascent-qceiling"))
{
    return AscentQCeilingCheck.Run(verbose);
}

if (args.Contains("--ascent-high-twr"))
{
    return AscentHighTwrCheck.Run(verbose);
}

if (args.Contains("--ascent"))
{
    return AscentCheck.Run(verbose);
}

if (args.Contains("--shoot"))
{
    return ShootCheck.Run();
}

if (args.Contains("--gates"))
{
    return NodeGateCheck.Run(FindFile("loop_ref.csv"));
}

if (args.Contains("--catch-approach"))
{
    return CatchCorridorCheck.Approach(verbose);
}

if (args.Contains("--catch-late-tilt"))
{
    return CatchCorridorCheck.LateTilt(verbose);
}

if (args.Contains("--catch-twist"))
{
    return CatchCorridorCheck.Twist(verbose);
}

if (args.Contains("--catch-stall"))
{
    return CatchCorridorCheck.Stall(verbose);
}

if (args.Contains("--ignition-alt"))
    return CatchCorridorCheck.IgnitionAlt(verbose);

if (args.Contains("--coast-bias"))
    return CatchCorridorCheck.RunCoastBias();

if (args.Contains("--catch-flown"))
{
    return CatchCorridorCheck.Flown(verbose);
}

if (args.Contains("--catch-replay"))
{
    return CatchCorridorCheck.Replay(verbose);
}

if (args.Contains("--catch"))
{
    return CatchCorridorCheck.Run(verbose);
}

if (args.Contains("--problem-hash"))
{
    return ProblemHashCheck.Run(FindFile("loop_ref.csv"), args.Contains("--print"));
}

if (args.Contains("--path"))
{
    return PathConstraintCheck.Run(FindFile("loop_ref.csv"));
}

if (args.Contains("--loop"))
    return LoopCheck(verbose);

// --rh: measure receding-horizon cost, the number that decides whether this is
// realtime feasible. Cold-converge once, then repeatedly advance one control
// interval and re-converge from the shifted reference with a capped budget.
if (args.Contains("--mpc"))
{
    MpcHarness.TruncOnly = args.Contains("--trunc");
    MpcHarness.BudgetOnly = args.Contains("--budget");
    MpcHarness.SplitOnly = args.Contains("--split");
    MpcHarness.GravityOnly = args.Contains("--grav");
    MpcHarness.TailOnly = args.Contains("--tail");
    return MpcHarness.Run();
}

if (args.Contains("--fixed"))
    return FixedTimeCheck();

if (args.Contains("--ablate"))
    return AblateCheck();

if (args.Contains("--roll"))
    return RollCheck();

if (args.Contains("--arc"))
    return ArcCheck();

if (args.Contains("--body"))
    return BodyCheck();

if (args.Contains("--cond"))
    return CondCheck();

if (args.Contains("--scale"))
    return ScaleCheck();

if (args.Contains("--change-price"))
    return ChangePriceCheck();

if (args.Contains("--handover-aim"))
    return HandoverAimCheck();
if (args.Contains("--launch-clamps"))
    return LaunchClampsCheck();
if (args.Contains("--glide-bank"))
    return GlideBankCheck();

if (args.Contains("--lock-settle"))
    return LockSettleCheck();

if (args.Contains("--end-bound"))
    return EndBoundCheck();
if (args.Contains("--lit-aggression"))
    return LitAggressionCheck();

if (args.Contains("--funnel-open"))
    return FunnelOpenCheck();

if (args.Contains("--search-fallback"))
    return SearchFallbackCheck.Run();

if (args.Contains("--rh") && args.Contains("--cadence"))
    return CadenceSweep();

if (args.Contains("--rh"))
    return RecedingHorizonCheck();

if (args.Contains("--aero"))
    return AeroCheck.Run();

if (args.Contains("--scs-layout"))
{
    Console.WriteLine(ScsWorkspace.DumpNativeStructLayouts());
    return 0;
}
string csv = args.FirstOrDefault(a => !a.StartsWith("--"))
             ?? FindRef() ?? "dyn_ref.csv";

if (!File.Exists(csv))
{
    Console.Error.WriteLine($"reference not found: {csv}");
    Console.Error.WriteLine("run:  python scvx/python_ref/dyn_ref.py");
    return 2;
}

var p = new Dynamics6Dof.Params();

// Relative comparison with an absolute floor: entries span ~1e-8 (mass flow)
// to ~1e6 (thrust/mass), so a pure absolute tolerance would be meaningless at
// one end and a pure relative one would blow up on entries that are legitimately
// zero. The floor is scaled by the largest magnitude in each matrix.
const double RelTol = 1e-9;

int cases = 0, failures = 0;
double worstF = 0, worstA = 0, worstB = 0;
string worstWhere = "";

foreach (string line in File.ReadLines(csv))
{
    if (line.Length == 0 || line[0] == '#') continue;
    double[] vals = line.Split(',')
        .Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray();
    if (vals.Length != RowLen)
    {
        Console.Error.WriteLine($"case {cases}: expected {RowLen} values, got {vals.Length}");
        return 2;
    }

    int o = 0;
    double[] x = vals[o..(o += NX)];
    double[] u = WidenU(vals[o..(o += RefNU)]);
    double[] fRef = vals[o..(o += NX)];
    double[] aRef = vals[o..(o += NX * NX)];
    double[] bRef = vals[o..(o += NX * RefNU)];

    double[] f = new double[NX];
    double[] A = new double[NX * NX];
    double[] B = new double[NX * NU];
    Dynamics6Dof.Jacobian(x, u, p, f, A, B);

    double ef = MaxRelDiff(f, fRef, out int wf);
    double ea = MaxRelDiff(A, aRef, out int wa);
    double eb = MaxRelDiff(NarrowB(B), bRef, out int wb);

    if (ef > worstF) { worstF = ef; worstWhere = $"case {cases} f[{wf}]"; }
    if (ea > worstA) worstA = ea;
    if (eb > worstB) worstB = eb;

    bool ok = ef <= RelTol && ea <= RelTol && eb <= RelTol;
    if (!ok) failures++;

    if (verbose || !ok)
    {
        Console.WriteLine($"case {cases}: f {ef:E2} (idx {wf})   " +
                          $"A {ea:E2} (r{wa / NX},c{wa % NX})   B {eb:E2} (r{wb / RefNU},c{wb % RefNU})   " +
                          (ok ? "ok" : "FAIL"));
    }
    cases++;
}

// Independent cross-check: central finite differences against the same F().
// This validates the derivative rules a second way (it cannot share a seeding
// bug with the AD path) and measures what accuracy FD actually delivers here -
// directly relevant to bolting on a black-box aero model later, where AD isn't
// available and FD is the fallback.
if (args.Contains("--fd"))
{
    Console.WriteLine();
    Console.WriteLine("AD vs central finite differences (same C# F):");
    double worstFd = 0;
    int fdCase = 0;
    foreach (string line in File.ReadLines(csv))
    {
        if (line.Length == 0 || line[0] == '#') continue;
        double[] vals = line.Split(',')
            .Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray();
        double[] x = vals[0..NX];
        double[] u = WidenU(vals[NX..(NX + RefNU)]);

        double[] A = new double[NX * NX], B = new double[NX * NU];
        Dynamics6Dof.Jacobian(x, u, p, [], A, B);
        double[] Afd = FdStateJacobian(x, u, p);

        double scale = A.Max(Math.Abs);
        double worst = 0;
        for (int i = 0; i < A.Length; i++)
            worst = Math.Max(worst, Math.Abs(A[i] - Afd[i]) / scale);
        worstFd = Math.Max(worstFd, worst);
        Console.WriteLine($"  case {fdCase}: max rel diff {worst:E2}");
        fdCase++;
    }
    Console.WriteLine($"  worst {worstFd:E2}  (AD vs JAX was {worstA:E2})");
    Console.WriteLine("  FD is ~5-6 orders of magnitude looser than AD, as expected " +
                      "for central differences at h = cbrt(eps)*scale.");
}

Console.WriteLine();
Console.WriteLine($"{cases} cases, {failures} failing (tolerance {RelTol:E0})");
Console.WriteLine($"worst relative error:  f {worstF:E2}   A {worstA:E2}   B {worstB:E2}");
if (worstF > 0) Console.WriteLine($"worst f entry: {worstWhere}");
Console.WriteLine(failures == 0
    ? "PASS - C# forward-mode AD matches JAX"
    : "FAIL - see cases above");
return failures == 0 ? 0 : 1;


// Validate the cone assembly against the SCS native-P formulation:
// reference-point feasibility + objective audit, then an actual solve, then
// compare X/U/sigma/objective to the CVXPY reference. Also exercises the
// warm-start path (second solve with warmStart=true) since that's the entire
// reason to prefer SCS here.
static int SubproblemCheckScs(bool verbose)
{
    string path = FindFile("sub_ref.csv") ?? "sub_ref.csv";
    if (!File.Exists(path))
    {
        Console.Error.WriteLine($"reference not found: {path}");
        Console.Error.WriteLine("run:  python scvx/python_ref/sub_ref.py");
        return 2;
    }

    string[] lines = File.ReadAllLines(path).Where(l => l.Length > 0 && l[0] != '#').ToArray();
    double[] Row(int i) => lines[i].Split(',')
        .Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray();

    double[] x0 = Row(0), xf = Row(1), xbar = Row(2), ubar = WidenU(Row(3));
    double[] meta = Row(4);
    double[] xRef = Row(5), uRef = Row(6), tail = Row(7);
    double[] uRefWide = WidenU(uRef);
    double sigBar = meta[0], tr = meta[1];
    double sigRef = tail[0], objRef = tail[1];

    int n = xbar.Length / NX;
    var cfg = new Scvx6DofConfig { Nodes = n };
    var dyn = new Dynamics6Dof.Params();

    double[] A = new double[n * NX * NX];
    double[] B = new double[n * NX * NU];
    double[] f0 = new double[n * NX];
    for (int k = 0; k < n; k++)
        Dynamics6Dof.Jacobian(
            xbar.AsSpan(k * NX, NX), ubar.AsSpan(k * NU, NU), dyn,
            f0.AsSpan(k * NX, NX),
            A.AsSpan(k * NX * NX, NX * NX),
            B.AsSpan(k * NX * NU, NX * NU));

    var sub = new Scvx6DofSubproblemScs(cfg);
    Console.WriteLine($"SCS {ScsWorkspace.NativeVersion}   " +
                      $"n={sub.VariableCount} eq={sub.EqualityCount} rows={sub.RowCount}   " +
                      $"(ECOS port was n=950 rows=1972 - {950 - sub.VariableCount} fewer vars, " +
                      $"{1972 - sub.RowCount} fewer rows, from dropping the epigraphs)");

    sub.Assemble(x0, xf, xbar, ubar, sigBar, tr, A, B, f0);
    if (lines.Length > 8)
    {
        double[] wvRef = Row(8);
        double[] packed = sub.PackPrimal(xRef, uRefWide, wvRef, sigRef);
        var (eqRes, eqRow, coneVio, coneIdx) = sub.CheckPrimal(packed);
        double obj = sub.Objective(packed);
        Console.WriteLine($"reference point audit: max |Az-b| {eqRes:E2} (row {eqRow}), " +
                          $"worst cone violation {coneVio:E2} (row {coneIdx})");
        Console.WriteLine($"  objective at reference = {obj:E10}   expected {objRef - 1.0:E10}   " +
                          $"rel {Math.Abs(obj - (objRef - 1.0)) / Math.Abs(objRef - 1.0):E2}");
    }

    Console.WriteLine(sub.DiagnoseScsValidation());

    var t0 = System.Diagnostics.Stopwatch.StartNew();
    ScsStatus st = sub.Run(warmStart: false, verbose, maxIterations: 100_000, epsAbs: 1e-7, epsRel: 1e-7);
    double firstMs = t0.Elapsed.TotalMilliseconds;
    Console.WriteLine($"first solve : {st} \"{sub.StatusText}\", {sub.Iterations} iters, {firstMs:F1} ms");

    if (!st.IsUsable())
    {
        Console.Error.WriteLine($"solve failed: {st}");
        return 1;
    }

    // Re-assemble with IDENTICAL data (a no-op iteration) and solve warm-started,
    // to show the warm-start path runs and to see its iteration count against
    // the cold solve above - on identical data this should converge in very few
    // iterations if warm starting is doing anything.
    t0 = System.Diagnostics.Stopwatch.StartNew();
    sub.Assemble(x0, xf, xbar, ubar, sigBar, tr, A, B, f0);
    ScsStatus st2 = sub.Run(warmStart: true, false, maxIterations: 100_000, epsAbs: 1e-7, epsRel: 1e-7);
    double warmMs = t0.Elapsed.TotalMilliseconds;
    Console.WriteLine($"warm solve  : {st2} \"{sub.StatusText}\", {sub.Iterations} iters, {warmMs:F1} ms " +
                      "(re-init is unavoidable, so timing reflects the ADMM iteration count, not a skipped setup)");

    double[] xGot = sub.SolutionX, uGot = sub.SolutionU;
    double objGot = sub.PrimalObjective;   // SCS's own reported (1/2)x'Px+c'x, already unscaled to our units? see note below

    double ex = MaxRelDiff(xGot, xRef, out int wx);
    double eu = MaxRelDiff(NarrowU(uGot), uRef, out int wu);
    double es = Math.Abs(sub.SolutionSigma - sigRef) / Math.Abs(sigRef);

    Console.WriteLine();
    Console.WriteLine("vs CVXPY reference:");
    Console.WriteLine($"  X       max rel diff {ex:E2}  (node {wx / NX}, comp {wx % NX})");
    Console.WriteLine($"  U       max rel diff {eu:E2}  (node {wu / RefNU}, comp {wu % RefNU})");
    Console.WriteLine($"  sigma   {sub.SolutionSigma:F6} vs {sigRef:F6}   rel {es:E2}");
    Console.WriteLine($"  SCS-reported objective (scaled coords): {objGot:E6}");

    // Recompute the objective from the unscaled solution the same way the audit
    // did, which is the honest apples-to-apples number against objRef.
    double[] solZ = sub.PackPrimal(xGot, uGot, sub.SolutionWv, sub.SolutionSigma);
    double objRecomputed = sub.Objective(solZ);
    double eo = Math.Abs(objRecomputed - (objRef - 1.0)) / Math.Abs(objRef - 1.0);
    Console.WriteLine($"  objective (recomputed) {objRecomputed:E10} vs {objRef - 1.0:E10}   rel {eo:E2}");

    // Tolerance is set by the WEAKEST of the four comparisons, which is the
    // per-component control diff (~1.5e-3); everything else lands far tighter
    // (X 6e-6, sigma 3e-7, objective 1.2e-5).
    //
    // That spread is the point: the OBJECTIVE agrees to 1.2e-5 while an
    // individual control component differs by 1.5e-3. Matching objective with
    // differing components is the signature of a near-degenerate optimum - at
    // SCvx iteration 0 the trust region is active on almost every variable
    // (visible as dozens of trust rows at ~0 slack in the audit above), so the
    // argmin is close to non-unique and two correct solvers can legitimately
    // land on different points of the same optimal face.
    //
    // So this is deliberately NOT justified by "solvers disagree by about this
    // much" - the Clarabel-vs-SCS gap measured in session 2 was an OBJECTIVE
    // gap (~1e-5), which is a different quantity and would be the wrong thing
    // to compare a component tolerance against.
    const double Tol = 1e-2;
    bool ok = ex < Tol && eu < Tol && es < Tol && eo < Tol;
    Console.WriteLine();
    Console.WriteLine(ok
        ? "PASS - SCS native-P formulation reproduces the reference subproblem"
        : $"FAIL - exceeds {Tol:E0}");
    return ok ? 0 : 1;
}

// Run the full SCvx loop from the same cold seed as python_ref/loop_ref.py and
// compare the CONVERGED result. SCvx is a nonconvex local method, so the
// meaningful test is that both implementations land on the same fixed point -
// matching iteration-for-iteration is a bonus that only holds while both take
// identical accept/reject decisions, and the two use different convex solvers.
static int LoopCheck(bool verbose)
{
    string path = FindFile("loop_ref.csv") ?? "loop_ref.csv";
    if (!File.Exists(path))
    {
        Console.Error.WriteLine($"reference not found: {path}");
        Console.Error.WriteLine("run:  python scvx/python_ref/loop_ref.py");
        return 2;
    }

    string[] lines = File.ReadAllLines(path).Where(l => l.Length > 0 && l[0] != '#').ToArray();
    double[] Row(int i) => lines[i].Split(',')
        .Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray();

    double[] x0 = Row(0), xf = Row(1), xRef = Row(2), uRef = Row(3);
    double[] meta = Row(4);
    double sigRef = meta[0], itersRef = meta[1], costRef = meta[2], defectRef = meta[3];

    int n = xRef.Length / NX;
    var cfg = new Scvx6DofConfig { Nodes = n };
    if (CheckConstants(path, cfg, new Dynamics6Dof.Params()) != 0)
        return 1;

    // Same cold seed as the reference: straight-line r/v, identity attitude,
    // linear mass bleed, hover-ish axial thrust, sigma = 12 s.
    double m0 = x0[Dynamics6Dof.IM];
    double[] xSeed = new double[n * NX];
    double[] uSeed = new double[n * NU];
    for (int k = 0; k < n; k++)
    {
        double t = (double)k / (n - 1);
        for (int i = 0; i < 3; i++)
        {
            xSeed[k * NX + i] = x0[i] + t * (xf[i] - x0[i]);
            xSeed[k * NX + 3 + i] = x0[3 + i] + t * (xf[3 + i] - x0[3 + i]);
        }
        xSeed[k * NX + Dynamics6Dof.IQ] = 1.0;
        xSeed[k * NX + Dynamics6Dof.IM] = m0 + t * (0.92 * m0 - m0);
        uSeed[k * NU + Dynamics6Dof.IT] = 1.05 * m0 * 9.81;
    }

    double eps = ScsWorkspace.DefaultEps;
    int epsIdx = Array.FindIndex(Environment.GetCommandLineArgs(), a => a == "--eps");
    if (epsIdx >= 0) eps = double.Parse(Environment.GetCommandLineArgs()[epsIdx + 1], CultureInfo.InvariantCulture);
    Console.WriteLine($"subproblem eps = {eps:E0}");
    bool noWarm = Environment.GetCommandLineArgs().Contains("--no-warm");
    var solver = new Scvx6DofSolver(cfg) { SubproblemEps = eps, WarmStart = !noWarm };
    Console.WriteLine($"warm start = {!noWarm}");
    solver.Initialize(x0, xf, xSeed, uSeed, sigmaSeed: 12.0);

    var sw = System.Diagnostics.Stopwatch.StartNew();
    ScvxStatus status = solver.Solve(maxIterations: 150);
    double totalMs = sw.Elapsed.TotalMilliseconds;

    Console.WriteLine($"SCS {ScsWorkspace.NativeVersion}   SCvx loop from cold seed");
    foreach (var it in solver.Trace)
    {
        if (!verbose && it.Index > 0 && !it.Accepted && it.Solved) continue;
        Console.WriteLine(it.Solved
            ? $"  iter {it.Index,3}: rho={it.Rho,+7:F2} {(it.Accepted ? "accept" : "REJECT")}  " +
              $"tr={it.TrustRegion:F3}  sig={it.Sigma,6:F2}  step={it.Step:E2}  " +
              $"defect={it.DefectNorm:E2}  J={it.Cost:E3}  ({it.SolverIterations} scs, {it.ElapsedMs:F0} ms)"
            : $"  iter {it.Index,3}: subproblem FAILED ({solver.LastFailureReason}) " +
              $"after {it.SolverIterations} scs iters, {it.ElapsedMs:F0} ms -> shrink tr={it.TrustRegion:F4}");
    }

    Console.WriteLine();
    Console.WriteLine($"status={status}  iterations={solver.IterationCount}  " +
                      $"total={totalMs:F0} ms  ({totalMs / Math.Max(solver.IterationCount, 1):F0} ms/iter)");

    double[] xGot = solver.ReferenceX, uGot = solver.ReferenceU;
    (double costGot, double defectGot) = solver.TrueCost(xGot, uGot, solver.Sigma);
    double propGot = m0 - xGot[(n - 1) * NX + Dynamics6Dof.IM];
    double propRef = m0 - xRef[(n - 1) * NX + Dynamics6Dof.IM];

    double ex = MaxRelDiff(xGot, xRef, out int wx);
    double eu = MaxRelDiff(NarrowU(uGot), uRef, out int wu);
    double es = Math.Abs(solver.Sigma - sigRef) / Math.Abs(sigRef);
    double ep = Math.Abs(propGot - propRef) / Math.Abs(propRef);

    Console.WriteLine();
    Console.WriteLine("converged solution vs python_ref/loop_ref.py:");
    Console.WriteLine($"  X          max rel diff {ex:E2}  (node {wx / NX}, comp {wx % NX})");
    Console.WriteLine($"  U          max rel diff {eu:E2}  (node {wu / RefNU}, comp {wu % RefNU})");
    Console.WriteLine($"  sigma      {solver.Sigma:F6} vs {sigRef:F6}   rel {es:E2}");
    Console.WriteLine($"  propellant {propGot:F0} vs {propRef:F0} kg   rel {ep:E2}");
    Console.WriteLine($"  cost       {costGot:E6} vs {costRef:E6}");
    Console.WriteLine($"  defect     {defectGot:E2} vs {defectRef:E2}   (tolerance 1e-3)");
    Console.WriteLine($"  iterations {solver.IterationCount} vs {itersRef:F0}");

    // SCvx is a LOCAL method on a nonconvex problem, so "did it reproduce the
    // reference trajectory" is the wrong pass criterion - and demonstrably so
    // here. The reference run hit SIX convex-solver failures (iterations 6, 7,
    // 8, 10, 13, 15 come back rho=0 / rejected in loop_ref.csv); each one
    // shrank the trust region, and that is what arrested sigma's growth around
    // 17 s. This run had zero solver failures, so sigma kept growing until the
    // ratio test shrank the region on its own merits, landing at ~24 s.
    //
    // Both are legitimate SCvx runs of the same algorithm. The right test is
    // therefore: did it converge, is the answer genuinely FEASIBLE against the
    // TRUE nonlinear constraints (not the linearised ones it was solved with),
    // and is its merit no worse than the reference's.
    // Dump the converged trajectory so python_ref/plot_compare.py can render it
    // with the SAME matplotlib code 6dof.py uses, overlaid on the reference.
    string outPath = Path.Combine(Path.GetDirectoryName(path)!, "loop_cs.csv");
    using (var w = new StreamWriter(outPath))
    {
        w.WriteLine($"# C# SCvx: sigma={solver.Sigma:R} iters={solver.IterationCount} status={status}");
        w.WriteLine(string.Join(",", xGot.Select(z => z.ToString("R"))));
        w.WriteLine(string.Join(",", uGot.Select(z => z.ToString("R"))));
        w.WriteLine(string.Join(",", new[] { solver.Sigma, solver.IterationCount, costGot, defectGot }
            .Select(z => z.ToString("R"))));
        foreach (var t in solver.Trace)
            w.WriteLine(string.Join(",", new[]
            {
                (double)t.Index, t.Rho, t.Accepted ? 1.0 : 0.0, t.TrustRegion,
                t.Sigma, t.Step, t.DefectNorm, t.Cost, t.SolverIterations, t.ElapsedMs
            }.Select(z => z.ToString("R"))));
    }
    Console.WriteLine($"wrote {outPath}");

    string audit = AuditTrajectory(xGot, uGot, solver.Sigma, x0, xf, cfg,
                                   solver.SubproblemEps, out bool feasible);
    Console.WriteLine();
    Console.WriteLine("true (nonlinear) constraint audit of the converged solution:");
    Console.Write(audit);

    bool converged = status == ScvxStatus.Converged;
    bool meritNoWorse = costGot <= costRef * 1.05;
    bool ok = converged && feasible && defectGot < 1e-3 && meritNoWorse;

    Console.WriteLine();
    Console.WriteLine($"  converged            {converged}");
    Console.WriteLine($"  feasible (nonlinear) {feasible}");
    Console.WriteLine($"  defect < 1e-3        {defectGot < 1e-3}  ({defectGot:E2})");
    Console.WriteLine($"  merit <= reference   {meritNoWorse}  ({costGot:E4} vs {costRef:E4})");
    Console.WriteLine();
    Console.WriteLine(ok
        ? "PASS - SCvx loop converges to a feasible solution at least as good as the reference"
        : "FAIL");
    return ok ? 0 : 1;
}

// Measure what a receding-horizon guidance cycle actually costs.
//
// The cold-start numbers (17 iterations, ~6 s) are NOT the realtime figure: in
// flight the previous cycle's solution is available and one control interval of
// motion barely changes the problem. This walks the plan forward the way a
// guidance loop would - advance the state to plan node 1, shift the reference,
// shrink sigma by one interval - and reports per-cycle cost at several
// iteration budgets.
static int RecedingHorizonCheck()
{
    string path = FindFile("loop_ref.csv") ?? "loop_ref.csv";
    string[] lines = File.ReadAllLines(path).Where(l => l.Length > 0 && l[0] != '#').ToArray();
    double[] Row(int i) => lines[i].Split(',')
        .Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray();
    double[] x0 = Row(0), xf = Row(1), xRef = Row(2);

    int n = xRef.Length / NX;
    var cfg = new Scvx6DofConfig { Nodes = n };
    double m0 = x0[Dynamics6Dof.IM];

    double[] xSeed = new double[n * NX], uSeed = new double[n * NU];
    for (int k = 0; k < n; k++)
    {
        double t = (double)k / (n - 1);
        for (int i = 0; i < 3; i++)
        {
            xSeed[k * NX + i] = x0[i] + t * (xf[i] - x0[i]);
            xSeed[k * NX + 3 + i] = x0[3 + i] + t * (xf[3 + i] - x0[3 + i]);
        }
        xSeed[k * NX + Dynamics6Dof.IQ] = 1.0;
        xSeed[k * NX + Dynamics6Dof.IM] = m0 + t * (0.92 * m0 - m0);
        uSeed[k * NU + Dynamics6Dof.IT] = 1.05 * m0 * 9.81;
    }

    double rhEps = ScsWorkspace.DefaultEps;
    var cliArgs = Environment.GetCommandLineArgs();
    int ei = Array.FindIndex(cliArgs, a => a == "--eps");
    if (ei >= 0) rhEps = double.Parse(cliArgs[ei + 1], CultureInfo.InvariantCulture);
    Console.WriteLine($"subproblem eps = {rhEps:E0}");

    var solver = new Scvx6DofSolver(cfg) { SubproblemEps = rhEps };
    solver.Initialize(x0, xf, xSeed, uSeed, sigmaSeed: 12.0);
    var cold = System.Diagnostics.Stopwatch.StartNew();
    ScvxStatus st = solver.Solve(150);
    Console.WriteLine($"cold start: {st}, {solver.IterationCount} iters, " +
                      $"{cold.Elapsed.TotalMilliseconds:F0} ms  (built once, during the coast)");
    if (st != ScvxStatus.Converged) { Console.Error.WriteLine("cold solve failed"); return 1; }

    // Walk the plan forward. Each cycle: the vehicle has flown one control
    // interval, so take plan node 1 as the new state (plus a little tracking
    // error, since a real vehicle never lands exactly on the plan), shift the
    // reference, and re-converge.
    var rng = new Random(12345);
    foreach (int budget in new[] { 1, 2, 5 })
    {
        // Restart from the converged plan for each budget so they are comparable.
        var s2 = new Scvx6DofSolver(cfg) { SubproblemEps = rhEps };
        s2.Initialize(x0, xf, xSeed, uSeed, 12.0);
        s2.Solve(150);

        double[] x = (double[])s2.ReferenceX.Clone();
        double[] u = (double[])s2.ReferenceU.Clone();
        double sig = s2.Sigma;

        var times = new List<double>();
        var iters = new List<int>();
        int converged = 0, cycles = 8;
        var itersUsed = new List<int>();
        for (int c = 0; c < cycles; c++)
        {
            double dt = sig / (n - 1);
            double[] xs = new double[n * NX], us = new double[n * NU];
            // shift one node forward, hold the tail
            for (int k = 0; k < n; k++)
            {
                int src = Math.Min(k + 1, n - 1);
                Array.Copy(x, src * NX, xs, k * NX, NX);
                Array.Copy(u, src * NU, us, k * NU, NU);
            }
            double[] newX0 = new double[NX];
            Array.Copy(xs, 0, newX0, 0, NX);
            for (int i = 0; i < 3; i++)
            {
                newX0[i] += (rng.NextDouble() - 0.5) * 2.0;        // ~1 m position error
                newX0[3 + i] += (rng.NextDouble() - 0.5) * 0.6;    // ~0.3 m/s velocity error
            }
            Array.Copy(newX0, 0, xs, 0, NX);
            sig = Math.Max(sig - dt, cfg.SigmaMin + 1e-3);

            s2.Reseed(newX0, xs, us, sig, trustRegion: 0.05);
            var sw = System.Diagnostics.Stopwatch.StartNew();
            ScvxStatus rs = s2.Solve(budget);
            itersUsed.Add(s2.IterationCount);
            times.Add(sw.Elapsed.TotalMilliseconds);
            iters.Add(s2.IterationCount);
            if (rs == ScvxStatus.Converged) converged++;
            x = (double[])s2.ReferenceX.Clone();
            u = (double[])s2.ReferenceU.Clone();
            sig = s2.Sigma;
        }

        times.Sort();
        double med = times[times.Count / 2], worst = times[^1], mean = times.Average();
        Console.WriteLine($"  budget {budget} SCvx iter(s)/cycle: " +
                          $"mean {mean,6:F0} ms   median {med,6:F0} ms   WORST {worst,6:F0} ms   " +
                          $"({converged}/{cycles} hit the convergence test)  " +
                          $"SCvx iters actually used: [{string.Join(",", itersUsed)}]");
    }

    Console.WriteLine();
    Console.WriteLine("Realtime reading: the WORST case is what matters for a control loop,");
    Console.WriteLine("not the mean - a guidance cycle that occasionally takes 5x its budget");
    Console.WriteLine("is a dropped update, and ADMM iteration counts here vary ~9x.");
    return 0;
}

// --change-price: does pricing a re-solve's move off its seed (Scvx6DofConfig.ChangeWeight) and a larger control smoothing (WDu) stop plans
// wandering between re-solves? The --rh walk (one node per cycle, ~1 m and 0.3 m/s of tracking noise, one SCvx iteration per cycle as flight
// mostly gets), for each setting from the same cold plan and the same noise. It reports, between consecutive plans at the same moment of time,
// the largest axial-thrust difference as a share of Tmax and the largest position difference, and the fuel the walk's plans end with: the
// change price should cut the first two without costing the last.
// BELLYFLOP FOLLOWS TOUCHDOWN (HandoverAimRules): a toy loop of the two planners. Bellyflop's path passes its aim point plus a bias it does not model (the
// flip's throw, the coast's glide: what touchdown sees and bellyflop does not); touchdown wants to light at a fixed place, plus noise from one plan to the next.
// The aim must close the gap, never step faster than the rate cap, stay inside the offset cap, and hold still in the freeze before ignition.
// Launch clamps (Core/LaunchClamps.cs): the [[launchClamp]] reader keeps the parts and skips other tables, and the release waits for the engines to carry the rocket.
// --glide-bank: GlideBankRules - the booster glide's wing banked square to the plane of its angle of attack, so the air meets the fins in their plane of symmetry.
static int GlideBankCheck()
{
    bool ok = true;
    void Check(string what, bool pass, string detail)
    {
        Console.WriteLine($"  {(pass ? "ok  " : "FAIL")} {what}: {detail}");
        ok &= pass;
    }
    (double X, double Y, double Z) V(double x, double y, double z) => (x, y, z);
    double Deg(double r) => r * Math.PI / 180.0;
    // Site-like frame: z up, the booster flying west (-x) engine first, so its commanded axis points east and a little up or sideways; the level wing is up x track = north (+y).
    var level = V(0, 1, 0);
    var air = V(-1, 0, 0); // the craft's velocity through the air, west; the airflow it meets is the reverse - the rule takes either
    (double X, double Y, double Z) Axis(double alphaDeg, double sideShareDeg)
    {
        // Engine first: the axis is the reverse of the velocity (east), tilted by alpha, with the tilt sideShareDeg round from straight up towards south.
        double a = Deg(alphaDeg), phi = Deg(sideShareDeg);
        return V(Math.Cos(a), -Math.Sin(a) * Math.Sin(phi), Math.Sin(a) * Math.Cos(phi));
    }

    // 1. Lift straight up: the level wing.
    var w1 = GlideBankRules.Wing(Axis(7, 0), air, level);
    Check("lift straight up keeps the level wing", Math.Abs(w1.Y - 1.0) < 1e-9, $"wing ({w1.X:F3}, {w1.Y:F3}, {w1.Z:F3})");

    // 2. The 16:31 flight: 7 deg of angle of attack, about 50 deg of it round to the side. The level wing leaves ~5 deg across the fins; the banked one none.
    var ax = Axis(7, 50);
    double crossLevel = GlideBankRules.CrossFinDeg(ax, air, level);
    var w2 = GlideBankRules.Wing(ax, air, level);
    double crossBanked = GlideBankRules.CrossFinDeg(ax, air, w2);
    double squareToAxis = Math.Abs(w2.X * ax.X + w2.Y * ax.Y + w2.Z * ax.Z);
    Check("sideways lift: the banked wing takes the cross-fin flow away", Math.Abs(crossLevel) > 4.5 && Math.Abs(crossBanked) < 1e-6 && squareToAxis < 1e-9,
        $"across the fins {crossLevel:F2} deg level, {crossBanked:F4} deg banked");
    Check("sideways lift: the bank stays on the level wing's side", w2.X * level.X + w2.Y * level.Y + w2.Z * level.Z > 0.0,
        $"bank {Math.Acos(Math.Clamp(w2.Y, -1, 1)) * 180 / Math.PI:F1} deg");

    // 3. Lift down (the glide steepening): the plane is vertical again and the wing stays level, not rolled over.
    var w3 = GlideBankRules.Wing(Axis(-5, 0), air, level);
    Check("lift down keeps the level wing", w3.Y > 0.999, $"wing ({w3.X:F3}, {w3.Y:F3}, {w3.Z:F3})");

    // 4. Under StartDeg there is no plane: level. Between StartDeg and FullDeg a blend.
    var w4 = GlideBankRules.Wing(Axis(0.3, 80), air, level);
    var w5 = GlideBankRules.Wing(Axis(1.25, 80), air, level);
    var w6 = GlideBankRules.Wing(Axis(3.0, 80), air, level);
    double b5 = Math.Acos(Math.Clamp(w5.Y, -1, 1)) * 180 / Math.PI, b6 = Math.Acos(Math.Clamp(w6.Y, -1, 1)) * 180 / Math.PI;
    Check("tiny angle of attack keeps the level wing; the bank blends in", w4.Y > 0.9999 && b5 > 1.0 && b5 < b6 - 1.0,
        $"bank {Math.Acos(Math.Clamp(w4.Y, -1, 1)) * 180 / Math.PI:F2} / {b5:F1} / {b6:F1} deg at 0.3 / 1.25 / 3 deg");

    // 5. The slew: at most the step, and it arrives.
    var lp = GlideBankRules.Slew(ax, level, level, 0.0);
    var s1 = GlideBankRules.Slew(ax, level, w2, Deg(10));
    double moved = Math.Acos(Math.Clamp(s1.X * lp.X + s1.Y * lp.Y + s1.Z * lp.Z, -1, 1)) * 180 / Math.PI;
    var s2 = GlideBankRules.Slew(ax, level, w2, Deg(180));
    double left = Math.Acos(Math.Clamp(s2.X * w2.X + s2.Y * w2.Y + s2.Z * w2.Z, -1, 1)) * 180 / Math.PI;
    Check("slew limited to its step, and reaches the wing", Math.Abs(moved - 10.0) < 1e-6 && left < 1e-6, $"moved {moved:F2} deg of a 10 deg step, {left:E1} deg left");

    // 6. The roll's weight: bellyflop's 4 while the roll holds, roll first (25) once it is 15 deg off, a ramp between, either sign.
    double p0 = GlideBankRules.RollPriority(2.0), p1 = GlideBankRules.RollPriority(-10.0), p2 = GlideBankRules.RollPriority(40.0), pn = GlideBankRules.RollPriority(double.NaN);
    Check("roll weight: 4 holding, ramp, 25 going", p0 == 4.0 && Math.Abs(p1 - 14.5) < 1e-9 && p2 == 25.0 && pn == 4.0, $"{p0} / {p1} / {p2} / {pn} at 2 / -10 / 40 deg / unknown");

    Console.WriteLine(ok ? "GLIDE BANK: PASS" : "GLIDE BANK: FAIL");
    return ok ? 0 : 1;
}

static int LaunchClampsCheck()
{
    bool ok = true;
    void Expect(bool cond, string what) { Console.WriteLine($"  {(cond ? "ok  " : "FAIL")} {what}"); ok &= cond; }

    var found = new HashSet<string>(StringComparer.Ordinal);
    var notes = new List<string>();
    AdvancedFlightComputer.Features.LandingSites.LaunchClampRules.Parse(new[]
    {
        "# comment", "format = 1", "",
        "[[launchClamp]]", "part = \"KSAStarbase_Prefab_MountA\"  # the mount",
        "[[catch]]", "part = \"NotAClamp\"",
        "[[launchClamp]]", "part = \"KSAStarbase_Prefab_TowerA\"", "colour = \"red\"",
        "[[launchClamp]]",
    }, "test", found, notes);
    Expect(found.SetEquals(new[] { "KSAStarbase_Prefab_MountA", "KSAStarbase_Prefab_TowerA" }), $"reader keeps the two clamps, skips the other table ({string.Join(", ", found)})");
    Expect(notes.Count == 2, $"two notes: the unknown key and the clamp without a part ({string.Join(" | ", notes)})");

    // The KSAStarship file as shipped, when it is beside this repo.
    // Up from the run folder: KSAStarship sits beside the AFC repo (C:/Users/.../Code/KSAStarship).
    string shipped = "";
    for (string? dir = AppContext.BaseDirectory; dir != null && shipped.Length == 0; dir = Path.GetDirectoryName(dir))
    {
        string candidate = Path.Combine(dir, "KSAStarship", "mod", AdvancedFlightComputer.Features.LandingSites.LaunchClampRules.FileName);
        if (File.Exists(candidate))
            shipped = candidate;
    }
    if (shipped.Length > 0 && File.Exists(shipped))
    {
        var fromFile = new HashSet<string>(StringComparer.Ordinal);
        var fileNotes = new List<string>();
        AdvancedFlightComputer.Features.LandingSites.LaunchClampRules.Parse(File.ReadAllLines(shipped), shipped, fromFile, fileNotes);
        Expect(fromFile.Contains("KSAStarbase_Prefab_MountA") && fromFile.Contains("KSAStarbase_Prefab_TowerA") && fileNotes.Count == 0,
            $"KSAStarship's file declares the mount and the tower, no notes ({shipped})");
    }
    else
        Console.WriteLine("  (KSAStarship's file not found beside the repo: skipped)");

    double w = 50e6;   // a 5,100 t rocket's weight, N
    Expect(!AdvancedFlightComputer.Features.LandingSites.LaunchClampRules.ReleaseReady(0.0, w, double.NaN, 0.0), "held with the engines off");
    Expect(!AdvancedFlightComputer.Features.LandingSites.LaunchClampRules.ReleaseReady(0.6 * w, w, 0.3 * w, 0.6), "held while spooling below the weight");
    Expect(!AdvancedFlightComputer.Features.LandingSites.LaunchClampRules.ReleaseReady(1.05 * w, w, 0.95 * w, 0.6), "held above the weight while still rising");
    Expect(AdvancedFlightComputer.Features.LandingSites.LaunchClampRules.ReleaseReady(1.05 * w, w, 1.049 * w, 0.6), "released above the weight once settled");
    Expect(!AdvancedFlightComputer.Features.LandingSites.LaunchClampRules.ReleaseReady(1.05 * w, w, 1.049 * w, 0.2), "settling needs half a second of samples");
    Expect(AdvancedFlightComputer.Features.LandingSites.LaunchClampRules.ReleaseReady(1.2 * w, w, 0.5 * w, 0.1), "released at once past 1.1 x the weight");
    Expect(!AdvancedFlightComputer.Features.LandingSites.LaunchClampRules.ReleaseReady(0.999 * w, w, 0.999 * w, 1.0), "never below the weight, settled or not");
    Expect(!AdvancedFlightComputer.Features.LandingSites.LaunchClampRules.ReleaseReady(1e9, double.NaN, 0.0, 1.0), "held when the weight is unknown");

    Console.WriteLine(ok ? "LAUNCH CLAMPS: PASS" : "LAUNCH CLAMPS: FAIL");
    return ok ? 0 : 1;
}

static int HandoverAimCheck()
{
    bool ok = true;
    double dt = 0.25;
    (double X, double Y) want = (-60.0, 25.0); // where touchdown lights, site frame
    (double X, double Y) bias = (-20.0, -15.0); // bellyflop's path at that time = aim point + bias
    (double X, double Y) off = (50.0, 0.0);     // the rule's: 50 m short along +x
    double worstStep = 0.0;
    uint seed = 7;
    double Noise() { seed = seed * 1664525u + 1013904223u; return ((seed >> 8) / 16777216.0 - 0.5) * 6.0; }
    (double X, double Y) filt = (double.NaN, double.NaN);
    for (int i = 0; i < 240; i++)
    {
        double ax = -off.X, ay = -off.Y; // the aim point is the site less the offset
        double gx = want.X + Noise() - (ax + bias.X), gy = want.Y + Noise() - (ay + bias.Y);
        filt = AdvancedFlightComputer.Features.LandingSites.HandoverAimRules.FilterGap(filt.X, filt.Y, gx, gy, dt);
        var next = AdvancedFlightComputer.Features.LandingSites.HandoverAimRules.Step(off.X, off.Y, filt.X, filt.Y, dt);
        double step = Math.Sqrt((next.X - off.X) * (next.X - off.X) + (next.Y - off.Y) * (next.Y - off.Y));
        worstStep = Math.Max(worstStep, step / dt);
        off = next;
    }
    double endGap = Math.Sqrt(Math.Pow(want.X - (-off.X + bias.X), 2) + Math.Pow(want.Y - (-off.Y + bias.Y), 2));
    Console.WriteLine(FormattableString.Invariant($"handover-aim: after 60 s the gap is {endGap:F1} m (noise +/-3 m, dead band {AdvancedFlightComputer.Features.LandingSites.HandoverAimRules.DeadbandM}), offset ({off.X:F1}, {off.Y:F1}), fastest {worstStep:F2} m/s (cap {AdvancedFlightComputer.Features.LandingSites.HandoverAimRules.MaxRateMs})."));
    ok &= endGap < AdvancedFlightComputer.Features.LandingSites.HandoverAimRules.DeadbandM + 4.0 && worstStep <= AdvancedFlightComputer.Features.LandingSites.HandoverAimRules.MaxRateMs + 1e-9;

    // A JUMPING TOUCHDOWN (2026-12-12): where the standby lights, as the 12:32 and 12:37 catches logged it every 5 s (the aim then plus the gap, site x; bellyflop's
    // path taken as on its aim), each held 5 s. The aim must not swing: no reversal over 6 m (the 12:32 run's first -102 m want moves it 5 m out before the
    // +62 m wants turn it), and it stays on the tower's side (x <= 0). The rule as it flew swung the 12:37 aim -50, -33, -48, -33, -13, 0.
    foreach (var (name, wants) in new[] { ("12:32", new[] { -102.0, 62.0, 64.0, -72.0 }), ("12:37", new[] { 19.0, -12.0, -59.0, 13.0, 16.0, 17.0 }) })
    {
        off = (50.0, 0.0);
        filt = (double.NaN, double.NaN);
        // The swing: the smaller of the largest fall back from the furthest +x reached and the largest rise from the furthest -x reached; nil for a one-way move.
        double lo = -off.X, hi = -off.X, backFromHi = 0.0, backFromLo = 0.0;
        var marks = new List<string>();
        for (int i = 0; i < wants.Length * 20; i++)
        {
            double gx = wants[i / 20] - (-off.X);
            filt = AdvancedFlightComputer.Features.LandingSites.HandoverAimRules.FilterGap(filt.X, filt.Y, gx, 0.0, dt);
            var next = AdvancedFlightComputer.Features.LandingSites.HandoverAimRules.Step(off.X, off.Y, filt.X, filt.Y, dt);
            off = AdvancedFlightComputer.Features.LandingSites.HandoverAimRules.KeepTowerSide(next.X, next.Y, 1.0, 0.0, AdvancedFlightComputer.Features.LandingSites.HandoverAimRules.CatchTowerSideMinM);
            double x = -off.X;
            (lo, hi) = (Math.Min(lo, x), Math.Max(hi, x));
            (backFromHi, backFromLo) = (Math.Max(backFromHi, hi - x), Math.Max(backFromLo, x - lo));
            if (i % 20 == 19)
                marks.Add(FormattableString.Invariant($"{x:F0}"));
        }
        double worstBack = Math.Min(backFromHi, backFromLo);
        Console.WriteLine(FormattableString.Invariant($"handover-aim: the {name} jumps ({string.Join(", ", wants)}) move the aim through x {string.Join(", ", marks)} every 5 s; swing {worstBack:F1} m."));
        ok &= worstBack <= 6.0 && -off.X <= 1e-9;
    }

    // The cap: touchdown wants 400 m away; the offset stops at MaxOffsetM.
    off = (0.0, 0.0);
    for (int i = 0; i < 2000; i++)
        off = AdvancedFlightComputer.Features.LandingSites.HandoverAimRules.Step(off.X, off.Y, 400.0 - (-off.X), 0.0, dt);
    double r = Math.Sqrt(off.X * off.X + off.Y * off.Y);
    Console.WriteLine(FormattableString.Invariant($"handover-aim: a 400 m want stops at {r:F1} m (cap {AdvancedFlightComputer.Features.LandingSites.HandoverAimRules.MaxOffsetM})."));
    ok &= Math.Abs(r - AdvancedFlightComputer.Features.LandingSites.HandoverAimRules.MaxOffsetM) < 1e-6;

    // A catch: touchdown wants the aim over on the open side (toward +x from the tower side here); the offset's part along toward stops at the floor, the part across follows.
    off = (50.0, 0.0);
    for (int i = 0; i < 400; i++)
    {
        var next = AdvancedFlightComputer.Features.LandingSites.HandoverAimRules.Step(off.X, off.Y, 40.0 - (-off.X), -30.0 - (-off.Y), dt);
        off = AdvancedFlightComputer.Features.LandingSites.HandoverAimRules.KeepTowerSide(next.X, next.Y, 1.0, 0.0, AdvancedFlightComputer.Features.LandingSites.HandoverAimRules.CatchTowerSideMinM);
    }
    Console.WriteLine(FormattableString.Invariant($"handover-aim: a catch whose touchdown wants the open side stops {off.X:F1} m out on the tower's side (floor {AdvancedFlightComputer.Features.LandingSites.HandoverAimRules.CatchTowerSideMinM}), {off.Y:F1} m across (wanted 30)."));
    ok &= Math.Abs(off.X - AdvancedFlightComputer.Features.LandingSites.HandoverAimRules.CatchTowerSideMinM) < 1e-6 && Math.Abs(off.Y - 30.0) < 1.0;

    // Nothing finite, no time: unchanged. The freeze and staleness gate.
    var same = AdvancedFlightComputer.Features.LandingSites.HandoverAimRules.Step(10.0, 5.0, double.NaN, 0.0, dt);
    ok &= same == (10.0, 5.0) && AdvancedFlightComputer.Features.LandingSites.HandoverAimRules.Step(10.0, 5.0, 30.0, 0.0, 0.0) == (10.0, 5.0);
    ok &= AdvancedFlightComputer.Features.LandingSites.HandoverAimRules.PlanMovesAim(1.0, 20.0) && !AdvancedFlightComputer.Features.LandingSites.HandoverAimRules.PlanMovesAim(1.0, 5.0) && !AdvancedFlightComputer.Features.LandingSites.HandoverAimRules.PlanMovesAim(5.0, 20.0);
    Console.WriteLine(ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}

// AFC_X_LOCK_SETTLE and AFC_X_ADOPT_AGE (IgnitionSearchRules.LockSettleHolds, RestartAge, CatchApproachRules.HandoverDue's ignitionRuleHeld) on the 2026-12-11
// night harness timelines: the -8 s collapse race (the ignition-lead rule due 1.74-2.31 s after the move, the next search landing 1.91-2.18 s after it) and mode A
// (a search's plan put in 1.8-2.3 s old, the stale restart 3.0 s from its state). Unset, both are the rules as they were.
static int LockSettleCheck()
{
    bool ok = true;
    const double Lead = 5.0, ImpactLead = 12.0;
    double inf = double.PositiveInfinity;
    // The race: the lock moved -8 s at t = 0, the plan lighting 6.9 s ahead (due at 1.9 s); bellyflop's ground 30 s out.
    double moved = -8.0, movedAt = 0.0, ignition = 6.9, modeEnd = 30.0;
    (double Due, AdvancedFlightComputer.Features.LandingSites.HandoverReason Why) Due(double now, bool held)
        => AdvancedFlightComputer.Features.LandingSites.CatchApproachRules.HandoverDue(now, ignition, Lead, modeEnd, ImpactLead, inf, true, false, ignitionRuleHeld: held);
    bool Holds(double now, bool landed) => AdvancedFlightComputer.Features.LandingSites.IgnitionSearchRules.LockSettleHolds(moved, movedAt, now, ignition, landed);
    // Unset (never held): due at 1.9 s for the ignition, before the next search at 2.1 s.
    var asWas = Due(1.95, false);
    ok &= asWas.Why == AdvancedFlightComputer.Features.LandingSites.HandoverReason.Ignition && 1.95 >= asWas.Due;
    // Set: held at 1.95 s with no search landed; the hold is the ignition rule's alone (the impact rule's due is what is left).
    var held = Due(1.95, Holds(1.95, false));
    ok &= Holds(1.95, false) && held.Due == modeEnd - ImpactLead && held.Why == AdvancedFlightComputer.Features.LandingSites.HandoverReason.None;
    // The next search's answer settles it, whatever it is.
    ok &= !Holds(2.11, true);
    // No search: settles by itself 2.5 s after the move.
    ok &= Holds(2.49, false) && !Holds(2.5, false);
    // Safety: never within 3 s of the ignition.
    ok &= !AdvancedFlightComputer.Features.LandingSites.IgnitionSearchRules.LockSettleHolds(moved, movedAt, 1.0, 3.9, false)
        && AdvancedFlightComputer.Features.LandingSites.IgnitionSearchRules.LockSettleHolds(moved, movedAt, 1.0, 4.1, false);
    // Moves under 2 s earlier, later moves and the first lock (NaN) never hold.
    ok &= !AdvancedFlightComputer.Features.LandingSites.IgnitionSearchRules.LockSettleHolds(-1.99, 0.0, 1.0, 10.0, false)
        && AdvancedFlightComputer.Features.LandingSites.IgnitionSearchRules.LockSettleHolds(-2.0, 0.0, 1.0, 10.0, false)
        && !AdvancedFlightComputer.Features.LandingSites.IgnitionSearchRules.LockSettleHolds(4.0, 0.0, 1.0, 10.0, false)
        && !AdvancedFlightComputer.Features.LandingSites.IgnitionSearchRules.LockSettleHolds(double.NaN, 0.0, 1.0, 10.0, false);
    // Never past the plan's readiness (review S11 F1): a plan put in 2.0 s old at the move, lighting 4.5 s ahead, is ready to hand over until 0.5 s; the hold ends
    // 0.3 s before that (0.2 s), well before the 3 s safety (1.5 s), so the hand-over still gets a plan. A NaN time left never holds.
    double ReadyLeft(double now) => 2.5 - (2.0 + now);
    bool HoldsReady(double now) => AdvancedFlightComputer.Features.LandingSites.IgnitionSearchRules.LockSettleHolds(-2.5, 0.0, now, 4.5, false, ReadyLeft(now));
    ok &= HoldsReady(0.0) && HoldsReady(0.19) && !HoldsReady(0.2) && !HoldsReady(0.21) && !HoldsReady(1.0)
        && !AdvancedFlightComputer.Features.LandingSites.IgnitionSearchRules.LockSettleHolds(-8.0, 0.0, 1.0, 10.0, false, double.NaN)
        && AdvancedFlightComputer.Features.LandingSites.IgnitionSearchRules.LockSettleHolds(-8.0, 0.0, 1.0, 10.0, false, 2.0);
    double readyRelease = double.NaN;
    for (double t = 0.0; t < 2.0 && double.IsNaN(readyRelease); t += 0.01)
        if (!HoldsReady(t)) readyRelease = t;
    Console.WriteLine(FormattableString.Invariant($"lock-settle: a hold on a plan put in 2.0 s old ends at {readyRelease:F2} s, {ReadyLeft(readyRelease):F2} s before it is too old to hand over (3 s safety at 1.50 s)."));
    ok &= Math.Abs(readyRelease - 0.2) < 0.011 && ReadyLeft(readyRelease) > 0.0;
    // The impact rule, the margin and the turn-away are not held.
    var impact = AdvancedFlightComputer.Features.LandingSites.CatchApproachRules.HandoverDue(19.0, 25.0, Lead, 30.0, ImpactLead, inf, true, false, ignitionRuleHeld: true);
    ok &= impact.Reason == AdvancedFlightComputer.Features.LandingSites.HandoverReason.Impact && impact.Due == 18.0;
    var margin = AdvancedFlightComputer.Features.LandingSites.CatchApproachRules.HandoverDue(10.0, 20.0, Lead, 60.0, ImpactLead, inf, true, true, ignitionRuleHeld: true);
    ok &= margin.Reason == AdvancedFlightComputer.Features.LandingSites.HandoverReason.CatchMargin;
    var turn = AdvancedFlightComputer.Features.LandingSites.CatchApproachRules.HandoverDue(4.0, 20.0, Lead, 60.0, ImpactLead, 3.0, true, false, ignitionRuleHeld: true);
    ok &= turn.Reason == AdvancedFlightComputer.Features.LandingSites.HandoverReason.TurnAway;
    // A walk of the race at 0.01 s: unset hands over at 1.90 s, set waits for the search at 2.11 s, which moved the lock +4 s (then due at 5.9 s).
    double handUnset = double.NaN, handSet = double.NaN;
    for (double t = 0.0; t < 8.0 && double.IsNaN(handSet); t += 0.01)
    {
        bool landed = t >= 2.11;
        if (landed) ignition = 10.9;
        if (double.IsNaN(handUnset) && t >= Due(t, false).Due) handUnset = t;
        if (t >= Due(t, Holds(t, landed)).Due) handSet = t;
    }
    Console.WriteLine(FormattableString.Invariant($"lock-settle: the -8 s race hands over at {handUnset:F2} s unset, {handSet:F2} s with AFC_X_LOCK_SETTLE (next search at 2.11 s moved it +4 s)."));
    ok &= Math.Abs(handUnset - 1.9) < 0.011 && Math.Abs(handSet - 5.9) < 0.011;

    // AFC_X_ADOPT_AGE: a plan solved 2.1 s before its adoption at t = 0; the probe never ran. Unset, stale (over 3 s) at 0.9 s; set, at 3.0 s.
    double solve = -2.1, probe = double.NegativeInfinity, adopted = 0.0;
    double ageUnset = AdvancedFlightComputer.Features.LandingSites.IgnitionSearchRules.RestartAge(0.95, solve, probe, adopted, false);
    double ageSet = AdvancedFlightComputer.Features.LandingSites.IgnitionSearchRules.RestartAge(0.95, solve, probe, adopted, true);
    Console.WriteLine(FormattableString.Invariant($"adopt-age: 0.95 s after a 2.1 s-old plan was put in, the restart reads {ageUnset:F2} s unset, {ageSet:F2} s with AFC_X_ADOPT_AGE."));
    ok &= Math.Abs(ageUnset - 3.05) < 1e-9 && Math.Abs(ageSet - 0.95) < 1e-9;
    // A later solve or probe still counts; no adoption (NaN) and no plan are as before.
    ok &= AdvancedFlightComputer.Features.LandingSites.IgnitionSearchRules.RestartAge(2.0, 1.5, probe, adopted, true) == 0.5
        && AdvancedFlightComputer.Features.LandingSites.IgnitionSearchRules.RestartAge(2.0, 0.0, 1.8, adopted, true) == 2.0 - 1.8
        && AdvancedFlightComputer.Features.LandingSites.IgnitionSearchRules.RestartAge(2.0, -1.0, probe, double.NaN, true) == 3.0
        && double.IsPositiveInfinity(AdvancedFlightComputer.Features.LandingSites.IgnitionSearchRules.RestartAge(2.0, double.NaN, probe, adopted, true));
    Console.WriteLine(ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}

// --lit-aggression: LIT AGGRESSION (LitTimePrice): the burn time's price once lit, in seconds of hover. Nothing before ignition or at 0; the setup's own price kept
// under it; 1 adds Alpha * g (a Starship-like 330 s engine on Earth: 1 / 330 of the mass a second); clamped to 1; NaN, negative or unusable inputs add nothing.
static int LitAggressionCheck()
{
    const double isp = 330.0, g0 = 9.81, g = 9.81;
    double alpha = 1.0 / (isp * g0);
    double hover = LitTimePrice.HoverSecond(alpha, g);
    bool ok = true;
    void Expect(string what, double got, double want)
    {
        bool pass = Math.Abs(got - want) <= 1e-12 + 1e-9 * Math.Abs(want);
        ok &= pass;
        Console.WriteLine(FormattableString.Invariant($"lit-aggression: {what}: {got:G6} (want {want:G6}) {(pass ? "ok" : "FAIL")}"));
    }
    Expect("one second of hover, share of the mass", hover, 1.0 / isp);
    Expect("not lit, aggression 1", LitTimePrice.TimeWeight(0.0, false, 1.0, alpha, g), 0.0);
    Expect("lit, aggression 0", LitTimePrice.TimeWeight(0.0, true, 0.0, alpha, g), 0.0);
    Expect("lit, aggression 0.5", LitTimePrice.TimeWeight(0.0, true, 0.5, alpha, g), 0.5 / isp);
    Expect("lit, aggression 1", LitTimePrice.TimeWeight(0.0, true, 1.0, alpha, g), 1.0 / isp);
    Expect("lit, aggression 3 (clamped)", LitTimePrice.TimeWeight(0.0, true, 3.0, alpha, g), 1.0 / isp);
    Expect("lit, aggression NaN", LitTimePrice.TimeWeight(0.0, true, double.NaN, alpha, g), 0.0);
    Expect("lit, aggression -1", LitTimePrice.TimeWeight(0.0, true, -1.0, alpha, g), 0.0);
    Expect("the setup's 0.002 kept, not lit", LitTimePrice.TimeWeight(0.002, false, 1.0, alpha, g), 0.002);
    Expect("the setup's 0.002 kept, lit at 1", LitTimePrice.TimeWeight(0.002, true, 1.0, alpha, g), 0.002 + 1.0 / isp);
    Expect("no gravity adds nothing", LitTimePrice.TimeWeight(0.0, true, 1.0, alpha, 0.0), 0.0);
    Expect("Moon, aggression 1", LitTimePrice.TimeWeight(0.0, true, 1.0, alpha, 1.62), 1.62 / (isp * g0));
    // What it buys: a second at the 0.40 floor of a craft whose floor is 0.93 of its weight burns 0.93 s of hover; at 1 a stretched floor second costs about twice that.
    double floorSecond = 0.93 * hover;
    Console.WriteLine(FormattableString.Invariant($"lit-aggression: a stretched floor second costs {floorSecond:G4} free, {floorSecond + LitTimePrice.TimeWeight(0.0, true, 1.0, alpha, g):G4} at 1 ({(floorSecond + hover) / floorSecond:F2}x)."));
    Console.WriteLine(ok ? "lit-aggression: PASS" : "lit-aggression: FAIL");
    return ok ? 0 : 1;
}

// --end-bound: AFC_X_LIT_END_BOUND (S12, LitEndBound) on a toy lit loop shaped like the 2026-12-11 night catches: re-solves every 0.1 s, each wanting the burn's
// end +0.035 s later than the last (the creep: +0.02 to +0.05 s a solve), from a plan at ignition ending 13.0 s out. Each cycle's burn is the wanted one under the
// burn's upper bound as Ksa6DofGuidance sets it (setup's 60 s, lower bound 0.5 s), released in the last LateSigmaS (2 s). The bound must hold the end at the anchor
// plus the slip (growing at the rate) while it holds, leave a shortening plan alone, and its re-anchors must never pull the allowed end earlier.
static int EndBoundCheck()
{
    const double dt = 0.1, late = 2.0, built = 60.0, sigmaMin = 0.5, anchor = 13.0, creep = 0.035;
    bool ok = true;
    // One flight: the latest end published while the bound held, the final end, and the end allowed when it let go. drift is how far each solve wants its end moved;
    // slip NaN flies without a bound.
    (double HeldMax, double Final, double AllowedAtRelease) Fly(double slip, double rate, double drift)
    {
        double end = anchor, heldMax = double.NegativeInfinity, allowedAtRelease = double.NaN;
        for (double t = 0.0; t < end - 0.05; t += dt)
        {
            double want = Math.Max(end + drift - t, 0.05);
            double allowed = LitEndBound.AllowedEndAt(double.IsNaN(slip) ? double.NaN : anchor, 0.0, slip, rate, t);
            double most = built;
            bool holds = LitEndBound.Holds(allowed, t, 0.0, late);
            if (holds)
                most = LitEndBound.SigmaMax(built, sigmaMin, allowed, t, 0.0);
            else if (double.IsNaN(allowedAtRelease))
                allowedAtRelease = allowed;
            end = t + Math.Min(want, most);
            if (holds)
                heldMax = Math.Max(heldMax, end);
        }
        return (heldMax, end, allowedAtRelease);
    }

    var free = Fly(double.NaN, 0.0, creep);
    var slip05 = Fly(0.5, 0.0, creep);
    var slip0 = Fly(0.0, 0.0, creep);
    var rate = Fly(0.0, 0.1, creep);
    var shorter = Fly(0.5, 0.0, -0.02);
    var shorterFree = Fly(double.NaN, 0.0, -0.02);
    Console.WriteLine(FormattableString.Invariant($"end-bound: creeping +{creep:F3} s a solve from {anchor:F1} s: free ends {free.Final:F2} s; slip 0.5 holds {slip05.HeldMax:F2} (<= {anchor + 0.5:F2}) and ends {slip05.Final:F2}; slip 0 holds {slip0.HeldMax:F2} and ends {slip0.Final:F2}; slip 0 at 0.1 s/s holds {rate.HeldMax:F2}, released at an allowed {rate.AllowedAtRelease:F2} and ends {rate.Final:F2}."));
    // The free flight (slip NaN here: no anchor) never holds.
    ok &= free.Final > anchor + 1.0 && double.IsNegativeInfinity(free.HeldMax);
    ok &= slip05.HeldMax <= anchor + 0.5 + 1e-9 && slip0.HeldMax <= anchor + 1e-9;
    // Released in the last LateSigmaS, free there: the end recedes creep / dt s a second, so it takes late / (1 - creep / dt) s to reach, creeping all the way.
    ok &= slip05.Final <= anchor + 0.5 + creep * late / (dt - creep) + creep + 1e-9 && slip05.Final < free.Final;
    // At 0.1 s/s the slip grows as the clock runs: released where allowed - t = late, i.e. 13 + 0.1 t = t + 2, t = 12.22 s, allowed 14.22 s.
    ok &= Math.Abs(rate.AllowedAtRelease - (anchor + 0.1 * (anchor - late) / 0.9)) < 0.11 && rate.HeldMax <= rate.AllowedAtRelease + 1e-9 && rate.HeldMax > anchor + 0.5;
    Console.WriteLine(FormattableString.Invariant($"end-bound: a plan shortening -0.020 s a solve ends {shorter.Final:F2} s under the bound, {shorterFree.Final:F2} s free (shortening is never held)."));
    ok &= Math.Abs(shorter.Final - shorterFree.Final) < 1e-9;

    // The upper bound never under the lower bound plus MinSpanS, never over the setup's, and the setup's as it is without an anchor.
    ok &= LitEndBound.SigmaMax(built, 5.0, 3.0, 0.0, 0.0) == 5.0 + LitEndBound.MinSpanS
        && LitEndBound.SigmaMax(10.0, 0.5, 100.0, 0.0, 0.0) == 10.0
        && LitEndBound.SigmaMax(built, 0.5, double.NaN, 0.0, 0.0) == built
        && Math.Abs(LitEndBound.SigmaMax(built, 0.5, 13.0, 4.0, 1.0) - 8.0) < 1e-12;
    // Holds counts the coast off, and not at LateSigmaS exactly.
    ok &= LitEndBound.Holds(13.0, 10.0, 0.0, late) && !LitEndBound.Holds(12.0, 10.0, 0.0, late) && !LitEndBound.Holds(13.0, 10.0, 1.5, late) && !LitEndBound.Holds(double.NaN, 0.0, 0.0, late);
    // The slip grows only after the anchoring; negative slips and rates count as none.
    ok &= LitEndBound.AllowedEndAt(13.0, 2.0, 0.5, 0.1, 1.0) == 13.5 && Math.Abs(LitEndBound.AllowedEndAt(13.0, 2.0, 0.5, 0.1, 7.0) - 14.0) < 1e-12
        && LitEndBound.AllowedEndAt(13.0, 0.0, -1.0, -1.0, 5.0) == 13.0;

    // Refusal re-anchors: on a binding plan each buys one slip; on a plan well inside the bound, nothing is taken away; with no slip, nothing at all.
    double allowedNow = 14.0;
    double a1 = LitEndBound.RefusalAnchor(14.0, allowedNow, 0.5), a2 = LitEndBound.RefusalAnchor(11.0, allowedNow, 0.5), a3 = LitEndBound.RefusalAnchor(13.9, allowedNow, 0.0);
    Console.WriteLine(FormattableString.Invariant($"end-bound: refusal re-anchors from an allowed 14.00 s: on a plan ending 14.00 (slip 0.5) allows {a1 + 0.5:F2}; on one ending 11.00 allows {a2 + 0.5:F2}; slip 0 on one ending 13.90 allows {a3:F2}."));
    ok &= Math.Abs(a1 + 0.5 - 14.5) < 1e-12 && Math.Abs(a2 + 0.5 - allowedNow) < 1e-12 && Math.Abs(a3 - allowedNow) < 1e-12;

    // A target move: over TargetMoveM re-anchors, a cradle's centimetres do not, nothing without a target.
    ok &= LitEndBound.TargetMoved(0.0, 0.0, 0.8, 0.8) && !LitEndBound.TargetMoved(0.0, 0.0, 0.6, 0.6) && !LitEndBound.TargetMoved(double.NaN, 0.0, 50.0, 0.0);
    // A retarget moves the SITE, not the end in its frame (every touchdown end is (0, 0) there; 2026-12-12 S12 review, A): a divert 300 m off with the end still at
    // (0, 0) is a new target; a catch point's few centimetres are not; the larger of the two moves counts, and a site move not known counts as none.
    bool divert = LitEndBound.TargetMoved(300.0, 0.0, 0.0, 0.0, 0.0), creepCm = LitEndBound.TargetMoved(0.05, 0.0, 0.0, 0.0, 0.0);
    double both = LitEndBound.TargetMovedM(0.4, 0.0, 0.0, 0.0, 1.2), unknown = LitEndBound.TargetMovedM(double.NaN, 0.0, 0.0, 0.3, 0.4);
    Console.WriteLine(FormattableString.Invariant($"end-bound: target moves: a divert 300 m off with the end at (0, 0) moves it {divert}; a 5 cm catch point follow {creepCm}; site 0.4 m with the end 1.2 m across counts {both:F2} m; a site not known with the end 0.5 m across {unknown:F2} m."));
    ok &= divert && !creepCm && Math.Abs(both - 1.2) < 1e-12 && Math.Abs(unknown - 0.5) < 1e-12 && !LitEndBound.TargetMoved(double.NaN, double.NaN, 0.0, 50.0, 0.0);
    Console.WriteLine(ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}

static int ChangePriceCheck()
{
    string path = FindFile("loop_ref.csv") ?? "loop_ref.csv";
    string[] lines = File.ReadAllLines(path).Where(l => l.Length > 0 && l[0] != '#').ToArray();
    double[] Row(int i) => lines[i].Split(',').Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray();
    double[] x0 = Row(0), xf = Row(1), xRef = Row(2);
    int n = xRef.Length / NX;
    double m0 = x0[Dynamics6Dof.IM];
    double[] xSeed = new double[n * NX], uSeed = new double[n * NU];
    for (int k = 0; k < n; k++)
    {
        double t = (double)k / (n - 1);
        for (int i = 0; i < 3; i++)
        {
            xSeed[k * NX + i] = x0[i] + t * (xf[i] - x0[i]);
            xSeed[k * NX + 3 + i] = x0[3 + i] + t * (xf[3 + i] - x0[3 + i]);
        }
        xSeed[k * NX + Dynamics6Dof.IQ] = 1.0;
        xSeed[k * NX + Dynamics6Dof.IM] = m0 + t * (0.92 * m0 - m0);
        uSeed[k * NU + Dynamics6Dof.IT] = 1.05 * m0 * 9.81;
    }

    int fails = 0;
    var results = new List<(double wdu, double change, double dT, double dR, double mEnd, int conv, double dS)>();
    // The fifth: both on with the burn's length left free (ChangeSigmaS 0), as built before the 21:35/21:54 flights.
    foreach ((double wdu, double change, double sigmaS) in new[] { (0.05, 0.0, 3.0), (0.2, 0.0, 3.0), (0.05, 0.05, 3.0), (0.2, 0.05, 3.0), (0.2, 0.05, 0.0) })
    {
        var cfg = new Scvx6DofConfig { Nodes = n, WDu = wdu, ChangeWeight = change, ChangeSigmaS = sigmaS };
        var s = new Scvx6DofSolver(cfg);
        s.Initialize(x0, xf, xSeed, uSeed, sigmaSeed: 12.0);
        if (s.Solve(150) != ScvxStatus.Converged) { Console.WriteLine($"  WDu {wdu} change {change}: cold solve failed"); fails++; continue; }
        double[] x = (double[])s.ReferenceX.Clone(), u = (double[])s.ReferenceU.Clone();
        double sig = s.Sigma, tStart = 0.0;
        var rng = new Random(12345);
        double worstT = 0.0, worstR = 0.0, worstS = 0.0;
        int conv = 0, cycles = Math.Min(n - 6, 12);
        for (int c = 0; c < cycles; c++)
        {
            double dt = sig / (n - 1);
            double[] xs = new double[n * NX], us = new double[n * NU];
            for (int k = 0; k < n; k++)
            {
                int src = Math.Min(k + 1, n - 1);
                Array.Copy(x, src * NX, xs, k * NX, NX);
                Array.Copy(u, src * NU, us, k * NU, NU);
            }
            double[] newX0 = new double[NX];
            Array.Copy(xs, 0, newX0, 0, NX);
            for (int i = 0; i < 3; i++)
            {
                newX0[i] += (rng.NextDouble() - 0.5) * 2.0;
                newX0[3 + i] += (rng.NextDouble() - 0.5) * 0.6;
            }
            Array.Copy(newX0, 0, xs, 0, NX);
            double sigNew = Math.Max(sig - dt, cfg.SigmaMin + 1e-3);
            s.Reseed(newX0, xs, us, sigNew, trustRegion: 0.05);
            if (s.Solve(1) == ScvxStatus.Converged) conv++;
            double[] x2 = s.ReferenceX, u2 = s.ReferenceU;
            double sig2 = s.Sigma, tStart2 = tStart + dt;
            worstS = Math.Max(worstS, Math.Abs(sig2 - sigNew));
            // The two plans over the time they share, sampled finely: node k of a plan sits at its start + k * sigma / (n - 1).
            double tEnd = Math.Min(tStart + sig, tStart2 + sig2);
            for (int q = 0; q <= 200; q++)
            {
                double t = tStart2 + (tEnd - tStart2) * q / 200.0;
                double Lerp(double[] arr, int stride, int idx, double ts, double sg)
                {
                    double f = Math.Clamp((t - ts) / sg * (n - 1), 0.0, n - 1);
                    int k = Math.Min((int)f, n - 2);
                    double w = f - k;
                    return arr[k * stride + idx] * (1 - w) + arr[(k + 1) * stride + idx] * w;
                }
                worstT = Math.Max(worstT, Math.Abs(Lerp(u2, NU, Dynamics6Dof.IT, tStart2, sig2) - Lerp(u, NU, Dynamics6Dof.IT, tStart, sig)) / cfg.Tmax);
                double d2 = 0.0;
                for (int i = 0; i < 3; i++)
                {
                    double d = Lerp(x2, NX, i, tStart2, sig2) - Lerp(x, NX, i, tStart, sig);
                    d2 += d * d;
                }
                worstR = Math.Max(worstR, Math.Sqrt(d2));
            }
            x = (double[])x2.Clone(); u = (double[])u2.Clone(); sig = sig2; tStart = tStart2;
        }
        double mEnd = x[(n - 1) * NX + Dynamics6Dof.IM];
        results.Add((wdu, change, worstT, worstR, mEnd, conv, worstS));
        Console.WriteLine($"  WDu {wdu,4:F2}  change {change,4:F2}  sigma {(change > 0 ? sigmaS : 0.0),3:F1} s:  end moves {worstS,5:F2} s   worst thrust step {worstT * 100,6:F2} % of Tmax   worst path step {worstR,6:F2} m   " +
                          $"end mass {mEnd,9:F1} kg   {conv}/{cycles} re-solves converged");
    }
    if (results.Count == 5)
    {
        var off = results[0]; var both = results[3];
        bool steadier = both.dT <= off.dT + 1e-9;
        bool fuelOk = both.mEnd >= off.mEnd - 0.002 * m0;
        Console.WriteLine($"  both on vs both off: thrust step {both.dT / Math.Max(off.dT, 1e-12):F2}x, path step {both.dR / Math.Max(off.dR, 1e-12):F2}x, " +
                          $"end mass {both.mEnd - off.mEnd:+0.0;-0.0} kg  -> {(steadier && fuelOk ? "PASS" : "FAIL")}");
        if (!(steadier && fuelOk)) fails++;
    }
    return fails == 0 ? 0 : 1;
}

// Check a converged trajectory against the TRUE nonlinear constraint set - the
// one the problem actually has, not the linearisation any single subproblem was
// solved with. A solution can satisfy every linearised constraint and still
// violate the real one (the tilt cone especially, since its linearisation is
// only exact at the reference), so this is the check that means something.
static string AuditTrajectory(double[] x, double[] u, double sigma,
                              double[] x0, double[] xf, Scvx6DofConfig cfg,
                              double solverEps, out bool feasible)
{
    int n = cfg.Nodes;
    var sb = new System.Text.StringBuilder();
    bool allOk = true;   // local, because a lambda cannot capture an out parameter

    // Constraint tolerances SCALE WITH THE SOLVER TOLERANCE, because auditing more
    // tightly than you solved is just measuring the solver's own residual and
    // calling it a violation. A fixed 1e-6 gate against a 1e-5 solve reported
    // terminal-state and throttle-floor "violations" of 2e-6 and 8e-6 -- i.e. below
    // what was asked for -- while the physical answer was identical to five
    // significant figures.
    //
    // The 10x multiple is because these are DERIVED quantities: the solver's eps
    // bounds its own residual on the convex subproblem, and the audit measures the
    // result of the whole SCvx loop through the true nonlinear constraints. The 1e-6
    // floor keeps the historical gate for tight solves, so nothing gets looser than
    // it was.
    double conTol = Math.Max(10.0 * solverEps, 1e-6);

    void Check(string name, double worst, double tol, string units = "")
    {
        bool ok = worst <= tol;
        if (!ok) allOk = false;
        sb.AppendLine($"  {name,-28} worst {worst:E2}{units}  tol {tol:E1}  {(ok ? "ok" : "VIOLATED")}");
    }

    double bc0 = 0;
    for (int i = 0; i < NX; i++) bc0 = Math.Max(bc0, Math.Abs(x[i] - x0[i]) / Math.Max(Math.Abs(x0[i]), 1));
    double bcf = 0;
    for (int i = 0; i < NX - 1; i++)
        bcf = Math.Max(bcf, Math.Abs(x[(n - 1) * NX + i] - xf[i]) / Math.Max(Math.Abs(xf[i]), 1));
    Check("initial state (rel)", bc0, conTol);
    Check("terminal state (rel)", bcf, conTol);

    double quatErr = 0, thrustLo = 0, thrustHi = 0, gimbal = 0, roll = 0, tilt = 0, ground = 0;
    for (int k = 0; k < n; k++)
    {
        int q = k * NX + Dynamics6Dof.IQ;
        double norm = Math.Sqrt(x[q] * x[q] + x[q + 1] * x[q + 1] + x[q + 2] * x[q + 2] + x[q + 3] * x[q + 3]);
        quatErr = Math.Max(quatErr, Math.Abs(norm - 1.0));

        double tdx = u[k * NU + 0], tdy = u[k * NU + 1], T = u[k * NU + 2], tau = u[k * NU + 3];
        thrustLo = Math.Max(thrustLo, (cfg.Tmin - T) / cfg.Tmax);
        thrustHi = Math.Max(thrustHi, (T - cfg.Tmax) / cfg.Tmax);
        gimbal = Math.Max(gimbal, (Math.Sqrt(tdx * tdx + tdy * tdy) - cfg.TanGimbal * T) / cfg.Tmax);
        roll = Math.Max(roll, (Math.Abs(tau) - cfg.TauRollMax) / cfg.TauRollMax);

        // TRUE tilt: R22 = 1 - 2(qx^2+qy^2) >= cos(tilt_max), no linearisation.
        double qx = x[q + 1], qy = x[q + 2];
        double r22 = 1.0 - 2.0 * (qx * qx + qy * qy);
        tilt = Math.Max(tilt, cfg.CosTilt - r22);

        ground = Math.Max(ground, cfg.GroundFloor - x[k * NX + 2]);
    }

    // |q|=1 does NOT scale: the solver reprojects the quaternion on every accepted
    // step, so this is exact regardless of tolerance and a loose gate would hide a
    // real bug. "above ground" does not scale either - it is a physical margin in
    // metres, not a solver residual.
    Check("|q| = 1", quatErr, 1e-9);
    Check("thrust >= Tmin (rel Tmax)", thrustLo, conTol);
    Check("thrust <= Tmax (rel Tmax)", thrustHi, conTol);
    Check("gimbal cone (rel Tmax)", gimbal, conTol);
    Check("|roll torque| (rel max)", roll, conTol);
    Check("tilt cone (cos margin)", tilt, conTol);
    Check("above ground (m)", ground, 1e-3, " m");

    double peakTiltDeg = 0;
    for (int k = 0; k < n; k++)
    {
        int q = k * NX + Dynamics6Dof.IQ;
        double r22 = 1.0 - 2.0 * (x[q + 1] * x[q + 1] + x[q + 2] * x[q + 2]);
        peakTiltDeg = Math.Max(peakTiltDeg, Math.Acos(Math.Clamp(r22, -1, 1)) * 180 / Math.PI);
    }
    double minT = double.MaxValue, maxT = 0;
    for (int k = 0; k < n; k++) { double T = u[k * NU + 2]; minT = Math.Min(minT, T); maxT = Math.Max(maxT, T); }
    sb.AppendLine($"  (peak tilt {peakTiltDeg:F1} deg of {cfg.TiltMaxDeg:F0} limit; " +
                  $"throttle {minT / cfg.Tmax * 100:F0}-{maxT / cfg.Tmax * 100:F0}% of {cfg.ThrottleFloor * 100:F0}% floor; " +
                  $"burn {sigma:F1} s)");
    feasible = allOk;
    return sb.ToString();
}

// df/dx by central differences. Step per variable is cbrt(eps) scaled by the
// variable's own magnitude - central differences trade O(h^2) truncation against
// O(eps/h) round-off, so cbrt(eps) is the optimum, giving ~eps^(2/3) accuracy.
// (Forward differences would want sqrt(eps) and deliver only ~sqrt(eps).)
static double[] FdStateJacobian(double[] x, double[] u, Dynamics6Dof.Params p)
{
    const int NXl = Dynamics6Dof.NX;
    double cbrtEps = Math.Cbrt(2.220446049250313e-16);
    double[] A = new double[NXl * NXl];
    double[] fp = new double[NXl], fm = new double[NXl];
    double[] xp = (double[])x.Clone();

    for (int c = 0; c < NXl; c++)
    {
        double h = cbrtEps * Math.Max(Math.Abs(x[c]), 1.0);
        xp[c] = x[c] + h;
        Dynamics6Dof.Eval(xp, u, p, fp);
        xp[c] = x[c] - h;
        Dynamics6Dof.Eval(xp, u, p, fm);
        xp[c] = x[c];
        double inv = 1.0 / (2.0 * h);
        for (int r = 0; r < NXl; r++)
            A[r * NXl + c] = (fp[r] - fm[r]) * inv;
    }
    return A;
}

// Largest |a-b| normalised by the scale of the array, so entries that are
// legitimately zero don't produce a divide-by-zero and large entries don't
// swamp small ones.
// A reference's controls, RefNU per node, in the solver's layout: the RCS controls at zero.
static double[] WidenU(double[] u4)
{
    int n = u4.Length / RefNU;
    var u = new double[n * NU];
    for (int k = 0; k < n; k++)
        for (int j = 0; j < RefNU; j++)
            u[k * NU + j] = u4[k * RefNU + j];
    return u;
}

// The solver's controls cut back to a reference's RefNU per node.
static double[] NarrowU(double[] u)
{
    int n = u.Length / NU;
    var u4 = new double[n * RefNU];
    for (int k = 0; k < n; k++)
        for (int j = 0; j < RefNU; j++)
            u4[k * RefNU + j] = u[k * NU + j];
    return u4;
}

// One node's B (NX x NU, row-major) cut back to a reference's RefNU columns.
static double[] NarrowB(double[] b)
{
    var b4 = new double[NX * RefNU];
    for (int r = 0; r < NX; r++)
        for (int j = 0; j < RefNU; j++)
            b4[r * RefNU + j] = b[r * NU + j];
    return b4;
}

static double MaxRelDiff(double[] got, double[] want, out int worstIdx)
{
    double scale = 0;
    for (int i = 0; i < want.Length; i++)
        scale = Math.Max(scale, Math.Abs(want[i]));
    if (scale == 0) scale = 1;

    double worst = 0;
    worstIdx = 0;
    for (int i = 0; i < got.Length; i++)
    {
        double e = Math.Abs(got[i] - want[i]) / scale;
        if (e > worst) { worst = e; worstIdx = i; }
    }
    return worst;
}

// Walk up from the executable to find the repo's python_ref output.
static string? FindRef() => FindFile("dyn_ref.csv");

static string? FindFile(string name)
{
    var dir = new DirectoryInfo(AppContext.BaseDirectory);
    while (dir != null)
    {
        string candidate = Path.Combine(dir.FullName, "python_ref", name);
        if (File.Exists(candidate)) return candidate;
        dir = dir.Parent;
    }
    return null;
}


// Guard against the C# and Python constant sets drifting apart.
//
// The SCENARIO (x0/xf) travels through loop_ref.csv rows, so the two sides cannot
// disagree about WHICH problem they solve. Everything else -- gravity, Isp, inertia,
// thrust and gimbal limits, SCvx weights -- is hand-mirrored between
// Dynamics6Dof.Params / Scvx6DofConfig and 6dof.py. Editing one side alone used to
// leave this comparison reporting PASS while the two sides solved DIFFERENT
// problems: a green tick on the wrong question. loop_ref.py now emits its values on
// a "# consts" line and this asserts against them.
//
// Tolerance is RELATIVE, not exact: values that round-trip through radians come back
// as e.g. 29.999999999999996 deg, which is agreement, not drift.
static int CheckConstants(string path, Scvx6DofConfig cfg, Dynamics6Dof.Params dyn)
{
    const double RelTolerance = 1e-9;

    string? line = File.ReadLines(path).FirstOrDefault(l => l.StartsWith("# consts "));
    if (line == null)
    {
        Console.Error.WriteLine("reference has no '# consts' line - regenerate it:");
        Console.Error.WriteLine("  python scvx/python_ref/loop_ref.py");
        return 1;
    }

    var reference = new Dictionary<string, double>();
    foreach (string token in line["# consts ".Length..].Split(' ', StringSplitOptions.RemoveEmptyEntries))
    {
        string[] kv = token.Split('=');
        if (kv.Length == 2 && double.TryParse(kv[1], NumberStyles.Float, CultureInfo.InvariantCulture, out double v))
            reference[kv[0]] = v;
    }

    (string Name, double Ours)[] ours =
    [
        ("gz", dyn.Gz), ("g0", dyn.G0), ("isp", dyn.Isp), ("l_arm", dyn.LArm),
        ("ixx", dyn.Ixx), ("iyy", dyn.Iyy), ("izz", dyn.Izz),
        ("tmax", cfg.Tmax), ("throttle_floor", cfg.ThrottleFloor),
        ("gimbal_max_deg", cfg.GimbalMaxDeg), ("tau_roll_max", cfg.TauRollMax),
        ("tilt_max_deg", cfg.TiltMaxDeg),
        ("rho_vc", cfg.RhoVc), ("w_du", cfg.WDu), ("w_w", cfg.WW),
        ("sig_min", cfg.SigmaMin), ("sig_max", cfg.SigmaMax), ("sig_scale", cfg.SigmaScale),
    ];

    int bad = 0;
    foreach ((string name, double mine) in ours)
    {
        if (!reference.TryGetValue(name, out double theirs))
        {
            Console.Error.WriteLine($"  constant '{name}' missing from the reference");
            bad++;
            continue;
        }
        double scale = Math.Max(Math.Abs(theirs), 1.0);
        if (Math.Abs(mine - theirs) > RelTolerance * scale)
        {
            Console.Error.WriteLine($"  CONSTANT DRIFT '{name}': C# {mine:G17} vs 6dof.py {theirs:G17}");
            bad++;
        }
    }

    if (bad > 0)
    {
        Console.Error.WriteLine(
            $"{bad} constant(s) differ - the C# and Python sides are solving different " +
            "problems, so any comparison below would be meaningless. Reconcile " +
            "Dynamics6Dof.Params / Scvx6DofConfig against 6dof.py.");
    }
    return bad;
}

// How does the re-solve cadence affect COST? Intuition says fewer solves is cheaper.
// It is the other way round: the warm start is only good while the vehicle is still
// near its previous plan, so a LONGER interval makes each individual solve harder as
// well as the plan staler. This sweeps the advance per cycle, in fractions of a plan
// node, and reports both cost per cycle and cost per second of flight.
static int CadenceSweep()
{
    string path = FindFile("loop_ref.csv") ?? "loop_ref.csv";
    string[] lines = File.ReadAllLines(path).Where(l => l.Length > 0 && l[0] != '#').ToArray();
    double[] Row(int i) => lines[i].Split(',')
        .Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray();
    double[] x0 = Row(0), xf = Row(1), xRef = Row(2);

    int n = xRef.Length / NX;
    var cfg = new Scvx6DofConfig { Nodes = n };
    double m0 = x0[Dynamics6Dof.IM];

    double[] xSeed = new double[n * NX], uSeed = new double[n * NU];
    for (int k = 0; k < n; k++)
    {
        double t = (double)k / (n - 1);
        for (int i = 0; i < 3; i++)
        {
            xSeed[k * NX + i] = x0[i] + t * (xf[i] - x0[i]);
            xSeed[k * NX + 3 + i] = x0[3 + i] + t * (xf[3 + i] - x0[3 + i]);
        }
        xSeed[k * NX + Dynamics6Dof.IQ] = 1.0;
        xSeed[k * NX + Dynamics6Dof.IM] = m0 + t * (0.92 * m0 - m0);
        uSeed[k * NU + Dynamics6Dof.IT] = 1.05 * m0 * 9.81;
    }

    Console.WriteLine("re-solve cadence sweep (eps 1e-5, budget 5, 12 cycles each)");
    Console.WriteLine("advance is in PLAN NODES; 1.0 node is what --rh measures");
    Console.WriteLine();
    Console.WriteLine("  advance   cadence     mean     median     worst    ms per second of flight");

    foreach (double step in new[] { 0.25, 0.5, 1.0, 1.5, 2.0, 3.0 })
    {
        var s2 = new Scvx6DofSolver(cfg) { SubproblemEps = Scvx6DofSolver.RealTimeEps };
        s2.Initialize(x0, xf, xSeed, uSeed, 12.0);
        s2.Solve(150);

        double[] x = (double[])s2.ReferenceX.Clone();
        double[] u = (double[])s2.ReferenceU.Clone();
        double sig = s2.Sigma;
        var rng = new Random(12345);
        var times = new List<double>();

        for (int c = 0; c < 12; c++)
        {
            double dt = sig / (n - 1);
            double[] xs = new double[n * NX], us = new double[n * NU];
            for (int k = 0; k < n; k++)
            {
                double src = Math.Min(k + step, n - 1);
                int a = (int)src, b = Math.Min(a + 1, n - 1);
                double f = src - a;
                for (int i = 0; i < NX; i++)
                    xs[k * NX + i] = x[a * NX + i] * (1 - f) + x[b * NX + i] * f;
                for (int i = 0; i < NU; i++)
                    us[k * NU + i] = u[a * NU + i] * (1 - f) + u[b * NU + i] * f;
            }
            double qn = 0;
            for (int k = 0; k < n; k++)
            {
                qn = 0;
                for (int i = 0; i < 4; i++) qn += xs[k * NX + 6 + i] * xs[k * NX + 6 + i];
                qn = Math.Sqrt(qn);
                if (qn > 1e-12) for (int i = 0; i < 4; i++) xs[k * NX + 6 + i] /= qn;
            }

            double[] newX0 = new double[NX];
            Array.Copy(xs, 0, newX0, 0, NX);
            // Tracking error accumulates with the interval, so scale it with the step
            // rather than injecting a fixed amount regardless of how far we advanced.
            for (int i = 0; i < 3; i++)
            {
                newX0[i] += (rng.NextDouble() - 0.5) * 2.0 * step;
                newX0[3 + i] += (rng.NextDouble() - 0.5) * 0.6 * step;
            }
            Array.Copy(newX0, 0, xs, 0, NX);
            sig = Math.Max(sig - dt * step, cfg.SigmaMin + 1e-3);

            s2.Reseed(newX0, xs, us, sig, trustRegion: 0.05);
            var sw = System.Diagnostics.Stopwatch.StartNew();
            s2.Solve(5);
            times.Add(sw.Elapsed.TotalMilliseconds);
            x = (double[])s2.ReferenceX.Clone();
            u = (double[])s2.ReferenceU.Clone();
            sig = s2.Sigma;
        }

        double nodeDt = s2.Sigma / (n - 1);
        double cadence = step * nodeDt;
        times.Sort();
        double mean = times.Average(), med = times[times.Count / 2], worst = times[^1];
        Console.WriteLine($"  {step,5:F2} nd  {cadence,7:F2} s  {mean,7:F0} ms {med,8:F0} ms {worst,8:F0} ms   {mean / cadence,8:F0} ms/s");
    }

    Console.WriteLine();
    Console.WriteLine("A SHORTER cadence is cheaper PER SOLVE (better warm start) and the");
    Console.WriteLine("last column shows whether it is also cheaper in total CPU.");
    return 0;
}

// Does the problem still solve when it is BIGGER than the reference case?
//
// The solver works on x~ = x/scale and the trust region is in those units, so a
// scale hard-coded to one test case means the physical step size stays fixed while
// the problem grows - and the iteration budget eventually cannot traverse it. This
// scales the reference descent up and compares a FIXED reference XScale against one
// sized from the problem itself.
static int ScaleCheck()
{
    string path = FindFile("loop_ref.csv") ?? "loop_ref.csv";
    string[] lines = File.ReadAllLines(path).Where(l => l.Length > 0 && l[0] != '#').ToArray();
    double[] Row(int i) => lines[i].Split(',')
        .Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray();
    double[] baseX0 = Row(0), baseXf = Row(1), xRef = Row(2);
    int n = xRef.Length / NX;

    Console.WriteLine("descent scaled up; 1x is the reference case (300 m, 50 m/s)");
    Console.WriteLine();
    Console.WriteLine("  size        FIXED XScale [100,100,300,50,50,50]      ADAPTIVE XScale");

    foreach (double mult in new[] { 1.0, 2.0, 5.0, 10.0, 20.0 })
    {
        var x0 = (double[])baseX0.Clone();
        var xf = (double[])baseXf.Clone();
        for (int i = 0; i < 3; i++) { x0[i] *= mult; xf[i] *= mult; }
        for (int i = 3; i < 6; i++) x0[i] *= Math.Sqrt(mult);   // free-fall-ish entry speed
        double sigma = 12.0 * Math.Sqrt(mult);

        string Run(bool adaptive)
        {
            double L = Math.Sqrt((x0[0]-xf[0])*(x0[0]-xf[0]) + (x0[1]-xf[1])*(x0[1]-xf[1]) + (x0[2]-xf[2])*(x0[2]-xf[2]));
            double sp = Math.Sqrt(x0[3]*x0[3] + x0[4]*x0[4] + x0[5]*x0[5]);
            double V = Math.Max(Math.Max(sp, Math.Sqrt(L * 9.81)), 1.0);
            double[] xs = adaptive
                ? [L, L, L, V, V, V, 1, 1, 1, 1, 1, 1, 1, 250000.0]
                : [100, 100, 300, 50, 50, 50, 1, 1, 1, 1, 1, 1, 1, 250000.0];

            var cfg = new Scvx6DofConfig
            {
                Nodes = n, XScale = xs, SigmaScale = sigma,
                SigmaMin = sigma * 0.25, SigmaMax = sigma * 2.5,
            };
            var xSeed = new double[n * NX];
            var uSeed = new double[n * NU];
            double m0 = x0[Dynamics6Dof.IM];
            for (int k = 0; k < n; k++)
            {
                double t = (double)k / (n - 1);
                for (int i = 0; i < 3; i++)
                {
                    xSeed[k * NX + i] = x0[i] + t * (xf[i] - x0[i]);
                    xSeed[k * NX + 3 + i] = x0[3 + i] + t * (xf[3 + i] - x0[3 + i]);
                }
                xSeed[k * NX + Dynamics6Dof.IQ] = 1.0;
                xSeed[k * NX + Dynamics6Dof.IM] = m0 * (1.0 - 0.08 * t);
                uSeed[k * NU + Dynamics6Dof.IT] = 1.05 * m0 * 9.81;
            }

            var s = new Scvx6DofSolver(cfg) { SubproblemEps = Scvx6DofSolver.RealTimeEps };
            s.Initialize(x0, xf, xSeed, uSeed, sigma);
            var sw = System.Diagnostics.Stopwatch.StartNew();
            ScvxStatus st = s.Solve(25);
            return $"{st,-22} {s.IterationCount,2} it {sw.Elapsed.TotalMilliseconds,6:F0} ms";
        }

        Console.WriteLine($"  {mult,4:F0}x   {Run(false)}   {Run(true)}");
    }
    return 0;
}

// Where is the SOLVE TIME going? ADMM iteration count is the currency, not wall
// clock: a subproblem that needs 50x the ADMM iterations costs 50x, and that is a
// CONDITIONING property of the matrices we hand it. This isolates the two things
// the mod changed relative to the validated reference - the state scaling and the
// objective weights - and reports ADMM iterations for each.
static int CondCheck()
{
    string path = FindFile("loop_ref.csv") ?? "loop_ref.csv";
    string[] lines = File.ReadAllLines(path).Where(l => l.Length > 0 && l[0] != '#').ToArray();
    double[] Row(int i) => lines[i].Split(',')
        .Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray();
    double[] x0 = Row(0), xf = Row(1), xRef = Row(2);
    int n = xRef.Length / NX;
    double m0 = x0[Dynamics6Dof.IM];

    double[] refScale = [100, 100, 300, 50, 50, 50, 1, 1, 1, 1, 1, 1, 1, 250000.0];
    double L = 0, sp = 0;
    for (int i = 0; i < 3; i++) { L += (x0[i] - xf[i]) * (x0[i] - xf[i]); sp += x0[3 + i] * x0[3 + i]; }
    L = Math.Sqrt(L); sp = Math.Sqrt(sp);
    double V = Math.Max(Math.Max(sp, Math.Sqrt(L * 9.81)), 1.0);
    double[] adaptScale = [L, L, L, V, V, V, 1, 1, 1, 1, 1, 1, 1, 250000.0];

    Console.WriteLine($"reference XScale  pos {refScale[2],8:F1}  vel {refScale[3],8:F1}");
    Console.WriteLine($"adaptive  XScale  pos {L,8:F1}  vel {V,8:F1}");
    Console.WriteLine();
    Console.WriteLine("  case                          SCvx it   ADMM it    ms   burn time   merit");

    void Run(string name, double[] xs, double wDu, double wW, double prox = 0.0)
    {
        var cfg = new Scvx6DofConfig { Nodes = n, XScale = xs, WDu = wDu, WW = wW, ProximalWeight = prox };
        var xSeed = new double[n * NX];
        var uSeed = new double[n * NU];
        for (int k = 0; k < n; k++)
        {
            double t = (double)k / (n - 1);
            for (int i = 0; i < 3; i++)
            {
                xSeed[k * NX + i] = x0[i] + t * (xf[i] - x0[i]);
                xSeed[k * NX + 3 + i] = x0[3 + i] + t * (xf[3 + i] - x0[3 + i]);
            }
            xSeed[k * NX + Dynamics6Dof.IQ] = 1.0;
            xSeed[k * NX + Dynamics6Dof.IM] = m0 * (1.0 - 0.08 * t);
            uSeed[k * NU + Dynamics6Dof.IT] = 1.05 * m0 * 9.81;
        }
        var s = new Scvx6DofSolver(cfg) { SubproblemEps = Scvx6DofSolver.RealTimeEps };
        s.Initialize(x0, xf, xSeed, uSeed, 12.0);
        var sw = System.Diagnostics.Stopwatch.StartNew();
        ScvxStatus st = s.Solve(25);
        double ms = sw.Elapsed.TotalMilliseconds;
        int admm = s.Trace.Sum(t => t.SolverIterations);
        Console.WriteLine($"  {name,-28} {s.IterationCount,5}  {admm,8}  {ms,6:F0}   sigma {s.Sigma,6:F2}  merit {s.Cost:E4}   {st}");
    }

    // Reference weights are 0.2 / 1.0. The mod now runs far smaller ones.
    Run("reference scale + weights", refScale, 0.2, 1.0);
    Run("adaptive scale, ref weights", adaptScale, 0.2, 1.0);
    Run("reference scale, low weights", refScale, 0.01, 0.05);
    Run("adaptive scale, low weights", adaptScale, 0.01, 0.05);
    Run("adaptive scale, tiny weights", adaptScale, 0.001, 0.005);
    Console.WriteLine();
    Console.WriteLine("  + proximal conditioning (same low weights, no bias):");
    foreach (double prox in new[] { 0.001, 0.01, 0.05, 0.2 })
        Run($"  prox {prox:F3}", adaptScale, 0.01, 0.05, prox);

    Console.WriteLine();
    Console.WriteLine("ADMM iterations is the cost driver. If the low-weight rows blow up,");
    Console.WriteLine("the objective weights are conditioning P, not just shaping the answer.");
    return 0;
}

// Is the solver body-agnostic? Gravity enters the dynamics, the velocity scale, the
// seed thrust and the over-powered test; a hard-coded 9.81 anywhere would show up as
// the Moon case failing or planning something unflyable. Vehicle thrust is scaled
// with gravity so the TWR is comparable and only the body changes.
static int BodyCheck()
{
    string path = FindFile("loop_ref.csv") ?? "loop_ref.csv";
    string[] lines = File.ReadAllLines(path).Where(l => l.Length > 0 && l[0] != '#').ToArray();
    double[] Row(int i) => lines[i].Split(',')
        .Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray();
    double[] x0 = Row(0), xf = Row(1), xRef = Row(2);
    int n = xRef.Length / NX;
    double m0 = x0[Dynamics6Dof.IM];

    Console.WriteLine("  body        g     v0       Tmax      sigma   defect     merit   ADMM    ms   status");

    foreach ((string name, double g) in new[]
             { ("Earth", 9.81), ("Moon", 1.62), ("Mars", 3.72), ("Ceres", 0.27) })
    {
        // Same TWR on every body, so only gravity differs.
        double tmax = 6.0e6 * (g / 9.81);

        // AND a physically equivalent entry speed. Holding v0 at the Earth value is
        // not a body-agnosticism test - at the same TWR the stopping distance scales
        // as v0^2/g, so 50 m/s needs 532 m on the Moon and 3193 m on Ceres against
        // 316 m of altitude. Those cases are simply impossible, and the solver
        // correctly refuses them. Scaling v0 as sqrt(L*g) makes the descent equally
        // hard everywhere (109 m of stopping distance on every body).
        double L = 0;
        for (int i = 0; i < 3; i++) L += (x0[i] - xf[i]) * (x0[i] - xf[i]);
        L = Math.Sqrt(L);

        var bx0 = (double[])x0.Clone();
        double vEntry = Math.Sqrt(L * g);
        bx0[3] = 0.0; bx0[4] = 0.0; bx0[5] = -vEntry;
        double V = Math.Max(vEntry, 1.0);

        // Free-fall-ish time over the descent, the same rule the mod's seed uses.
        double sigma = Math.Sqrt(2.0 * L / g);
        var cfg = new Scvx6DofConfig
        {
            Nodes = n, Tmax = tmax, WDu = 0.01, WW = 0.05, ProximalWeight = 0.05,
            SigmaMin = sigma * 0.15, SigmaMax = sigma * 4.0, SigmaScale = sigma,
            XScale = [L, L, L, V, V, V, 1, 1, 1, 1, 1, 1, 1, m0],
        };
        var dyn = new Dynamics6Dof.Params { Gz = -g };

        var xSeed = new double[n * NX];
        var uSeed = new double[n * NU];
        for (int k = 0; k < n; k++)
        {
            double t = (double)k / (n - 1);
            for (int i = 0; i < 3; i++)
            {
                xSeed[k * NX + i] = bx0[i] + t * (xf[i] - bx0[i]);
                xSeed[k * NX + 3 + i] = bx0[3 + i] + t * (xf[3 + i] - bx0[3 + i]);
            }
            xSeed[k * NX + Dynamics6Dof.IQ] = 1.0;
            xSeed[k * NX + Dynamics6Dof.IM] = m0 * (1.0 - 0.08 * t);
            uSeed[k * NU + Dynamics6Dof.IT] = 1.05 * m0 * g;
        }

        var s = new Scvx6DofSolver(cfg, dyn) { SubproblemEps = Scvx6DofSolver.RealTimeEps };
        s.Initialize(bx0, xf, xSeed, uSeed, sigma);
        var sw = System.Diagnostics.Stopwatch.StartNew();
        ScvxStatus st = s.Solve(25);
        double ms = sw.Elapsed.TotalMilliseconds;
        int admm = s.Trace.Sum(t => t.SolverIterations);
        double defect = double.PositiveInfinity;
        for (int i = s.Trace.Count - 1; i >= 0; i--)
            if (s.Trace[i].Accepted) { defect = s.Trace[i].DefectNorm; break; }

        Console.WriteLine($"  {name,-8} {g,5:F2} {vEntry,5:F1}  {tmax,9:E2}  {s.Sigma,6:F2}  {defect,9:E2}  " +
                          $"{s.Cost,8:E2}  {admm,6}  {ms,5:F0}  {st}");
    }
    Console.WriteLine();
    Console.WriteLine("All bodies must converge with a defect under 1e-3. A hard-coded 9.81");
    Console.WriteLine("would show as the low-gravity cases failing or drifting.");
    return 0;
}

// A descent starting DIRECTLY ABOVE the pad, with no horizontal position or velocity
// and pointing straight up. Nothing in the geometry favours going sideways, so any
// horizontal excursion is the solver telling us something. Sweeps the throttle floor,
// because a floor above hover forces the vehicle to tilt to shed thrust and an arc is
// then the CORRECT min-fuel answer, not a bug.
static int ArcCheck()
{
    const int n = 30;
    double g = 9.81, m0 = 250000.0, tmax = 6.0e6;
    double h = 300.0, vDown = 40.0, alt = 20.0;

    var x0 = new double[NX];
    x0[2] = h; x0[5] = -vDown; x0[Dynamics6Dof.IQ] = 1.0; x0[Dynamics6Dof.IM] = m0;
    var xf = new double[NX];
    xf[2] = alt; xf[Dynamics6Dof.IQ] = 1.0;

    Console.WriteLine($"straight-down descent: {h:F0} m -> {alt:F0} m, {vDown:F0} m/s, starting vertical");
    Console.WriteLine($"weight {m0 * g / 1e6:F2} MN, Tmax {tmax / 1e6:F2} MN (max TWR {tmax / (m0 * g):F2})");
    Console.WriteLine();
    Console.WriteLine("  floor  TWRmin   sigma   max |horizontal|   peak tilt   defect     status");

    foreach (double floor in new[] { 0.05, 0.10, 0.20, 0.30, 0.40, 0.50 })
    {
        double L = h - alt;
        double V = Math.Max(Math.Max(vDown, Math.Sqrt(L * g)), 1.0);
        double sigma = Math.Sqrt(2.0 * L / g) * 2.0;
        var cfg = new Scvx6DofConfig
        {
            Nodes = n, Tmax = tmax, ThrottleFloor = floor,
            WDu = 0.0, WW = 0.0, ProximalWeight = 0.05,     // penalties OFF, as reported
            SigmaMin = sigma * 0.15, SigmaMax = sigma * 4.0, SigmaScale = sigma,
            XScale = [L, L, L, V, V, V, 1, 1, 1, 1, 1, 1, 1, m0],
        };
        var dyn = new Dynamics6Dof.Params { Gz = -g };

        var xSeed = new double[n * NX];
        var uSeed = new double[n * NU];
        for (int k = 0; k < n; k++)
        {
            double t = (double)k / (n - 1);
            for (int i = 0; i < 3; i++)
            {
                xSeed[k * NX + i] = x0[i] + t * (xf[i] - x0[i]);
                xSeed[k * NX + 3 + i] = x0[3 + i] + t * (xf[3 + i] - x0[3 + i]);
            }
            xSeed[k * NX + Dynamics6Dof.IQ] = 1.0;
            xSeed[k * NX + Dynamics6Dof.IM] = m0 * (1.0 - 0.08 * t);
            uSeed[k * NU + Dynamics6Dof.IT] = Math.Max(1.05 * m0 * g, floor * tmax);
        }

        var s = new Scvx6DofSolver(cfg, dyn) { SubproblemEps = Scvx6DofSolver.RealTimeEps };
        s.Initialize(x0, xf, xSeed, uSeed, sigma);
        ScvxStatus st = s.Solve(30);

        double[] X = s.ReferenceX;
        double horiz = 0, tilt = 0;
        for (int k = 0; k < n; k++)
        {
            horiz = Math.Max(horiz, Math.Sqrt(X[k * NX] * X[k * NX] + X[k * NX + 1] * X[k * NX + 1]));
            double qx = X[k * NX + 7], qy = X[k * NX + 8];
            double r22 = 1.0 - 2.0 * (qx * qx + qy * qy);
            tilt = Math.Max(tilt, Math.Acos(Math.Clamp(r22, -1, 1)) * 180.0 / Math.PI);
        }
        double defect = double.PositiveInfinity;
        for (int i = s.Trace.Count - 1; i >= 0; i--)
            if (s.Trace[i].Accepted) { defect = s.Trace[i].DefectNorm; break; }

        Console.WriteLine($"  {floor,5:F2}  {floor * tmax / (m0 * g),6:F2}  {s.Sigma,6:F2}   {horiz,12:F1} m   {tilt,8:F1} deg  {defect,9:E2}  {st}");
    }
    // Now perturb the START, one variable at a time, to see what actually bends it.
    Console.WriteLine();
    Console.WriteLine("  perturbation of the START (floor 0.10 throughout):");
    Console.WriteLine("  case                       sigma   max |horizontal|   peak tilt   status");

    void Perturb(string label, double vx, double tiltDeg, double xOffset)
    {
        var px0 = new double[NX];
        px0[0] = xOffset; px0[2] = h; px0[3] = vx; px0[5] = -vDown; px0[Dynamics6Dof.IM] = m0;
        double a = tiltDeg * Math.PI / 180.0 / 2.0;
        px0[Dynamics6Dof.IQ] = Math.Cos(a); px0[Dynamics6Dof.IQ + 2] = Math.Sin(a);

        double L = Math.Sqrt(xOffset * xOffset + (h - alt) * (h - alt));
        double sp = Math.Sqrt(vx * vx + vDown * vDown);
        double V = Math.Max(Math.Max(sp, Math.Sqrt(L * g)), 1.0);
        double sg = Math.Sqrt(2.0 * L / g) * 2.0;
        var cfg = new Scvx6DofConfig
        {
            Nodes = n, Tmax = tmax, ThrottleFloor = 0.10,
            WDu = 0.0, WW = 0.0, ProximalWeight = 0.05,
            SigmaMin = sg * 0.15, SigmaMax = sg * 4.0, SigmaScale = sg,
            XScale = [L, L, L, V, V, V, 1, 1, 1, 1, 1, 1, 1, m0],
        };
        var dyn = new Dynamics6Dof.Params { Gz = -g };
        var xs = new double[n * NX];
        var us = new double[n * NU];
        for (int k = 0; k < n; k++)
        {
            double t = (double)k / (n - 1);
            for (int i = 0; i < 3; i++)
            {
                xs[k * NX + i] = px0[i] + t * (xf[i] - px0[i]);
                xs[k * NX + 3 + i] = px0[3 + i] + t * (xf[3 + i] - px0[3 + i]);
            }
            for (int i = 0; i < 4; i++)
                xs[k * NX + Dynamics6Dof.IQ + i] = px0[Dynamics6Dof.IQ + i] * (1 - t) + xf[Dynamics6Dof.IQ + i] * t;
            double qn = 0;
            for (int i = 0; i < 4; i++) qn += xs[k * NX + 6 + i] * xs[k * NX + 6 + i];
            qn = Math.Sqrt(qn);
            for (int i = 0; i < 4; i++) xs[k * NX + 6 + i] /= qn;
            xs[k * NX + Dynamics6Dof.IM] = m0 * (1.0 - 0.08 * t);
            us[k * NU + Dynamics6Dof.IT] = 1.05 * m0 * g;
        }
        Array.Copy(px0, 0, xs, 0, NX);

        var sv = new Scvx6DofSolver(cfg, dyn) { SubproblemEps = Scvx6DofSolver.RealTimeEps };
        sv.Initialize(px0, xf, xs, us, sg);
        ScvxStatus st = sv.Solve(30);
        double[] X = sv.ReferenceX;
        double hz = 0, tl = 0;
        for (int k = 0; k < n; k++)
        {
            hz = Math.Max(hz, Math.Sqrt(X[k * NX] * X[k * NX] + X[k * NX + 1] * X[k * NX + 1]));
            double qx = X[k * NX + 7], qy = X[k * NX + 8];
            tl = Math.Max(tl, Math.Acos(Math.Clamp(1.0 - 2.0 * (qx * qx + qy * qy), -1, 1)) * 180.0 / Math.PI);
        }
        Console.WriteLine($"  {label,-24} {sv.Sigma,6:F2}   {hz,12:F1} m   {tl,8:F1} deg  {st}");
    }

    Perturb("baseline (nothing)",        0.0,  0.0,  0.0);
    Perturb("horiz velocity 10 m/s",    10.0,  0.0,  0.0);
    Perturb("horiz velocity 30 m/s",    30.0,  0.0,  0.0);
    Perturb("initial tilt 10 deg",       0.0, 10.0,  0.0);
    Perturb("initial tilt 25 deg",       0.0, 25.0,  0.0);
    Perturb("downrange offset 100 m",    0.0,  0.0, 100.0);

    Console.WriteLine();
    Console.WriteLine("TWRmin > 1 CANNOT hold altitude pointing up: it must tilt to shed thrust,");
    Console.WriteLine("so a large horizontal excursion there is correct physics, not a solver bug.");
    return 0;
}

// Motion starts in the x-z plane (horizontal velocity along +x only) and the target
// is on the axis, so the optimal trajectory is PLANAR. Any y excursion is the solver
// exploiting a degeneracy, not physics.
//
// The degeneracy: the translational dynamics only see R(q)*(tdx,tdy,T) - three
// numbers - but the control has FOUR components. Roll is a free parameter; infinitely
// many (roll, tdx, tdy) triples give the same inertial thrust. W_W (the angular-rate
// penalty) is the only thing that picks among them. Drive it to zero and roll becomes
// arbitrary, which shows up as out-of-plane kinks.
static int RollCheck()
{
    const int n = 30;
    double g = 9.81, m0 = 250000.0, tmax = 6.0e6;
    double h = 300.0, alt = 20.0, vx = 20.0, vDown = 40.0;

    var x0 = new double[NX];
    x0[2] = h; x0[3] = vx; x0[5] = -vDown; x0[Dynamics6Dof.IQ] = 1.0; x0[Dynamics6Dof.IM] = m0;
    var xf = new double[NX];
    xf[2] = alt; xf[Dynamics6Dof.IQ] = 1.0;

    Console.WriteLine("planar problem: velocity along +x only, target on the axis.");
    Console.WriteLine("any OUT-OF-PLANE (y) motion is degeneracy, not physics.");
    Console.WriteLine();
    Console.WriteLine("   W_W     in-plane |x|   OUT-OF-PLANE |y|   peak roll rate   peak |tau_roll|   merit");

    foreach (double ww in new[] { 0.0, 1e-4, 1e-3, 1e-2, 5e-2 })
    {
        double L = h - alt;
        double V = Math.Max(Math.Sqrt(vx * vx + vDown * vDown), 1.0);
        double sg = Math.Sqrt(2.0 * L / g) * 2.0;
        var cfg = new Scvx6DofConfig
        {
            Nodes = n, Tmax = tmax, ThrottleFloor = 0.10,
            WDu = 0.0, WW = ww, ProximalWeight = 0.05,
            SigmaMin = sg * 0.15, SigmaMax = sg * 4.0, SigmaScale = sg,
            XScale = [L, L, L, V, V, V, 1, 1, 1, 1, 1, 1, 1, m0],
        };
        var dyn = new Dynamics6Dof.Params { Gz = -g };
        var xs = new double[n * NX];
        var us = new double[n * NU];
        for (int k = 0; k < n; k++)
        {
            double t = (double)k / (n - 1);
            for (int i = 0; i < 3; i++)
            {
                xs[k * NX + i] = x0[i] + t * (xf[i] - x0[i]);
                xs[k * NX + 3 + i] = x0[3 + i] + t * (xf[3 + i] - x0[3 + i]);
            }
            xs[k * NX + Dynamics6Dof.IQ] = 1.0;
            xs[k * NX + Dynamics6Dof.IM] = m0 * (1.0 - 0.08 * t);
            us[k * NU + Dynamics6Dof.IT] = 1.05 * m0 * g;
        }
        Array.Copy(x0, 0, xs, 0, NX);

        var sv = new Scvx6DofSolver(cfg, dyn) { SubproblemEps = Scvx6DofSolver.RealTimeEps };
        sv.Initialize(x0, xf, xs, us, sg);
        sv.Solve(30);
        double[] X = sv.ReferenceX, U = sv.ReferenceU;
        double inPlane = 0, outPlane = 0, rollRate = 0, tauRoll = 0;
        for (int k = 0; k < n; k++)
        {
            inPlane = Math.Max(inPlane, Math.Abs(X[k * NX]));
            outPlane = Math.Max(outPlane, Math.Abs(X[k * NX + 1]));
            rollRate = Math.Max(rollRate, Math.Abs(X[k * NX + 12]));
            tauRoll = Math.Max(tauRoll, Math.Abs(U[k * NU + 3]));
        }
        Console.WriteLine($"  {ww,6:F4}  {inPlane,12:F1} m  {outPlane,15:F2} m  {rollRate,14:F4}  {tauRoll,16:E2}  {sv.Cost:E3}");
    }
    // The clean start above stays perfectly planar. Now the two things a REAL engage
    // has that it did not: an arbitrary initial attitude (including ROLL about the
    // thrust axis, which rotates how tdx/tdy map to inertial directions) and non-zero
    // body rates. Plus a sweep of W_DU, since with no control-rate penalty the
    // min-fuel optimum is bang-bang and the thrust vector may jump between nodes.
    Console.WriteLine();
    Console.WriteLine("  realistic start (tilt 15 deg + roll 40 deg, rates 0.05 rad/s):");
    Console.WriteLine("   W_DU   path kink        speed at kink        slowest point        burn time");

    foreach (double wdu in new[] { 0.0, 1e-3, 1e-2, 5e-2 })
    {
        var px0 = new double[NX];
        px0[2] = h; px0[3] = vx; px0[5] = -vDown; px0[Dynamics6Dof.IM] = m0;
        // tilt 15 deg about body Y, then roll 40 deg about body Z
        double ha = 15.0 * Math.PI / 180.0 / 2.0, hr = 40.0 * Math.PI / 180.0 / 2.0;
        double tw = Math.Cos(ha), ty = Math.Sin(ha);
        double rw = Math.Cos(hr), rz = Math.Sin(hr);
        px0[Dynamics6Dof.IQ + 0] = tw * rw;
        px0[Dynamics6Dof.IQ + 1] = -ty * rz;
        px0[Dynamics6Dof.IQ + 2] = ty * rw;
        px0[Dynamics6Dof.IQ + 3] = tw * rz;
        px0[10] = 0.05; px0[11] = -0.05; px0[12] = 0.05;

        double L = h - alt;
        double V = Math.Max(Math.Sqrt(vx * vx + vDown * vDown), 1.0);
        double sg = Math.Sqrt(2.0 * L / g) * 2.0;
        var cfg = new Scvx6DofConfig
        {
            Nodes = n, Tmax = tmax, ThrottleFloor = 0.10,
            WDu = wdu, WW = 1e-3, ProximalWeight = 0.05,
            SigmaMin = sg * 0.15, SigmaMax = sg * 4.0, SigmaScale = sg,
            XScale = [L, L, L, V, V, V, 1, 1, 1, 1, 1, 1, 1, m0],
        };
        var dyn = new Dynamics6Dof.Params { Gz = -g };
        var xs = new double[n * NX];
        var us = new double[n * NU];
        for (int k = 0; k < n; k++)
        {
            double t = (double)k / (n - 1);
            for (int i = 0; i < 3; i++)
            {
                xs[k * NX + i] = px0[i] + t * (xf[i] - px0[i]);
                xs[k * NX + 3 + i] = px0[3 + i] + t * (xf[3 + i] - px0[3 + i]);
            }
            for (int i = 0; i < 4; i++)
                xs[k * NX + 6 + i] = px0[6 + i] * (1 - t) + xf[6 + i] * t;
            double qn = 0;
            for (int i = 0; i < 4; i++) qn += xs[k * NX + 6 + i] * xs[k * NX + 6 + i];
            qn = Math.Sqrt(qn);
            for (int i = 0; i < 4; i++) xs[k * NX + 6 + i] /= qn;
            for (int i = 0; i < 3; i++) xs[k * NX + 10 + i] = px0[10 + i] * (1 - t);
            xs[k * NX + Dynamics6Dof.IM] = m0 * (1.0 - 0.08 * t);
            us[k * NU + Dynamics6Dof.IT] = 1.05 * m0 * g;
        }
        Array.Copy(px0, 0, xs, 0, NX);

        var sv = new Scvx6DofSolver(cfg, dyn) { SubproblemEps = Scvx6DofSolver.RealTimeEps };
        sv.Initialize(px0, xf, xs, us, sg);
        sv.Solve(30);
        double[] X = sv.ReferenceX, U = sv.ReferenceU;
        double ip = 0, op = 0, jump = 0, rr = 0;
        double px = 0, py = 0, pz = 0;
        for (int k = 0; k < n; k++)
        {
            ip = Math.Max(ip, Math.Abs(X[k * NX]));
            op = Math.Max(op, Math.Abs(X[k * NX + 1]));
            rr = Math.Max(rr, Math.Abs(X[k * NX + 12]));
            double tn = Math.Sqrt(U[k * NU] * U[k * NU] + U[k * NU + 1] * U[k * NU + 1] + U[k * NU + 2] * U[k * NU + 2]);
            double dx = U[k * NU] / tn, dy = U[k * NU + 1] / tn, dz = U[k * NU + 2] / tn;
            if (k > 0)
            {
                double d = Math.Acos(Math.Clamp(dx * px + dy * py + dz * pz, -1, 1)) * 180.0 / Math.PI;
                jump = Math.Max(jump, d);
            }
            px = dx; py = dy; pz = dz;
        }
        // The thing actually being LOOKED AT: the angle between consecutive position
        // segments. Control smoothness is not the same measurement, and a path kink
        // is what the overlay draws.
        double pathKink = 0; int kinkAt = -1;
        for (int k = 1; k + 1 < n; k++)
        {
            double ax = X[k * NX] - X[(k - 1) * NX], ay = X[k * NX + 1] - X[(k - 1) * NX + 1], az = X[k * NX + 2] - X[(k - 1) * NX + 2];
            double bx = X[(k + 1) * NX] - X[k * NX], by = X[(k + 1) * NX + 1] - X[k * NX + 1], bz = X[(k + 1) * NX + 2] - X[k * NX + 2];
            double na = Math.Sqrt(ax * ax + ay * ay + az * az), nb = Math.Sqrt(bx * bx + by * by + bz * bz);
            if (na < 1e-9 || nb < 1e-9) continue;
            double c = Math.Clamp((ax * bx + ay * by + az * bz) / (na * nb), -1, 1);
            double ang = Math.Acos(c) * 180.0 / Math.PI;
            if (ang > pathKink) { pathKink = ang; kinkAt = k; }
        }
        double defc = double.PositiveInfinity;
        for (int i = sv.Trace.Count - 1; i >= 0; i--)
            if (sv.Trace[i].Accepted) { defc = sv.Trace[i].DefectNorm; break; }
        double vAtKink = kinkAt >= 0
            ? Math.Sqrt(X[kinkAt * NX + 3] * X[kinkAt * NX + 3] + X[kinkAt * NX + 4] * X[kinkAt * NX + 4] + X[kinkAt * NX + 5] * X[kinkAt * NX + 5])
            : 0.0;
        double vMin = double.MaxValue; int vMinAt = -1;
        for (int k = 0; k < n; k++)
        {
            double vv = Math.Sqrt(X[k * NX + 3] * X[k * NX + 3] + X[k * NX + 4] * X[k * NX + 4] + X[k * NX + 5] * X[k * NX + 5]);
            if (vv < vMin) { vMin = vv; vMinAt = k; }
        }
        double thrMin = double.MaxValue, thrMax = 0;
        for (int k = 0; k < n; k++) { thrMin = Math.Min(thrMin, U[k * NU + 2]); thrMax = Math.Max(thrMax, U[k * NU + 2]); }
        Console.WriteLine($"  {wdu,6:F3} kink {pathKink,6:F1} deg @{kinkAt,2}  |v| there {vAtKink,6:F2} m/s   " +
                          $"min |v| {vMin,6:F2} @{vMinAt,2}   sigma {sv.Sigma,6:F2}  " +
                          $"throttle {thrMin / tmax * 100,4:F0}-{thrMax / tmax * 100,3:F0}%");
    }

    // Is the kink a bad LOCAL OPTIMUM (seed / budget) or the true answer? Sweep the
    // iteration budget and the sigma seed at fixed weights.
    Console.WriteLine();
    Console.WriteLine("  is it a local optimum? (W_DU 0.01, W_W 1e-3)");
    Console.WriteLine("   iters  sigma seed   sigma   path kink   |v| at kink   merit      status");

    foreach (int budget in new[] { 30, 100 })
    foreach (double seedMult in new[] { 0.7, 1.0, 1.5 })
    {
        var px0 = new double[NX];
        px0[2] = h; px0[3] = vx; px0[5] = -vDown; px0[Dynamics6Dof.IM] = m0;
        double ha = 15.0 * Math.PI / 180.0 / 2.0, hr = 40.0 * Math.PI / 180.0 / 2.0;
        double tw = Math.Cos(ha), ty = Math.Sin(ha), rw = Math.Cos(hr), rz = Math.Sin(hr);
        px0[6] = tw * rw; px0[7] = -ty * rz; px0[8] = ty * rw; px0[9] = tw * rz;
        px0[10] = 0.05; px0[11] = -0.05; px0[12] = 0.05;

        double L = h - alt;
        double V = Math.Max(Math.Sqrt(vx * vx + vDown * vDown), 1.0);
        double sg = Math.Sqrt(2.0 * L / g) * 2.0 * seedMult;
        var cfg = new Scvx6DofConfig
        {
            Nodes = n, Tmax = tmax, ThrottleFloor = 0.10,
            WDu = 0.01, WW = 1e-3, ProximalWeight = 0.05,
            SigmaMin = sg * 0.15, SigmaMax = sg * 4.0, SigmaScale = sg,
            XScale = [L, L, L, V, V, V, 1, 1, 1, 1, 1, 1, 1, m0],
        };
        var dyn = new Dynamics6Dof.Params { Gz = -g };
        var xs = new double[n * NX];
        var us = new double[n * NU];
        for (int k = 0; k < n; k++)
        {
            double t = (double)k / (n - 1);
            for (int i = 0; i < 3; i++)
            {
                xs[k * NX + i] = px0[i] + t * (xf[i] - px0[i]);
                xs[k * NX + 3 + i] = px0[3 + i] + t * (xf[3 + i] - px0[3 + i]);
            }
            for (int i = 0; i < 4; i++) xs[k * NX + 6 + i] = px0[6 + i] * (1 - t) + xf[6 + i] * t;
            double qn = 0;
            for (int i = 0; i < 4; i++) qn += xs[k * NX + 6 + i] * xs[k * NX + 6 + i];
            qn = Math.Sqrt(qn);
            for (int i = 0; i < 4; i++) xs[k * NX + 6 + i] /= qn;
            for (int i = 0; i < 3; i++) xs[k * NX + 10 + i] = px0[10 + i] * (1 - t);
            xs[k * NX + Dynamics6Dof.IM] = m0 * (1.0 - 0.08 * t);
            us[k * NU + Dynamics6Dof.IT] = 1.05 * m0 * g;
        }
        Array.Copy(px0, 0, xs, 0, NX);

        var sv = new Scvx6DofSolver(cfg, dyn) { SubproblemEps = Scvx6DofSolver.RealTimeEps };
        sv.Initialize(px0, xf, xs, us, sg);
        ScvxStatus st = sv.Solve(budget);
        double[] X = sv.ReferenceX;
        double kink = 0; int at = -1;
        for (int k = 1; k + 1 < n; k++)
        {
            double ax = X[k * NX] - X[(k - 1) * NX], ay = X[k * NX + 1] - X[(k - 1) * NX + 1], az = X[k * NX + 2] - X[(k - 1) * NX + 2];
            double bx = X[(k + 1) * NX] - X[k * NX], by = X[(k + 1) * NX + 1] - X[k * NX + 1], bz = X[(k + 1) * NX + 2] - X[k * NX + 2];
            double na = Math.Sqrt(ax * ax + ay * ay + az * az), nb = Math.Sqrt(bx * bx + by * by + bz * bz);
            if (na < 1e-9 || nb < 1e-9) continue;
            double ang = Math.Acos(Math.Clamp((ax * bx + ay * by + az * bz) / (na * nb), -1, 1)) * 180.0 / Math.PI;
            if (ang > kink) { kink = ang; at = k; }
        }
        double vk = at >= 0 ? Math.Sqrt(X[at * NX + 3] * X[at * NX + 3] + X[at * NX + 4] * X[at * NX + 4] + X[at * NX + 5] * X[at * NX + 5]) : 0;
        Console.WriteLine($"  {budget,5}  {sg,10:F2}  {sv.Sigma,6:F2}   {kink,7:F1} deg  {vk,10:F2} m/s  {sv.Cost:E3}  {st}");
    }

    Console.WriteLine();
    Console.WriteLine("If more iterations do not remove it, the kink is a genuine local optimum");
    Console.WriteLine("and the SEED is what selects it.");
    return 0;
}

// Is the Python reference's neat trajectory a property of the SOLVER, or of a
// benign initial condition? Its x0 is planar (r.y = v.y = 0), has NO horizontal
// velocity, is perfectly upright at BOTH ends, and is not rotating. Perturb one
// thing at a time from that exact state and watch the path kink.
static int AblateCheck()
{
    string path = FindFile("loop_ref.csv") ?? "loop_ref.csv";
    string[] lines = File.ReadAllLines(path).Where(l => l.Length > 0 && l[0] != '#').ToArray();
    double[] R(int i) => lines[i].Split(',').Select(z => double.Parse(z, CultureInfo.InvariantCulture)).ToArray();
    double[] refX0 = R(0), xf = R(1);
    const int n = 30;
    double g = 9.81, tmax = 6.0e6, m0 = refX0[Dynamics6Dof.IM];

    Console.WriteLine("perturbing the PYTHON REFERENCE initial condition, one change at a time");
    Console.WriteLine();
    Console.WriteLine("  case                          path kink   |v| at kink   out-of-plane   merit");

    void Run(string label, double vy, double tiltDeg, double rollDeg, double rate)
    {
        var x0 = (double[])refX0.Clone();
        x0[4] = vy;
        double ha = tiltDeg * Math.PI / 180.0 / 2.0, hr = rollDeg * Math.PI / 180.0 / 2.0;
        double tw = Math.Cos(ha), ty = Math.Sin(ha), rw = Math.Cos(hr), rz = Math.Sin(hr);
        x0[6] = tw * rw; x0[7] = -ty * rz; x0[8] = ty * rw; x0[9] = tw * rz;
        x0[10] = rate; x0[11] = -rate; x0[12] = rate;

        double L = 0;
        for (int i = 0; i < 3; i++) L += (x0[i] - xf[i]) * (x0[i] - xf[i]);
        L = Math.Sqrt(L);
        double sp = Math.Sqrt(x0[3] * x0[3] + x0[4] * x0[4] + x0[5] * x0[5]);
        double V = Math.Max(Math.Max(sp, Math.Sqrt(L * g)), 1.0);
        double sg = 12.0;
        var cfg = new Scvx6DofConfig
        {
            Nodes = n, Tmax = tmax, ThrottleFloor = 0.40,
            WDu = 0.01, WW = 1e-3, ProximalWeight = 0.05,
            SigmaMin = sg * 0.15, SigmaMax = sg * 4.0, SigmaScale = sg,
            XScale = [L, L, L, V, V, V, 1, 1, 1, 1, 1, 1, 1, m0],
        };
        var dyn = new Dynamics6Dof.Params { Gz = -g };
        var xs = new double[n * NX];
        var us = new double[n * NU];
        for (int k = 0; k < n; k++)
        {
            double t = (double)k / (n - 1);
            for (int i = 0; i < 3; i++)
            {
                xs[k * NX + i] = x0[i] + t * (xf[i] - x0[i]);
                xs[k * NX + 3 + i] = x0[3 + i] + t * (xf[3 + i] - x0[3 + i]);
            }
            for (int i = 0; i < 4; i++) xs[k * NX + 6 + i] = x0[6 + i] * (1 - t) + xf[6 + i] * t;
            double qn = 0;
            for (int i = 0; i < 4; i++) qn += xs[k * NX + 6 + i] * xs[k * NX + 6 + i];
            qn = Math.Sqrt(qn);
            for (int i = 0; i < 4; i++) xs[k * NX + 6 + i] /= qn;
            for (int i = 0; i < 3; i++) xs[k * NX + 10 + i] = x0[10 + i] * (1 - t);
            xs[k * NX + Dynamics6Dof.IM] = m0 * (1.0 - 0.08 * t);
            us[k * NU + Dynamics6Dof.IT] = 1.05 * m0 * g;
        }
        Array.Copy(x0, 0, xs, 0, NX);

        var sv = new Scvx6DofSolver(cfg, dyn) { SubproblemEps = Scvx6DofSolver.RealTimeEps };
        sv.Initialize(x0, xf, xs, us, sg);
        sv.Solve(60);
        double[] X = sv.ReferenceX;
        double kink = 0, oop = 0; int at = -1;
        for (int k = 0; k < n; k++) oop = Math.Max(oop, Math.Abs(X[k * NX + 1]));
        for (int k = 1; k + 1 < n; k++)
        {
            double ax = X[k * NX] - X[(k - 1) * NX], ay = X[k * NX + 1] - X[(k - 1) * NX + 1], az = X[k * NX + 2] - X[(k - 1) * NX + 2];
            double bx = X[(k + 1) * NX] - X[k * NX], by = X[(k + 1) * NX + 1] - X[k * NX + 1], bz = X[(k + 1) * NX + 2] - X[k * NX + 2];
            double na = Math.Sqrt(ax * ax + ay * ay + az * az), nb = Math.Sqrt(bx * bx + by * by + bz * bz);
            if (na < 1e-9 || nb < 1e-9) continue;
            double a2 = Math.Acos(Math.Clamp((ax * bx + ay * by + az * bz) / (na * nb), -1, 1)) * 180.0 / Math.PI;
            if (a2 > kink) { kink = a2; at = k; }
        }
        double vk = at >= 0 ? Math.Sqrt(X[at * NX + 3] * X[at * NX + 3] + X[at * NX + 4] * X[at * NX + 4] + X[at * NX + 5] * X[at * NX + 5]) : 0;
        Console.WriteLine($"  {label,-28} {kink,7:F1} deg  {vk,10:F2} m/s  {oop,10:F2} m  {sv.Cost:E3}");
    }

    Run("reference exactly",            0.0,  0.0,  0.0, 0.0);
    Run("+ out-of-plane vel 10 m/s",   10.0,  0.0,  0.0, 0.0);
    Run("+ initial tilt 15 deg",        0.0, 15.0,  0.0, 0.0);
    Run("+ initial ROLL 40 deg",        0.0,  0.0, 40.0, 0.0);
    Run("+ body rates 0.05 rad/s",      0.0,  0.0,  0.0, 0.05);
    Run("+ all of the above",          10.0, 15.0, 40.0, 0.05);
    return 0;
}

// Does pinning sigma actually deliver what it promises? The claim is that with sigma
// fixed the regularisers can no longer buy anything by stretching time, so raising
// them for smoothness stops distorting the trajectory.
static int FixedTimeCheck()
{
    string path = FindFile("loop_ref.csv") ?? "loop_ref.csv";
    string[] lines = File.ReadAllLines(path).Where(l => l.Length > 0 && l[0] != '#').ToArray();
    double[] R(int i) => lines[i].Split(',').Select(z => double.Parse(z, CultureInfo.InvariantCulture)).ToArray();
    double[] rx = R(0), xf = R(1);
    const int n = 30;
    double g = 9.81, tmax = 6.0e6, m0 = rx[Dynamics6Dof.IM];

    // The realistic (perturbed) start, which is where the kinks showed up.
    var x0 = (double[])rx.Clone();
    x0[4] = 10.0;
    double ha = 15.0 * Math.PI / 180.0 / 2.0, hr = 40.0 * Math.PI / 180.0 / 2.0;
    double tw = Math.Cos(ha), ty = Math.Sin(ha), rw = Math.Cos(hr), rz = Math.Sin(hr);
    x0[6] = tw * rw; x0[7] = -ty * rz; x0[8] = ty * rw; x0[9] = tw * rz;
    x0[10] = 0.05; x0[11] = -0.05; x0[12] = 0.05;

    Console.WriteLine("realistic perturbed start, sweeping W_DU under FREE vs FIXED burn time");
    Console.WriteLine();
    Console.WriteLine("  mode     W_DU    sigma    path kink   out-of-plane   merit");

    void Run(bool fixedTime, double wdu)
    {
        double L = 0;
        for (int i = 0; i < 3; i++) L += (x0[i] - xf[i]) * (x0[i] - xf[i]);
        L = Math.Sqrt(L);
        double sp = Math.Sqrt(x0[3] * x0[3] + x0[4] * x0[4] + x0[5] * x0[5]);
        double V = Math.Max(Math.Max(sp, Math.Sqrt(L * g)), 1.0);
        double sg = 16.0;
        var cfg = new Scvx6DofConfig
        {
            Nodes = n, Tmax = tmax, ThrottleFloor = 0.40,
            WDu = wdu, WW = 1e-3, ProximalWeight = 0.05, SigmaScale = sg,
            SigmaMin = fixedTime ? sg * (1 - 1e-9) : sg * 0.15,
            SigmaMax = fixedTime ? sg * (1 + 1e-9) : sg * 4.0,
            XScale = [L, L, L, V, V, V, 1, 1, 1, 1, 1, 1, 1, m0],
        };
        var dyn = new Dynamics6Dof.Params { Gz = -g };
        var xs = new double[n * NX];
        var us = new double[n * NU];
        for (int k = 0; k < n; k++)
        {
            double t = (double)k / (n - 1);
            for (int i = 0; i < 3; i++)
            {
                xs[k * NX + i] = x0[i] + t * (xf[i] - x0[i]);
                xs[k * NX + 3 + i] = x0[3 + i] + t * (xf[3 + i] - x0[3 + i]);
            }
            for (int i = 0; i < 4; i++) xs[k * NX + 6 + i] = x0[6 + i] * (1 - t) + xf[6 + i] * t;
            double qn = 0;
            for (int i = 0; i < 4; i++) qn += xs[k * NX + 6 + i] * xs[k * NX + 6 + i];
            qn = Math.Sqrt(qn);
            for (int i = 0; i < 4; i++) xs[k * NX + 6 + i] /= qn;
            for (int i = 0; i < 3; i++) xs[k * NX + 10 + i] = x0[10 + i] * (1 - t);
            xs[k * NX + Dynamics6Dof.IM] = m0 * (1.0 - 0.08 * t);
            us[k * NU + Dynamics6Dof.IT] = 1.05 * m0 * g;
        }
        Array.Copy(x0, 0, xs, 0, NX);

        var sv = new Scvx6DofSolver(cfg, dyn) { SubproblemEps = Scvx6DofSolver.RealTimeEps };
        sv.Initialize(x0, xf, xs, us, sg);
        sv.Solve(40);
        double[] X = sv.ReferenceX;
        double kink = 0, oop = 0;
        for (int k = 0; k < n; k++) oop = Math.Max(oop, Math.Abs(X[k * NX + 1]));
        for (int k = 1; k + 1 < n; k++)
        {
            double ax = X[k * NX] - X[(k - 1) * NX], ay = X[k * NX + 1] - X[(k - 1) * NX + 1], az = X[k * NX + 2] - X[(k - 1) * NX + 2];
            double bx = X[(k + 1) * NX] - X[k * NX], by = X[(k + 1) * NX + 1] - X[k * NX + 1], bz = X[(k + 1) * NX + 2] - X[k * NX + 2];
            double na = Math.Sqrt(ax * ax + ay * ay + az * az), nb = Math.Sqrt(bx * bx + by * by + bz * bz);
            if (na < 1e-9 || nb < 1e-9) continue;
            kink = Math.Max(kink, Math.Acos(Math.Clamp((ax * bx + ay * by + az * bz) / (na * nb), -1, 1)) * 180.0 / Math.PI);
        }
        Console.WriteLine($"  {(fixedTime ? "FIXED" : "free "),-6} {wdu,6:F3}  {sv.Sigma,6:F2}   {kink,7:F1} deg  {oop,10:F2} m  {sv.Cost:E3}");
    }

    // How tight can the sigma pin be before it fights the solver's own tolerance?
    Console.WriteLine("  sigma pin width vs solve cost (SubproblemEps is 1e-5):");
    Console.WriteLine("   rel slack   ADMM it     ms    sigma      status");
    foreach (double slack in new[] { 1e-9, 1e-7, 1e-5, 1e-3, 1e-2 })
    {
        double L = 0;
        for (int i = 0; i < 3; i++) L += (x0[i] - xf[i]) * (x0[i] - xf[i]);
        L = Math.Sqrt(L);
        double sp = Math.Sqrt(x0[3] * x0[3] + x0[4] * x0[4] + x0[5] * x0[5]);
        double V = Math.Max(Math.Max(sp, Math.Sqrt(L * g)), 1.0);
        double sg = 16.0;
        var cfg = new Scvx6DofConfig
        {
            Nodes = n, Tmax = tmax, ThrottleFloor = 0.40,
            WDu = 0.05, WW = 1e-3, ProximalWeight = 0.05, SigmaScale = sg,
            SigmaMin = sg * (1 - slack), SigmaMax = sg * (1 + slack),
            XScale = [L, L, L, V, V, V, 1, 1, 1, 1, 1, 1, 1, m0],
        };
        var dyn = new Dynamics6Dof.Params { Gz = -g };
        var xs = new double[n * NX];
        var us = new double[n * NU];
        for (int k = 0; k < n; k++)
        {
            double t = (double)k / (n - 1);
            for (int i = 0; i < 3; i++)
            {
                xs[k * NX + i] = x0[i] + t * (xf[i] - x0[i]);
                xs[k * NX + 3 + i] = x0[3 + i] + t * (xf[3 + i] - x0[3 + i]);
            }
            for (int i = 0; i < 4; i++) xs[k * NX + 6 + i] = x0[6 + i] * (1 - t) + xf[6 + i] * t;
            double qn = 0;
            for (int i = 0; i < 4; i++) qn += xs[k * NX + 6 + i] * xs[k * NX + 6 + i];
            qn = Math.Sqrt(qn);
            for (int i = 0; i < 4; i++) xs[k * NX + 6 + i] /= qn;
            for (int i = 0; i < 3; i++) xs[k * NX + 10 + i] = x0[10 + i] * (1 - t);
            xs[k * NX + Dynamics6Dof.IM] = m0 * (1.0 - 0.08 * t);
            us[k * NU + Dynamics6Dof.IT] = 1.05 * m0 * g;
        }
        Array.Copy(x0, 0, xs, 0, NX);
        var sv = new Scvx6DofSolver(cfg, dyn) { SubproblemEps = Scvx6DofSolver.RealTimeEps };
        sv.Initialize(x0, xf, xs, us, sg);
        var sw = System.Diagnostics.Stopwatch.StartNew();
        ScvxStatus st = sv.Solve(40);
        Console.WriteLine($"   {slack,9:E0}  {sv.Trace.Sum(t => t.SolverIterations),8}  {sw.Elapsed.TotalMilliseconds,6:F0}  {sv.Sigma,7:F3}   {st}");
    }
    Console.WriteLine();

    foreach (double wdu in new[] { 0.01, 0.05, 0.20 }) Run(false, wdu);
    Console.WriteLine();
    foreach (double wdu in new[] { 0.01, 0.05, 0.20 }) Run(true, wdu);
    Console.WriteLine();
    Console.WriteLine("free: sigma should DRIFT UPWARD with W_DU (the regulariser buying time).");
    Console.WriteLine("fixed: sigma constant, so W_DU only smooths and does not distort.");
    return 0;
}

static int WarmBenchCheck()
{
    const int trials = 30;
    Dynamics6Dof.RcsModel rcs = SixDofRcsCheck.RcsModel();
    Dynamics6Dof.Params dyn = SixDofRcsCheck.Params(SixDofRcsCheck.MomentPerDeg(1.0), rcs);
    double[] x0Base = SixDofRcsCheck.State(257.0, [25.0, -10.0], [-12.0, -8.0, -102.0], 7.3, 16_400.0);
    double[] xf = SixDofRcsCheck.Target(x0Base[13]);
    const double sigmaInit = 6.0;

    Console.WriteLine("Warm MPC single-iteration benchmark (30 perturbations, RCS + gimbal slew, warm vc-rv):");
    Console.WriteLine("   N | total p50 / p95 / max (ms) | native p50 (ms) | C#+AD p50 (ms) | IPM p50/p95 | max defect | rebuilds/updates");

    double prevProx = SixDofRcsCheck.ProbeProx;
    SixDofRcsCheck.ProbeProx = 0.0;
    try
    {
        foreach (int n in new[] { 15, 25, 50 })
        {
            Scvx6DofConfig cfg = SixDofRcsCheck.Config(n, sigmaInit, x0Base, xf, dyn);
            cfg.VirtualControlScale = [5, 5, 5, 5, 5, 5, 0, 0, 0, 0, 0, 0, 0, 0];
            using var solver = new Scvx6DofSolver(cfg, dyn) { SubproblemEps = Scvx6DofSolver.RealTimeEps };

            ColdSeed6Dof.Build(x0Base, xf, sigmaInit, n, cfg, dyn, out double[] xs, out double[] us);
            solver.Initialize(x0Base, xf, xs, us, sigmaInit);
            solver.Solve(maxIterations: 25);

            double[] baseX = (double[])solver.ReferenceX.Clone();
            double[] baseU = (double[])solver.ReferenceU.Clone();
            double baseSig = solver.Sigma;

            ClarabelWorkspace.ResetTimers();
            ScsWorkspace.ResetTimers();
            var totalMs = new List<double>(trials);
            var nativeMs = new List<double>(trials);
            var managedMs = new List<double>(trials);
            var innerIters = new List<int>(trials);
            double maxDefect = 0.0;

            // Prime persistent solver once before timing warm updates.
            solver.Reseed(x0Base, baseX, baseU, baseSig, trustRegion: 0.05);
            solver.Iterate();

            long rebuildsBefore = ClarabelWorkspace.TotalRebuilds;
            long callsBefore = ClarabelWorkspace.TotalCalls;
            for (int t = 0; t < trials; t++)
            {
                double phase = 0.35 * (t + 1);
                double[] xPert = (double[])x0Base.Clone();
                xPert[0] += 0.8 * Math.Sin(phase);
                xPert[1] += 0.8 * Math.Cos(1.3 * phase);
                xPert[2] += 0.5 * Math.Sin(0.7 * phase);
                xPert[3] += 0.4 * Math.Cos(phase);
                xPert[4] += 0.4 * Math.Sin(1.1 * phase);
                xPert[5] += 0.3 * Math.Cos(0.9 * phase);
                xPert[10] += 0.015 * Math.Sin(phase);
                xPert[11] += 0.015 * Math.Cos(phase);

                double[] xRef = (double[])baseX.Clone();
                double[] uRef = (double[])baseU.Clone();
                ColdReferenceShift.Apply(xRef, n, baseSig, xPert);
                solver.Reseed(xPert, xRef, uRef, baseSig, trustRegion: 0.05);

                double natBefore = ScvxConic.Backend == ScvxConicBackend.Clarabel
                    ? ClarabelWorkspace.TotalSetupMs + ClarabelWorkspace.TotalSolveMs
                    : ScsWorkspace.TotalInitMs + ScsWorkspace.TotalSolveMs + ScsWorkspace.TotalFinishMs;
                ScvxIteration it = solver.Iterate();
                double natAfter = ScvxConic.Backend == ScvxConicBackend.Clarabel
                    ? ClarabelWorkspace.TotalSetupMs + ClarabelWorkspace.TotalSolveMs
                    : ScsWorkspace.TotalInitMs + ScsWorkspace.TotalSolveMs + ScsWorkspace.TotalFinishMs;
                double nat = Math.Max(0.0, natAfter - natBefore);

                totalMs.Add(it.ElapsedMs);
                nativeMs.Add(nat);
                managedMs.Add(Math.Max(0.0, it.ElapsedMs - nat));
                innerIters.Add(it.SolverIterations);
                if (double.IsFinite(it.DefectNorm))
                    maxDefect = Math.Max(maxDefect, it.DefectNorm);
            }

            static double Pct(List<double> v, double q)
            {
                var s = new List<double>(v);
                s.Sort();
                return s[Math.Clamp((int)Math.Round(q * (s.Count - 1)), 0, s.Count - 1)];
            }
            static int PctInt(List<int> v, double q)
            {
                var s = new List<int>(v);
                s.Sort();
                return s[Math.Clamp((int)Math.Round(q * (s.Count - 1)), 0, s.Count - 1)];
            }

            string reuse = ScvxConic.Backend == ScvxConicBackend.Clarabel
                ? $"{ClarabelWorkspace.TotalRebuilds - rebuildsBefore} / {(ClarabelWorkspace.TotalCalls - callsBefore) - (ClarabelWorkspace.TotalRebuilds - rebuildsBefore)}"
                : "n/a (scs)";
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"  {n,2} | {Pct(totalMs, 0.5),6:F2} / {Pct(totalMs, 0.95),6:F2} / {Pct(totalMs, 1.0),6:F2}      | {Pct(nativeMs, 0.5),15:F2} | {Pct(managedMs, 0.5),14:F2} | {PctInt(innerIters, 0.5),4} / {PctInt(innerIters, 0.95),4} | {maxDefect,10:E2} | {reuse}"));
        }
    }
    finally
    {
        SixDofRcsCheck.ProbeProx = prevProx;
    }

    return 0;
}

// --funnel-open: the catch funnel opened on its open side (FunnelWall.OpenK, 2026-12-12). KSAStarship's funnel (0.8 m, 0.25, neck 10 m, 300 m wide 90 m) at a
// flare of 5: the tower side's wall where the round one was, the open side's growth over the catch point's radius 5 times, nothing changed at the catch point, a flare of 1 round, and the
// linearised row (both tangents at a reference) inside the true wall everywhere: any point that meets it is not outside the wall.
static int FunnelOpenCheck()
{
    bool ok = true;
    void Expect(string what, double got, double want, double tol = 1e-9)
    {
        bool pass = Math.Abs(got - want) <= tol;
        ok &= pass;
        Console.WriteLine(FormattableString.Invariant($"funnel-open: {what}: {got:G6} (want {want:G6}) {(pass ? "ok" : "FAIL")}"));
    }
    FunnelWall round = FunnelWall.From(0.8, 0.25, 10.0, 300.0, 90.0)!;
    var spec = new CatchCorridorSpec { FunnelOpenX = 3.0, FunnelOpenY = 0.0, FunnelOpenFlare = 5.0 };
    FunnelWall open = CatchCorridorBuilder.WithOpenSide(round, spec)!;
    Expect("bulge share", open.OpenK, 2.0);
    Expect("open side unit", open.OpenX, 1.0);
    foreach (double eta in new[] { -1.0, 0.0, 20.0, 40.0, 80.0, 121.0, 200.0, 300.0, 400.0 })
    {
        double growth = Math.Max(round.F(eta) - round.R0, 0.0);
        Expect($"eta {eta}: tower side unchanged", open.ReachAlong(-1.0, 0.0, eta), round.F(eta));
        Expect($"eta {eta}: open side grows 5x", open.ReachAlong(1.0, 0.0, eta), round.F(eta) + 4.0 * growth, 1e-7);
        Expect($"eta {eta}: across is between", Math.Min(open.ReachAlong(0.0, 1.0, eta) - round.F(eta), 0.0), 0.0);
        Expect($"eta {eta}: a flare of 1 is round", CatchCorridorBuilder.WithOpenSide(round, spec with { FunnelOpenFlare = 1.0 })!.Excess(3.0, 4.0, eta), 5.0 - round.F(eta));
    }
    Expect("at the catch point: no bulge", open.Bulge(0.0), 0.0);
    Expect("under the catch point: no bulge", open.Bulge(-5.0), 0.0);
    Expect("no open side: round", CatchCorridorBuilder.WithOpenSide(round, new CatchCorridorSpec { FunnelOpenFlare = 5.0 })!.HasOpen ? 1.0 : 0.0, 0.0);

    // The linearised row at reference eb: ||p - (d(eb) + d'(eb)(eta - eb)) u|| <= f(eb) + f'(eb)(eta - eb) + d(eb) + d'(eb)(eta - eb). Every point that meets it is inside.
    var rng = new Random(7);
    int met = 0, outside = 0;
    for (int i = 0; i < 200000; i++)
    {
        double eb = open.TangentHeight(rng.NextDouble() * 350.0), eta = rng.NextDouble() * 360.0 - 10.0;
        double px = (rng.NextDouble() * 2.0 - 1.0) * 120.0, py = (rng.NextDouble() * 2.0 - 1.0) * 120.0;
        double dt = open.Bulge(eb) + open.BulgeSlope(eb) * (eta - eb), ft = open.F(eb) + open.Slope(eb) * (eta - eb);
        double ex = px - dt * open.OpenX, ey = py - dt * open.OpenY;
        if (Math.Sqrt(ex * ex + ey * ey) > ft + dt)
            continue;
        met++;
        if (open.Excess(px, py, eta) > 1e-9)
            outside++;
    }
    bool conservative = met > 1000 && outside == 0;
    ok &= conservative;
    Console.WriteLine(FormattableString.Invariant($"funnel-open: linearised row met at {met} random points, {outside} of them outside the wall {(conservative ? "ok" : "FAIL")}"));
    Console.WriteLine(FormattableString.Invariant($"funnel-open: at 107 m (eta 121) the round wall is {round.F(121.0):F1} m, open side {open.ReachAlong(1.0, 0.0, 121.0):F1} m; at 66 m (eta 80) {round.F(80.0):F1} / {open.ReachAlong(1.0, 0.0, 80.0):F1} m."));
    Console.WriteLine(ok ? "funnel-open: PASS" : "funnel-open: FAIL");
    return ok ? 0 : 1;
}
