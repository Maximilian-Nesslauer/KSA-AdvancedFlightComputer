#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;
using System.Collections.Generic;
using AdvancedFlightComputer.Features.AeroControl;
using AdvancedFlightComputer.Features.RcsTorque;
using AdvancedFlightComputer.Guidance.Conic;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;
using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Features.Ui.Logic;

// The 6-DOF MPC guidance, built on the frame bridge. Its content on the LAND page is Ui/Gauges/SixDofGauge.cs.
//
// The 6-DOF SCvx model works in a different inertial frame, a different body-axis convention and a different quaternion convention from KSA (see KsaFrameBridge).
// Every one of those fails silently: get a sign wrong and the symptom is "the controller is unstable" days later, not an exception here.
public static partial class GuidanceWindow
{

    // 50. Measured in closed loop (Scvx.Console --mpc, zero dispersion, so any plan movement is the model's own error rather than disturbance): nodes miss path/direct plan jump ADMM/cycle 20 1.9 m 1.50 4.0 m 2377 30 2.1 m 1.36 2.4 m 1785 50 1.6 m 1.28 1.3 m 1988 80 4.3 m 1.25 1.0 m 821
    //
    // The plan jumping between re-solves is discretisation error - the gap between the trapezoidal collocation and the true dynamics - and it falls monotonically with node count.
    // No weight, scale or conditioning change moved it at all.
    // The over-long curved path improves with nodes too, and the vehicle never actually moves AWAY from the target (away-from-target is 0.0 m at every node count), so the "loops" are a long curve, not a loop.
    //
    // 20 was the worst point on this curve on all three reported symptoms at once - most plan jump, longest path, and the MOST ADMM iterations.
    // More nodes does not cost more here: the smoother problem converges in fewer ADMM iterations.
    /// <summary>
    /// The vehicle currently being serviced. Set once at every entry point, before the
    /// sim step or draw, and read by everything downstream.
    ///
    /// An ambient current rather than a parameter threaded through sixty methods,
    /// which is what keeps this a rename rather than a rewrite.
    ///
    /// The invariant is not "one vehicle at a time per thread", which is what this
    /// field does not provide. It is a plain static, not
    /// [ThreadStatic], so what it actually requires is stronger and narrower:
    ///
    /// Every writer and every reader of _s runs on one thread.
    ///
    /// Vehicle.PrepareWorker is called per vehicle in sequence on the main thread.
    /// Universe.PrepareVehicleWorkers runs after the vehicle solver jobs complete and
    /// before the tasks are re-queued, so no job thread is in flight. StarMap's GUI
    /// hook draws on that same main thread after the step, so the sim step and the draw
    /// interleave rather than overlap, and one pointer between them is safe without
    /// synchronisation.
    ///
    /// If that ever stops being true the failure is silent and total: the draw would
    /// re-point _s mid-step and the sim would fly one vehicle's plan onto another. It
    /// would not throw, and it would not look like a threading bug. Hence AssertOwner
    /// in Use() below, which turns that into one line in the log instead. The invariant
    /// is a property of how KSA schedules its hooks, so it is the game - not this mod -
    /// that can invalidate it, which is exactly why it is checked rather than assumed.
    ///
    /// The Harmony postfixes that run on vehicle solver job threads never touch _s. They
    /// use per-vehicle slots keyed on VehicleConfigInfo and read a published immutable
    /// snapshot instead.
    ///
    /// Never null once Use() has run. It starts as a detached instance so a stray read
    /// before the first vehicle arrives reads harmless defaults rather than throwing.
    /// </summary>
    private static VehicleAutopilotState _s = new();

    /// <summary>
    /// The thread every _s access is expected on, latched on first use. Zero until
    /// then, because there is no point in the mod's lifecycle where "the main thread"
    /// can be captured more reliably than simply taking the first one that arrives.
    /// </summary>
    private static int _ownerThreadId;

    /// <summary>Set once when the invariant above is first seen to be violated, so the
    /// AFC console can say so rather than leaving it to a log nobody reads.</summary>
    internal static string OwnerThreadViolation = "";

    /// <summary>
    /// Check the single-thread invariant _s depends on. One integer compare against a
    /// static on the per-vehicle path, which is nothing next to a guidance step, and it
    /// reports ONCE - a violation would otherwise be a violation every step for the
    /// rest of the session.
    ///
    /// It does not throw. By the time this could fire the state is already shared, and
    /// taking the game down over it would be worse than flying the frame and saying so.
    /// </summary>
    private static void AssertOwner()
    {
        int id = Environment.CurrentManagedThreadId;
        if (_ownerThreadId == 0)
        {
            _ownerThreadId = id;
            return;
        }
        if (id == _ownerThreadId || OwnerThreadViolation.Length > 0)
            return;

        OwnerThreadViolation =
            $"ambient state touched from thread {id}, expected {_ownerThreadId} - "
          + "the sim step and the draw are no longer on one thread, and per-vehicle "
          + "state is now racing. See GuidanceWindow._s.";
        AdvancedFlightComputer.Core.LogHelper.WarnOnce("guidance-owner-thread", "[AFC] Guidance " + OwnerThreadViolation);
    }

    /// <summary>
    /// Mass loss in a single step that means a separation rather than a burn. A step is
    /// milliseconds; even at full flow a burn is a fraction of a percent, so 5% is far
    /// above anything propellant can do and far below any real separation.
    /// </summary>
    private const double StagingMassDropFraction = 0.05;

    /// <summary>How long before the plan's ignition the gimbals are put on the trim deflection of an off-centre engine choice (Ksa6DofGuidance.TrimTorquePerNewton), s: a 10 deg trim at the stock engines' 4 deg/s with room to spare.</summary>
    private const double TrimPrepositionLeadS = 3.0;

    /// <summary>Point the ambient state at this vehicle for the work that follows.</summary>
    private static VehicleAutopilotState Use(Vehicle vehicle)
    {
        AssertOwner();
        _s = vehicle != null ? VehicleAutopilotState.For(vehicle) : new VehicleAutopilotState();
        BodySettings.Follow(_s, vehicle);
        return _s;
    }


    private static bool ScvxUsesClarabel => ScvxConic.Backend == ScvxConicBackend.Clarabel;

    // Under Clarabel, touchdown uses a two-grid schedule (25 coast+burn, 15 burn-only). Under SCS, the cold count comes from the node spacing target on NodeRungs.
    private static int ColdNodesFor(double sigmaSeed)
    {
        if (ScvxUsesClarabel)
            return _s.SixDofCoastPending || CatchHoldsNodes ? TwoGridCoastNodes : TwoGridBurnNodes;
        int ideal = (int)Math.Ceiling(sigmaSeed / Math.Max(NodeDtTargetNow, 0.05)) + 1;
        int nodes = MaxNodes;
        for (int i = NodeRungs.Length - 1; i >= 0; i--)
            if (NodeRungs[i] >= ideal) { nodes = NodeRungs[i]; break; }
        return Math.Clamp(nodes, MinNodes, MaxNodes);
    }

    /// <summary>A catch with a corridor keeps its plans fine to the end: no step to the coarse burn grid under Clarabel, and under SCS node spacing to CatchNodeDtTargetS at most.</summary>
    private static bool CatchHoldsNodes => _s.Catch != null;

    /// <summary>The node spacing a catch holds under SCS at most, s: the ladder steps down as the burn shortens rather than at ignition.</summary>
    private const double CatchNodeDtTargetS = 0.7;

    /// <summary>The node spacing the SCS ladder holds now: the setting, or a catch's CatchNodeDtTargetS when that is finer.</summary>
    private static double NodeDtTargetNow => CatchHoldsNodes ? Math.Min(_s.SixDofNodeDtTarget, CatchNodeDtTargetS) : _s.SixDofNodeDtTarget;

    private static double SixDofProximalForBackend()
        => ScvxUsesClarabel ? _s.SixDofProximal : (_s.SixDofProximal > 0.0 ? _s.SixDofProximal : 0.05);
    // Tilt cone, in degrees from vertical.
    // 120 degrees suits a booster entry better than 60 degrees.
    // This vehicle arrives in a 92 degree belly-flop.
    // It must rotate upright under thrust.
    // A cap below the entry attitude would be infeasible.
    // The cone applies at node 0.
    // Node 0 is pinned to the measured state by equality.
    // Approach corridor and climb limit.
    // Both constraints are soft.
    // They start at node 1 and use penalised slack.
    // This makes the aggressive defaults safe.
    // Ten degrees above horizontal prevents a wide path without forcing a narrow corridor.
    // Zero means "never climb".
    // A climbing vehicle then gets an expensive plan instead of no plan.

    // Terminal hover takes the last stretch.
    // It is on by default and hands over above the target altitude.
    // This avoids the part of the trajectory the solver handles worst.
    // Cadence is in wall-clock seconds.
    // The scale-free quantity is plan nodes.
    // Node spacing is sigma/(N-1).
    // As sigma shrinks, a fixed interval covers more nodes.
    // Seconds match the frame budget and are easier to use while flying.
    //
    // Measured (Scvx.Console --rh --cadence), worst-case solve vs advance per cycle:
    //   0.25 nd -> 63 ms | 0.5 nd -> 71 ms | 1.0 nd -> 335 ms | 3.0 nd -> 2829 ms
    // Past about 2 nodes, the warm start is too stale and the tight trust region fails.
    // At the default 0.1 s and N=80, a 20 s burn has 0.25 s per node.
    // The interval then covers 0.4 nodes.
    // The bound tightens as sigma falls.
    // The readout also reports cadence in nodes.

    // Objective regulariser weights.
    // Both were originally the Python test case's (W_DU 0.2, W_W 1.0), where they came to 121% of the fuel term - dominating the objective and, because both shrink as burn time grows, pinning sigma at its upper bound.
    // Turned down twice after flight testing.
    // Exposed because the right value depends on the vehicle and is easiest to find by flying it.
    // W_DU.
    // Raised back to 0.05 after flight testing: unlike W_W (which was pinning burn time at its upper bound and deserved cutting), THIS term has a distinct job - it is the only thing keeping the control profile CONTINUOUS.
    // Min-fuel with no control-rate penalty is bang-bang, and the optimum genuinely has the thrust direction jumping between nodes.
    // Measured on a realistic start:
    //   W_DU 0.000 -> 19.1 deg thrust-direction jump node-to-node (visible kinks)
    //   W_DU 0.010 ->  5.9 deg
    //   W_DU 0.050 ->  3.9 deg
    // It also suppresses out-of-plane wandering (15.9 m -> 8.3 m) by discouraging the solver from hopping between local optima.
    // Cost is a slightly longer path.

    // Proximal conditioning.
    // The regularisers above were also holding P together; turning them down for a correct trajectory tripled the ADMM iteration count.
    // This puts the conditioning back without the bias. 0.05 keeps the answer and is ~3.8x faster; higher is faster still but starts moving the solution.

    // Fixed burn time (see Ksa6DofGuidance.FixedTime).
    // Free final time makes the dynamics bilinear in (sigma, x, u) and is the root of sigma pinning, the regularisers biasing the trajectory, and loitering.
    // Gfold already works this way.
    // Free final time remains available because it can be useful for trajectories that do not need the fixed-time conditioning described above.

    // Touchdown latch.
    // A vehicle sitting on the pad ALREADY reports terrain contact (the launch-pad collider counts), so "cut on contact" must not fire until the vehicle has first been observed OFF the ground.
    // Same trap the landing flow hit.
    // Telemetry, default ON.
    // The whole point is to catch a bad run without having to reproduce it, so it needs to already be recording when one happens.

    /// <param name="cutEngine">
    /// False when handing the vehicle to another controller rather than ending the
    /// flight. Cutting the engine on a handover would drop thrust for the frame
    /// between this and the next controller's first command - survivable high up,
    /// not at the handover altitude, which is exactly where it would happen.
    /// </param>
    /// <summary>
    /// Altitude gates and the node count to run below each, highest first. Read as
    /// "below 1000 m, 50 nodes". Above the first gate the configured count applies,
    /// clamped to <see cref="MaxNodes"/>.
    ///
    /// Ten nodes per step, 50 down to 10 between 1000 m and 100 m. The point is to
    /// hold node SPACING roughly constant rather than any particular count: spacing
    /// is sigma/(N-1), and sigma shrinks as the vehicle closes in, so the same count
    /// buys steadily finer resolution than the problem needs. The bands tighten
    /// toward the ground for the same reason - the last 150 m go by far quicker than
    /// the first 250.
    ///
    /// The cost of a step is a solver rebuild and the loss of the ADMM warm start
    /// (the sparsity pattern is frozen at the node count), which is why this is a
    /// ladder and not a continuously tracked value. The reference TRAJECTORY carries
    /// across by resampling, and that is the seed that actually matters.
    /// </summary>
    /// <summary>
    /// Node counts the ladder is allowed to take, coarsest last. Quantised rather
    /// than continuous because every change of N rebuilds the solver and throws away
    /// the ADMM warm start - a continuously tracked count would pay that every cycle.
    /// </summary>
    private const int TwoGridCoastNodes = 25;
    private const int TwoGridBurnNodes = 15;
    private static readonly int[] TwoGridRungs = [TwoGridCoastNodes, TwoGridBurnNodes];
    private static readonly int[] NodeRungs = [50, 40, 30, 25, 20, 15, 10];
    private static int[] ActiveNodeRungs() => ScvxUsesClarabel ? TwoGridRungs : NodeRungs;

    private static void ResetNodeLadderForBackend(bool clarabel)
    {
        _s.GateRungsClarabel = clarabel;
        _s.GateIndex = -1;
        _s.RungFloor = int.MaxValue;
        _s.RungFloorSpeed = 0.0;
        _s.BackedOffTo = -1;
    }

    /// <summary>
    /// Target node SPACING, seconds. This is the quantity the ladder is really
    /// derived from.
    ///
    /// Collocation error depends on spacing, not on node count, and spacing is
    /// sigma/(N-1). Measured across a descent (Scvx.Console --nodes), pooling every
    /// altitude and node count together:
    ///
    ///     dt &lt; 2 s     defect &lt;= 0.09 m
    ///     dt 2 - 4 s   median 0.12 m
    ///     dt 4 - 8 s   median 0.36 m, worst 0.77 m
    ///     dt &gt; 8 s     median 0.57 m, worst 0.90 m
    ///
    /// A dt band predicts defect far better than a node count does, because two
    /// vehicles at the same altitude with different burn times need different counts
    /// for the same accuracy. Targeting 1.5 s leaves roughly a 10x margin on the 1 m
    /// flight gate.
    ///
    /// 1.5 s looked safe on that evidence and was NOT, in flight. The sweep advances
    /// the state ALONG the plan, so it measures collocation error with no tracking
    /// error present; a real descent has both, and their combination is what the gate
    /// sees. Flight log 20260806-142450 stepped to 5 nodes at 261 m with a nominal dt
    /// of 1.48 s, and the defect immediately blew past 390 m and refused every
    /// subsequent re-solve - leaving the vehicle open loop.
    ///
    /// 0.85 s is calibrated instead against the altitude ladder that DID work,
    /// swept against the burn times actually flown in that log. It reproduces the old
    /// gates almost exactly - 20 nodes at 1000 m, 15 at 500, 10 at 100-350 - and its
    /// worst disagreement anywhere is one rung. The one deliberate difference is at
    /// the bottom: where the old ladder dropped to 5 it now holds 10, because 5 is
    /// the rung that failed.
    ///
    /// The floor matters more than the ceiling here. Too many nodes costs solve time,
    /// which the wall-clock budget already bounds; too few costs the PLAN, and a
    /// refused plan means flying open loop.
    /// </summary>
    // NODE SPACING TARGET, seconds.
    // Measured on this vehicle, flight defect against the spacing that produced it:
    //
    //     dt 1.80 s -> 8.02 m      dt 0.79 s -> 1.13 m
    //     dt 1.30 s -> 3.93 m      dt 0.65 s -> 0.25 m
    //     dt 0.93 s -> 4.49 m      dt 0.61 s -> 0.18 m
    //                              dt 0.46 s -> 0.52 m
    //
    // The knee is sharp and it sits between 0.79 s and 0.65 s: above it the plan is at or over the 1 m gate and the loop refuses everything it produces, below it there is an order of magnitude of margin. 0.85 s was on the wrong side of that knee, which is why the ladder kept asking for counts whose plans could not be flown.

    /// <summary>
    /// Hard bounds on manual and scheduled node counts. The automatic ladders stop at 15 nodes (Clarabel two-grid) or 10 nodes (SCS), while manual configuration keeps 5..50.
    /// </summary>
    private const int MinNodes = 5;
    private const int MaxNodes = 50;

    // Consecutive refused re-solves since the last node step, and the coarsest rung index the ladder may still move to.
    // A refused plan means the vehicle is flying the previous one OPEN LOOP, so a step that causes them has to be undone - one-way stepping on its own cannot recover from a rung that does not work.

    // Speed at which the rung floor was set.
    // A refusal is evidence about the conditions it happened in, NOT about the whole descent, and this is what lets the floor expire once those conditions have gone.
    // Rung index a back-off has already been attempted from, so a failed attempt is not repeated. -1 means none tried yet.

    // Refusals tolerated before undoing a node step.
    // Long enough that one awkward cycle does not trigger it, short enough that the vehicle is not open loop for long: at a 0.1 s cadence this is half a second.
    private const int RefusalsBeforeBackOff = 5;

    // Refusals after which the plan is abandoned and cold-started again.
    // Well past the back-off threshold, so the cheaper remedy is tried first, but far short of the ~100 consecutive refusals seen in flight log 20260807-093052.
    private const int RefusalsBeforeRestart = 15;

    // Drift past which the warm seed has stopped being worth having and a cold restart is the cheaper option.
    // Taken as the larger of this and 5% of altitude, so it scales with how much room there is: 20 m matters at 100 m and is noise at 2 km.
    private const double ColdRestartDriftM = 20.0;

    private static double SixDofRestartDriftLimit(double heightM)
        => Math.Max(ColdRestartDriftM, 0.05 * Math.Max(heightM, 1.0));

    // Seed the cold solve from a convex 3-DOF G-FOLD solve.
    //
    // OFF, because it was MEASURED not to help (Scvx.Console --seed).
    // The idea is sound in general - SCvx refines a reference rather than searching for one - but there is almost no headroom to win here: at the node counts now flown the straight-line seed already converges in 6 to 8 SCvx iterations and 130-260 ms total, so a seed costing 300-1000 ms to compute cannot pay for itself, and on several cases it made the first subproblem fail outright.
    //
    // Kept behind a flag with its test, because it should be revisited if cold-solve cost ever becomes the bottleneck again - at higher node counts, or from a much worse initial state, the balance would be different.

    // Spread the cold solve over frames instead of blocking on it.
    //
    // A blocking cold solve costs 130-280 ms in the sim thread's frame, which is a visible hitch.
    // SCvx is iterative and the solver keeps its state between calls, so the same work can be done one iteration per frame.
    // Measured, a flyable plan arrives in about three frames and the vehicle falls 1-6 m in the meantime - absorbed automatically, because each frame re-anchors at the measured state exactly as the warm loop does.
    // Gap between cold-solve iterations, in seconds.
    // At 0.25 s the handful of iterations a cold solve needs lands across about a second, as separate short hitches rather than one merged freeze.

    /// <summary>
    /// Step the node count down when the vehicle drops past a gate, carrying the
    /// current plan across by resampling it onto the new node count.
    ///
    /// A failed rebuild leaves the existing guidance untouched and simply retries at
    /// the next gate - losing the optimisation is survivable, losing the plan is not.
    /// </summary>
    private static void StepNodeGates(Vehicle vehicle, IParentBody parent, double3 siteCci,
                                      double[] x, double now)
    {
        // A rebuild on the worker: nothing moves until it lands (FinishNodeRebuild). Nor while a solve holds the worker: the rebuild goes there next (BeginRebuild), not onto this thread.
        if (NodeRebuildRunning || (_s.Worker != null && !_s.Worker.IsIdle))
            return;
        // RECOVERY.
        // A run of refusals means the vehicle is flying an ageing open-loop plan, and the commonest cause is a node step that landed on a count too coarse for the conditions - the flight log for 20260806-142450 shows a step to 5 nodes at 261 m taking the defect from 0.49 m to 390 m and refusing every re-solve thereafter.
        // One-way stepping cannot recover from that on its own, so step BACK UP one rung and refuse to go that coarse again for the rest of the run.
        // GateIndex > 0 IS A SEPARATE CONDITION FROM GateIndex > BackedOffTo, and both are needed.
        // The second asks "have we already backed off from this rung this run", and BackedOffTo starts at -1 meaning never - so at the FINEST rung (index 0) it reads 0 > -1, passes, and lets finer become -1.
        // NodeRungs is ordered finest-first, so index 0 is 50 nodes and there is nothing finer to step to; NodeRungs[-1] then throws while evaluating the argument to RebuildAt.
        //
        // GateIndex reaches 0 on the ordinary path - the ladder asking for 50 while the guidance already runs at 40 sets it there to record "already finer than asked" - after which the vehicle sits one refusal run away from the crash for the rest of the flight.
        // Four flights hit it (6dof-faults.log, gate=0 rungFloor=-1 every time); 20260821-093905 died at 360 m on five consecutive refusals of 1.1-1.2x tolerance, RefusalsBeforeBackOff being exactly 5.
        //
        // The guard also protects RungFloor below: with finer = -1 it was set to -1, which as an index floor means no rung is permitted at all, and would have silently disabled the node ladder for the rest of the run had the throw ever been swallowed rather than ending the flight.
        bool clarabel = ScvxUsesClarabel;
        if (_s.GateRungsClarabel != clarabel)
            ResetNodeLadderForBackend(clarabel);
        int[] rungs = ActiveNodeRungs();
        if (_s.GateIndex >= rungs.Length)
            _s.GateIndex = -1;

        if (_s.RefusalRun >= RefusalsBeforeBackOff && _s.GateIndex > 0
            && _s.GateIndex > _s.BackedOffTo)
        {
            int finer = _s.GateIndex - 1;
            // Record the attempt BEFORE trying, so a rebuild that fails is not retried every five cycles forever.
            // Flight log 20260807-093052 did exactly that: the same back-off to 25 nodes failed and was retried ~40 times, each one a full config build plus a failed cold solve, which is pure added cost on top of an already-failing loop.
            _s.BackedOffTo = _s.GateIndex;
            _s.RungFloor = Math.Min(_s.RungFloor, finer);
            _s.RungFloorSpeed = Math.Sqrt(x[3] * x[3] + x[4] * x[4] + x[5] * x[5]);
            _s.RefusalRun = 0;

            bool? backedOff = BeginRebuild(vehicle, parent, siteCci, x, now, rungs[finer], finer, backOff: true);
            if (backedOff.HasValue)
                EndBackOff(backedOff.Value, finer, x[2], now);
            return;
        }

        // Nodes needed to hold the target spacing at the CURRENT burn time.
        // Sigma is what sets spacing, and sigma counts down through the descent, so this falls naturally without reference to altitude at all - and it adapts to a fast entry or a slow one, which an altitude ladder cannot.
        double sigma = _s.Guidance.Sigma;
        if (sigma <= 0.0)
            return;

        int want0;
        if (clarabel)
        {
            // Under Clarabel, burn-only descent stays on TwoGridBurnNodes (15) because StepNodeGates runs only after ignition. A catch stays on TwoGridCoastNodes (25): at 15 the intervals of the final approach are 40-50 m long, against a corridor a few metres wide between the arms (CatchHoldsNodes).
            want0 = CatchHoldsNodes ? 0 : 1;
        }
        else
        {
            int ideal = (int)Math.Ceiling(sigma / Math.Max(NodeDtTargetNow, 0.05)) + 1;
            int snapped = MaxNodes;
            for (int i = rungs.Length - 1; i >= 0; i--)
                if (rungs[i] >= ideal) { snapped = rungs[i]; break; }
            snapped = Math.Clamp(snapped, MinNodes, MaxNodes);
            want0 = Array.IndexOf(rungs, snapped);
            if (want0 < 0)
                return;
        }
        // EXPIRE THE FLOOR WHEN THE CONDITIONS THAT SET IT HAVE GONE.
        //
        // A refused rung is evidence about the state it was refused in, not a fact about the descent.
        // Collocation defect follows how fast the state is changing, so a rung that could not hold 130 m/s at 92 degrees off vertical says nothing about the same rung at 34 m/s upright - and treating it as permanent pins the whole approach at a count it stopped needing.
        //
        // That is exactly what flight log 20260807-103232 did: one refusal at 1738 m fixed the floor at 25 nodes, and the run then flew all 18 s to touchdown at 25 while the ladder was asking for 20 and then 10, with defect margins of 24x to 92x on the gate and solves costing 75-330 ms that should have cost ~16 ms.
        // The user read that as being too coarse near the end; it was the opposite, and this is why.
        //
        // Speed rather than altitude, because speed is what the defect tracks.
        // A third off is a material change and cheap to re-test: the retry costs one refused reseed, and if conditions really have not eased it just sets the floor again at the new speed.
        double speedNow = Math.Sqrt(x[3] * x[3] + x[4] * x[4] + x[5] * x[5]);
        if (_s.RungFloor != int.MaxValue && speedNow < 0.67 * _s.RungFloorSpeed)
        {
            int refusedIdx = Math.Clamp(_s.RungFloor + 1, 0, rungs.Length - 1);
            SixDofLog.Event(_s, now,
                $"NODE FLOOR CLEARED at alt {x[2]:F0} m: speed {speedNow:F0} m/s is well below the "
                + $"{_s.RungFloorSpeed:F0} m/s that refused {rungs[refusedIdx]} nodes");
            _s.RungFloor = int.MaxValue;
            _s.BackedOffTo = -1;
        }

        // Never move coarser than a rung already shown to be unflyable in CURRENT conditions - see the expiry above.
        int want = Math.Min(want0, _s.RungFloor);
        if (want <= _s.GateIndex)
            return;
        int nodes = rungs[want];
        // A catch rebuilds at the same count once lit, so the coast's intervals (pinned at zero from ignition) come back to the burn: its 25 nodes, not 14 burn intervals.
        if (nodes >= _s.Guidance.Nodes && !(CatchHoldsNodes && nodes == _s.Guidance.Nodes && _s.Guidance.HasCoast && _s.Guidance.EngineLit))
        {
            _s.GateIndex = want;   // already at or below this count, nothing to do
            return;
        }

        bool? stepped = BeginRebuild(vehicle, parent, siteCci, x, now, nodes, want, backOff: false);
        if (stepped.HasValue)
            EndStep(stepped.Value, want, speedNow);
    }

    /// <summary>The ladder after a back-off rebuild to rung <paramref name="finer"/>, done in place or landed from the worker.</summary>
    private static void EndBackOff(bool ok, int finer, double altM, double now)
    {
        int[] rungs = ActiveNodeRungs();
        int prevNodes = _s.GateIndex >= 0 && _s.GateIndex < rungs.Length ? rungs[_s.GateIndex] : _s.Guidance?.Nodes ?? 0;
        int finerNodes = finer >= 0 && finer < rungs.Length ? rungs[finer] : _s.Guidance?.Nodes ?? 0;
        if (ok)
        {
            SixDofLog.Event(_s, now,
                $"NODE BACK-OFF at alt {altM:F0} m: {prevNodes} -> " +
                $"{finerNodes} nodes, and no coarser this run");
            _s.GateIndex = finer;
            _s.BackedOffTo = finer;
        }
        else
        {
            SixDofLog.Event(_s, now,
                $"NODE BACK-OFF at alt {altM:F0} m to {finerNodes} nodes FAILED; " +
                "not retrying - the node count is not what is wrong");
        }
    }

    /// <summary>The ladder after a step down to rung <paramref name="want"/>, done in place or landed from the worker; <paramref name="speed"/> is the craft's when the step was asked for.</summary>
    private static void EndStep(bool ok, int want, double speed)
    {
        if (ok)
        {
            _s.GateIndex = want;
            return;
        }

        // The step was refused, which means this rung is too coarse to produce a flyable plan for the trajectory actually being flown.
        // Remember that: the node-spacing target is a PROXY for collocation error, and how good a proxy it is depends on the manoeuvre.
        // Measured offline on gentle descents, 0.5-1 s spacing costs 0.02 m of defect; on the logged 81 m/s, 92-degrees-off-vertical entry the same spacing cost 1.13 m, twenty times more, because defect follows how fast the state is changing and not spacing alone.
        // Rather than retune a number that cannot be right for every case, let the rung floor record what this descent will actually take, and stop asking again.
        _s.RungFloor = Math.Min(_s.RungFloor, want - 1);
        _s.RungFloorSpeed = speed;
    }

    /// <summary>
    /// A node-count rebuild running on the solve worker (#226): what the ladder needs when it lands. The reseed (Ksa6DofGuidance.SeedFrom) starts the conic solver cold - its iterate cannot cross to another node count - and with RCS in the plan that ran to the iteration cap: 954 ms and 375 ms of the main thread at the 2026-11-20 16:53 booster's node steps, and the game fell to 0.77x real time through the burn. On the worker the craft flies the current plan meanwhile, as it does between re-solves.
    /// </summary>
    /// <param name="Why">Where the worker writes why a reseed was refused.</param>
    internal sealed record NodeRebuild(Ksa6DofGuidance Source, int Nodes, int NodesWas, double SigmaWas, int Want,
                                       bool BackOff, double Speed, double AltM, string[] Why, bool Clarabel);

    /// <summary>Whether a node-count rebuild of the guidance flying now is running on the worker.</summary>
    private static bool NodeRebuildRunning
        => _s.PendingNodeRebuild is { } pending && ReferenceEquals(pending.Source, _s.Guidance);

    /// <summary>
    /// Starts a rebuild at <paramref name="nodes"/>: prepared here (PrepareRebuild reads the craft), then reseeded on the solve worker where there is one, and taken by FinishNodeRebuild when it lands - null meanwhile. Without a worker, or with a solve still on it, as before: in place (RebuildAt), true or false.
    /// </summary>
    private static bool? BeginRebuild(Vehicle vehicle, IParentBody parent, double3 siteCci,
                                      double[] x, double now, int nodes, int want, bool backOff)
    {
        if (_s.Worker == null || !_s.Worker.IsIdle)
            return RebuildAt(vehicle, parent, siteCci, x, now, nodes);
        RebuildRequest req = PrepareRebuild(vehicle, parent, siteCci, x, now, nodes);
        if (req == null)
            return false;
        Ksa6DofGuidance from = _s.Guidance;
        var why = new string[1];
        if (!_s.Worker.TryDispatchRebuild((source, x0, t) => ApplyRebuild(req, source, x0, t, out why[0]), from, x, now))
            return RebuildAt(vehicle, parent, siteCci, x, now, nodes);
        _s.PendingNodeRebuild = new NodeRebuild(from, nodes, from.Nodes, from.Sigma, want, backOff,
                                                Math.Sqrt(x[3] * x[3] + x[4] * x[4] + x[5] * x[5]), x[2], why, ScvxUsesClarabel);
        return null;
    }

    /// <summary>
    /// A rebuild landed from the worker: the new guidance adopted (AdoptRebuild) and the ladder moved on, or the refusal logged and the rung floored, as a rebuild in place does. One for a guidance no longer flying - a restart, a new engagement or a disengage while it ran - is dropped.
    /// </summary>
    private static void FinishNodeRebuild(Ksa6DofSolveResult result, double now)
    {
        NodeRebuild pending = _s.PendingNodeRebuild;
        _s.PendingNodeRebuild = null;
        // A restart that reused the guidance (converging again) has dropped the plan the rebuild was seeded from.
        if (pending == null || _s.Converging || !ReferenceEquals(result.Source, pending.Source) || !ReferenceEquals(_s.Guidance, pending.Source))
        {
            result.Produced?.Dispose();
            return;
        }
        string why = result.Faulted ? result.Error : pending.Why[0] ?? result.Error;
        bool ok = AdoptRebuild(result.Ok && !result.Faulted ? result.Produced : null, why,
                               pending.Nodes, pending.NodesWas, pending.SigmaWas, pending.AltM, now);
        bool clarabel = ScvxUsesClarabel;
        if (pending.Clarabel != clarabel)
        {
            ResetNodeLadderForBackend(clarabel);
            return;
        }
        if (pending.BackOff)
            EndBackOff(ok, pending.Want, pending.AltM, now);
        else
            EndStep(ok, pending.Want, pending.Speed);
    }

    /// <summary>
    /// Everything a node-count rebuild needs, gathered from the live vehicle. Plain
    /// data: once this exists the rebuild touches no game state at all.
    ///
    /// The split exists because the two halves belong to different threads. Building
    /// the config reads the vehicle, its parts and the atmosphere, so it can only
    /// happen where KSA's state is safe to touch. Constructing the guidance and
    /// seeding it is arithmetic on arrays, and it is the expensive half - SeedFrom
    /// runs a full solve.
    /// </summary>
    private sealed record RebuildRequest(
        int Nodes, Scvx6DofConfig Cfg, Dynamics6Dof.Params Dyn, Ksa6DofInputs Inputs, double[] Xf,
        bool FixedTime);

    /// <summary>
    /// The GAME-THREAD half of a rebuild: read the vehicle and produce a request.
    /// Does no solving and mutates nothing, so a failure here costs only the node
    /// change.
    /// </summary>
    /// <param name="sizedOn">A catch probe's (TryDispatchStandbyCatchProbe): the problem sized as this guidance's is, so only the probe's seed differs - its sigma scale, and
    /// with it the burn-time bounds and the rate damping, and its state scales (XScale, the loose price on virtual control). Null for a rebuild of the plan's own.
    ///  WHY (2026-11-29 review of a0369ef8). Sized on the probe's 8 or 10 s seed and the hand-over state, the probe's problem was not the one the craft had been flying
    ///  (sized on a 15 s seed from 2 km), and it flew the rest of the coast: offline (--catch-flown, flown on the probe's own problem as the flight flies it) its warm
    ///  re-solves slid to 18-19 s burns lit at 450-480 m. The A/B that had shown 14 s flew the probe's plan on the standby's solver, whose re-solves never moved it.
    ///  AND ITS THRUST CEILING (2026-12-10 23:55): an ignition search's plan is put in on this guidance, whose re-solves have to hold it (CatchThrustReserve.BuildCeiling).</param>
    private static RebuildRequest PrepareRebuild(Vehicle vehicle, IParentBody parent,
                                                 double3 siteCci, double[] x, double now, int nodes, Ksa6DofGuidance sizedOn = null,
                                                 string purpose = null)
    {
        var xf = PlanEndState(x);

        double sigmaSeed = sizedOn != null ? sizedOn.SigmaScale : _s.Guidance.HasPlan ? SixDofSeedFloor : _s.SixDofEntrySigmaSeed;
        EnsureBoostbackAero(vehicle, parent);
        int coast = _s.SixDofCoastPending ? CoastIntervalsFor(nodes) : 0;
        if (!Ksa6DofSetup.TryBuild(vehicle, parent, siteCci, nodes, _s.SixDofTiltDeg,
                                   _s.SixDofThrottleFloor, sigmaSeed,
                                   _s.SixDofRateDampShare, _s.SixDofControlSmooth,
                                   SixDofProximalForBackend(),
                                   _s.SixDofGlideSlopeDeg, _s.SixDofVzEnabled && !CatchWaveOffClimbing ? _s.SixDofVzMaxMs : -1.0,
                                   x, xf,
                                   out Scvx6DofConfig cfg,
                                   out Dynamics6Dof.Params dyn, out _, LandingAccelLimitMs2,
                                   floorMargin: PlanFloorMarginFor(_s.SixDofStandby), aero: _s.Aero,
                                   keptRollFree: _s.Guidance.TerminalRollFree, bodyAero: _s.SixDofBodyAero,
                                   gimbalRateLimit: _s.SixDofGimbalRateLimit, rcs: PlanRcs(vehicle), rcsWeight: _s.SixDofRcsWeight, rateMaxDegS: _s.SixDofRateMaxDegS, changeWeight: _s.SixDofChangeWeight,
                                   coastIntervals: coast,
                                   scaleFrom: _s.SixDofCoastPending ? _s.SixDofCoastScaleState : null,
                                   momentLimiterPerPa: _s.MomentLimiterPerPa, torqueMargin: SixDofTorqueMarginNow, surfaceShare: _s.SixDofSurfaceShare,
                                   momentLimiterStiffnessPerPa: _s.MomentLimiterStiffnessPerPa,
                                   momentLimiterDampingPerPaMs: _s.MomentLimiterDampingPerPaMs,
                                   catchLayout: CatchLayoutNow(vehicle, parent),
                                   glideFunnelDeg: GlideFunnelDeg(), sideSpeedPerM: _s.SixDofSideSpeedPerM, lastSecondsSmooth: _s.SixDofLastSecondsSmooth,
                                   accelBiasUpMs2: PlanBiasUp(), endMassHint: PublishedEndMass(), descentFloor: !CatchWaveOffClimbing,
                                   xScale: sizedOn?.StateScale, reserveBrakeSpeedMs: ReserveBrake().SpeedMs, reserveBrakeMassKg: ReserveBrake().MassKg,
                                   sharedThrustShare: sizedOn?.PlanThrustShare ?? double.NaN,
                                   ignitionSearched: IgnitionSearchApplies, engineLit: ManualInputs(vehicle).EngineOn, aoaLimitDeg: AoaLimitDegNow(x, ManualInputs(vehicle).EngineOn),
                                   glideCatch: GlideCatchNow))
        {
            SixDofLog.Event(_s, now, $"{purpose ?? (sizedOn != null ? "CATCH PROBE" : "NODE REBUILD")} at {nodes} nodes rejected by TryBuild");
            return null;
        }

        Ksa6DofSetup.Inertia(vehicle, out double ixx, out double iyy, out double izz);
        return new RebuildRequest(nodes, cfg, dyn,
                                  new Ksa6DofInputs(_s.Guidance.AccelBias, ixx, iyy, izz).WithCatch(CatchCorridorNow(vehicle, parent, _s.SixDofStandby ? 1.0 : 0.0)), xf,
                                  _s.SixDofFixedTime);
    }

    /// <summary>
    /// The PURE half: construct the new guidance and carry the current plan across by
    /// resampling. Reads nothing but the request and the outgoing guidance, so this is
    /// the part that can move off the sim thread wholesale.
    ///
    /// Returns null and leaves the existing guidance untouched if the reseed fails -
    /// losing the node change is survivable, losing the plan is not.
    /// </summary>
    private static Ksa6DofGuidance ApplyRebuild(RebuildRequest req, Ksa6DofGuidance from,
                                                double[] x, double now)
        => ApplyRebuild(req, from, x, now, out _);

    /// <param name="why">Why the reseed was refused - the candidate's own error - or empty.</param>
    private static Ksa6DofGuidance ApplyRebuild(RebuildRequest req, Ksa6DofGuidance from,
                                                double[] x, double now, out string why)
    {
        Ksa6DofGuidance next = NewGuidance(req);
        bool ok = next.SeedFrom(from, x, now, targetAltM: req.Xf[2]);
        why = ok ? "" : next.Error;
        return ok ? next : null;
    }

    private static Ksa6DofGuidance NewGuidance(RebuildRequest req)
        => new(req.Cfg, req.Dyn) { FixedTime = req.FixedTime, Inputs = req.Inputs };

    /// <summary>
    /// Rebuild the guidance at a different node count, prepared and reseeded here, back to back: for a craft with no solve worker, and for the cold solve's retry at more nodes. The node ladder reseeds on the worker (BeginRebuild).
    /// </summary>
    private static bool RebuildAt(Vehicle vehicle, IParentBody parent, double3 siteCci,
                                  double[] x, double now, int nodes)
    {
        RebuildRequest req = PrepareRebuild(vehicle, parent, siteCci, x, now, nodes);
        if (req == null)
            return false;

        double sigmaWas = _s.Guidance.Sigma;
        Ksa6DofGuidance next = ApplyRebuild(req, _s.Guidance, x, now, out string why);
        return AdoptRebuild(next, why, nodes, _s.Guidance.Nodes, sigmaWas, x[2], now);
    }

    /// <summary>A reseeded guidance flown from now on, or the refusal logged and the current one kept: shared by a rebuild in place and one landed from the worker.</summary>
    private static bool AdoptRebuild(Ksa6DofGuidance next, string why, int nodes, int nodesWas, double sigmaWas,
                                     double altM, double now)
    {
        if (next == null)
        {
            SixDofLog.Event(_s, now, $"NODE STEP at alt {altM:F0} m FAILED to reseed at {nodes} " +
                                 $"nodes - staying at {nodesWas}: {why}");
            return false;
        }

        SixDofLog.Event(_s, now, $"NODE STEP at alt {altM:F0} m: {nodesWas} -> {nodes} nodes " +
                             $"(sigma {sigmaWas:F1} s -> dt {sigmaWas / Math.Max(nodes - 1, 1):F2} s, " +
                             $"defect {next.DefectText})");
        Ksa6DofGuidance previous = _s.Guidance;
        _s.Guidance = next;
        _s.LastReplan = now;
        if (!ReferenceEquals(previous, next) && (_s.Worker == null || _s.Worker.IsIdle))
            previous?.Dispose();
        return true;
    }

    private static bool RebuildUnplannedColdAt(Vehicle vehicle, IParentBody parent, double3 siteCci,
                                               double[] x, double now, int nodes)
    {
        RebuildRequest req = PrepareRebuild(vehicle, parent, siteCci, x, now, nodes);
        if (req == null)
            return false;

        Ksa6DofGuidance previous = _s.Guidance;
        _s.Guidance = NewGuidance(req);
        _s.LastReplan = now;
        if (_s.Worker == null || _s.Worker.IsIdle)
            previous?.Dispose();
        SixDofLog.Event(_s, now, $"COLD NODE STEP at alt {x[2]:F0} m: {nodes} nodes without a prior plan");
        return true;
    }

    /// <summary>
    /// What happens after a solve lands, whichever thread produced it. Shared on
    /// purpose: two copies of this would drift, and the A/B toggle is only worth
    /// having if both sides are otherwise identical.
    /// </summary>
    private static void OnSolveSucceeded(double now, double[] x)
    {
        _s.LastReplan = now;
        _s.Error = "";
        _s.SolveOk = true;
        _s.RefusalRun = 0;
        // Worth an event, not just a column: this fires exactly once per real sign flip - the plan is stored on the vehicle's branch afterwards, so the next cycle finds nothing to do - and before the fix each one cost fifteen refusals and a cold restart.
        if (_s.Guidance.LastBranchFlips > 0)
            SixDofLog.Event(_s, now,
                $"QUATERNION BRANCH FLIP at alt {x[2]:F0} m: re-expressed " +
                $"{_s.Guidance.LastBranchFlips} of {_s.Guidance.Nodes - 1} plan nodes onto the " +
                "vehicle's branch (q and -q are the same rotation; the defect is not)");
        SixDofLog.PlanSnapshot(_s, now, _s.Guidance.Published);
    }

    private static void OnSolveRefused(double now, string error)
    {
        _s.DiagError("re-solve failed: " + error);
        _s.SolveOk = false;
        _s.RefusalRun++;
        // Every refusal, with its reason and the last SCvx iteration, so a truncated subproblem can be told apart from a rejected step.
        // A refused re-solve silently leaves the vehicle on a stale open-loop plan, so a run of these in the event log is the signature to look for first.
        string attempt = _s.Guidance.LastIterations > 0
            ? " " + DescribeLastIteration(_s.Worker?.LastSolveMs ?? _s.Guidance.LastSolveMs)
            : "";
        SixDofLog.Event(_s, now, "RE-SOLVE REFUSED: " + error + attempt);
    }

    // The last SCvx iteration of the current guidance, for the event log. A failed subproblem carries the native solver's reason, which tells a truncated solve from an infeasible one.
    private static string DescribeLastIteration(double jobMs = double.NaN)
    {
        ScvxIteration last = _s.Guidance.LastIteration;
        return $"[subproblem {last.Solved}, step {last.Accepted}, rho {last.Rho:G3}, " +
               $"TRUST {last.TrustRegion:G3}, ADMM {last.SolverIterations}/" +
               $"{_s.Guidance.SubproblemIterationCap}, ITERATION {last.ElapsedMs:F0} ms" +
               (double.IsNaN(jobMs) ? "" : $", JOB {jobMs:F0} ms") +
               (last.Solved ? "]" : $", {_s.Guidance.LastSubproblemFailure}]");
    }

    // A/B TOGGLE.
    // The synchronous path is kept in full rather than removed, because every real bug this feature has produced was found in a flight log, and being able to switch back mid-descent is worth more than the duplicated branch costs.

    /// <summary>
    /// True when it is safe to touch the guidance object from the sim thread: solve on
    /// it, rebuild it, or replace it. While a solve is in flight the worker owns it
    /// outright - only Published and Inputs may be crossed, and both are immutable.
    /// </summary>
    private static bool GuidanceIdle => _s.Idle;

    // Set by the cadence gate so a row can say whether THIS cycle re-solved, rather than only reporting the last solve's result forever.
    // Without that distinction a run of refusals is indistinguishable from a run of cycles that simply were not due to solve.

    private static void LogCycle(Vehicle vehicle, IParentBody parent, double3 siteCci,
                                 double[] x, double now, double thrustN, double capability,
                                 double throttle, double3 torqueModel, double ambientPa)
    {
        if (!SixDofLog.Enabled)
            return;
        // A LOG NEVER FAULTS THE FLIGHT: an exception in a readout reached Step6Dof's fault handler, which restarted touchdown guidance 54 m up with no plan (2026-11-28, LastDefectRaw). It goes to the fault log once a touchdown and the row is dropped.
        try
        {
            LogCycleRow(vehicle, parent, siteCci, x, now, thrustN, capability, throttle, torqueModel, ambientPa);
        }
        catch (Exception e)
        {
            if (!_s.SixDofLogFaulted)
            {
                _s.SixDofLogFaulted = true;
                LogSixDofFault(vehicle, e);
            }
        }
    }

    private static void LogCycleRow(Vehicle vehicle, IParentBody parent, double3 siteCci,
                                    double[] x, double now, double thrustN, double capability,
                                    double throttle, double3 torqueModel, double ambientPa)
    {

        double g = parent.Mu / (siteCci.Length() * siteCci.Length());
        double mass = vehicle.TotalMass;
        double weight = Math.Max(mass * g, 1.0);
        double altToGo = x[2] - _s.SixDofTargetComAltM;
        double descent = -x[5];
        double netDecel = (capability / weight - 1.0) * g;
        double stopDist = descent > 0.0 && netDecel > 0.01
            ? descent * descent / (2.0 * netDecel)
            : 0.0;

        // Signed distance outside the glideslope cone, same convention the solver enforces: positive means outside.
        double glideViol = 0.0;
        if (_s.SixDofGlideSlopeDeg > 0.0)
            glideViol = Math.Sqrt(x[0] * x[0] + x[1] * x[1]) - Scvx6DofConfig.Radius(_s.SixDofGlideSlopeDeg,
                Ksa6DofSetup.LastGlideFunnelHeightsM, Ksa6DofSetup.LastGlideFunnelHalfAngleDeg, x[2] - _s.SixDofTargetComAltM);

        double r22 = 1.0 - 2.0 * (x[7] * x[7] + x[8] * x[8]);
        TvcAllocationResult a = KsaGimbalControl.Diagnostics(vehicle)?.LastAllocation ?? default;
        KsaGimbalControl.GimbalTrace? gimbal = KsaGimbalControl.Diagnostics(vehicle)?.Trace;
        KsaRcsTorqueControl.Report rcs = KsaRcsTorqueControl.Last(vehicle);

        AttitudeFeedback6Dof.Result fb = _s.Guidance.AttitudeCorrection;
        var row = new SixDofLog.CycleRow
        {
            T = now, Alt = x[2],
            Rx = x[0], Ry = x[1], Rz = x[2], Vx = x[3], Vy = x[4], Vz = x[5],
            Qw = x[6], Qx = x[7], Qy = x[8], Qz = x[9],
            TiltDeg = Math.Acos(Math.Clamp(r22, -1.0, 1.0)) * 180.0 / Math.PI,
            Wx = x[10], Wy = x[11], Wz = x[12], Mass = x[13],
            Solved = _s.DidSolve && _s.SolveOk,
            Status = _s.DidSolve ? _s.Guidance.Status.ToString() : "(NO SOLVE THIS CYCLE)",
            ScvxIters = _s.Guidance.LastIterations, Accepted = _s.Guidance.AcceptedSteps,
            SolveMs = _s.Guidance.LastSolveMs, Admm = _s.Guidance.LastAdmmIterations,
            DefectM = _s.Guidance.LastDefectM, DefectLimitM = _s.Guidance.MaxDefectM,
            DefectChan = _s.Guidance.LastDefectChannelName, DefectGroup = _s.Guidance.LastDefectGroup,
            DefectRaw = _s.Guidance.LastDefectRaw, DefectNode = _s.Guidance.LastDefectNode,
            GatedRatio = _s.Guidance.LastGatedRatio,
            GatedRaw = _s.Guidance.LastGatedRaw,
            GatedTolerance = _s.Guidance.LastGatedTolerance,
            GatedDefectChan = _s.Guidance.LastGatedDefectChannelName,
            GatedDefectNode = _s.Guidance.LastGatedDefectNode,
            CommitIntervals = _s.Guidance.LastCommitIntervals,
            QFlips = _s.Guidance.LastBranchFlips,
            AnchorM = _s.Guidance.AnchorOffsetM,
            // MeasureDrift ran earlier in this same step (see the cold-restart branch), so this is the value that decision was actually taken on rather than a second, slightly different measurement of the same thing.
            DriftM = _s.Guidance.PlanDriftM,
            DriftLimitM = Math.Max(ColdRestartDriftM, 0.05 * Math.Max(x[2], 1.0)),
            SeedShift = _s.Guidance.LastSeedShift,
            TrStart = _s.Guidance.LastTrustRegionStart,
            TrEnd = _s.Guidance.TrustRegionNow,
            TrMin = _s.Guidance.TrustRegionMin,
            FellBack = _s.Guidance.FellBack, Escalations = _s.Guidance.Escalations,
            Nodes = _s.Guidance.Nodes, Sigma = _s.Guidance.Sigma, PlanElapsed = _s.Guidance.PlanElapsed,
            ThrustDemandN = thrustN, CapabilityN = capability, Throttle = throttle,
            Saturated = _s.ThrustSaturated,
            TauX = torqueModel.X, TauY = torqueModel.Y, TauZ = torqueModel.Z,
            AllocX = a.AchievedTorque.X, AllocY = a.AchievedTorque.Y, AllocZ = a.AchievedTorque.Z,
            AllocSat = a.SaturationScale,
            AllocRoll = a.WeakAxisScale,
            GimCmdY = gimbal?.CmdY ?? double.NaN, GimCmdZ = gimbal?.CmdZ ?? double.NaN,
            GimAngY = gimbal?.AngleY ?? double.NaN, GimAngZ = gimbal?.AngleZ ?? double.NaN,
            GimRateY = gimbal?.RateY ?? double.NaN, GimRateZ = gimbal?.RateZ ?? double.NaN,
            GimMaxDeg = gimbal?.MaxAngleDeg ?? double.NaN, GimSlewPerS = gimbal?.SlewPerS ?? double.NaN,
            GimThrustN = gimbal?.ThrustN ?? double.NaN, GimCount = gimbal?.Count ?? 0,
            RcsX = _s.Guidance.RcsTorqueModel.X, RcsY = _s.Guidance.RcsTorqueModel.Y, RcsZ = _s.Guidance.RcsTorqueModel.Z,
            RcsGivenX = rcs.GivenNm.X, RcsGivenY = rcs.GivenNm.Y, RcsGivenZ = rcs.GivenNm.Z,
            RcsShortNm = rcs.ShortfallNm, RcsForceN = rcs.ForceN.Length(), RcsFlowKgS = rcs.FlowKgS, RcsFiring = rcs.Firing,
            RcsReached = KsaRcsTorqueControl.Reached(vehicle),
            Twr = capability / weight, TwrMin = _s.SixDofThrottleFloor * capability / weight,
            AmbientPa = ambientPa,
            AltToGo = altToGo, DescentRate = descent, StopDistM = stopDist,
            GlideViolM = glideViol,
            BiasX = _s.Guidance.AccelBias.X, BiasY = _s.Guidance.AccelBias.Y, BiasZ = _s.Guidance.AccelBias.Z,
            TrackPosM = _s.Guidance.TrackingError.PositionM, TrackVelMs = _s.Guidance.TrackingError.VelocityMs,
            TrackThrustN = _s.Guidance.TrackingError.ThrustN,
            VcVelMs = _s.Guidance.PricingVelocityMs,
            AttErrDeg = fb.AttitudeErrorDeg, RateErrDegS = fb.RateErrorDegS,
            FbWantX = fb.Wanted.X, FbWantY = fb.Wanted.Y, FbWantZ = fb.Wanted.Z,
            FbGimX = fb.Gimbal.X, FbGimY = fb.Gimbal.Y, FbGimZ = fb.Gimbal.Z,
            FbRcsX = fb.Rcs.X, FbRcsY = fb.Rcs.Y, FbRcsZ = fb.Rcs.Z, FbShortNm = fb.ShortNm,
            ToContact = _s.SixDofToContact, LegsM = LegsHeightM(vehicle, _s), CutShortM = _s.CutSup.ShortfallM, CutAction = _s.CutSupAction.ToString(),
            LatencyS = _s.SolveLatencyLastS, LeadS = _s.SolveDispatchLeadS,
            Error = _s.Error,
        };
        SixDofLog.Cycle(_s, row);
        _s.DidSolve = false;
    }

    // Acceleration-bias estimator state. Reset on engage.

    /// <summary>
    /// Estimate the acceleration the model does NOT account for, and hand it to the
    /// solver as a gravity offset.
    ///
    /// residual = measured acceleration - (delivered thrust / m + modelled gravity)
    ///
    /// Everything unmodelled lands here together - a mis-set gravity, a thrust
    /// calibration error, aerodynamic drag - which is the point: the correction does
    /// not need to know which. It also tracks drag DOWN as speed comes off, instead
    /// of assuming a fixed penalty.
    ///
    /// Three guards, none of them decoration:
    ///   - a time constant, because a one-frame velocity difference is mostly noise
    ///     and feeding that into the plan would make the trajectory jitter;
    ///   - a clamp, so a physics glitch or a stage separation cannot hand the solver
    ///     an absurd gravity and make every subsequent plan nonsense;
    ///   - a dt window, since the first cycle after engage has no previous sample and
    ///     a paused or warped frame produces a meaningless one.
    /// </summary>
    private static void UpdateAccelBias(double[] x, double now, double thrustDelivered, double3? thrustDirModel = null, double3 rcsForceModel = default, double[] flownFinDeg = null)
    {
        if (_s.Guidance == null)
            return;
        if (!_s.SixDofBiasEnabled)
        {
            _s.Guidance.Inputs = _s.Guidance.Inputs.WithBias(default);
            return;
        }

        double dt = now - _s.PrevT;
        if (_s.PrevV == null || dt < 1e-3 || dt > 0.5)
        {
            _s.PrevV = [x[3], x[4], x[5]];
            _s.PrevT = now;
            return;
        }

        // Measured acceleration, site frame.
        double ax = (x[3] - _s.PrevV[0]) / dt;
        double ay = (x[4] - _s.PrevV[1]) / dt;
        double az = (x[5] - _s.PrevV[2]) / dt;
        _s.PrevV = [x[3], x[4], x[5]];
        _s.PrevT = now;

        // Modelled acceleration: thrust along the body +Z axis, the model's own drag and lift, plus the gravity the config was built with (NOT the biased value, or the estimate feeds itself). With the aerodynamics in the model the bias is only what it misses, not the whole of the drag.
        double qw = x[6], qx = x[7], qy = x[8], qz = x[9];
        double zx = 2.0 * (qx * qz + qw * qy);
        double zy = 2.0 * (qy * qz - qw * qx);
        double zz = 1.0 - 2.0 * (qx * qx + qy * qy);
        // ALONG WHERE THE GIMBALS POINT THE THRUST, model body axes (KsaGimbalControl.Slot.ThrustDirAsmb), rotated into the site frame: the plan models the gimbal's sideways thrust (tdx, tdy), so the estimate must not learn it as a missing force. Along the body axis it did, and on the 2026-11-27 Starship landings 1.6-2.0 m/s^2 of the gimbal's own push to stand the ship up went into every late plan's gravity, 2 s late - phantom sideways braking the plans relied on. AFC_X_BIAS_AXIAL=1 takes the body axis again, for comparison.
        if (thrustDirModel is double3 d && !BiasAxialOnly)
        {
            zx = (1.0 - 2.0 * (qy * qy + qz * qz)) * d.X + 2.0 * (qx * qy - qw * qz) * d.Y + 2.0 * (qx * qz + qw * qy) * d.Z;
            zy = 2.0 * (qx * qy + qw * qz) * d.X + (1.0 - 2.0 * (qx * qx + qz * qz)) * d.Y + 2.0 * (qy * qz - qw * qx) * d.Z;
            zz = 2.0 * (qx * qz - qw * qy) * d.X + 2.0 * (qy * qz + qw * qx) * d.Y + (1.0 - 2.0 * (qx * qx + qy * qy)) * d.Z;
        }
        double m = Math.Max(x[13], 1.0);
        double3 g0 = _s.Guidance.BaseGravity;

        // THE AIR FORCE WITH THE FINS WHERE THEY ARE (FlownFinDeg): the plan models each fin's force at its deflection, so taken at rest the flaps' force was learnt again (2026-11-28 audit). AFC_X_BIAS_FINS_REST=1 takes it at rest, for comparison.
        double3 aero = _s.Guidance.ModelAeroAccel(x, BiasFinsRest || flownFinDeg == null ? default : flownFinDeg);
        // THE RCS FORCE THE PLAN MODELS, model body axes (RcsForceModel), rotated into the site frame: the plan carries it (Dynamics6Dof's RCS force per N m), so, like the gimbals' sideways thrust, the estimate must not learn it as a missing force (2026-11-27 review). AFC_X_BIAS_NO_RCS=1 leaves it out, for comparison.
        double3 f = BiasNoRcs ? default : rcsForceModel;
        double fx = (1.0 - 2.0 * (qy * qy + qz * qz)) * f.X + 2.0 * (qx * qy - qw * qz) * f.Y + 2.0 * (qx * qz + qw * qy) * f.Z;
        double fy = 2.0 * (qx * qy + qw * qz) * f.X + (1.0 - 2.0 * (qx * qx + qz * qz)) * f.Y + 2.0 * (qy * qz - qw * qx) * f.Z;
        double fz = 2.0 * (qx * qz - qw * qy) * f.X + 2.0 * (qy * qz + qw * qx) * f.Y + (1.0 - 2.0 * (qx * qx + qy * qy)) * f.Z;
        double rx = ax - (thrustDelivered / m * zx + fx / m + g0.X + aero.X);
        double ry = ay - (thrustDelivered / m * zy + fy / m + g0.Y + aero.Y);
        double rz = az - (thrustDelivered / m * zz + fz / m + g0.Z + aero.Z);

        // ~2 s time constant at a 0.02 s step: slow enough to ignore per-frame noise, fast enough to follow drag falling away through the descent.
        double alpha = Math.Clamp(dt / 2.0, 0.0, 1.0);
        _s.Bias = new double3(
            _s.Bias.X + alpha * (rx - _s.Bias.X),
            _s.Bias.Y + alpha * (ry - _s.Bias.Y),
            _s.Bias.Z + alpha * (rz - _s.Bias.Z));

        const double Limit = 5.0;
        // PUBLISHED, not applied.
        // The guidance folds it into the model at the entry to its next solve and not before, so a solve already running keeps the model it started with.
        // See Ksa6DofInputs.
        _s.Guidance.Inputs = _s.Guidance.Inputs.WithBias(new double3(
            Math.Clamp(_s.Bias.X, -Limit, Limit),
            Math.Clamp(_s.Bias.Y, -Limit, Limit),
            Math.Clamp(_s.Bias.Z, -Limit, Limit)));
    }

    /// <summary>
    /// Terminal attitude: UPRIGHT, at whatever yaw the vehicle already has.
    ///
    /// This used to be the identity quaternion, which pins the yaw as well - and yaw
    /// about the thrust axis is the one attitude degree of freedom a landing does not
    /// care about. Pinning it is not free: it is a ROLL in the model's body frame,
    /// the axis with by far the least authority, since roll comes only from the
    /// off-axis vernier gimbals (measured ~700x weaker than pitch/yaw on this
    /// vehicle). A vehicle that happens to be yawed 180 degrees - which is exactly
    /// what the flight logs show, qw ~ 0 and qz ~ -1 - is then required to perform a
    /// 180 degree roll on its weakest axis for no reason at all, and the optimiser
    /// spends real control authority and real trajectory shape doing it. Measured
    /// offline on the logged state, that alone turns a 1 degree bearing sweep into 26.
    ///
    /// Keeping the current yaw means levelling out is the ONLY attitude work left.
    /// Projecting q onto (w, 0, 0, z) and renormalising is exactly "same yaw, no
    /// tilt": the x and y components ARE the tilt.
    /// </summary>
    private static void TerminalAttitude(double[] x, double[] xf)
    {
        // A CATCH lays the craft's fitting line along the catch's line: upright at that heading, rather than at the craft's own (CatchTerminalYaw).
        if (CatchTerminalYaw(x, out double catchYaw))
        {
            double cw = Math.Cos(0.5 * catchYaw), cz = Math.Sin(0.5 * catchYaw);
            // The same hemisphere as the present attitude, so the plan does not take the long way round.
            double side = cw * x[6] + cz * x[9] < 0.0 ? -1.0 : 1.0;
            xf[6] = side * cw; xf[7] = 0.0; xf[8] = 0.0; xf[9] = side * cz;
            return;
        }
        // THE GLIDE'S ROLL. A returning booster that rolled to its least rolling moment in the glide (UpdateGlideRoll) lands with its wings there, rather than wherever it happens to be when each plan is made: upright, model x (the body's y, the held wing axis) along the wing direction's horizontal part.
        if (_s.ThreeDofLeastRollMoment && _s.GlideWingSite.Length() > 0.5)
        {
            var wing = new double3(_s.GlideWingSite.X, _s.GlideWingSite.Y, 0.0);
            if (wing.Length() > 0.1)
            {
                double3 mx = double3.Normalize(wing), mz = new double3(0.0, 0.0, 1.0);
                double3 my = double3.Cross(mz, mx);
                KsaFrameBridge.MatrixToQuat(mx, my, mz, out double tw, out double tx, out double ty, out double tz);
                // The same hemisphere as the present attitude, so the plan does not take the long way round.
                double dot = tw * x[6] + tx * x[7] + ty * x[8] + tz * x[9];
                double sign = dot < 0.0 ? -1.0 : 1.0;
                xf[6] = sign * tw; xf[7] = sign * tx; xf[8] = sign * ty; xf[9] = sign * tz;
                return;
            }
        }
        double qw = x[6], qz = x[9];
        double m = Math.Sqrt(qw * qw + qz * qz);
        if (m < 1e-9)
        {
            // Tilted a full 180 degrees, so there is no yaw to preserve.
            // Identity is as good an answer as any and keeps the quaternion a unit.
            xf[6] = 1.0; xf[7] = xf[8] = xf[9] = 0.0;
            return;
        }
        xf[6] = qw / m;
        xf[7] = 0.0;
        xf[8] = 0.0;
        xf[9] = qz / m;
    }

    /// <summary>
    /// ENGAGE 6-DOF. A helper and not a bare `_s.EngagePending = true`, because there are
    /// several commit points for this, and a bare flag at each would release nothing at
    /// all - see ClaimVehicle.
    ///
    /// The flag itself is still only a REQUEST. Engaging runs a cold solve, which
    /// belongs on the sim thread rather than in a draw; the claim is what can and must
    /// happen here, so that whatever was flying the vehicle stops on this frame rather
    /// than getting one more step in before the cold solve lands. Its attitude command
    /// stays held until the first plan can steer, see ApplyAutopilot.
    /// </summary>
    /// <param name="sigmaSeed">The burn time to seed the cold solve with, when the caller knows it better than the configured seed does: the 3-DOF's time to go.</param>
    /// <param name="tookBurn">The caller is another mode handing over its lit burn; see VehicleAutopilotState.SixDofTookBurn.</param>
    private static void Engage6Dof(Vehicle vehicle, bool fromBrakingBurn = false, double sigmaSeed = double.NaN, bool tookBurn = false)
    {
        _s.SixDofEntryBlendStart = double.NaN;
        _s.SixDofTookBurn = tookBurn || fromBrakingBurn;
        _s.UseSixDofLanding = true;
        _s.SixDofNoPlanLaw = false;
        double seed = _s.SixDofSigmaSeed;
        if (fromBrakingBurn && double.IsFinite(_s.Upfg.Tgo))
            seed = Math.Max(seed, _s.Upfg.Tgo);
        if (double.IsFinite(sigmaSeed) && sigmaSeed > 0.0)
            seed = sigmaSeed;
        // A standby already has its guidance, built on its own seed, and the plans it has published; the step promotes it rather than starting again (see SixDofStandby.cs).
        bool standby = _s.SixDofStandby;
        if (!standby)
            _s.SixDofEntrySigmaSeed = seed;
        ClaimVehicle(GuidanceMode.SixDof, vehicle);
        _s.SixDofFromBrakingBurn = fromBrakingBurn;
        if (!standby)
        {
            _s.SixDofLastPublishedPlan = null;
        }
        _s.EngagePending = true;
    }

    private static void Disengage6Dof(Vehicle vehicle, bool cutEngine = true)
    {
        ReportLogStop(SixDofLog.Stop(_s));
        _s.Active = false;
        _s.EngagePending = false;
        _s.Converging = false;
        _s.SixDofConvergingSince = double.NaN;
        _s.PendingNodeRebuild = null;
        _s.CatchIgnitionHolding = false;
        // THE OFF-ARMS RE-SOLVE ENDS WITH THE GUIDANCE (2026-12-06 review, P5): it belongs to the guidance that was flying it. Left set across a disengage with the aim
        //  standing, the next engage of the same catch would start under it: the keep-lit no-plan law, the catch's miss and stall rules skipped (NoPlanNearGround).
        _s.CatchOffArmsSolving = _s.CatchOffArmsFlying = _s.CatchOffArmsColdPending = false;
        _s.CatchOffArmsFlyEndAt = double.NaN;
        StopIgnitionSearch();
        // The touchdown experiments say themselves again on the next flight's first act (TouchdownSwitches).
        TouchdownSwitches.NewFlight();
        _standbyKeptPlan = null;
        CancelStandbyCatchProbe();
        _s.CatchStandbyProbeRunning = false;
        _s.CatchStandbyProbeSeedNext = 0;
        _s.SixDofEntryBlendStart = double.NaN;
        _s.SixDofRestartOpenLoop = false;
        _s.SixDofStandby = false;
        _s.SixDofFromBrakingBurn = false;
        _s.SixDofLastPublishedPlan = null;
        _s.SixDofCoastPending = false;
        _s.ThreeDofGlideHandoff = null;

        // CLEAR THE REFERENCE FIRST, then stop the worker.
        // If stopping ever throws, the mod must still end up disengaged: leaving a live _s.Worker behind means the next engage builds a second one and the first keeps solving into an orphan.
        // Disengage is also reached from the ImGui draw, so nothing here may block or throw - see Ksa6DofSolveWorker.Dispose.
        Ksa6DofSolveWorker worker = _s.Worker;
        Ksa6DofGuidance guidance = _s.Guidance;
        _s.Worker = null;
        _s.Guidance = null;
        bool guidanceOwned = worker == null;
        try
        {
            if (worker != null)
            {
                guidanceOwned = worker.TryStopWhenIdle();
                if (!guidanceOwned)
                    worker.Dispose();
            }
        }
        catch { /* disengaging must always succeed */ }
        if (guidanceOwned)
            try { guidance?.Dispose(); } catch { /* disengaging must always succeed */ }
        KsaGimbalControl.Disengage(vehicle);
        KsaRcsTorqueControl.Release(vehicle);
        ReleaseTouchdownFins(vehicle);
        // This also runs from the UI, so queue the engine cut for the next vehicle step.
        if (vehicle != null && cutEngine && _s.ControlAcquired)
            _s.LandingCutPending = true;
        if (!cutEngine)
            _s.ReleaseWithoutEngineCut = true;
    }

    // The TUNE page can enable telemetry after guidance engages.
    // Start a run at that click and capture the current plan, so the next solve has a reference in the CSV.
    private static void SetSixDofLogging(Vehicle vehicle, bool enabled)
    {
        _s.SixDofLogging = enabled;
        if (!enabled)
        {
            if (ReferenceEquals(SixDofLog.Owner, _s))
                ReportLogStop(SixDofLog.Stop(_s));
            return;
        }
        if (!_s.Active || SixDofLog.Enabled)
            return;
        if (!SixDofLog.Start(_s, vehicle.ToString(), vehicle.Orbit.Parent.ToString()))
            return;
        double now = SimNow();
        SixDofLog.Event(_s, now, "LOGGING ENABLED DURING FLIGHT");
        Ksa6DofPlan plan = _s.Guidance?.Published;
        if (plan != null)
            SixDofLog.PlanSnapshot(_s, now, plan);
    }

    // Once a second, so a cold solve of a few seconds leaves a readable trail of where the craft was while no plan steered it.
    private const double SixDofConvergenceLogIntervalS = 1.0;

    private static void LogSixDofConvergence(Vehicle vehicle, double[] state, double now)
    {
        if ((!GuidanceLog.Enabled && !SixDofLog.Enabled)
            || now - _s.LastGuidanceLogTime < SixDofConvergenceLogIntervalS)
            return;
        _s.LastGuidanceLogTime = now;
        ref ManualControlInputs inputs = ref ManualInputs(vehicle);
        double range = Math.Sqrt(state[0] * state[0] + state[1] * state[1]);
        double horizontalSpeed = Math.Sqrt(state[3] * state[3] + state[4] * state[4]);
        string line = $"Touchdown guidance cold solve: altitude {state[2]:F1} m, site range {range:F1} m, "
            + $"horizontal speed {horizontalSpeed:F1} m/s, sink {-state[5]:F1} m/s, "
            + $"engine {inputs.EngineOn}, throttle {inputs.EngineThrottle:F3}, cold frames {_s.ColdFrames}, status {_s.Error}";
        if (GuidanceIdle && _s.Guidance.LastIterations > 0)
            line += " " + DescribeLastIteration();
        if (GuidanceLog.Enabled)
            GuidanceLog.Debug(vehicle, line);
        SixDofLog.Event(_s, now, line);
    }

    // ---- Execute (runs from the PrepareWorker prefix, never the draw) ----
    //
    // Draw-time writes to the flight computer or _manualControlInputs are erased one frame later, so the page only sets flags and every command is issued here.
    internal static void Step6Dof(Vehicle vehicle)
    {
        Use(vehicle);

        // Caught here rather than left to Mod's prefix handler, which logs and swallows - for an engage failure that is indistinguishable from the button doing nothing at all.
        try
        {
            Step6DofCore(vehicle);
        }
        catch (Exception e)
        {
            // The MESSAGE alone is not a diagnosis.
            // "Index was outside the bounds of the array" names neither the array nor the line, and this catch then disengages - so by the time anyone looks, the state that produced it is gone.
            // The full exception goes to a file that always exists, with enough surrounding state to tell which of the several paths through a step was running when it threw.
            LogSixDofFault(vehicle, e);
            _s.EngagePending = false;
            if (!RestartAfterFault(vehicle, "TOUCHDOWN STOPPED: FAULT", "TOUCHDOWN STEP FAILED: " + e.Message))
            {
                EndTouchdownBadly(vehicle, "TOUCHDOWN STOPPED: FAULT", "TOUCHDOWN STEP FAILED: " + e.Message);
                Disengage6Dof(vehicle);
            }
        }
    }

    /// <summary>
    /// Records a 6-DOF fault with its stack, unconditionally - not via SixDofLog,
    /// which only runs when telemetry is switched on, and not via Console.Error, which
    /// under StarMap goes nowhere anyone can read.
    /// </summary>
    private static void LogSixDofFault(Vehicle vehicle, Exception e)
    {
        try
        {
            Ksa6DofGuidance g = _s.Guidance;
            string ctx =
                $"active={_s.Active} converging={_s.Converging} threaded={_s.SixDofThreaded} " +
                $"pending={_s.EngagePending} busy={(_s.Worker != null && _s.Worker.IsBusy)} " +
                $"gate={_s.GateIndex} rungFloor={_s.RungFloor} refusals={_s.RefusalRun} " +
                $"nodes={(g?.Nodes ?? -1)} planLen={(g == null ? -1 : g.PlanState.Length)} " +
                $"ctrlLen={(g == null ? -1 : g.PlanControl.Length)} hasPlan={(g?.HasPlan ?? false)} " +
                $"traceCount={_s.GfoldTraceCount} traceLen={(_s.GfoldTrace?.Length ?? -1)} " +
                $"seed={_s.SixDofGfoldSeed} spread={_s.SixDofSpreadCold} fixedTime={_s.SixDofFixedTime}";

            string dir = System.IO.Path.Combine(KSA.Constants.DocumentsFolderPath, "navbox-logs");
            System.IO.Directory.CreateDirectory(dir);
            System.IO.File.AppendAllText(System.IO.Path.Combine(dir, "6dof-faults.log"),
                $"{DateTime.Now:yyyy-MM-dd HH:mm:ss}  {vehicle}{Environment.NewLine}" +
                $"  {ctx}{Environment.NewLine}{e}{Environment.NewLine}{Environment.NewLine}");

            if (SixDofLog.Enabled)
                SixDofLog.Event(_s, SimNow(), "FAULT " + e);
        }
        catch
        {
            // Diagnostics must never be the thing that breaks the step.
        }
    }

    /// <summary>How long a flip seen at a build (AoaLimitDegNow) holds the angle-of-attack limit off, s: longer than a belly-flopper's standby, flip and burn.</summary>
    private const double AoaFlipHoldS = 60.0;

    /// <summary>
    /// The angle-of-attack limit a touchdown build is given (Ksa6DofSetup.TryBuild's aoaLimitDeg): AOA LIMIT, or none for a flip landing. A build sees a flip
    /// (AoaLimitFlipSeen) while bellyflop flies the craft - its standby's builds - or when the craft it plans from is belly first and fast with its engines off
    /// (Ksa6DofSetup.FlipStart: a flipper engaged some other way), and that holds the limit off for AoaFlipHoldS, so the rebuilds of the node ladder through the
    /// flip and after it, upright and slower, plan the same problem as the standby did: switched on halfway, at 50 deg and 70 m/s, the limit would price the rest of
    /// a flip the gimbals are already turning as fast as they can. Not the craft's tables: every sweep has belly tables since 2026-11-25, a booster's too, and keyed
    /// on them the limit was off for every craft (harness, launchpad_entry, 2026-12-07).
    ///  NEVER FROM A LIT CRAFT'S STATE. A booster braking on its hull is exactly that state, 50-60 deg off its air at 70-120 m/s with its engines lit (2026-12-06,
    ///  the Super Heavy this limit is for): keyed on the state alone, the first rebuild there switched the limit off for the rest of the landing (review, 2026-12-07).
    /// </summary>
    private static double AoaLimitDegNow(double[] x, bool engineLit)
    {
        double now = SimNow();
        if (AoaLimitFlipSeen(_s.OrbitalEntry?.Phase == OrbitalEntryPhase.Bellyflop, engineLit, Ksa6DofSetup.FlipStart(x)))
            _s.SixDofAoaFlipSeenAt = now;
        return now - _s.SixDofAoaFlipSeenAt is >= 0.0 and < AoaFlipHoldS ? 0.0 : _s.SixDofAoaLimitDeg;
    }

    /// <summary>Whether a touchdown build plans a flip landing's flip (AoaLimitDegNow): bellyflop flying the craft (<paramref name="bellyflopFlies"/>), or a belly-first fast state (<paramref name="bellyFirstFast"/>, Ksa6DofSetup.FlipStart) with the engines off.</summary>
    internal static bool AoaLimitFlipSeen(bool bellyflopFlies, bool engineLit, bool bellyFirstFast) => bellyflopFlies || (!engineLit && bellyFirstFast);

    /// <summary>
    /// The plan's floor margin (Ksa6DofSetup.TryBuild, KsaEnginePerf.LandingPlanFloorThrottle): LANDING PLAN FLOOR MARGIN, and none for a catch once touchdown guidance
    /// flies it (a rebuild, the catch probe's problem, an engage in the air), whose plans then keep the engines' own floor. The catch's STANDBY keeps the margin
    /// (<paramref name="standby"/>), and so the plan the craft is handed over on.
    ///  WHY THE STANDBY KEEPS IT (2026-11-29 review of 9a86ab22, --catch-flown --handover-rule). On the engines' floor the standby's first plans from 2 km ended
    ///  425-486 kg under the mass floor, the hand-over rule read that as the corridor's margin eroding (CatchMargin, PROPELLANT), and the hand-over came due at
    ///  1968-1981 m on all three tracks, where as flown it came at 724 m and not at all; from there the flying loop lit at 539-661 m on 23-26 s burns.
    ///  WHY (2026-11-29). The rule keeps the whole margin when the engines' floor is above the end weight it is judged on, and a catch's 15 s seed put one Raptor's
    ///  894 kN floor 8 kN above it: its plans were floored at 970 kN (0.397) where the landings from the same save, seeded 11.5 s, kept 891-894 kN. Under the upright
    ///  window, where a catch cannot tilt the excess away, such a plan cannot sink as slowly as a craft a little slower than planned, and every warm re-solve from one
    ///  needs phantom downward force on its first intervals: offline (--catch-flown, the late re-solve from p2's first refused state, 0.6 m/s slower than its plan)
    ///  0.37 m/s of vz on interval 0, 0.73x the gate, at 970 kN, against 0.006 m/s at 894; the flight's grew past the gate at 156 m and its re-solves were refused from
    ///  there to the ground. With the catch probe the engines' floor also keeps the probe's plans inside the envelope: on two of the three hand-overs the probe found
    ///  none at 970 kN that kept to it.
    /// </summary>
    private static double PlanFloorMarginFor(bool standby) => _s.Catch != null && !standby ? 0.0 : _s.LandingPlanFloorMargin;

    // A retry starts from the horizon the stalled solve had reached, and a descent that already has a plan never goes below the seed floor (see SixDofSeedFloor).
    private static double RetrySigma(Ksa6DofGuidance stalled)
    {
        double sigma = stalled.WorkingSigma;
        if (!double.IsFinite(sigma) || sigma <= 0.0)
            sigma = stalled.HasPlan ? stalled.Sigma : _s.SixDofEntrySigmaSeed;
        return stalled.HasPlan ? Math.Max(sigma, SixDofSeedFloor) : sigma;
    }

    /// <summary>
    /// A catch's cold solve that touchdown guidance took running from its standby (PromoteSixDofStandby; the no-plan backstop's forced hand-over), with no plan
    /// published yet, runs on at its node count while it has not stalled (CatchApproachRules.CatchColdStalled, the standby's own rule, to the standby's cold limit),
    /// rather than the node step the stall flag asks for: on Clarabel that step is a fresh 50-node cold start, the rung the 2026-11-29 04:08 p2 standby stalled on.
    /// Every other cold solve, and this one once it has published or stalled, steps as before. Said in the events log at most once a second.
    /// </summary>
    private static bool CatchColdRunsOn(double now)
    {
        Ksa6DofGuidance g = _s.Guidance;
        if (g == null || !CatchColdSolveRules || _s.SixDofLastPublishedPlan != null
            || AdvancedFlightComputer.Features.LandingSites.CatchApproachRules.CatchColdStalled(g.NeedsMoreNodes, g.ColdGates, SixDofStandbyColdLimit - _s.ColdFrames, g.ColdStallIterations))
            return false;
        if (!(now - _s.CatchRunOnLogTime < 1.0))
        {
            _s.CatchRunOnLogTime = now;
            SixDofLog.Event(_s, now, FormattableString.Invariant(
                $"COLD SOLVE RUNS ON (CATCH) at {g.Nodes} nodes after {g.LastIterations} iterations: gate {(g.ColdGates.Count > 0 ? g.ColdGates[^1] : double.NaN):G3}x, not stalled"));
        }
        return true;
    }

    // The last plan published, whose expiry is the craft losing its plan; see NoPlanNearGround. solved: a solve's plan, not one a node rebuild carried across from
    // before it.
    private static void NotePublishedPlan(Ksa6DofPlan plan, double now, bool solved = true)
    {
        _s.SixDofLastPublishedPlan = plan;
        // The re-solve toward the axis after a cut the arms' gate held has its plan (CatchOffTheArms): it is flown to ITS end, where the post-plan rules judge it. That
        // end is kept: the warm re-solves after it each publish a plan at least SigmaMin long, so the plan flown never runs out while they succeed, and a ship stopped
        // there would hover on, lit, for as long as they did (the 2026-11-29 review's finding 2).
        if (_s.CatchOffArmsSolving && !_s.CatchOffArmsColdPending && solved && plan != null)
        {
            _s.CatchOffArmsSolving = false;
            _s.CatchOffArmsFlying = true;
            _s.CatchOffArmsFlyEndAt = plan.SolveTime + plan.Duration;
        }
    }

    /// <summary>
    /// Keeps the actuators on the last published plan while a restart converges.
    /// The gimbal override keeps its last torque until it gets a new one, so without this a restart flies a constant torque that spins the craft up for as long as the new solve takes. Once a plan has been published the flight computer attitude is held in Manual and nothing else steers, so the old plan is the best command there is until it expires. After that the no-plan law flies it (FlyWithoutPlan). Before any plan exists the attitude and engine from the previous mode still steer and nothing is written here.
    /// </summary>
    private static void FlyLastPlanWhileConverging(Vehicle vehicle, IParentBody parent, double3 siteCci,
                                                   double[] x, double now)
    {
        if (_s.Guidance == null)
            return;
        if (_s.SixDofLastPublishedPlan == null)
        {
            // Before the first plan the previous mode's attitude and engine still fly the craft, and a braking burn handed over high up keeps its command. A burn taken over near the ground is a different matter: its last throttle is as stale as an expired plan's, and one flew a booster up from 23 m, tipped it over and dropped it (2026-10-08, 16:19).
            // A craft that touchdown guidance kept after it found no plan in the air flies the no-plan law at any height (KeepFlyingWithoutPlan).
            if (_s.SixDofNoPlanLaw)
                FlyWithoutPlan(vehicle, parent, siteCci, x, "SOLVING AGAIN");
            else if (_s.SixDofTookBurn && x[2] - _s.VehicleHeightM <= SixDofLostPlanGateM)
                FlyWithoutPlan(vehicle, parent, siteCci, x, "HANDOVER FROM BURN, NO PLAN YET");
            return;
        }

        // Untracked after a cold restart: the plan has been abandoned, so its position error is not one to correct (SixDofRestartOpenLoop).
        Ksa6DofPlan plan = _s.Guidance.Published;
        if (plan != null && now - plan.SolveTime < plan.Duration
            && _s.Guidance.Command(now, out double3 torqueModel, out double thrustN, x,
                                   _s.SixDofRestartOpenLoop ? null : SixDofTracker(),
                                   _s.SixDofRestartOpenLoop ? null : SixDofAttitude()))
        {
            // A held catch's light (StepCatchIgnitionHold) is judged on this step too, while the cold solve runs.
            StepCatchIgnitionHold(vehicle, parent, siteCci, x, now);
            ApplyPlanCommand(vehicle, parent, siteCci, x, now, torqueModel, thrustN);
            return;
        }

        FlyWithoutPlan(vehicle, parent, siteCci, x, "RE-SOLVING, LAST PLAN EXPIRED");
    }

    // A vertical speed below this is descending, for the stop-short check.
    private const double SixDofDescendingMs = 1.0;

    // A plan lost below this height of the legs over the pad is lost near the ground: a craft that can hold its weight is handed to terminal hover. Above it FlyWithoutPlan tracks the stopping curve while the solver restarts.
    private const double SixDofLostPlanGateM = 100;

    // A craft no higher than this over the plan end, with no contact, whose plan has run out, or which is no faster than SixDofArrivedMs vertically, has reached the end of its plan in the air.
    private const double SixDofArrivedM = 1.0;
    private const double SixDofArrivedMs = 0.1;

    // The plan ends this fast downward at the height of the first contact, and past the plan end the craft sinks at least this fast until a leg touches.
    // The plan end is an upper bound of the first contact on a slope (TouchdownContact). A plan that ended at rest there left a craft that can hover resting above lower ground, with every re-solve from rest to rest succeeding. Aiming down carries it on to the ground.
    private const double SixDofTouchdownSinkMs = 0.3;

    // Past the plan end the sink rate grows with the height above it, SixDofTouchdownSinkMs + SixDofSinkPerM * height and at most SixDofSinkMaxMs, so a craft cut high up by a climb comes down in seconds rather than at the touchdown rate.
    private const double SixDofSinkPerM = 0.5;
    private const double SixDofSinkMaxMs = 5.0;
    // The vertical acceleration asked per m/s of sink-rate error, 1/s.
    private const double SixDofSinkGain = 2.0;

    // A climb faster than this after the descent, with the engine lit and no contact, is a stop short: the engine is cut at any height and any thrust-to-weight.
    private const double SixDofClimbCutMs = 0.1;

    // Above this thrust-to-weight at the minimum throttle a craft cannot be trusted to brake a climb or hold a sink. It is not sunk to contact or handed to the hover: it drops once the drop is safe, and the no-plan law flies it down from above that. Below 1.0, so a craft whose minimum creeps past its weight as the propellant drains is not caught on the line.
    private const double SixDofHoverMaxMinTwr = 0.9;

    /// <summary>The end state of every touchdown plan: the centre of mass at the first-contact height over the target, sinking at SixDofTouchdownSinkMs, upright with the current heading and no rates.</summary>
    /// <summary>The progressive glideslope's half-angles from vertical for the setup: at one craft length, 300 m and 1000 m (Ksa6DofSetup.GlideFunnelKnots).</summary>
    private static double[] GlideFunnelDeg() => [_s.SixDofFunnelNearDeg, _s.SixDofFunnel300Deg, _s.SixDofFunnel1000Deg];

    /// <summary>The plan's end across with no cradle: the target's own (0, 0), sent every step (Ksa6DofGuidance.TargetHorizontal copies it).</summary>
    private static readonly double[] NoCradle = [0.0, 0.0];

    private static double[] PlanEndState(double[] x)
    {
        var xf = new double[14];
        // A catch the catcher has re-centred on the hull ends upright under where the pins were then (CatchCradle), not on the catch's axis.
        if (_s.Catch?.CradleAt is { } cradle)
        {
            xf[0] = cradle[0];
            xf[1] = cradle[1];
        }
        xf[2] = _s.SixDofTargetComAltM;
        xf[5] = -SixDofTouchdownSinkMs;
        TerminalAttitude(x, xf);
        return xf;
    }

    // The no-plan law lights the engine once stopping on the pad needs this share of the minimum thrust, and cuts it below the lower share, so a demand sitting on the minimum does not toggle the engine every step.
    private const double SixDofNoPlanLightShare = 1.0;
    private const double SixDofNoPlanCutShare = 0.9;

    /// <summary>
    /// The command when touchdown guidance has no live plan: the thrust that stops the descent with the legs on the pad, from the vertical speed and the height left - v^2 / 2h + g, along the thrust axis's vertical share. Below the engine's minimum thrust the engine is off, so a craft high up coasts and a craft that cannot hover burns only once it has to, a hoverslam on the stopping curve.
    /// It replaces the stale commands that flew craft away from the pad: the plan's terminal control held past its end, the last throttle left burning while a restart converged, and the handing-over mode's throttle before the first plan. Once a plan has steered the gimbals their torque is zeroed, since nothing plans one; before that the previous mode's attitude command still steers and is left alone.
    /// </summary>
    private static void FlyWithoutPlan(Vehicle vehicle, IParentBody parent, double3 siteCci, double[] x, string why)
    {
        if (_s.SixDofLastPublishedPlan != null && !_s.SixDofToContact)
            KsaGimbalControl.SetLsq(vehicle, default);
        // Nothing plans an RCS torque either. Flying to contact, the attitude hold after this step owns the RCS and the fins (HoldTouchdownAttitude).
        if (!_s.SixDofToContact)
        {
            KsaRcsTorqueControl.Release(vehicle);
            ReleaseTouchdownFins(vehicle);
        }

        double3 position = vehicle.Orbit.StateVectors.PositionCci;
        double3 up = double3.Normalize(position);
        double vertical = Math.Max(double3.Dot(KsaFrameBridge.ThrustAxisCci(vehicle), up), 0.5);
        double legs = Math.Max(x[2] - _s.SixDofTargetComAltM, 0.1);
        double sink = Math.Max(-x[5], 0.0);
        double gravity = parent.Mu / position.LengthSquared() - PostPlanBiasUp();
        double demand = sink > 0.0 ? vehicle.TotalMass * (sink * sink / (2.0 * legs) + gravity) / vertical : 0.0;

        double pressure = KsaEnginePerf.AmbientPressureAt(parent, siteCci.Length() - parent.MeanRadius + x[2]);
        double minimum = KsaEnginePerf.ThrustAtThrottle(vehicle, vehicle.GetMinThrottle(), pressure);
        ref ManualControlInputs manual = ref ManualInputs(vehicle);
        bool lit = manual.EngineOn && manual.EngineThrottle > 0f;
        // NOT CUT BESIDE THE ARMS: a catch solving again toward the axis after a cut the arms' gate held (CatchOffTheArms), or a wave-off's climb off the structure,
        // keeps a lit engine lit, at no less than the thrust that holds its weight (its floor when that is less): this law's cut would drop the ship beside the arms
        // while the plan is solved (a climb's no-plan law asked for nothing as the ship rose, its end above it).
        // So does a catch's wave-off in the sink to contact waiting for the solver before its divert's cold solve (SixDofDivertPending).
        bool keepLit = lit && (CatchWaveOffClimbing || _s.SixDofDivertPending || (_s.Catch != null && (_s.CatchOffArmsSolving || _s.CatchOffArmsFlying)));
        if (keepLit)
            demand = Math.Max(demand, vehicle.TotalMass * gravity / vertical);
        bool burn = keepLit || demand >= minimum * (lit ? SixDofNoPlanCutShare : SixDofNoPlanLightShare);
        double throttle = burn ? Math.Clamp(KsaEnginePerf.ThrottleForThrust(vehicle, demand, pressure), keepLit ? vehicle.GetMinThrottle() : 0.0, 1.0) : 0.0;
        manual.EngineOn = throttle > 0.0;
        manual.EngineThrottle = (float)throttle;
        _s.LastThrottle = throttle;
        _s.WarnError(FormattableString.Invariant($"{why}. NO PLAN: {(throttle > 0.0 ? FormattableString.Invariant($"STOPPING ON PAD AT {throttle:P0} THROTTLE") : "ENGINE OFF UNTIL STOP NEEDED")}."));
    }

    /// <summary>
    /// What touchdown guidance does about a craft that has stopped short, reached the end of its plan without contact, or has no plan near the ground; true when it has taken the craft out of the normal step.
    ///  - CLIMBING after the descent, engine lit and no contact: the engine is cut, at any height and any thrust-to-weight. A landing that climbs has gone wrong, and every second lit takes the craft higher. The rest of the way is flown to contact (StepSixDofToContact). A craft that cannot brake a climb is cut as soon as it stops descending.
    ///  - AT THE PLAN END with no contact - the plan ran out within SixDofArrivedM of its end, the craft is at or below the end, or it rests near the end - the rest of the way is flown to contact.
    ///  - NO LIVE PLAN elsewhere near the ground - the last one expired, or a burn was taken over from another mode and no plan has been published yet - and the craft can brake a climb: terminal hover takes it. A craft that cannot is left to the no-plan law (FlyWithoutPlan).
    /// None waits for a first plan: a burn handed over without one is in the same position as one whose plan ran out.
    /// </summary>
    private static bool NoPlanNearGround(Vehicle vehicle, IParentBody parent, double3 siteCci, double[] x, double now, bool lastPlanExpired)
    {
        if (!_s.Active || _s.Guidance == null)
            return false;

        bool contact = HasTouchedDown(vehicle);
        if (x[5] < -SixDofDescendingMs)
            _s.SixDofSeenDescending = true;
        // A catch whose pins will end outside the arms' gate with no re-solve paid for, or whose budget is down to the way back with the pins outside it and not closing in
        // time: waved off now, while the climb is paid for (CatchMissWithoutBudget).
        if (_s.Catch != null && !contact && !CatchWaveOffClimbing && _s.CatchWaveOff == null && !_s.CatchOffArmsSolving && !_s.CatchOffArmsFlying
            && !lastPlanExpired && _s.SixDofLastPublishedPlan != null && CatchMissWithoutBudget(vehicle, parent, _s.Catch, x, now))
            return true;
        // A catch stopped just above the rails under its plan: cut, and the rest of the way is flown to contact (StopIfStalledOnCatch).
        if (_s.Catch != null && !contact && !CatchWaveOffClimbing && StopIfStalledOnCatch(vehicle, now, x))
        {
            _s.SixDofToContact = true;
            return true;
        }
        // A catch solving again toward the axis after a cut the arms' gate held (CatchOffTheArms): no post-plan rule runs until its plan lands (the cold solve's
        // branch flies the last plan while it is live, then the no-plan law with the engine held lit: FlyLastPlanWhileConverging, FlyWithoutPlan), nor while that
        // plan flies: it starts at its end's height, stopped, so the plan-end and climb rules would take it at once. Its end is judged at that first plan's end
        // (CatchOffArmsFlyEndAt), whatever the warm re-solves after it publish, or sooner if the plans run out.
        if (_s.Catch != null && (_s.CatchOffArmsSolving || _s.CatchOffArmsFlying))
        {
            // THE BUDGET RUNS DOWN WHILE IT TRIES (CatchWaveOffDue): waved off while the climb is still paid for, not after it.
            //  Not on contact (2026-12-06 review, F22): Held is the catch (HasTouchedDown), and the touchdown check after this cuts it and ends the aim CAUGHT; on the
            //  step Held came with the budget at its line, this waved the held ship off, lit, and logged a wave-off. The other catch rules here test it too.
            if (!contact && CatchBudgetSpent(vehicle, parent, _s.Catch, x, now))
                return true;
            if (_s.CatchOffArmsSolving || (!lastPlanExpired && now < _s.CatchOffArmsFlyEndAt))
                return false;
            _s.CatchOffArmsFlying = false;
            CatchPinsAt(_s.Catch, x, out double endAbove, out double endOff, out double endTwist);
            SixDofLog.Event(_s, now, FormattableString.Invariant(
                $"CATCH: THE RE-SOLVE TO THE AXIS FLOWN TO ITS PLAN'S END{(lastPlanExpired ? " (ITS PLANS RAN OUT)" : "")}: pins {endAbove:F2} m over the rails, {endOff:F2} m off the axis, {endTwist:F1} deg off the line, {x[5]:F2} m/s; the post-plan rules judge it"));
        }
        if (_s.SixDofSeenDescending && !contact && ManualInputs(vehicle).EngineOn)
        {
            double minTwr = TerminalMinThrottleTwr(vehicle, vehicle.Orbit, parent.Mu);
            bool hasLivePlan = !lastPlanExpired && _s.SixDofLastPublishedPlan != null;
            if (Ui.Logic.GuidanceModeGuards.ShouldCutSixDofOnClimb(x[5], minTwr, hasLivePlan, SixDofClimbCutMs, SixDofHoverMaxMinTwr, climbIntended: CatchWaveOffClimbing))
            {
                // Not beside the arms: a catch whose pins are off the axis or twisted keeps its engine lit (CatchOffTheArms).
                if (CatchOffTheArms(vehicle, parent, siteCci, x, now, FormattableString.Invariant($"STOPPED SHORT {x[2] - _s.SixDofTargetComAltM:F1} m ABOVE PLAN END, RISING {x[5]:F1} m/s")))
                    return true;
                CutSixDofEngine(vehicle, parent, siteCci, now, x, minTwr);
                return true;
            }
        }

        double aboveEnd = x[2] - _s.SixDofTargetComAltM;
        // Not in a wave-off's climb: the craft starts under its plan's end there, and flying it to contact would bring it down onto the structure.
        if (_s.SixDofLastPublishedPlan != null && _s.SixDofSeenDescending && !contact && aboveEnd <= SixDofArrivedM && !CatchWaveOffClimbing
            && (lastPlanExpired || aboveEnd <= 0.0 || Math.Abs(x[5]) <= SixDofArrivedMs))
        {
            // Not flown to contact beside the arms (CatchOffTheArms).
            if (CatchOffTheArms(vehicle, parent, siteCci, x, now, FormattableString.Invariant($"AT PLAN END WITHOUT CONTACT, {aboveEnd:F1} m OVER IT")))
                return true;
            string why = FormattableString.Invariant($"TOUCHDOWN AT PLAN END WITHOUT CONTACT, {aboveEnd:F1} m OVER IT, {x[5]:F1} m/s. FLYING TO CONTACT.");
            SixDofLog.Event(_s, now, why);
            GuidanceLog.Info(vehicle, why);
            _s.DiagError(why);
            _s.SixDofToContact = true;
            _s.SixDofContactRelights = 0;
            _s.SixDofContactRelightRefusedSaid = false;
            _s.SixDofContactEngineLit = ManualInputs(vehicle).EngineOn;
            _s.CatchStalledSince = double.NaN;
            StepSixDofToContact(vehicle, parent, siteCci, now, x);
            return true;
        }

        bool noPlan = _s.SixDofLastPublishedPlan == null ? _s.SixDofTookBurn : lastPlanExpired;
        // A CATCH WITH NO PLAN is never handed to the ground's terminal hover, a ground-landing fallback that flies the ship down past the tower (r4 p5: from the catch
        // height 38 m off the axis to the ground 56 m off): it solves again to the catch's end while that is paid for and the pins can still reach the arms, or waves off.
        if (noPlan && !contact && !CatchWaveOffClimbing && _s.Catch is { } lostAim && _s.CatchWaveOff == null
            && x[2] - _s.VehicleHeightM <= SixDofLostPlanGateM && !Api.ExternalContact.IsHeld(vehicle))
            return CatchLostPlan(vehicle, parent, siteCci, lostAim, x, now,
                _s.SixDofLastPublishedPlan == null ? "TOOK THE BURN WITH NO PLAN" : FormattableString.Invariant($"LOST ITS PLAN {x[2] - _s.VehicleHeightM:F0} m ABOVE THE PAD"));
        // Not on contact: the touchdown check after this ends the landing there, and a craft held by something else must not be handed to a hover.
        if (noPlan && !contact && !CatchWaveOffClimbing && _s.Catch == null && x[2] - _s.VehicleHeightM <= SixDofLostPlanGateM
            && !(TerminalMinThrottleTwr(vehicle, vehicle.Orbit, parent.Mu) > SixDofHoverMaxMinTwr)
            && TerminalHoverAvailable(vehicle, out _))
        {
            string why = $"TOUCHDOWN {(_s.SixDofLastPublishedPlan == null ? "TOOK BURN WITH NO PLAN" : "LOST PLAN")} "
                       + $"{x[2] - _s.VehicleHeightM:F0} m ABOVE PAD. HANDOVER: HOVER.";
            SixDofLog.Event(_s, now, why);
            GuidanceLog.Info(vehicle, why);
            Disengage6Dof(vehicle, cutEngine: false);
            StartTerminalHover(vehicle);
            _s.WarnLanding(why);
            _s.DiagError(why);
            return true;
        }
        return false;
    }

    private static void CutSixDofEngine(Vehicle vehicle, IParentBody parent, double3 siteCci, double now, double[] x, double minTwr)
    {
        _s.SixDofToContact = true;
        _s.SixDofContactRelights = 0;
        _s.SixDofContactRelightRefusedSaid = false;
        _s.SixDofContactEngineLit = false;
        _s.CatchStalledSince = double.NaN;
        ref ManualControlInputs manual = ref ManualInputs(vehicle);
        manual.EngineOn = false;
        manual.EngineThrottle = 0f;
        _s.LastThrottle = 0.0;
        string why = FormattableString.Invariant($"TOUCHDOWN STOPPED SHORT {x[2] - _s.SixDofTargetComAltM:F1} m ABOVE PLAN END, ")
                   + FormattableString.Invariant($"RISING {x[5]:F1} m/s (TWR {minTwr:F2} AT MIN). ENGINE CUT, FLYING TO CONTACT.");
        SixDofLog.Event(_s, now, why);
        GuidanceLog.Info(vehicle, why);
        _s.WarnError(why);
    }

    // The speed at the pad that a craft which cannot brake a climb may be left to reach in free fall, m/s. A drop that ends faster is flown by the no-plan law.
    private const double SixDofSafeDropMs = 3.0;

    private static void HoldTouchdownAttitude(Vehicle vehicle, IParentBody parent)
    {
        if (!StockHoldToContact && HoldPlanEndAttitude(vehicle, parent))
            return;
        _s.SixDofContactHoldTorque = default;
        // The plan has ended. Let stock TVC and RCS damp the turn until first contact.
        KsaGimbalControl.Disengage(vehicle);
        KsaRcsTorqueControl.Release(vehicle);
        ReleaseTouchdownFins(vehicle);
        KsaAttitudeRate.Clear(vehicle);
        GiveRcsBack(vehicle);
        double3 up = double3.Normalize(vehicle.Orbit.StateVectors.PositionCci);
        double3 heading = double3.UnitY.Transform(KsaFrameBridge.BodyToCci(vehicle));
        CommandAttitude(vehicle, parent, up, !_s.WasEngaged, heading, FlightComputerRollMode.Decoupled);
        _s.WasEngaged = true;
    }

    /// <summary>AFC_X_STOCK_TO_CONTACT=1: flying to contact, the stock flight computer, TVC and RCS hold the craft upright (before 2026-11-28), for comparison flights.</summary>
    private static readonly bool StockHoldToContact = Environment.GetEnvironmentVariable("AFC_X_STOCK_TO_CONTACT") == "1";

    /// <summary>
    /// HOLD THE PLAN END'S ATTITUDE TO CONTACT: after the plan, the last published plan's command past its end - its last node's attitude, zero rates and its own trim torque - flown through the attitude feedback (AttitudeFeedback6Dof) on the gimbals and the RCS, as in the plan. The engine's throttle stays the post-plan law's (SinkToContact, FlyWithoutPlan); with the engine off the RCS takes all of the correction. False, for the stock hold, without a plan or the feedback.
    ///  WHY (2026-11-28). The stock hold (below) let a Starship whose plan ended 0.5 m short pitch at 1.7 deg/s, its gimbals left where the plan last put them and its RCS handed to the stock computer: the tilt grew 0.2 to 1.2 deg and its off-axis thrust took it from 0.1 to 0.8 m/s sideways in the 1.1 s to the cut. The plan's own feedback holds the trim the engine choice needs (its integral is the moment it found), which the stock computer does not know.
    /// </summary>
    private static bool HoldPlanEndAttitude(Vehicle vehicle, IParentBody parent)
    {
        Ksa6DofGuidance g = _s.Guidance;
        AttitudeFeedback6Dof attitude = SixDofAttitude();
        if (g?.Published == null || attitude == null)
            return false;
        double3 siteCci = SiteDirCciAt(parent, 0) * (parent.MeanRadius + SiteTerrainHeight(parent));
        double[] x = KsaFrameBridge.ToModelState(vehicle, KsaFrameBridge.BuildSiteFrame(siteCci));
        double now = SimNow();
        ref ManualControlInputs manual = ref ManualInputs(vehicle);
        bool lit = manual.EngineOn && manual.EngineThrottle > 0f;
        // NOTHING TO HOLD WITH: the engine off and no RCS in the plan leaves the gimbals and the plan's RCS nothing to give, so the stock hold keeps the stock RCS (review of 94415f8).
        if (!lit && !g.HasRcs)
            return false;
        double pressure = KsaEnginePerf.AmbientPressureAt(parent, siteCci.Length() - parent.MeanRadius + x[2]);
        double flownN = lit ? KsaEnginePerf.ThrustAtThrottle(vehicle, manual.EngineThrottle, pressure) : 0.0;
        if (!g.Command(now, out double3 torqueModel, out _, x, null, attitude, engineOff: !lit, flownThrustN: flownN))
            return false;
        HoldManualAttitude(vehicle);
        KsaFrameBridge.BodyAxes(vehicle, out double3 mx, out double3 my, out double3 mz);
        double3 torqueKsa = torqueModel.X * mx + torqueModel.Y * my + torqueModel.Z * mz;
        KsaGimbalControl.SetLsq(vehicle, torqueKsa, g.CoupledRollNm * mz);
        FlyPlanRcs(vehicle, mx, my, mz);
        ReleaseTouchdownFins(vehicle);
        // The cut supervisor's contact row logs it (CutSupervisorStep.LogContactCycle), one row a step.
        _s.SixDofContactHoldTorque = torqueModel;
        return true;
    }

    /// <summary>
    /// After the plan end or a climb cut, fly the sink or drop to first contact.
    ///  - A craft that can brake a climb (thrust-to-weight at the minimum throttle no more than SixDofHoverMaxMinTwr) sinks to contact on its engine (SinkToContact).
    ///  - One that cannot drops with the engine off while the fall from here ends at the pad no faster than SixDofSafeDropMs. The fall is measured to VehicleHeightM, the lowest height at which the craft meets the ground at the site, because the plan end is an upper bound of the first contact. From higher up the no-plan law flies the fall, which lights the engine again once the stop on the pad needs it.
    ///  A catch follows the same rules: the tower's hold (Api.ExternalContact.Held, both strips bearing) is its contact, and the sprung strips take the drop the rules allow.
    ///  The one addition is the cut for a ship stopped just above the rails that the tower does not hold (StopIfStalledOnCatch), whatever the floor thrust.
    /// </summary>
    private static void StepSixDofToContact(Vehicle vehicle, IParentBody parent, double3 siteCci, double now, double[] x)
    {
        ref ManualControlInputs manual = ref ManualInputs(vehicle);
        if (HasTouchedDown(vehicle))
        {
            manual.EngineOn = false;
            manual.EngineThrottle = 0f;
            _s.LastThrottle = 0.0;
            string what = FormattableString.Invariant($"TOUCHDOWN AFTER PLAN END, {-x[5]:F1} m/s down, {Math.Sqrt(x[3] * x[3] + x[4] * x[4]):F1} m/s sideways, ")
                        + FormattableString.Invariant($"tilt {TiltFromUpDeg(vehicle, double3.Normalize(vehicle.Orbit.StateVectors.PositionCci)):F1} deg, {Math.Sqrt(x[0] * x[0] + x[1] * x[1]):F1} m FROM TARGET") + TipText(vehicle, x);
            SixDofLog.Event(_s, now, what);
            GuidanceLog.Info(vehicle, "Touchdown guidance: " + what + ".");
            ReportLogStop(SixDofLog.Stop(_s));
            Disengage6Dof(vehicle);
            _s.Error = "TOUCHDOWN. ENGINE CUT. GUIDANCE ENDED.";
            return;
        }

        // A catch stopped just above the rails, whatever its floor thrust: the sink below and the no-plan law past the drop rule both hold a ship whose floor is near
        // its weight there (2026-11-29 13:24: 1.1 s lit at its floor, 0.1 m over the strips; that one was still sinking faster each step, so not a stall).
        if (StopIfStalledOnCatch(vehicle, now, x))
            return;
        // Every rule below can cut the engine or set the ship down where it is: not with the pins beside the arms (CatchOffTheArms).
        if (CatchOffTheArms(vehicle, parent, siteCci, x, now, "FLYING TO CONTACT"))
            return;

        if (!(TerminalMinThrottleTwr(vehicle, vehicle.Orbit, parent.Mu) > SixDofHoverMaxMinTwr))
        {
            SinkToContact(vehicle, parent, siteCci, x);
            LimitContactRelights(vehicle, now);
            return;
        }

        double gravity = parent.Mu / vehicle.Orbit.StateVectors.PositionCci.LengthSquared();
        double legs = Math.Max(x[2] - _s.VehicleHeightM, 0.0);
        double sink = Math.Max(-x[5], 0.0);
        if (Math.Sqrt(sink * sink + 2.0 * gravity * legs) > SixDofSafeDropMs)
        {
            FlyWithoutPlan(vehicle, parent, siteCci, x, "STOPPED SHORT");
            LimitContactRelights(vehicle, now);
            return;
        }
        // Said, every time it takes a lit engine off: this cut was silent, and at w3 p1-005653 (2026-12-12) both the plan-end cut and the final one after the only
        // relight left no line in the event log. No landing speed claimed: beside a catch's arms the fall does not end at the rails.
        if (manual.EngineOn && manual.EngineThrottle > 0f)
            SixDofLog.Event(_s, now, FormattableString.Invariant($"DROP RULE: ENGINE CUT {legs:F2} m OVER THE {(_s.Catch != null ? "RAILS" : "PAD")}, {sink:F2} m/s DOWN")
                + (_s.SixDofContactRelights >= SixDofMaxContactRelights ? ", NO RELIGHT LEFT: THE CUT IS FINAL." : "."));
        manual.EngineOn = false;
        manual.EngineThrottle = 0f;
        _s.LastThrottle = 0.0;
        _s.SixDofContactEngineLit = false;
    }

    /// <summary>The least time between two of the stall rule's "held by a gate" lines, s.</summary>
    private const double CatchStallGateSayS = 2.0;

    /// <summary>
    /// STOPPED JUST ABOVE THE RAILS WITHOUT THE TOWER'S HOLD (GuidanceModeGuards.CatchStallState): a catch whose pins have stopped (moved no more than CatchStallMoveM,
    /// under CatchStallMs) no more than CatchStallDropM over the strips, for CatchStallForS, lit and not held, within CatchStallOffAxisM of the catch's vertical and CatchStallTwistDeg of its line,
    /// has its engine cut with no relight left; the strips take the fall and the weight, sag onto the rails, and the tower's hold ends the landing as on any contact.
    /// True when it cut the engine. Run on every step of touchdown guidance for a catch: under the plan (NoPlanNearGround) and flying to contact (StepSixDofToContact),
    /// whatever the floor thrust.
    ///  WHY (2026-11-29, four catches). The rule it replaces ran only flying to contact on a ship whose floor thrust was under 0.9 of its weight, and asked for under
    ///  0.05 m/s for 1 s. Every one of the four had a floor at 0.98-1.02 of its weight, so it never ran: at 13:24 the ship hung lit at its floor 0.1 m over the strips
    ///  for 1.1 s, sinking 0.05-0.27 m/s, until the drop rule's fall came within its 3 m/s. That one was picking its sink back up, its starboard pin not yet over its
    ///  strip; the drop rule's cut was right there, and this rule leaves such a ship alone (the pins moved more than CatchStallMoveM in CatchStallForS). A ship whose floor is near its weight cannot sink faster at its floor, and
    ///  in the strips the strips make up the rest: it can sit there lit. A short fall onto the strips is what they are for.
    ///  The tower tells AFC only Held or a wave-off, never where the arms are, so the gates are AFC's own: the pins near the axis and on the line, where a rail is under
    ///  each. Stopped low but outside them, the cut is held and said once (GuidanceModeGuards.CatchStall.OffAxis, Twisted); the drop rule and the tower decide.
    /// </summary>
    private static bool StopIfStalledOnCatch(Vehicle vehicle, double now, double[] x)
    {
        CatchAim aim = _s.Catch;
        ref ManualControlInputs manual = ref ManualInputs(vehicle);
        bool lit = manual.EngineOn && manual.EngineThrottle > 0f;
        CatchPinsAt(aim, x, out double pinsAbove, out double offAxis, out double twist);
        GuidanceModeGuards.CatchStall state = GuidanceModeGuards.CatchStallState(aim != null, Api.ExternalContact.IsHeld(vehicle),
            _s.CatchWaveOff != null, lit, x[5], pinsAbove, CatchAimRules.StripStrokeM, offAxis, twist, now, ref _s.CatchStalledSince, ref _s.CatchStalledFromM);
        GuidanceModeGuards.CatchStall was = _s.CatchStallLast;
        _s.CatchStallLast = state;
        string Where() => FormattableString.Invariant($"pins {pinsAbove - CatchAimRules.StripStrokeM:F2} m over the strips ({pinsAbove:F2} m over the rails), {x[5]:F2} m/s, ")
                        + FormattableString.Invariant($"{offAxis:F2} m off the axis, {twist:F1} deg off the line");
        // Held by a gate: said when it starts, at most once in CatchStallGateSayS, so a ship hanging at a gate's edge does not fill the log.
        if (state is GuidanceModeGuards.CatchStall.OffAxis or GuidanceModeGuards.CatchStall.Twisted && state != was
            && !(now - _s.CatchStallGateSaidAt < CatchStallGateSayS))
        {
            _s.CatchStallGateSaidAt = now;
            string gate = state == GuidanceModeGuards.CatchStall.OffAxis
                ? FormattableString.Invariant($"MORE THAN {GuidanceModeGuards.CatchStallOffAxisM:F1} m OFF THE AXIS")
                : FormattableString.Invariant($"MORE THAN {GuidanceModeGuards.CatchStallTwistDeg:F0} deg OFF THE LINE");
            SixDofLog.Event(_s, now, "CATCH: STOPPED OVER THE RAILS BUT " + gate + ", SO NOT CUT: " + Where() + ".");
        }
        if (state != GuidanceModeGuards.CatchStall.Cut)
            return false;
        string where = Where();
        manual.EngineOn = false;
        manual.EngineThrottle = 0f;
        _s.LastThrottle = 0.0;
        // No relight: the sink or the no-plan law would light the engine again on the next step (LimitContactRelights holds it off), and the ship would be lifted
        // back to where it stopped.
        _s.SixDofContactRelights = SixDofMaxContactRelights;
        _s.SixDofContactEngineLit = false;
        _s.CatchStalledSince = double.NaN;
        string why = FormattableString.Invariant($"CATCH: STALLED OVER THE RAILS FOR {GuidanceModeGuards.CatchStallForS:F1} s WITHOUT THE TOWER'S HOLD. ENGINE CUT, NO RELIGHT.");
        SixDofLog.Event(_s, now, why + " " + where + (_s.SixDofToContact ? ", flying to contact." : ", under the plan."));
        GuidanceLog.Info(vehicle, "Touchdown guidance: " + why + " " + where + ".");
        _s.WarnError(why);
        return true;
    }

    /// <summary>
    /// The pins against the catch point: their height above it and their distance off its vertical, the fitting's along the thrust axis from the centre of mass
    /// (CatchAim.FittingAboveComM; all NaN without a catch); and their twist off the catch's line (CatchAim.YawBase; none to keep without one). Off the catcher's
    /// centre: the axis, or the pins' place once the catcher re-centred on the hull (CatchAim.CradleAt, the fitting's place as this measures it).
    /// </summary>
    private static void CatchPinsAt(CatchAim aim, double[] x, out double pinsAbove, out double offAxis, out double twist)
    {
        pinsAbove = offAxis = twist = double.NaN;
        if (aim == null)
            return;
        double cx = aim.CradleAt?[0] ?? 0.0, cy = aim.CradleAt?[1] ?? 0.0;
        CatchAimRules.FittingOffsets(x[0] - cx, x[1] - cy, x[2], x[6], x[7], x[8], x[9], aim.FittingAboveComM, out pinsAbove, out offAxis);
        twist = double.IsFinite(aim.YawBase) ? CatchAimRules.LineTwistDeg(CatchAimRules.BodyXHeading(x[6], x[7], x[8], x[9]), aim.YawBase) : 0.0;
    }

    /// <summary>
    /// NEVER DROP THE SHIP BESIDE THE ARMS (GuidanceModeGuards.CatchHoldsPostPlanCut, CatchOffArmsAction): called where a post-plan rule would cut a catch's lit engine
    /// or fly it to contact - the climb cut and the plan end's hand-over (NoPlanNearGround), and every step of the flight to contact (StepSixDofToContact), whose sink,
    /// drop rule, no-plan law and last relight all cut. With the pins outside the arms' gate (off the axis or twisted, the gate the stall rule holds its own cut by) the
    /// engine stays lit, and:
    ///  - the first time (CatchOffArmsReSolves), touchdown guidance solves again from here to the catch's end on the axis (KeepFlyingWithoutPlan), flying meanwhile the
    ///    last plan while it is live (FlyLastPlanWhileConverging: its end is on the axis, and it keeps the attitude control the no-plan law gives up), then the no-plan
    ///    law with the engine held lit (FlyWithoutPlan); no post-plan cut rule runs until that plan lands;
    ///  - after that, or when that solve gives no plan in SixDofGfoldAfterS, the catch is waved off (DivertFromCatch: a late wave-off climbs off the structure on the
    ///    open side first).
    /// With guidance's wave-offs off (GuidanceModeGuards.CatchWavesOff) it solves again as often as it takes while the pins are at or above the rails (CatchOffArmsActionNoWaveOff, CatchAtRailsBelowM).
    /// False when nothing is held: the caller's rule runs as before. <paramref name="what"/> names that rule for the log.
    /// </summary>
    private static bool CatchOffTheArms(Vehicle vehicle, IParentBody parent, double3 siteCci, double[] x, double now, string what)
    {
        CatchAim aim = _s.Catch;
        if (aim == null)
            return false;
        ref ManualControlInputs manual = ref ManualInputs(vehicle);
        bool lit = manual.EngineOn && manual.EngineThrottle > 0f;
        CatchPinsAt(aim, x, out double pinsAbove, out double offAxis, out double twist);
        bool held = GuidanceModeGuards.CatchHoldsPostPlanCut(true, Api.ExternalContact.IsHeld(vehicle), _s.CatchWaveOff != null, lit, offAxis, twist);
        GuidanceModeGuards.CatchOffArms action = GuidanceModeGuards.CatchWavesOff
            ? GuidanceModeGuards.CatchOffArmsAction(held, _s.CatchOffArmsSolving, aim.OffArmsReSolves, pinsAbove)
            : GuidanceModeGuards.CatchOffArmsActionNoWaveOff(held, _s.CatchOffArmsSolving, aim.OffArmsReSolves, pinsAbove,
                offAxis <= CatchReachAtRails(aim) && GuidanceModeGuards.CatchPinsState(offAxis, twist) != GuidanceModeGuards.CatchPins.Twisted);
        if (action is GuidanceModeGuards.CatchOffArms.None or GuidanceModeGuards.CatchOffArms.Solving)
            return false;
        string gate = GuidanceModeGuards.CatchPinsState(offAxis, twist) == GuidanceModeGuards.CatchPins.Twisted
            ? FormattableString.Invariant($"MORE THAN {GuidanceModeGuards.CatchStallTwistDeg:F0} deg OFF THE LINE")
            : FormattableString.Invariant($"MORE THAN {GuidanceModeGuards.CatchStallOffAxisM:F1} m OFF THE AXIS");
        string where = FormattableString.Invariant($"pins {pinsAbove:F2} m over the rails, {offAxis:F2} m off the axis, {twist:F1} deg off the line, {x[5]:F2} m/s");
        _s.CatchStalledSince = double.NaN;
        if (action == GuidanceModeGuards.CatchOffArms.ReSolve && !CatchReSolvePaid(vehicle, parent, aim, offAxis, out string paid))
        {
            // NOT PAID FOR (CatchReSolveAffordable): the budget does not cover the solve's allowance and the way back to the axis, so it waves off now, with the climb.
            CatchOffArmsWaveOff(vehicle, parent, aim, now, $"{what} WITH THE PINS {gate}, AND NO RE-SOLVE PAID FOR ({paid})", where);
            return true;
        }
        if (action == GuidanceModeGuards.CatchOffArms.ReSolve)
        {
            CatchReSolveToAxis(vehicle, parent, siteCci, aim, x, now, $"{what} WITH THE PINS {gate}: NOT CUT. ENGINE KEPT LIT, SOLVING AGAIN TO THE AXIS",
                $"{what} WITH THE PINS {gate}, AND NOTHING TO SOLVE WITH", where, "PINS OFF THE ARMS");
            return true;
        }
        CatchOffArmsWaveOff(vehicle, parent, aim, now,
            pinsAbove > 0.0 ? $"{what} WITH THE PINS {gate} AGAIN, AFTER ITS RE-SOLVE" : $"{what} WITH THE PINS {gate}, NOT ABOVE THE RAILS", where);
        return true;
    }

    /// <summary>
    /// The off-arms rule's re-solve (CatchOffTheArms, CatchLostPlan): one of the catch's CatchOffArmsReSolves; touchdown guidance solves again from here to the catch's
    /// end on the axis (KeepFlyingWithoutPlan), flying meanwhile the last plan while it is live (FlyLastPlanWhileConverging), else the no-plan law with the engine held
    /// lit (FlyWithoutPlan); waved off when there is nothing to solve with.
    ///  THE LIVE PLAN FIRST, AS EVERY RESTART (2026-12-06 review, F25): these comments had said the no-plan law flies at once. The code flies the last plan until it
    ///  runs out, as FlyLastPlanWhileConverging does for any restart: that plan ends on the axis (PlanEndState), its thrust is about the keep-lit law's on a craft that
    ///  cannot hover, and it keeps the gimbal and RCS attitude control the no-plan law releases. Kept; the comments now say so.
    /// <paramref name="what"/> is the event for the log (after "CATCH: "), <paramref name="nothing"/> the wave-off's when nothing can be solved, <paramref name="reason"/> the
    /// no-plan law's and the wave-off's reason.
    /// </summary>
    private static void CatchReSolveToAxis(Vehicle vehicle, IParentBody parent, double3 siteCci, CatchAim aim, double[] x, double now, string what, string nothing,
                                           string where, string reason)
    {
        aim.OffArmsReSolves++;
        string why = "CATCH: " + what;
        SixDofLog.Event(_s, now, why + ": " + where + ".");
        GuidanceLog.Info(vehicle, "Touchdown guidance: " + why + " (" + where + ").");
        _s.WarnError(why + ".");
        // Out of the flight to contact (its sink and drop rule are what this holds); the descent was seen, so the new plan's end is met by the rules as before.
        _s.SixDofToContact = false;
        _s.CatchOffArmsSolving = true;
        // Not while the worker still solves on this guidance: BeginCold reinitialises the solver out from under it (the restart branch's GuidanceIdle). The cold
        // solve starts once it is idle (StepCatchOffArmsColdPending), the no-plan law flying meanwhile with the engine held lit.
        if (!GuidanceIdle)
        {
            _s.CatchOffArmsColdPending = true;
            FlyWithoutPlan(vehicle, parent, siteCci, x, reason + ", SOLVER BUSY");
            return;
        }
        if (KeepFlyingWithoutPlan(vehicle, parent, siteCci, x, now, reason))
            return;
        _s.CatchOffArmsSolving = false;
        CatchOffArmsWaveOff(vehicle, parent, aim, now, nothing, where, reason);
    }

    /// <summary>
    /// The off-arms re-solve's cold solve held back while the worker was solving on the guidance (CatchOffTheArms, CatchOffArmsColdPending): started once it is idle,
    /// the no-plan law flying meanwhile with the engine held lit. Called after this step collected the worker's result. True when it took the step.
    /// </summary>
    private static bool StepCatchOffArmsColdPending(Vehicle vehicle, IParentBody parent, double3 siteCci, double[] x, double now)
    {
        if (!_s.CatchOffArmsColdPending)
            return false;
        if (!_s.Active || _s.Catch == null || !_s.CatchOffArmsSolving || _s.Guidance == null)
        {
            _s.CatchOffArmsColdPending = false;
            return false;
        }
        if (!GuidanceIdle)
        {
            FlyWithoutPlan(vehicle, parent, siteCci, x, "PINS OFF THE ARMS, SOLVER BUSY");
            return true;
        }
        _s.CatchOffArmsColdPending = false;
        if (KeepFlyingWithoutPlan(vehicle, parent, siteCci, x, now, "PINS OFF THE ARMS"))
            return true;
        _s.CatchOffArmsSolving = false;
        CatchPinsAt(_s.Catch, x, out double pinsAbove, out double offAxis, out double twist);
        CatchOffArmsWaveOff(vehicle, parent, _s.Catch, now, "PINS OFF THE ARMS, AND NOTHING TO SOLVE WITH",
            FormattableString.Invariant($"pins {pinsAbove:F2} m over the rails, {offAxis:F2} m off the axis, {twist:F1} deg off the line, {x[5]:F2} m/s"));
        return true;
    }

    /// <summary>
    /// Collects the worker's last result before a cold solve from the sink to contact (which collects none): true once the guidance is idle, so BeginCold does not
    /// reinitialise the solver out from under a solve. A node rebuild or a probe is finished as the step's own collection does; a re-solve's answer is dropped, the
    /// cold solve after this replacing whatever it would publish.
    /// </summary>
    private static bool CollectForColdSolve(Vehicle vehicle, double[] x, double now)
    {
        if (_s.Worker == null)
            return true;
        if (_s.Worker.IsBusy)
            return false;
        if (_s.Worker.TryCollect(out Ksa6DofSolveResult result))
        {
            if (result.Job == Ksa6DofJob.Rebuild)
                FinishNodeRebuild(result, now);
            else if (result.Job == Ksa6DofJob.Probe)
                FinishCatchProbe(vehicle, result, x, now);
        }
        return GuidanceIdle;
    }

    /// <summary>
    /// The off-arms rule's wave-off (CatchOffTheArms): the engine as it is (lit), and DivertFromCatch's path. A catch with an open side climbs off the structure first
    /// (BeginWaveOff, which engages touchdown guidance again for the climb); one without has its divert solved from the sink-to-contact branch, as a wave-off there is
    /// (SixDofDivertPending).
    /// </summary>
    private static void CatchOffArmsWaveOff(Vehicle vehicle, IParentBody parent, CatchAim aim, double now, string what, string where, string reason = "PINS OFF THE ARMS")
    {
        _s.CatchOffArmsSolving = _s.CatchOffArmsFlying = _s.CatchOffArmsColdPending = false;
        // Guidance's wave-offs are off (GuidanceModeGuards.CatchWavesOff): the catch stays the aim, and the next step's rules carry on from here.
        if (!GuidanceModeGuards.CatchWavesOff)
        {
            SixDofLog.Event(_s, now, $"CATCH: {what}. WAVE-OFFS ARE OFF, FLYING ON: {where}.");
            return;
        }
        string why = $"CATCH: {what}. NOT CUT: WAVING OFF";
        SixDofLog.Event(_s, now, why + ": " + where + ".");
        GuidanceLog.Info(vehicle, "Touchdown guidance: " + why + " (" + where + ").");
        DivertFromCatch(vehicle, parent, aim, reason);
        if (_s.Active && _s.CatchWaveOff == null && !HasTouchedDown(vehicle))
        {
            _s.SixDofToContact = true;
            _s.SixDofDivertPending = true;
        }
    }

    /// <summary>
    /// The tilt a catch counts on to get back to the axis beside the arms, deg (GuidanceModeGuards.CatchLateralAccelMs2): five times the late tilt price's window
    /// (CatchAimRules.LateTiltDeg), above what r4's plans flew there (0.1-1.7 deg) and far under what the corridor's price lets a plan take.
    /// </summary>
    private const double CatchBackTiltDeg = 5.0;

    /// <summary>
    /// The way back to the axis for a catch, s, from <paramref name="offAxisM"/> (GuidanceModeGuards.CatchBackToAxisS) at the lateral acceleration of the floor's
    /// thrust (never under the weight) at CatchBackTiltDeg; NaN without a floor thrust.
    /// </summary>
    private static double CatchBackS(Vehicle vehicle, IParentBody parent, double floorThrustN, double offAxisM, out double lateralAccel)
    {
        double gravity = parent.Mu / vehicle.Orbit.StateVectors.PositionCci.LengthSquared();
        lateralAccel = GuidanceModeGuards.CatchLateralAccelMs2(floorThrustN, vehicle.TotalMass, gravity, CatchBackTiltDeg);
        return GuidanceModeGuards.CatchBackToAxisS(offAxisM, lateralAccel);
    }

    /// <summary>
    /// The catcher's reach at the rails, m off the axis (GuidanceModeGuards.CatchReachM): the catch file's funnel at the catch point (its heights are the fitting's over
    /// the catch point, the rails' top), where the arms take the hull, and its capture box where it declares one.
    /// </summary>
    private static double CatchReachAtRails(CatchAim aim)
    {
        CatchPointSpec spec = aim?.Spec;
        double funnel = spec?.Funnel is { } f ? FunnelWall.From(f.RadiusM, f.Slope, f.NeckM, f.TopM, f.RadiusTopM)?.F(0.0) ?? f.RadiusM : double.NaN;
        double capture = spec?.Capture is { } c ? Math.Min(c.AlongM, c.AcrossM) : double.NaN;
        return GuidanceModeGuards.CatchReachM(funnel, capture);
    }

    /// <summary>The time a re-solve to the axis is given, s of game time: the cold solve's allowance (SixDofGfoldAfterS, after which the off-arms rule waves off), or the last measured solve's latency where that was longer.</summary>
    private static double CatchSolveAllowanceS()
        => Math.Max(SixDofGfoldAfterS, double.IsFinite(_s.SolveLatencyLastS) ? _s.SolveLatencyLastS : 0.0);

    /// <summary>
    /// Whether the off-arms rule's re-solve to the axis is paid for (GuidanceModeGuards.CatchReSolveAffordable): the wave-off's budget (CatchWaveOffBudget) over the
    /// solve's allowance and the way back from <paramref name="offAxisM"/>. A catch with no budget to work out (no open side, so no late climb) re-solves as before.
    /// <paramref name="text"/>: the numbers, for the log.
    /// </summary>
    private static bool CatchReSolvePaid(Vehicle vehicle, IParentBody parent, CatchAim aim, double offAxisM, out string text)
    {
        text = "";
        // No wave-off to keep propellant for (GuidanceModeGuards.CatchWavesOff).
        if (!GuidanceModeGuards.CatchWavesOff || !CatchWaveOffBudget(vehicle, parent, aim, out double budget, out double floorThrust))
            return true;
        double back = CatchBackS(vehicle, parent, floorThrust, offAxisM, out _);
        double solve = CatchSolveAllowanceS();
        text = FormattableString.Invariant($"{budget:F1} s OF PROPELLANT SPARE AFTER THE WAVE-OFF, {solve:F1} s TO SOLVE AND {back:F1} s BACK TO THE AXIS");
        return GuidanceModeGuards.CatchReSolveAffordable(budget, solve, back);
    }

    /// <summary>
    /// A try at the axis under way (solving, or flying its plan back): waved off once the budget is down to the way back (GuidanceModeGuards.CatchWaveOffDue), so the
    /// climb is still paid for. True when it waved off.
    /// </summary>
    private static bool CatchBudgetSpent(Vehicle vehicle, IParentBody parent, CatchAim aim, double[] x, double now)
    {
        if (!GuidanceModeGuards.CatchWavesOff || !CatchWaveOffBudget(vehicle, parent, aim, out double budget, out double floorThrust))
            return false;
        CatchPinsAt(aim, x, out double pinsAbove, out double offAxis, out double twist);
        double back = CatchBackS(vehicle, parent, floorThrust, offAxis, out _);
        if (!GuidanceModeGuards.CatchWaveOffDue(budget, back))
            return false;
        CatchOffArmsWaveOff(vehicle, parent, aim, now,
            FormattableString.Invariant($"THE TRY AT THE AXIS IS DOWN TO ITS LAST PROPELLANT ({budget:F1} s SPARE AFTER THE WAVE-OFF, {back:F1} s BACK TO THE AXIS)"),
            FormattableString.Invariant($"pins {pinsAbove:F2} m over the rails, {offAxis:F2} m off the axis, {twist:F1} deg off the line, {x[5]:F2} m/s"));
        return true;
    }

    /// <summary>
    /// A catch flying its plan whose pins will end outside the arms' gate (GuidanceModeGuards.CatchPinsMissPredicted, from the pins' distance off the axis, how fast it
    /// opens and the plan's time left, at the way back's lateral acceleration) with no re-solve paid for (CatchReSolvePaid): waved off now, while the climb is, rather
    /// than at the plan's end (r4 p4: visible from about 268 s, waved off at 276 s with nothing left for the climb). A miss the budget pays a re-solve for is left to the
    /// plan's end, where the off-arms rule solves again. Before that, whatever the prediction: the pins outside the gate, not closing in time, with the budget down to
    /// the way back (GuidanceModeGuards.CatchLivePlanWaveOffDue, phys1wb). True when it waved off.
    /// </summary>
    private static bool CatchMissWithoutBudget(Vehicle vehicle, IParentBody parent, CatchAim aim, double[] x, double now)
    {
        if (!GuidanceModeGuards.CatchWavesOff)
            return false;
        ref ManualControlInputs manual = ref ManualInputs(vehicle);
        if (!(manual.EngineOn && manual.EngineThrottle > 0f) || Api.ExternalContact.IsHeld(vehicle))
            return false;
        Ksa6DofPlan plan = _s.SixDofLastPublishedPlan;
        double left = plan.SolveTime + plan.Duration - now;
        if (!(left >= 0.0))
            return false;
        CatchPinsAt(aim, x, out double pinsAbove, out double offAxis, out double twist);
        // How fast the pins' distance off the axis opens: the same distance a tenth of a second on along the velocity.
        const double ahead = 0.1;
        double[] xa = (double[])x.Clone();
        xa[0] += x[3] * ahead;
        xa[1] += x[4] * ahead;
        xa[2] += x[5] * ahead;
        CatchPinsAt(aim, xa, out _, out double offAhead, out _);
        double opening = (offAhead - offAxis) / ahead;
        if (!CatchWaveOffBudget(vehicle, parent, aim, out double budget, out double floorThrust))
            return false;
        double back = CatchBackS(vehicle, parent, floorThrust, offAxis, out double lateral);
        double solve = CatchSolveAllowanceS();
        // An arrival the arms can still take is flown on (CatchArrivingInReach, q4br4); otherwise the budget's last line on a live plan, as the try at the axis has it
        // (CatchBudgetSpent), then the predicted miss with no re-solve paid for (GuidanceModeGuards.CatchLivePlanWaveOff).
        GuidanceModeGuards.CatchLiveWaveOff rule = GuidanceModeGuards.CatchLivePlanWaveOff(budget, back, solve, offAxis, opening, left, lateral,
            pinsAbove, -x[5], CatchReachAtRails(aim));
        if (rule == GuidanceModeGuards.CatchLiveWaveOff.LastLine)
        {
            CatchOffArmsWaveOff(vehicle, parent, aim, now,
                FormattableString.Invariant($"THE PINS ARE {offAxis:F2} m OFF THE AXIS (OPENING {opening:F2} m/s, {left:F1} s OF PLAN LEFT) AND THE PROPELLANT IS DOWN TO THE WAY BACK ({budget:F1} s SPARE AFTER THE WAVE-OFF, {back:F1} s BACK TO THE AXIS)"),
                FormattableString.Invariant($"pins {pinsAbove:F2} m over the rails, {offAxis:F2} m off the axis, {twist:F1} deg off the line, {x[5]:F2} m/s"));
            return true;
        }
        if (rule != GuidanceModeGuards.CatchLiveWaveOff.PredictedMiss)
            return false;
        CatchOffArmsWaveOff(vehicle, parent, aim, now,
            FormattableString.Invariant($"THE PINS WILL END MORE THAN {GuidanceModeGuards.CatchStallOffAxisM:F1} m OFF THE AXIS ({offAxis:F2} m OFF, OPENING {opening:F2} m/s, {left:F1} s OF PLAN LEFT), AND NO RE-SOLVE IS PAID FOR ({budget:F1} s SPARE AFTER THE WAVE-OFF, {solve:F1} s TO SOLVE AND {back:F1} s BACK TO THE AXIS)"),
            FormattableString.Invariant($"pins {pinsAbove:F2} m over the rails, {offAxis:F2} m off the axis, {twist:F1} deg off the line, {x[5]:F2} m/s"));
        return true;
    }

    /// <summary>
    /// A catch with no plan near its end (NoPlanNearGround: the plan lost, or the burn taken with none), never handed to terminal hover: solved again to the catch's end
    /// with the engine held lit, as the off-arms rule's re-solve (CatchReSolveToAxis), while that is paid for (CatchReSolvePaid) and the pins are above the rails with a
    /// re-solve left (CatchOffArmsReSolves); otherwise waved off. Takes the step, except with wave-offs off and the pins under the rails.
    /// </summary>
    private static bool CatchLostPlan(Vehicle vehicle, IParentBody parent, double3 siteCci, CatchAim aim, double[] x, double now, string what)
    {
        CatchPinsAt(aim, x, out double pinsAbove, out double offAxis, out double twist);
        string where = FormattableString.Invariant($"pins {pinsAbove:F2} m over the rails, {offAxis:F2} m off the axis, {twist:F1} deg off the line, {x[5]:F2} m/s");
        _s.CatchStalledSince = double.NaN;
        bool lit = ManualInputs(vehicle).EngineOn && ManualInputs(vehicle).EngineThrottle > 0f;
        // Wave-offs off (GuidanceModeGuards.CatchWavesOff): solved again however often while the pins are above the rails, lit or not (the no-plan law lights it when the
        // stop needs it); under them the step goes on as without this rule.
        if (!GuidanceModeGuards.CatchWavesOff && !(pinsAbove > 0.0))
            return false;
        if (GuidanceModeGuards.CatchWavesOff && (!lit || !(pinsAbove > 0.0) || aim.OffArmsReSolves >= GuidanceModeGuards.CatchOffArmsReSolves))
        {
            CatchOffArmsWaveOff(vehicle, parent, aim, now, $"TOUCHDOWN {what}", where, "NO PLAN");
            return true;
        }
        if (!CatchReSolvePaid(vehicle, parent, aim, offAxis, out string paid))
        {
            CatchOffArmsWaveOff(vehicle, parent, aim, now, $"TOUCHDOWN {what}, AND NO RE-SOLVE PAID FOR ({paid})", where, "NO PLAN");
            return true;
        }
        CatchReSolveToAxis(vehicle, parent, siteCci, aim, x, now, $"TOUCHDOWN {what}: NOT HANDED TO THE HOVER. ENGINE KEPT LIT, SOLVING AGAIN TO THE CATCH",
            $"TOUCHDOWN {what}, AND NOTHING TO SOLVE WITH", where, "NO PLAN");
        return true;
    }

    /// <summary>
    /// A catch with no plan in its burn (touchdown converging, its last plan run out): waved off when GuidanceModeGuards.CatchNoPlanWaveOff says so, from the budget, the
    /// way back from the pins' distance off the axis, how long it has converged against the solve's allowance, and the time left to the catch height. True when it
    /// waved off.
    /// </summary>
    private static bool CatchNoPlanInBurn(Vehicle vehicle, IParentBody parent, CatchAim aim, double[] x, double now)
    {
        if (!GuidanceModeGuards.CatchWavesOff || !CatchWaveOffBudget(vehicle, parent, aim, out double budget, out double floorThrust))
            return false;
        CatchPinsAt(aim, x, out double pinsAbove, out double offAxis, out double twist);
        // The way back from where the centre of mass is off the axis: in the burn the craft is tilted, and its pins swing far off the axis with the tilt alone (r4 p3,
        // caught: 405 m at 59 deg), where the plan rights it on the way down.
        double comOff = Math.Sqrt(Math.Pow(x[0] - (aim.CradleAt?[0] ?? 0.0), 2) + Math.Pow(x[1] - (aim.CradleAt?[1] ?? 0.0), 2));
        double back = CatchBackS(vehicle, parent, floorThrust, comOff, out _);
        double converging = double.IsFinite(_s.SixDofConvergingSince) ? now - _s.SixDofConvergingSince : 0.0;
        // THE CATCH HEIGHT IS THE PLAN'S END (2026-12-06 review, P3): the centre of mass where the pins meet the rails, the fitting's height over it (less the
        //  clearance) below the catch point (SixDofTargetComAltM), not the catch point itself, which the centre of mass passes with the pins still that far up. Measured from the catch point the
        //  time left read short by the fitting's height (about 1.5 s at 20 m/s on the Starship), and once the centre of mass was under the point it read none at all.
        double comAbove = x[2] - _s.SixDofTargetComAltM;
        double sink = Math.Max(-x[5], 0.0);
        double allowance = CatchSolveAllowanceS();
        if (!GuidanceModeGuards.CatchNoPlanWaveOff(budget, back, converging, allowance, comAbove, sink))
            return false;
        double toCatch = sink > 0.0 && comAbove > 0.0 ? 2.0 * comAbove / sink : double.NaN;
        CatchOffArmsWaveOff(vehicle, parent, aim, now,
            FormattableString.Invariant($"NO PLAN IN THE BURN FOR {converging:F1} s OF {allowance:F1} ({comAbove:F0} m ABOVE THE CATCH HEIGHT, {toCatch:F1} s TO IT, {comOff:F1} m OFF THE AXIS AND {back:F1} s BACK TO IT, {budget:F1} s SPARE AFTER THE WAVE-OFF)"),
            FormattableString.Invariant($"pins {pinsAbove:F2} m over the rails, {offAxis:F2} m off the axis, {twist:F1} deg off the line, {x[5]:F2} m/s"), "NO PLAN");
        return true;
    }

    /// <summary>Relights allowed while flying to contact after the plan.</summary>
    private const int SixDofMaxContactRelights = 1;

    /// <summary>
    /// ONE RELIGHT, THEN NONE. Flying to contact, both rules above cut the engine whenever holding the sink would need less than its minimum thrust while the craft climbs, and light it again as it sinks: on a booster whose minimum thrust is about its weight that is a cut and a relight every second or two, all the way down (2026-11-20: 6.6 s of it, drifting to 14.9 m from the target). A real engine cannot relight like that. Once it has been relit once here, a cut is final and the craft falls the rest of the way.
    /// </summary>
    private static void LimitContactRelights(Vehicle vehicle, double now)
    {
        ref ManualControlInputs manual = ref ManualInputs(vehicle);
        bool lit = manual.EngineOn && manual.EngineThrottle > 0f;
        if (lit && !_s.SixDofContactEngineLit)
        {
            if (_s.SixDofContactRelights >= SixDofMaxContactRelights)
            {
                float asked = manual.EngineThrottle;
                manual.EngineOn = false;
                manual.EngineThrottle = 0f;
                _s.LastThrottle = 0.0;
                lit = false;
                // SAY WHAT IS FLOWN. The rule that asked for the light has already written what it would fly (FlyWithoutPlan's "STOPPING ON PAD AT n % THROTTLE"),
                // and this refusal zeroed it silently: at w3 p1-005653 (2026-12-12) the status read 100 % for 50 steps while 0 % was flown and the ship fell past the
                // arms. No count of relights used: the cut supervisor's and the stall rule's latches refuse here too with none used.
                string refused = FormattableString.Invariant($"NO RELIGHT LEFT FLYING TO CONTACT: THE POST-PLAN RULES ASKED {asked:P0}, ENGINE HELD OFF, FALLING TO CONTACT.");
                _s.WarnError(refused);
                if (!_s.SixDofContactRelightRefusedSaid)
                {
                    _s.SixDofContactRelightRefusedSaid = true;
                    SixDofLog.Event(_s, now, refused);
                    GuidanceLog.Info(vehicle, "Touchdown guidance: " + refused);
                }
            }
            else
            {
                _s.SixDofContactRelights++;
                string why = FormattableString.Invariant($"RELIGHT {_s.SixDofContactRelights} OF {SixDofMaxContactRelights} FLYING TO CONTACT: the next cut is final.");
                SixDofLog.Event(_s, now, why);
                GuidanceLog.Info(vehicle, "Touchdown guidance: " + why);
            }
        }
        _s.SixDofContactEngineLit = lit;
    }

    /// <summary>The engine holds a sink rate down to contact: SixDofTouchdownSinkMs at and below the plan end, faster above it. Asked for less than the minimum thrust while climbing, the engine goes off and gravity takes the climb out.</summary>
    private static void SinkToContact(Vehicle vehicle, IParentBody parent, double3 siteCci, double[] x)
    {
        double3 position = vehicle.Orbit.StateVectors.PositionCci;
        double3 up = double3.Normalize(position);
        double vertical = Math.Max(double3.Dot(KsaFrameBridge.ThrustAxisCci(vehicle), up), 0.5);
        double rate = Math.Min(SixDofTouchdownSinkMs + SixDofSinkPerM * Math.Max(x[2] - _s.SixDofTargetComAltM, 0.0), SixDofSinkMaxMs);
        double gravity = parent.Mu / position.LengthSquared() - PostPlanBiasUp();
        double demand = vehicle.TotalMass * (gravity + SixDofSinkGain * (-rate - x[5])) / vertical;
        double pressure = KsaEnginePerf.AmbientPressureAt(parent, siteCci.Length() - parent.MeanRadius + x[2]);
        KsaEnginePerf.ThrustCommand command = KsaEnginePerf.CommandForThrust(vehicle, demand, pressure);
        bool climbing = command.Status == KsaEnginePerf.ThrustStatus.BelowMinimum && x[5] > SixDofClimbCutMs;
        double throttle = climbing ? 0.0 : command.Throttle;
        ref ManualControlInputs manual = ref ManualInputs(vehicle);
        manual.EngineOn = throttle > 0.0;
        manual.EngineThrottle = (float)throttle;
        _s.LastThrottle = throttle;
    }

    private static void Step6DofCore(Vehicle vehicle)
    {
        // No vehicle-identity guard any more, and none needed: the state IS keyed on the vehicle, so a save load or a vessel switch simply arrives with different state rather than with the wrong state.
        // The old guard existed only because one set of statics had to serve every craft.
        // STAGING TERMINATES GUIDANCE ON THE STAGE THAT LOST PARTS.
        //
        // KSA keeps the SAME Vehicle object through a separation - it calls UpdateAfterPartTreeModification on it - and the discarded stage becomes a new one.
        // So keying state on the vehicle already does most of the work: the upper stage carries its guidance across the event, and the spent booster arrives as a craft with no state and is simply not flown.
        //
        // What that does NOT cover is the vehicle that KEPT the state suddenly being a different rocket.
        // Tmax, the inertia and the whole trajectory were built for a stack that no longer exists, and the plan is not merely stale but wrong about the vehicle.
        // Terminating is the honest default: re-engaging is one button, and it rebuilds the config against what is actually there.
        if (_s.Active && _s.LastMass > 0.0)
        {
            double m = vehicle.TotalMass;
            if (m < _s.LastMass * (1.0 - StagingMassDropFraction))
            {
                SixDofLog.Event(_s, SimNow(),
                    $"STAGED: mass {_s.LastMass:F0} -> {m:F0} kg in one step - the plan was " +
                    "built for a different vehicle. Terminating touchdown guidance.");
                Disengage6Dof(vehicle, cutEngine: false);
                EndTouchdownBadly(vehicle, "TOUCHDOWN STOPPED: STAGED",
                    "STAGED IN FLIGHT. TOUCHDOWN ENDED. RESTART TO PLAN FOR THE REMAINING VEHICLE.");
                return;
            }
        }
        _s.LastMass = vehicle.TotalMass;

        IParentBody parent = vehicle.Orbit.Parent;
        double3 siteCci = SiteDirCciAt(parent, 0) * (parent.MeanRadius + SiteTerrainHeight(parent));
        KsaFrameBridge.SiteFrame frame = KsaFrameBridge.BuildSiteFrame(siteCci);
        double[] x = KsaFrameBridge.ToModelState(vehicle, frame);
        double now = SimNow();
        // AFC_X_LIT_END_BOUND: the site the frame was just built on, before anything below solves or restarts, so a retarget (LAND AT, a divert, a catch point that
        // moved) lets the lit end bound go: the end stays at (0, 0) in the frame, only the site moves (nothing while the switch is off).
        if (TouchdownSwitches.LitEndBound)
            _s.Guidance?.NoteLandingSite(_s.SiteLatDeg, _s.SiteLonDeg, parent.MeanRadius);
        // The touchdown experiments' notes (TouchdownSwitches); none while they are unset.
        SayTouchdownSwitchNotes(vehicle, now);
        // AFC_X_COAST_ON_PATH: no coast path reference on the guidance flying the craft (nothing while unset).
        ClearFlyingCoastReference();

        // Same trace the descent plot draws for G-FOLD and hover, so the 6-DOF page shows a flown path against its plan too.
        if (_s.Active)
        {
            // KsaFrameBridge's frame is Z-UP, unlike the G-FOLD one.
            double3 sdLocal = frame.PosToLocal(vehicle.Orbit.StateVectors.PositionCci);
            RecordGfoldTrace(Math.Sqrt(sdLocal.X * sdLocal.X + sdLocal.Y * sdLocal.Y), sdLocal.Z);
        }

        // A catch wave-off in the post-plan sink: the sink only ever comes straight down, which here is onto the launch mount under the catch, so it is left for a
        // cold solve to the divert site, the engine kept as it is and the no-plan law holding the craft until the plan lands (KeepFlyingWithoutPlan).
        if (_s.SixDofDivertPending)
        {
            // Not while the worker still solves on this guidance: BeginCold reinitialises the solver out from under it (the restart branch's GuidanceIdle). The sink to
            // contact collects no results, so its last one is collected here; the no-plan law holds the craft meanwhile, a lit engine kept lit (FlyWithoutPlan).
            if (_s.Active && _s.SixDofToContact && !HasTouchedDown(vehicle) && !CollectForColdSolve(vehicle, x, now))
            {
                FlyWithoutPlan(vehicle, parent, siteCci, x, "CATCH WAVE-OFF, SOLVER BUSY");
                return;
            }
            _s.SixDofDivertPending = false;
            if (_s.Active && _s.SixDofToContact && !HasTouchedDown(vehicle))
            {
                _s.SixDofToContact = false;
                _s.SixDofSeenDescending = false;
                SixDofLog.Event(_s, now, "CATCH WAVE-OFF IN THE SINK TO CONTACT: SOLVING AGAIN FOR THE DIVERT SITE.");
                GuidanceLog.Info(vehicle, "Touchdown guidance: the catch waved the craft off after the plan's end, so it leaves the sink to contact and solves for the divert site.");
                if (KeepFlyingWithoutPlan(vehicle, parent, siteCci, x, now, "CATCH WAVE-OFF"))
                    return;
            }
        }

        if (_s.Active && _s.SixDofToContact)
        {
            StepSixDofToContact(vehicle, parent, siteCci, now, x);
            return;
        }

        bool firstBrakingCommand = false;
        // A direct engage waits for the flaps' tables, flying the no-plan law meanwhile (TouchdownWaitsForSurfaces).
        if (_s.EngagePending && !(_s.SixDofStandby && _s.Guidance != null))
        {
            EnsureBoostbackAero(vehicle, parent);
            if (TouchdownWaitsForSurfaces(vehicle, out string waitWhy))
            {
                FlyWithoutPlan(vehicle, parent, siteCci, x, waitWhy);
                return;
            }
        }
        if (_s.EngagePending)
        {
            _s.EngagePending = false;
            // A standby has been solving through the 3-DOF's burn, and takes over where it is.
            if (_s.SixDofStandby && _s.Guidance != null)
            {
                firstBrakingCommand = _s.SixDofFromBrakingBurn;
                PromoteSixDofStandby(vehicle, now, x);
            }
            else
            {
                StopSixDofStandby();
                if (!Engage6Dof(vehicle, parent, siteCci, x, now))
                    return;
            }
            double speed = Universe.GetSimulationSpeed();
            if (Universe.IsAutoWarpActive || speed > 1.0)
            {
                Universe.ResetSimulationSpeed();
                GuidanceLog.Info(vehicle, $"Touchdown guidance set simulation speed from {speed:F1}x to 1x.");
            }
            // A synchronous solve publishes its first gimbal and engine command further down in this same step, so the craft is acquired here and not on the next step's entry.
            AcquireControl(vehicle);
        }

        // Collect before a restart or node rebuild can change the source guidance.
        Ksa6DofSolveResult coldResult = null;
        Ksa6DofSolveResult result = null;
        if (_s.Worker != null && _s.Worker.TryCollect(out result) && result.Job == Ksa6DofJob.Rebuild)
        {
            FinishNodeRebuild(result, now);
            result = null;
        }
        else if (result is { Job: Ksa6DofJob.Probe })
        {
            FinishCatchProbe(vehicle, result, x, now);
            result = null;
        }
        if (result != null
            && (result.Matches(_s.Converging ? Ksa6DofJob.StepCold : Ksa6DofJob.Update, _s.Guidance)
                || (!_s.Converging && result.Matches(Ksa6DofJob.Track, _s.Guidance))))
        {
            if (result.Faulted)
            {
                string error = (result.Job == Ksa6DofJob.StepCold ? "COLD" : "WARM")
                    + " SOLVE FAILED: " + result.Error;
                SixDofLog.Event(_s, now, error);
                if (!RestartAfterFault(vehicle, "TOUCHDOWN STOPPED: SOLVER FAULT", error))
                {
                    Disengage6Dof(vehicle);
                    EndTouchdownBadly(vehicle, "TOUCHDOWN STOPPED: SOLVER FAULT", error);
                }
                return;
            }
            if (result.Job == Ksa6DofJob.StepCold && _s.Converging)
            {
                coldResult = result;
            }
            else if (!_s.Converging)
            {
                _s.DidSolve = true;
                if (result.Ok) OnSolveSucceeded(now, x);
                else OnSolveRefused(now, result.Error);
            }
        }

        // THE LAST PLAN PUBLISHED.
        // Its expiry runs from when it was solved, across refused re-solves, restarts and node changes, so a run of failed attempts cannot keep resetting it.
        // A plan the worker published counts once its result is collected, because until then the cold solve is still running.
        Ksa6DofPlan publishedPlan = _s.Guidance?.Published;
        bool newPlan = publishedPlan != null
            && !ReferenceEquals(publishedPlan, _s.SixDofLastPublishedPlan);
        if (newPlan && (!_s.Converging || coldResult?.Ok == true))
            NotePublishedPlan(publishedPlan, now);
        bool lastPlanExpired = _s.SixDofLastPublishedPlan != null
            && now - _s.SixDofLastPublishedPlan.SolveTime >= _s.SixDofLastPublishedPlan.Duration;

        // STOPPED SHORT, OR NO PLAN NEAR THE GROUND. The 6-DOF model keeps the engine lit at T >= Tmin, so a craft whose minimum thrust is above its weight climbs from wherever it stops, and no plan with the engine lit brings it back down: the engine is cut. A plan lost near the ground goes to terminal hover when the craft can hold its weight. Neither falls back to G-FOLD, which cannot plan what 6-DOF could not.
        if (NoPlanNearGround(vehicle, parent, siteCci, x, now, lastPlanExpired))
            return;

        // TOUCHDOWN.
        // Without this the guidance kept commanding the plan's terminal control forever after arriving - nothing watched the ground, nothing cut the engine.
        // Armed only once the vehicle has been seen OFF the ground, because a vehicle on the pad already reports contact against the pad.
        // Ahead of the restart branch: the plan ends at the first contact, so contact is the plan's own end, and the last re-solves of a collapsing horizon are the likeliest to be refused into a restart. Behind it, contact during a restart left the engine burning on the pad.
        //
        // This MUST live in the step, not the draw: the draw only runs when the tab is open, and writes from it are erased by the sim copy-back a frame later.
        if (_s.Active && _s.Guidance != null)
        {
            // Held by something else (Api.ExternalContact) counts as contact, and it ends the landing whether or not the craft was seen off the ground: whatever holds it said so.
            // For a tower catch Held is both sprung strips bearing: the ship's contact, as the legs' is on the ground, so the cut here is the touchdown rule. The plan never flies the stroke.
            bool held = Api.ExternalContact.IsHeld(vehicle);
            if (!HasTouchedDown(vehicle))
            {
                _s.TouchdownArmed = true;
            }
            else if (_s.TouchdownArmed || held)
            {
                if (held)
                    CutEngineNow(vehicle, "HELD");
                SixDofLog.Event(_s, now, $"TOUCHDOWN at alt {x[2]:F1} m (plan end {_s.SixDofTargetComAltM:F1} m), vz {x[5]:F2} m/s, " +
                                     $"lateral {Math.Sqrt(x[0] * x[0] + x[1] * x[1]):F1} m from target, {Math.Sqrt(x[3] * x[3] + x[4] * x[4]):F1} m/s sideways" + TipText(vehicle, x));
                // In the game log too: without it a landing reads the same there as an abort.
                GuidanceLog.Info(vehicle, $"Touchdown guidance: touchdown at {-x[5]:F1} m/s down and {Math.Sqrt(x[3] * x[3] + x[4] * x[4]):F1} m/s sideways, " +
                                          $"{Math.Sqrt(x[0] * x[0] + x[1] * x[1]):F1} m from the target - engine cut.");
                ReportLogStop(SixDofLog.Stop(_s));
                Disengage6Dof(vehicle);
                _s.Error = "TOUCHDOWN. ENGINE CUT. GUIDANCE ENDED.";
                // Caught: the landing is over, and so is the catch aim; the craft's own heights, legs and ground come back for whatever it flies next.
                if (held)
                    EndCatchAim(vehicle, "CAUGHT");
                return;
            }
        }

        // The off-arms re-solve's cold solve held back for the worker (CatchOffTheArms): started once it is idle.
        if (StepCatchOffArmsColdPending(vehicle, parent, siteCci, x, now))
            return;

        // The UI changes the requested mode.
        // Keep the worker until its current result is collected, so inline work cannot share the same mutable solver.
        if (!_s.SixDofThreaded && _s.Worker != null && _s.Worker.TryStopWhenIdle())
            _s.Worker = null;
        else if (_s.SixDofThreaded && _s.Active && _s.Worker == null)
            _s.Worker = new Ksa6DofSolveWorker();

        // CIRCUIT BREAKER.
        // A long run of refusals means the plan is stale, the vehicle has diverged from it, and every further Update is running the wide-trust- region retry - so failure costs MORE than success and the loop digs itself deeper.
        // Once that happens the answer is not to keep hammering it: throw the plan away and cold-start again, spread over frames so it does not stall the sim thread.
        // ESCALATION LADDER.
        // Each rung is only reached when the cheaper one below has stopped working.
        //
        // 1. warm re-solve, carried trust region (Update, normal case)
        // 2. wide trust region, re-linearised (Update's retry, on divergence)
        // 3. RESTART ON THE CURRENT PLAN (here, on a run of refusals)
        // 4. cold re-seed from a straight line (here, on drift)
        //
        // The two triggers need different remedies because they identify different faults:
        //
        // - Drift means the vehicle is not where its plan says, so rung 4 replaces the inconsistent trajectory with a straight-line seed.
        //
        // - A run of refusals means the plan failed the defect gate, even when the geometry is usually fine and drift is nil.
        // - The loop cannot take an accepted step, so a straight-line seed would discard a converged trajectory for one that is not dynamically feasible.
        // - Rung 3 keeps the plan and rebuilds the solver around it.
        //
        // When the loop is stuck, change the solve rather than the trajectory.
        // Reads the PUBLISHED plan, so it is safe while a solve is in flight - see Ksa6DofGuidance.MeasureDrift.
        double drift = _s.Guidance != null ? _s.Guidance.MeasureDrift(x, now) : 0.0;
        double driftLimit = SixDofRestartDriftLimit(x[2]);
        bool driftedOff = _s.Guidance != null && _s.Guidance.HasPlan && drift > driftLimit;

        // GuidanceIdle: a cold restart calls BeginCold, which reinitialises the solver out from under anything using it.
        // While a solve is in flight the worker owns the guidance outright, so this waits - a cycle of delay on a restart that only fires after fifteen refusals is not a cost worth worrying about.
        if (!firstBrakingCommand && !_s.Converging && _s.Guidance != null && GuidanceIdle &&
            (driftedOff || _s.RefusalRun >= RefusalsBeforeRestart))
        {
            var xfR = PlanEndState(x);
            // No pacing when threaded: spacing iterations out exists to keep frames smooth, and off the sim thread there is no frame to protect - it would only make the vehicle fall further before it has a plan.
            _s.Guidance.ColdIterationIntervalS = _s.SixDofThreaded ? 0.0 : _s.SixDofColdIntervalS;
            double sigmaR = Math.Max(_s.Guidance.Sigma, SixDofSeedFloor);

            // Refusals keep the plan; drift does not.
            // BeginWarmRestart declines if there is no plan to keep, in which case there is nothing to choose between them and the straight line is all that is left.
            bool keptPlan = !driftedOff && _s.Guidance.BeginWarmRestart(x, xfR, sigmaR, now);
            if (!keptPlan)
                _s.Guidance.BeginCold(x, xfR, sigmaR, simNow: now);
            _s.SixDofRestartGeneration++;

            SixDofLog.Event(_s, now,
                (keptPlan ? "WARM RESTART" : "COLD RESTART") + $" at alt {x[2]:F0} m: " +
                (driftedOff ? $"drifted {drift:F0} m from the plan (limit {driftLimit:F0} m)"
                            : $"{_s.RefusalRun} refused re-solves, drift {drift:F0} m of " +
                              $"{driftLimit:F0} m") +
                $" - plan {_s.Guidance.PlanElapsed:F1} s stale, defect {_s.Guidance.DefectText}" +
                (keptPlan ? " - reseeding from the existing plan"
                          : " - reseeding from a straight line, flying the last plan untracked meanwhile"));
            _s.Converging = true;
            _s.ColdFrames = 0;
            _s.RefusalRun = 0;
            // The plan a cold restart abandons is flown open loop until the new one lands; see SixDofRestartOpenLoop.
            _s.SixDofRestartOpenLoop = !keptPlan;
            _s.DiagError("re-converging...");
        }

        // Advance a spread cold solve.
        // Before the first plan the attitude held from the previous mode steers. A restart after a plan keeps flying that plan until it expires, see FlyLastPlanWhileConverging, which runs on every exit that leaves the restart unfinished. A restart that converges falls through to the new plan's command below.
        if (!_s.Converging)
            _s.SixDofConvergingSince = double.NaN;
        if (_s.Converging)
        {
            LogSixDofConvergence(vehicle, x, now);
            // A solve that has no plan for a craft in the air after SixDofGfoldAfterS hands the craft to G-FOLD when G-FOLD can fly it, while there is still height for its plan. The count of solver steps below does not bound that time, because one step can take a second. A craft G-FOLD cannot fly is asked again after the same time.
            if (!double.IsFinite(_s.SixDofConvergingSince))
                _s.SixDofConvergingSince = now;
            // A CATCH WITH NO PLAN IN ITS BURN (CatchNoPlanWaveOff): no G-FOLD to fall back to, so it waves off while the climb is paid for, the allowance runs out, or the
            // time left to the catch height is under the way back to the axis (r4 p5). Only in the burn (taken lit, or lit since): a first cold solve in the coast before
            // ignition, with no standby plan, goes on solving as before.
            if (_s.Catch is { } noPlanAim && _s.CatchWaveOff == null && !_s.CatchOffArmsSolving && !_s.CatchOffArmsFlying && !HasTouchedDown(vehicle)
                && (_s.SixDofTookBurn || ManualInputs(vehicle).EngineOn)
                && (lastPlanExpired || _s.SixDofLastPublishedPlan == null) && CatchNoPlanInBurn(vehicle, parent, noPlanAim, x, now))
                return;
            if (now - _s.SixDofConvergingSince > SixDofGfoldAfterS && !HasTouchedDown(vehicle))
            {
                if (FallBackToGfold(vehicle, now, FormattableString.Invariant($"no plan after {SixDofGfoldAfterS:F0} s")))
                    return;
                // A catch solving again toward the axis (CatchOffTheArms) that has no plan by now cannot get there: waved off, not dropped beside the arms. So is one
                // whose re-solve's plan was flying when a drift or refusal restart began converging again (FallBackToGfold refuses a catch, so this clock only resets).
                // With guidance's wave-offs off (GuidanceModeGuards.CatchWavesOff) it goes on solving.
                if (GuidanceModeGuards.CatchWavesOff && _s.Catch is { } offArms && (_s.CatchOffArmsSolving || _s.CatchOffArmsFlying))
                {
                    CatchPinsAt(offArms, x, out double pinsAbove, out double offAxis, out double twist);
                    CatchOffArmsWaveOff(vehicle, parent, offArms, now, FormattableString.Invariant($"NO PLAN BACK TO THE AXIS AFTER {SixDofGfoldAfterS:F0} s"),
                        FormattableString.Invariant($"pins {pinsAbove:F2} m over the rails, {offAxis:F2} m off the axis, {twist:F1} deg off the line, {x[5]:F2} m/s"));
                    return;
                }
                _s.SixDofConvergingSince = now;
            }
            if (!GuidanceIdle)
            {
                FlyLastPlanWhileConverging(vehicle, parent, siteCci, x, now);
                return;
            }

            _s.ColdFrames++;

            // THE COLD SOLVE IS A SOLVE TOO.
            // Threading Update alone left this running inline, and flight log 20260809-113132 hitched throughout because of it - three cold solves of a dozen iterations each, every one on the sim thread at up to 300 ms a piece.
            //
            // Dispatched one iteration at a time rather than looping on the worker, so the anchor stays as fresh as it was inline: at 126 m/s the vehicle falls over a hundred metres during a cold solve, and freezing x0 for the whole of it would seed the first warm cycle from where the vehicle used to be.
            bool coldDone;
            string coldError;
            if (coldResult != null)
            {
                coldDone = coldResult.Ok;
                coldError = coldResult.Error;
            }
            else if (_s.Worker != null)
            {
                _s.Worker.TryDispatchStepCold(_s.Guidance, x, now);
                FlyLastPlanWhileConverging(vehicle, parent, siteCci, x, now);
                return;
            }
            else
            {
                coldDone = _s.Guidance.StepCold(x, now);
                coldError = _s.Guidance.Error;
            }

            // A stuck spread solve starts itself again (Ksa6DofGuidance.StepCold); say so.
            string stuck = _s.Guidance.TakeStuckRestartNote();
            if (stuck != null)
                SixDofLog.Event(_s, now, $"{stuck}, at alt {x[2]:F0} m");

            if (coldDone)
            {
                _s.Converging = false;
                _s.SixDofRestartOpenLoop = false;
                _s.Error = "";
                SixDofLog.Event(_s, now,
                    $"COLD SOLVE CONVERGED in {_s.Guidance.LastIterations} iterations spread over " +
                    $"{_s.ColdFrames} frames, defect {_s.Guidance.DefectText}, " +
                    $"sigma {_s.Guidance.Sigma:F1} s");
                SixDofLog.PlanSnapshot(_s, now, _s.Guidance.Published);
            }
            else if (_s.Guidance.NeedsMoreNodes && _s.Guidance.Nodes < MaxNodes && CatchColdRunsOn(now))
            {
                // A catch's cold solve taken running from its standby, no plan yet, runs on at its node count while it is not stalled (CatchColdRunsOn).
                _s.DiagError($"converging... {_s.Guidance.LastIterations} iterations, defect {_s.Guidance.DefectText}");
                FlyLastPlanWhileConverging(vehicle, parent, siteCci, x, now);
                return;
            }
            else if (_s.Guidance.NeedsMoreNodes && _s.Guidance.Nodes < MaxNodes)
            {
                // Increase the node count when the cold solve stops improving above the warm-loop gate, because repeating the same node count repeats the same problem.
                int nodes = Math.Clamp(FinerNodeRung(_s.Guidance.Nodes), MinNodes, MaxNodes);

                SixDofLog.Event(_s, now,
                    $"COLD SOLVE stalled at {_s.Guidance.DefectText} with {_s.Guidance.Nodes} nodes " +
                    $"after {_s.Guidance.LastIterations} iterations - retrying at {nodes} nodes");

                var xfMore = PlanEndState(x);
                double retrySigma = RetrySigma(_s.Guidance);
                bool rebuilt = _s.Guidance.HasPlan
                    ? RebuildAt(vehicle, parent, siteCci, x, now, nodes)
                    : RebuildUnplannedColdAt(vehicle, parent, siteCci, x, now, nodes);
                if (rebuilt)
                {
                    Ksa6DofPlan rebuiltPlan = _s.Guidance.Published;
                    if (rebuiltPlan != null && !ReferenceEquals(rebuiltPlan, _s.SixDofLastPublishedPlan))
                        NotePublishedPlan(rebuiltPlan, now, solved: false);
                    _s.Guidance.ColdIterationIntervalS = _s.SixDofThreaded ? 0.0 : _s.SixDofColdIntervalS;
                    // A rebuild that carried the plan across continues its horizon; one without a plan continues the stalled solve's.
                    double sigma = rebuiltPlan != null
                        ? Math.Max(_s.Guidance.Sigma, SixDofSeedFloor) : retrySigma;
                    _s.Guidance.BeginCold(x, xfMore,
                        Math.Clamp(sigma, _s.Guidance.SigmaMin, _s.Guidance.SigmaMax), simNow: now);
                    _s.ColdFrames = 0;
                }
                else
                {
                    // The rebuild itself failed, so there is nothing finer to try.
                    // Fall back to the loose cold gate rather than never engaging.
                    SixDofLog.Event(_s, now, $"COLD SOLVE cannot rebuild at {nodes} nodes - " +
                                         "accepting the coarse plan against the cold gate");
                    if (_s.Guidance.AcceptCold(x, now))
                    {
                        _s.Converging = false;
                        _s.SixDofRestartOpenLoop = false;
                        _s.Error = "";
                    }
                    else
                    {
                        // START A FRESH COLD SOLVE rather than iterating the stalled one.
                        //
                        // Reaching here means the solve has stopped improving, a finer node count cannot be built, and the result will not pass even the loose cold gate.
                        // Returning without doing anything leaves _s.Converging set, so the next frame walks straight back into the same branch - and because "stalled" latches once ColdStallIterations is passed, it can never leave.
                        //
                        // A fresh BeginCold is not the same work again: it re-anchors at the state the vehicle is in NOW and starts the SCvx loop over.
                        // Cheap, because the iterations are spread over frames.
                        SixDofLog.Event(_s, now,
                            $"COLD SOLVE stuck after {_s.Guidance.LastIterations} iterations " +
                            $"at alt {x[2]:F0} m - starting a FRESH cold solve from the current state");
                        _s.Guidance.ColdIterationIntervalS =
                            _s.SixDofThreaded ? 0.0 : _s.SixDofColdIntervalS;
                        _s.Guidance.BeginCold(x, xfMore,
                            Math.Clamp(retrySigma, _s.Guidance.SigmaMin, _s.Guidance.SigmaMax), simNow: now);
                        _s.ColdFrames = 0;
                    }
                }
                FlyLastPlanWhileConverging(vehicle, parent, siteCci, x, now);
                return;
            }
            else
            {
                _s.DiagError($"converging... {_s.Guidance.LastIterations} iterations, " +
                               $"defect {_s.Guidance.DefectText}" +
                               (string.IsNullOrEmpty(coldError) ? "" : ": " + coldError));
                // Give up rather than fall forever if it is not going to converge.
                if (_s.ColdFrames > 240)
                {
                    string error = "COLD SOLVE FAILED: " + coldError;
                    SixDofLog.Event(_s, now, "COLD SOLVE gave up after 240 frames: " + coldError);
                    if (!KeepFlyingWithoutPlan(vehicle, parent, siteCci, x, now, error))
                    {
                        Disengage6Dof(vehicle);
                        EndTouchdownBadly(vehicle, "TOUCHDOWN: NO PLAN", error);
                    }
                }
                else
                {
                    FlyLastPlanWhileConverging(vehicle, parent, siteCci, x, now);
                }
                return;
            }
        }

        if (_s.Guidance == null || !_s.Guidance.HasPlan)
            return;

        // NO HOVER HAND-OFF ON THE WAY DOWN. The plan ends at zero/zero - at rest where the first point of the craft meets the ground - so it lands the craft itself, and a craft that cannot hover could not be handed one anyway. The hover takes over only when the plan is lost near the ground or has ended without contact, and the craft can hold its weight; see NoPlanNearGround.

        // Estimate what the model is missing BEFORE re-solving, so the optimiser plans around it rather than rediscovering it every cycle.
        // The thrust the last throttle DELIVERS, off the engines' own curve - the one the command was inverted through - not throttle x full thrust. In an atmosphere that straight line overstates low-throttle thrust by a near-constant amount (see ApplyPlanCommand), and the estimate took the difference for a missing force: on the 2026-10-09 7 t booster, about 85 kN at a quarter throttle, a -3.7 m/s^2 "gravity" every plan then braked against, stopping the booster 5 m high and climbing.
        double thrustDelivered = _s.LastThrottle > 0.0
            ? KsaEnginePerf.ThrustAtThrottle(vehicle, _s.LastThrottle,
                  KsaEnginePerf.AmbientPressureAt(parent, siteCci.Length() - parent.MeanRadius + x[2]))
            : 0.0;
        UpdateAccelBias(x, now, thrustDelivered, ThrustDirModel(vehicle, thrustDelivered), RcsForceModel(vehicle), FlownFinDeg(vehicle));
        // NO LATER IGNITION holds for as long as touchdown has the craft, whatever guidance it flies now: a rebuild without a plan (RebuildUnplannedColdAt) or a direct engage starts a fresh guidance unarmed (2026-11-27 review).
        if (_s.Active && _s.Guidance != null && !_s.Guidance.IgnitionCapArmed)
            _s.Guidance.ArmIgnitionCap();

        // NODE SCHEDULE: drop node count at fixed altitude GATES.
        //
        // The quantity worth holding roughly constant is node SPACING, not node count.
        // Node spacing is sigma/(N-1), so as the horizon collapses on approach the same N buys ever finer resolution than the problem needs, and the solve is paying for nodes that are no longer earning anything.
        // The earlier measurement that fewer nodes means more plan jump (4.0 m at N=20 against 1.0 m at N=80) was taken over a FULL-LENGTH trajectory, where N=20 meant coarse spacing; close in, the same count is fine.
        //
        // Stepped at gates rather than recomputed continuously, on purpose.
        // Every change of N rebuilds the solver and throws away the ADMM warm start (the sparsity pattern is frozen at the node count), so a continuously-tracked N would pay that on EVERY cycle and never keep a warm start at all.
        // Four transitions over a descent is affordable; four hundred is not.
        //
        // One-way, too: the ladder never steps back up.
        // Re-crossing a gate during a brief climb would rebuild twice for no benefit.
        // Same rule: StepNodeGates can call RebuildAt, which constructs a new guidance and assigns _s.Guidance.
        // Doing that while the worker holds a reference to the old one would leave a solve running on an object nothing is going to read.
        // Not before ignition: the ladder's spacing is the burn's, and a rebuild after it drops the coast.
        if (!firstBrakingCommand && _s.SixDofNodeGates && GuidanceIdle && !_s.SixDofCoastPending)
            StepNodeGates(vehicle, parent, siteCci, x, now);

        // THE MPC STEP: re-solve from the MEASURED state on a cadence.
        // This is where all the feedback in the system comes from - there is nothing else.
        //
        // The cadence timer advances ONLY ON SUCCESS.
        // Previously it was stamped before the attempt, so a failed re-solve burned the whole interval before trying again while Command kept advancing the plan clock - the plan's time index ran on along a trajectory that was never refreshed, which is the "green dot outruns the vehicle" symptom.
        // A failed solve now retries on the next step instead of letting the clock run.
        double cadence = Math.Clamp(_s.SixDofReplanSec, 0.02, 5.0);
        // Refresh inertia from the live vehicle before re-solving.
        // It changes as propellant drains, and a stale value is a SYSTEMATIC torque error that MPC structurally cannot correct - re-anchoring the state does not fix the model.
        Ksa6DofSetup.Inertia(vehicle, out double ixx, out double iyy, out double izz);
        UpdateMomentLimiter(vehicle, now);
        _s.Guidance.Inputs = _s.Guidance.Inputs.WithInertia(ixx, iyy, izz)
            .WithArm(Ksa6DofSetup.EngineArm(vehicle))
            .WithTipGeometry(TipRadiusM(_s), TipHeightNowM)
            .WithMomentLimiterExact(_s.MomentLimiterPerPa, _s.MomentLimiterStiffnessPerPa, _s.MomentLimiterDampingPerPaMs)
            .WithMomentBias(UpdateMomentBias(vehicle, x, now))
            // The catch corridor as flown (CatchCorridorNow): the standby's tightening is let go once touchdown guidance flies.
            .WithCatch(CatchCorridorNow(vehicle, parent, 0.0));
        // Flying, every solve starts from the craft as measured (the standby's hand-over start, BellyflopForecastOrigin, ends at the hand-over).
        _s.Guidance.ForecastLeadS = 0.0;
        LogAeroCheck(vehicle, x, now, "flying");
        // Where the gimbals are, for a re-solve's first gimbal command to start from (Ksa6DofGuidance.NoteGimbalLag).
        NoteGimbalLag(vehicle);
        // The end height for the next re-solve, as the propellant moves the centre of mass (Ksa6DofGuidance.TargetAltM).
        _s.Guidance.TargetAltM = _s.SixDofTargetComAltM;
        // LIT AGGRESSION (LitTimePrice): the price on the burn time once lit, read at the next solve's entry.
        _s.Guidance.LitAggression = Math.Clamp(_s.SixDofAggression, 0.0, 1.0);
        // Across, once a catcher has re-centred on the hull (Api.ExternalContact.Cradled): the end where the craft was then (CatchCradle, Ksa6DofGuidance.TargetHorizontal).
        //  With no cradle, the axis (0, 0) itself, not null: null leaves the end where it is, and a cradle latched by an aim that has since ended (a wave-off, the
        //  craft leaving the body, a rebuild that kept the old end) would otherwise go on ending every warm re-solve at that stale place. Every touchdown end is
        //  PlanEndState's, on (0, 0) without a cradle, so for every other landing this moves nothing (FollowTargetHorizontal: within 1 cm).
        _s.Guidance.TargetHorizontal = CatchCradle(vehicle, x, now) ?? NoCradle;

        // THE FEASIBILITY-FIRST IGNITION (StepIgnitionSearch): a catch in its coast searches for its latest physical ignition on a worker of its own and locks it.
        StepIgnitionSearch(vehicle, parent, siteCci, x, now);
        // NO LIGHT ON A POOR PLAN (StepCatchIgnitionHold): a catch in its coast on a plan not physical over the whole of it coasts on, its next re-solve's ignition
        // free. Not with the feasibility-first ignition, which replaces it.
        StepCatchIgnitionHold(vehicle, parent, siteCci, x, now);

        // The first command after braking handover uses the plan the braking mode checked.
        if (!firstBrakingCommand && now - _s.LastReplan >= cadence)
        {
            // Never a catch probe in place of this re-solve: the plan flown re-solves every cycle (CatchProbe.cs; a probe on the standby is cancelled at the hand-over).
            if (_s.Worker != null)
            {
                // DELAY COMPENSATION (AFC_X_SOLVE_LEAD=1): the re-solve is posed where the craft will be when its answer is flown (SolveLeadS), not where it is now.
                double lead = !_s.Worker.IsBusy ? SolveLeadS(now) : 0.0;
                double[] from = x;
                if (lead > 0.0 && _s.Guidance.PredictAlongPlan(x, now, lead, _s.SolveLeadState))
                    from = _s.SolveLeadState;
                else
                    lead = 0.0;
                if (_s.Worker.TryDispatchUpdate(_s.Guidance, from, now + lead, 5))
                {
                    _s.SolveDispatchAt = now;
                    _s.SolveDispatchLeadS = lead;
                }
            }
            else
            {
                _s.DidSolve = true;
                if (_s.Guidance.Update(x, now)) OnSolveSucceeded(now, x);
                else OnSolveRefused(now, _s.Guidance.Error);
            }
        }

        // Past the end of the plan the node index clamps, so Command would hold the terminal control indefinitely: a thrust of at least the minimum, which for a craft that cannot hover is a climb. Not guidance any more, so the craft flies the no-plan law until a re-solve lands.
        // The age and the burn time are read from the one published plan. Ksa6DofGuidance.PlanElapsed is the age at the last command, which belongs to the plan before when a re-solve has just published. Near the ground that age can be more than the burn time of the new plan, and no command would run to renew it.
        Ksa6DofPlan flying = _s.Guidance.Published;
        if (flying != null && now - flying.SolveTime > flying.Duration)
        {
            FlyWithoutPlan(vehicle, parent, siteCci, x,
                $"PLAN EXPIRED {now - flying.SolveTime - flying.Duration:F1} s AGO");
            return;
        }

        NoteSolveLatency(now);
        if (!_s.Guidance.Command(now, out double3 torqueModel, out double thrustN, x, SixDofTracker(), SixDofAttitude()))
            return;

        ApplyPlanCommand(vehicle, parent, siteCci, x, now, torqueModel, thrustN);
    }

    /// <summary>AFC_X_SOLVE_LEAD=1: warm re-solves are delay-compensated (SolveLeadS). Off by default for now.</summary>
    private static bool SolveLead => Ksa6DofGuidance.SolveLeadOn;

    /// <summary>The longest lead a re-solve is posed ahead by, s.</summary>
    private const double SolveLeadMaxS = 0.3;

    /// <summary>
    /// THE SOLVE'S LATENCY, measured: from a warm re-solve's dispatch to the step its plan is first flown, the last few (VehicleAutopilotState.SolveLatencies), whether or not the lead is on.
    /// </summary>
    private static void NoteSolveLatency(double now)
    {
        Ksa6DofPlan plan = _s.Guidance?.Published;
        if (plan == null || ReferenceEquals(plan, _s.SolveLatencyPlan))
            return;
        _s.SolveLatencyPlan = plan;
        // Only the plan the last warm dispatch produced: it carries that dispatch's stamp. A cold or restart plan, or one from a refused dispatch's successor, is not its latency.
        if (!double.IsFinite(_s.SolveDispatchAt) || Math.Abs(plan.SolveTime - (_s.SolveDispatchAt + _s.SolveDispatchLeadS)) > 1e-6)
            return;
        double latency = now - _s.SolveDispatchAt;
        _s.SolveDispatchAt = double.NaN;
        if (!(latency >= 0.0 && latency < 2.0))
            return;
        _s.SolveLatencyLastS = latency;
        _s.SolveLatencies[_s.SolveLatencyNext++ % _s.SolveLatencies.Length] = latency;
    }

    /// <summary>
    /// HOW FAR AHEAD A WARM RE-SOLVE IS POSED, s: the longest of the last four measured latencies (NoteSolveLatency), at most SolveLeadMaxS and 0.4 of the burn left, while the engine burns the plan; 0 with the switch off, before any measurement, in the coast, or with no plan.
    ///  WHY (2026-11-28). A warm re-solve started from the state at its dispatch and was stamped with its dispatch time, so the first L seconds of every plan - where it puts its correction for the craft having run behind - had passed by the time it was flown. Late in a booster's burn, with plans arriving 0.13-0.29 s old, only each plan's floor-thrust middle was ever flown: the craft fell at 2.6-4.5 m/s past 2 m and, once in four, met the ground at 1.4 m/s before the brake every plan promised (design review of the 070814 run). Real-time MPC's delay compensation: solve from the state predicted at the time the answer applies.
    /// </summary>
    private static double SolveLeadS(double now)
    {
        Ksa6DofPlan plan = _s.Guidance?.Published;
        if (!SolveLead || plan == null || _s.Guidance.InCoast || _s.CatchIgnitionHolding)
            return 0.0;
        double worst = 0.0;
        int n = Math.Min(_s.SolveLatencyNext, _s.SolveLatencies.Length);
        for (int i = 0; i < n; i++)
            worst = Math.Max(worst, _s.SolveLatencies[i]);
        double left = plan.Duration - (now - plan.SolveTime);
        if (!(left > 0.0))
            return 0.0;
        return Math.Clamp(Math.Min(worst, 0.4 * left), 0.0, SolveLeadMaxS);
    }

    /// <summary>How often the game's moment limiter is measured, s (UpdateMomentLimiter).</summary>
    private const double MomentLimiterEveryS = 0.5;

    /// <summary>
    /// THE ATTITUDE CONTROLLER'S OWN MOMENT LIMITER for orbital entry and bellyflop, per Pa, as UpdateMomentLimiter measures it but on <paramref name="aero"/>, the
    /// entry's aero result the controller flies, and into the craft's controller field (VehicleAutopilotState.ControllerMomentLimiterPerPa): the touchdown model's
    /// limiter (MomentLimiter*) is the standby's, measured on its own aero result, and goes into its plans. The polled measurement when the closed form has none; the
    /// touchdown's value until either has one.
    /// </summary>
    internal static double ControllerMomentLimiter(Vehicle vehicle, double now, KsaAeroSweep.Result aero)
    {
        if (KsaAeroSweep.TryComputeMomentLimiterClosedForm(vehicle, aero, out _, out _, out double perPaNow, out _))
        {
            _s.ControllerMomentLimiterPerPa = perPaNow;
            _s.ControllerMomentLimiterAt = now;
            return perPaNow;
        }
        if (now - _s.ControllerMomentLimiterAt >= MomentLimiterEveryS)
        {
            _s.ControllerMomentLimiterAt = now;
            if (KsaAeroSweep.TryMomentLimiter(vehicle, out double perPa, out _))
                _s.ControllerMomentLimiterPerPa = double.IsFinite(_s.ControllerMomentLimiterPerPa) && _s.ControllerMomentLimiterPerPa > 0.0
                    ? 0.7 * _s.ControllerMomentLimiterPerPa + 0.3 * perPa
                    : perPa;
        }
        return double.IsFinite(_s.ControllerMomentLimiterPerPa) ? _s.ControllerMomentLimiterPerPa : _s.MomentLimiterPerPa;
    }

    /// <summary>
    /// UpdateMomentLimiter on <paramref name="state"/>, the craft's own, from outside the guidance step (hand flying, which stops every AFC programme and so every other
    /// caller): the limiter at the step flown, with the aero result <paramref name="aero"/> the controller flies. The ambient state is put back after.
    /// </summary>
    internal static void UpdateMomentLimiterFor(Vehicle vehicle, VehicleAutopilotState state, double now, KsaAeroSweep.Result aero)
    {
        if (vehicle == null || state == null)
            return;
        VehicleAutopilotState previous = _s;
        try
        {
            _s = state;
            UpdateMomentLimiter(vehicle, now, aero);
        }
        finally
        {
            _s = previous;
        }
    }

    /// <summary>
    /// Updates KSA's aerodynamic moment limiter from closed-form sweep bounds and live inverse inertia every step with zero lag.
    /// Falls back to polled ComputeDerivatives sampling every MomentLimiterEveryS when closed-form bounds are unavailable.
    /// </summary>
    internal static void UpdateMomentLimiter(Vehicle vehicle, double now, KsaAeroSweep.Result aero = null)
    {
        if (KsaAeroSweep.TryComputeMomentLimiterClosedForm(vehicle, aero ?? _s.Aero,
                out double stiffPerPa, out double dampPerPaMs, out double perPaNow, out double divisorNow))
        {
            _s.MomentLimiterStiffnessPerPa = stiffPerPa;
            _s.MomentLimiterDampingPerPaMs = dampPerPaMs;
            _s.MomentLimiterPerPa = perPaNow;
            _s.MomentLimiterDivisor = divisorNow;
            _s.MomentLimiterAt = now;
            return;
        }
        _s.MomentLimiterStiffnessPerPa = 0.0;
        _s.MomentLimiterDampingPerPaMs = 0.0;
        if (now - _s.MomentLimiterAt < MomentLimiterEveryS)
            return;
        _s.MomentLimiterAt = now;
        if (!KsaAeroSweep.TryMomentLimiter(vehicle, out double perPa, out double divisor))
            return;
        _s.MomentLimiterDivisor = divisor;
        _s.MomentLimiterPerPa = double.IsFinite(_s.MomentLimiterPerPa) && _s.MomentLimiterPerPa > 0.0
            ? 0.7 * _s.MomentLimiterPerPa + 0.3 * perPa
            : perPa;
    }

    /// <summary>
    /// THE MOMENT-ERROR INTEGRATOR: the error of touchdown guidance's air moment, learnt in flight and fed back into its model (BodyAero6Dof.MomentBias*PerPa), as the force's is (AccelBias). Every MomentBiasEveryS, at the craft's state with the surfaces where they are: the game's moment as its integrator applies it (KsaAeroSweep.TryLiveAero at its substep) less the model's without the error it already carries, per pascal of dynamic pressure, smoothed over MomentBiasTauS; held to MomentBiasCap times the larger of the two moments. Per pascal, so the plan scales it with the air: none at the end of the burn. Any craft: the tables' error, the limiter's and the flaps' interference alike. A Starship's flip was planned on a moment 0.5 to 1.2 MN m off the game's between 115 and 45 deg of tilt, the flaps credited three times what they gave, and it fell 21 deg behind its plan (2026-11-24). Not below MomentBiasMinPa, where the moment is too small to read. Main thread: it reads the craft.
    /// </summary>
    internal static double3 UpdateMomentBias(Vehicle vehicle, double[] x, double now)
    {
        Ksa6DofGuidance g = _s.Guidance;
        if (g == null || x == null || now - _s.MomentBiasAt < MomentBiasEveryS)
            return _s.MomentBiasPerPa;
        // Not learnt for a while (another descent, a reload): start from none.
        if (!(now - _s.MomentBiasAt <= MomentBiasStaleS))
            _s.MomentBiasPerPa = default;
        double dt = double.IsFinite(_s.MomentBiasAt) && now - _s.MomentBiasAt <= MomentBiasStaleS ? Math.Min(now - _s.MomentBiasAt, 1.0) : MomentBiasEveryS;
        _s.MomentBiasAt = now;
        try
        {
            float3 airF = PhysicsStates.ComputeAirVelocityBody(vehicle.BubbleOrigin, vehicle.KinematicStates, vehicle.PhysicsEnvironment);
            double3 air = double3.Unpack(in airF);
            double q = 0.5 * vehicle.PhysicsEnvironment.AtmosphericDensity * air.LengthSquared();
            if (!(q > MomentBiasMinPa))
                return _s.MomentBiasPerPa;
            if (!KsaAeroSweep.TryLiveAero(vehicle, out _, out double3 tGameBody, vehicle.KinematicMeasurements.DeltaTime))
                return _s.MomentBiasPerPa;
            var surfaces = new List<ControlSurface>();
            Ksa6DofSetup.FinsFor(vehicle, _s.Aero, surfaces);
            var flown = new double[g.FinCount];
            for (int i = 0; i < Math.Min(flown.Length, surfaces.Count); i++)
                flown[i] = surfaces[i].DeflectionDeg;
            Span<double> w = stackalloc double[6];
            if (!g.ModelAeroWrench(x, flown, w, out double3 modelBiasPerPa))
                return _s.MomentBiasPerPa;
            KsaFrameBridge.BodyAxes(vehicle, out double3 mx, out double3 my, out double3 mz);
            var game = new double3(double3.Dot(tGameBody, mx), double3.Dot(tGameBody, my), double3.Dot(tGameBody, mz));
            // The model's own, without the error it already carries.
            double3 model = new double3(w[3], w[4], w[5]) - modelBiasPerPa * q;
            double3 target = (game - model) / q;
            double3 b = _s.MomentBiasPerPa + Math.Min(dt / MomentBiasTauS, 1.0) * (target - _s.MomentBiasPerPa);
            double cap = MomentBiasCap * Math.Max(game.Length(), model.Length()) / q;
            if (b.Length() > cap && cap > 0.0)
                b *= cap / b.Length();
            if (double.IsFinite(b.X) && double.IsFinite(b.Y) && double.IsFinite(b.Z))
                _s.MomentBiasPerPa = b;
        }
        catch (Exception)
        {
            // A bad read keeps the last estimate.
        }
        return _s.MomentBiasPerPa;
    }

    private const double MomentBiasEveryS = 0.1;
    private const double MomentBiasTauS = 1.0;
    private const double MomentBiasMinPa = 300.0;
    private const double MomentBiasCap = 2.0;
    private const double MomentBiasStaleS = 10.0;

    /// <summary>
    /// TOUCHDOWN WAITS FOR THE FLAPS' TABLES: true while the craft has control surfaces and the sweep touchdown would plan on (VehicleAutopilotState.Aero) has not finished sweeping them, up to SurfaceWaitMaxS after it was taken. A sweep hands over its body tables first and its surfaces seconds later (KsaAeroSweep.Result.Surfaces, written when they are all done); planned before then, touchdown had no flaps to trim a belly-flopper's -0.9 MN m with, and every cold solve stalled and started again, every half second, from a bellyflop save (2026-11-24).
    /// </summary>
    internal static bool TouchdownWaitsForSurfaces(Vehicle vehicle, out string why)
    {
        why = "";
        KsaAeroSweep.Result aero = _s.Aero;
        if (aero == null || !ControlSurfaces.Any || System.Threading.Volatile.Read(ref aero.Surfaces).Length > 0)
            return false;
        var surfaces = new List<ControlSurface>();
        ControlSurfaces.Collect(vehicle, surfaces);
        if (surfaces.Count == 0 || !(SimNow() - aero.SampledAt < SurfaceWaitMaxS))
            return false;
        why = FormattableString.Invariant($"TOUCHDOWN WAITING FOR THE {surfaces.Count} CONTROL SURFACES' TABLES");
        return true;
    }

    /// <summary>The longest touchdown waits for a sweep's control surfaces, s of sim time after the sweep was taken: past it, one that never finished is planned without them.</summary>
    private const double SurfaceWaitMaxS = 90.0;

    /// <summary>How often the AERO CHECK is logged, s (LogAeroCheck).</summary>
    private const double AeroCheckEveryS = 1.0;

    /// <summary>
    /// AERO CHECK: touchdown guidance's air model against the game's own, at the craft's state as it is, for a craft with whole-sphere tables (a belly-flopper). Every AeroCheckEveryS, in the game log and the 6-DOF event log: the force in model body axes, kN, and the moment, kN m, the model gives (Ksa6DofGuidance.ModelAeroWrench) with the flaps where they are now, and apart, the body's with them at rest and so the flaps' share, against the game's (KsaAeroSweep.TryLiveAero) as the sweep measures it (no moment limiter) and as the integrator applies it (at its substep); the flaps as flown and as the plan commands them. A Starship's touchdown plan held the air and its flaps to about nothing belly first while the craft felt -1.1 to -1.2 MN m on model x, which bellyflop's flaps had been trimming (2026-11-24): this says which of the body's tables and the flaps' is wrong. Main thread: it reads the craft. Not on a predicted state.
    /// </summary>
    internal static void LogAeroCheck(Vehicle vehicle, double[] x, double now, string phase)
    {
        Ksa6DofGuidance g = _s.Guidance;
        if (g == null || x == null || _s.Aero?.SphereBodyAero == null || now - _s.AeroCheckAt < AeroCheckEveryS)
            return;
        _s.AeroCheckAt = now;
        try
        {
            if (!KsaAeroSweep.TryLiveAero(vehicle, out double3 fGame, out double3 tGame))
                return;
            double dt = vehicle.KinematicMeasurements.DeltaTime;
            bool applied = KsaAeroSweep.TryLiveAero(vehicle, out _, out double3 tApplied, dt);
            var surfaces = new List<ControlSurface>();
            Ksa6DofSetup.FinsFor(vehicle, _s.Aero, surfaces);
            int nf = g.FinCount;
            var flown = new double[nf];
            for (int i = 0; i < Math.Min(nf, surfaces.Count); i++)
                flown[i] = surfaces[i].DeflectionDeg;
            Span<double> wFlown = stackalloc double[6], wRest = stackalloc double[6];
            if (!g.ModelAeroWrenchPair(x, flown, wFlown, wRest, out double3 modelBiasPerPa))
                return;
            // The model's force, site frame, into its body axes: R's transpose, R from the state's quaternion (body to site).
            double qw = x[Dynamics6Dof.IQ], qx = x[Dynamics6Dof.IQ + 1], qy = x[Dynamics6Dof.IQ + 2], qz = x[Dynamics6Dof.IQ + 3];
            double qn = Math.Sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
            qw /= qn; qx /= qn; qy /= qn; qz /= qn;
            double r00 = 1 - 2 * (qy * qy + qz * qz), r01 = 2 * (qx * qy - qw * qz), r02 = 2 * (qx * qz + qw * qy);
            double r10 = 2 * (qx * qy + qw * qz), r11 = 1 - 2 * (qx * qx + qz * qz), r12 = 2 * (qy * qz - qw * qx);
            double r20 = 2 * (qx * qz - qw * qy), r21 = 2 * (qy * qz + qw * qx), r22 = 1 - 2 * (qx * qx + qy * qy);
            double3 Body(Span<double> w) => new(r00 * w[0] + r10 * w[1] + r20 * w[2], r01 * w[0] + r11 * w[1] + r21 * w[2], r02 * w[0] + r12 * w[1] + r22 * w[2]);
            KsaFrameBridge.BodyAxes(vehicle, out double3 mx, out double3 my, out double3 mz);
            double3 Model(double3 v) => new(double3.Dot(v, mx), double3.Dot(v, my), double3.Dot(v, mz));
            double3 fModel = Body(wFlown), tModel = new(wFlown[3], wFlown[4], wFlown[5]), tBody = new(wRest[3], wRest[4], wRest[5]);
            static string K(double3 v) => FormattableString.Invariant($"{v.X / 1e3:F0} {v.Y / 1e3:F0} {v.Z / 1e3:F0}");
            string Deg(double[] d) => d == null || d.Length == 0 ? "none" : string.Join(" ", Array.ConvertAll(d, v => v.ToString("F1", System.Globalization.CultureInfo.InvariantCulture)));
            double speed = Math.Sqrt(x[3] * x[3] + x[4] * x[4] + x[5] * x[5]);
            double tilt = Math.Acos(Math.Clamp(r22, -1.0, 1.0)) * 180.0 / Math.PI;
            string text = FormattableString.Invariant(
                $"AERO CHECK ({phase}) at {x[2]:F0} m, {speed:F1} m/s, tilt {tilt:F1} deg: force model {K(fModel)} kN, game {K(Model(fGame))} kN; ")
                + FormattableString.Invariant($"moment model {K(tModel)} kN m (body {K(tBody)}, flaps {K(tModel - tBody)}), game {K(Model(tGame))} kN m")
                + (applied ? $" (applied {K(Model(tApplied))})" : "")
                + $"; flaps flown {Deg(flown)} deg, plan {Deg(g.FinDeflectionDeg)}; model limiter {_s.MomentLimiterPerPa * 1e3:F3} per kPa; moment error learnt {K(modelBiasPerPa * (0.5 * vehicle.PhysicsEnvironment.AtmosphericDensity * speed * speed))} kN m (in the model above).";
            GuidanceLog.Info(vehicle, text);
            SixDofLog.Event(_s, now, text);
        }
        catch (Exception ex)
        {
            GuidanceLog.Info(vehicle, $"AERO CHECK failed: {ex.Message}");
        }
    }

    /// <summary>Pitch and yaw before roll when the RCS cannot give the whole of the plan's torque: model z is the roll axis.</summary>
    private static readonly double[] RcsAxisPriority = [1.0, 1.0, 0.3];

    /// <summary>
    /// The RCS the touchdown plan may use: measured by the allocator that will fly it (Ksa6DofSetup.RcsModel), or none when RCS TORQUE is off (SixDofRcs). The stock flight computer's RCS switch plays no part: that switch is stock's own steering with RCS, which guidance keeps out of the burn (SteerLandingBurnWithGimbal), and this fires the thrusters itself (KsaRcsTorqueControl).
    /// </summary>
    private static Dynamics6Dof.RcsModel PlanRcs(Vehicle vehicle)
        => _s.SixDofRcs ? Ksa6DofSetup.RcsModel(vehicle) : null;

    /// <summary>
    /// Flies the plan's RCS torque (Ksa6DofGuidance.RcsTorqueModel) through the RCS allocator, in the model's body axes, which KSA axes mx, my, mz are. Like the gimbals' torque it is the plan's own, untouched between re-solves. Nothing fires for a plan without RCS.
    /// </summary>
    private static void FlyPlanRcs(Vehicle vehicle, double3 mx, double3 my, double3 mz)
    {
        if (_s.Guidance == null || !_s.Guidance.HasRcs)
        {
            KsaRcsTorqueControl.Release(vehicle);
            return;
        }
        double3 rcs = _s.Guidance.RcsTorqueModel;
        double3 torqueKsa = rcs.X * mx + rcs.Y * my + rcs.Z * mz;
        KsaRcsTorqueControl.Command(vehicle, torqueKsa, mx, my, mz, RcsAxisPriority);
    }

    /// <summary>Sends the fins touchdown guidance flew home (FlyPlanFins).</summary>
    private static void ReleaseTouchdownFins(Vehicle vehicle)
    {
        if (!_s.TouchdownFinsFlown)
            return;
        KsaAeroTorqueControl.Release(vehicle);
        _s.TouchdownFinsFlown = false;
    }

    /// <summary>
    /// Flies the plan's fin deflections (Ksa6DofGuidance.FinDeflectionDeg) on the craft's control surfaces, in the order the plan was built with (Ksa6DofSetup.FinsFor, the registry's). The surfaces travel to them at their own rate, which the plan already respects. A plan without fins sends them home.
    /// </summary>
    private static void FlyPlanFins(Vehicle vehicle)
    {
        int fins = _s.Guidance?.FinCount ?? 0;
        if (fins == 0)
        {
            if (_s.TouchdownFinsFlown)
            {
                KsaAeroTorqueControl.Release(vehicle);
                _s.TouchdownFinsFlown = false;
            }
            return;
        }
        var surfaces = new List<ControlSurface>();
        ControlSurfaces.Collect(vehicle, surfaces);
        double[] deg = _s.Guidance.FinDeflectionDeg;
        // The registry's surfaces that the sweep had tables for, in its order: the plan's fins, one for one.
        Ksa6DofSetup.FinsFor(vehicle, _s.Aero, surfaces);
        for (int i = 0; i < Math.Min(surfaces.Count, deg.Length); i++)
            surfaces[i].Command(deg[i]);
        _s.TouchdownFinsFlown = true;
    }

    /// <summary>The feedback the plan's thrust is flown through between re-solves, from the panel's gains, or null to fly it open loop.</summary>
    private static Tracker6Dof SixDofTracker() => _s.SixDofTrack
        ? new Tracker6Dof
        {
            Kp = Math.Max(_s.SixDofTrackKp, 0.0),
            Kd = Math.Max(_s.SixDofTrackKd, 0.0),
        }
        : null;

    /// <summary>The feedback that holds the plan's attitude from the torque margin (AttitudeFeedback6Dof), or null to fly the plan's torques open loop.</summary>
    private static AttitudeFeedback6Dof SixDofAttitude() => _s.SixDofAttitudeFeedback
        ? new AttitudeFeedback6Dof
        {
            BandwidthRadS = Math.Max(_s.SixDofAttitudeBandwidth, 0.0),
            Integral = _s.SixDofAttitudeIntegralOn ? _s.SixDofAttitudeIntegral : null,
        }
        : null;

    /// <summary>The share of the gimbals' and RCS's torque the plans leave for the attitude feedback; none without it.</summary>
    private static double SixDofTorqueMarginNow => _s.SixDofAttitudeFeedback ? Math.Clamp(_s.SixDofTorqueMargin, 0.0, 0.5) : 0.0;

    /// <summary>
    /// Turns one plan command into the throttle and the gimbal torque, and logs the cycle.
    /// </summary>
    /// <summary>The radius of what the craft stands on, m, for the tip-over line: its NARROWEST reach from the thrust axis over all directions, among the colliders whose lowest point is within half a metre of the deepest (ContactDepth.NarrowestStanceM) - a skirt's rim, or the feet's inscribed circle; NaN with none measured. Not the widest: the Starship's aft flaps reach 3 m past its skirt port and starboard only.</summary>
    internal static double TipRadiusM(VehicleAutopilotState s)
        => Features.Ui.Logic.ContactDepth.NarrowestStanceM(s.FootX, s.FootY, s.FootHalfX, s.FootHalfY, s.FootDepthM);

    /// <summary>
    /// The centre of mass's height over what the craft stands on at its plan's end, for the tip-over line (Ksa6DofInputs.WithTipGeometry): VehicleHeightM, or NaN, the
    /// line loose, where the plan does not end standing: a catch (held on the pins, not on the skirt) and a wave-off's climb (a hover).
    ///  WHY (2026-12-06 review, P1). For a catch VehicleHeightM is the fitting's depth under the centre of mass plus the clearance (CatchAimRules.VehicleHeightM),
    ///  negative on the Starship, so the line went loose only by its sign (Scvx6DofConfig.TipLine's h &gt; 0); a fitting low on another craft would have priced the
    ///  catch's end on the ground's tip-over. Off by rule now, the same for the ship as before.
    /// </summary>
    private static double TipHeightNowM => _s.Catch != null || CatchWaveOffClimbing ? double.NaN : _s.VehicleHeightM;

    /// <summary>The touchdown's share of the energy that tips the craft over (TipOver.Share), worst case, for the log: "tip 63 % of what tips it", or empty with nothing measured.</summary>
    private static string TipText(Vehicle vehicle, double[] x)
    {
        double radius = TipRadiusM(_s);
        Ksa6DofSetup.Inertia(vehicle, out double ixx, out double iyy, out _);
        double3 r = vehicle.Orbit.StateVectors.PositionCci;
        double g = vehicle.Orbit.Parent.Mu / r.LengthSquared();
        double side = Math.Sqrt(x[3] * x[3] + x[4] * x[4]);
        double rate = Math.Sqrt(x[10] * x[10] + x[11] * x[11]);
        double tilt = TiltFromUpDeg(vehicle, double3.Normalize(r)) * Math.PI / 180.0;
        double share = Features.Ui.Logic.TipOver.Share(vehicle.TotalMass, 0.5 * (ixx + iyy), radius, _s.VehicleHeightM, g, side, rate, tilt);
        return double.IsNaN(radius) ? "" : FormattableString.Invariant($", tip {share * 100.0:F0} % of what tips it (line {Features.Ui.Logic.TipOver.AcceptShare * 100.0:F0} %; stance {radius:F1} m, centre of mass {_s.VehicleHeightM:F1} m up, inertia {0.5 * (ixx + iyy):E2} kg m^2, tilt {tilt * 180.0 / Math.PI:F1} deg, {rate * 180.0 / Math.PI:F1} deg/s)");
    }

    /// <summary>AFC_X_BIAS_AXIAL=1: the acceleration estimate takes the thrust along the body axis, as it did before 2026-11-27, for comparison flights.</summary>
    private static readonly bool BiasAxialOnly = Environment.GetEnvironmentVariable("AFC_X_BIAS_AXIAL") == "1";

    /// <summary>The acceleration bias the next plan is built with, up (site frame), m/s^2: the filtered estimate when the bias is on, else none. Ksa6DofSetup.TryBuild draws the floor's hover line on gravity less this.</summary>
    private static double PlanBiasUp() => _s.SixDofBiasEnabled ? _s.Bias.Z : 0.0;

    /// <summary>The mass at the end of the last published plan, kg, or NaN with none: the weight the next plan's floor must sit under at its end.</summary>
    /// <summary>Where the published plan's final braking starts, its speed and mass (CatchThrustReserve.FinalBraking): what a catch's thrust reserve is sized on. NaN for none.</summary>
    private static (double SpeedMs, double MassKg) ReserveBrake()
    {
        Ksa6DofPlan plan = _s.Guidance?.Published;
        return plan == null ? (double.NaN, double.NaN)
            : AdvancedFlightComputer.Guidance.Scvx.SixDof.CatchThrustReserve.FinalBraking(plan.X, plan.U, plan.Nodes, plan.CoastIntervals);
    }

    private static double PublishedEndMass()
    {
        Ksa6DofPlan plan = _s.Guidance?.Published;
        if (plan == null || plan.Nodes < 1 || plan.X == null || plan.X.Length < plan.Nodes * Dynamics6Dof.NX)
            return double.NaN;
        return plan.X[(plan.Nodes - 1) * Dynamics6Dof.NX + Dynamics6Dof.IM];
    }

    /// <summary>
    /// The acceleration bias, up, that the post-plan laws (SinkToContact, FlyWithoutPlan) take off gravity, m/s^2: the same estimate the plan flew with, held to +-2. The thrust-to-weight gates that choose between those laws stay on raw gravity, so the route after the plan does not change, only the thrust each law asks for.
    ///  WHY (2026-11-28 audit). On raw gravity the booster's sink law asked a net 0.54 m/s^2 down and got 0.57 up - its bias of 1.19 - and settled to a hover or a slight climb instead of its sink. AFC_X_SINK_RAW_G=1 flies raw gravity, as before.
    /// </summary>
    private static double PostPlanBiasUp() => SinkRawGravity || !_s.SixDofBiasEnabled ? 0.0 : Math.Clamp(_s.Bias.Z, -2.0, 2.0);

    private static readonly bool SinkRawGravity = Environment.GetEnvironmentVariable("AFC_X_SINK_RAW_G") == "1";

    /// <summary>AFC_X_BIAS_FINS_REST=1: the acceleration estimate takes the model's air force with the fins at rest (before 2026-11-28), for comparison flights.</summary>
    private static readonly bool BiasFinsRest = Environment.GetEnvironmentVariable("AFC_X_BIAS_FINS_REST") == "1";

    // FlownFinDeg's buffers, reused every step: FinsFor fills the list in the plan's fin order.
    private static readonly List<ControlSurface> FlownFinSurfaces = new();
    private static double[] _flownFinDeg = [];

    /// <summary>The deflections the plan's fins are flown at now, deg, in the plan's fin order (Ksa6DofSetup.FinsFor), or null with no fins in the plan.</summary>
    internal static double[] FlownFinDeg(Vehicle vehicle)
    {
        Ksa6DofGuidance g = _s.Guidance;
        if (g == null || g.FinCount == 0)
            return null;
        Ksa6DofSetup.FinsFor(vehicle, _s.Aero, FlownFinSurfaces);
        if (_flownFinDeg.Length != g.FinCount)
            _flownFinDeg = new double[g.FinCount];
        for (int i = 0; i < _flownFinDeg.Length; i++)
            _flownFinDeg[i] = i < FlownFinSurfaces.Count ? FlownFinSurfaces[i].DeflectionDeg : 0.0;
        return _flownFinDeg;
    }

    /// <summary>AFC_X_BIAS_NO_RCS=1: the acceleration estimate leaves the RCS's force out (before 2026-11-27 evening), for comparison flights.</summary>
    private static readonly bool BiasNoRcs = Environment.GetEnvironmentVariable("AFC_X_BIAS_NO_RCS") == "1";

    /// <summary>
    /// The RCS force the PLAN models, model body axes (Ksa6DofGuidance.PlanRcsForceModel: ForcePerNm times the plan's own RCS torque), while AFC's RCS flies; zero otherwise. Not the force of the whole command: the attitude feedback's part and the allocator's departure from ForcePerNm are not in the plan's model, so the estimate must go on learning them (2026-11-27 evening review; the delivered force had been taken out whole).
    /// </summary>
    private static double3 RcsForceModel(Vehicle vehicle)
    {
        KsaRcsTorqueControl.Report rcs = KsaRcsTorqueControl.Last(vehicle);
        if (!rcs.Active || _s.Guidance == null)
            return default;
        double3 f = _s.Guidance.PlanRcsForceModel;
        return double.IsFinite(f.X) && double.IsFinite(f.Y) && double.IsFinite(f.Z) ? f : default;
    }

    /// <summary>AFC_X_BIAS_RAWDIR=1: the estimate takes the gimbals' measured direction whole (e3701e9), for comparison flights.</summary>
    private static readonly bool BiasRawDirection = Environment.GetEnvironmentVariable("AFC_X_BIAS_RAWDIR") == "1";

    /// <summary>AFC_X_KEEP_STANDBY_BIAS=1: touchdown keeps the standby's sideways bias at promotion (before fda30fb), for comparison flights.</summary>
    internal static readonly bool KeepStandbyBias = Environment.GetEnvironmentVariable("AFC_X_KEEP_STANDBY_BIAS") == "1";

    /// <summary>
    /// Where the thrust points, model body axes, as far as the plan models it: the thrust axis plus the lit gimbals' deflection (KsaGimbalControl.Slot.ThrustDirAsmb less ThrustRestDirAsmb), that deflection scaled by the gimbals' share of <paramref name="thrustDelivered"/> - engines without a gimbal push along their own axis whatever the gimbals do. A cluster's cant at rest is left to the estimate, which learns it as before. Null when the last pass did not measure it.
    /// </summary>
    private static double3? ThrustDirModel(Vehicle vehicle, double thrustDelivered)
    {
        KsaGimbalControl.Slot slot = KsaGimbalControl.Diagnostics(vehicle);
        if (slot == null || !slot.ThrustDirKnown || !(thrustDelivered > 0.0))
            return null;
        KsaFrameBridge.BodyAxes(vehicle, out double3 mx, out double3 my, out double3 mz);
        // AFC_X_BIAS_RAWDIR=1: the measured direction whole, as e3701e9 took it (no rest subtracted, no thrust share), for comparison flights.
        if (BiasRawDirection)
        {
            double3 d = slot.ThrustDirAsmb;
            var raw = new double3(double3.Dot(d, mx), double3.Dot(d, my), double3.Dot(d, mz));
            return raw.Z > Math.Cos(20.0 * Math.PI / 180.0) ? raw : null;
        }
        double3 deflect = slot.ThrustDirAsmb - slot.ThrustRestDirAsmb;
        // The gimbals' share of the thrust from rated thrusts, theirs against every active engine's: the live gimbal thrust against the delivered estimate lags through a throttle change, and on the 2026-11-27 booster that cut the deflection the estimate took and left part of the phantom force in (1 of 4 landed, against 4 of 4 with the whole deflection).
        // Active engines only: VacuumThrust totals every engine on the craft, and a Starship landing on one engine of six read a share of a sixth (2026-11-27 review).
        double allRated = KsaEnginePerf.ActiveVacuumThrust(vehicle);
        double share = allRated > 0.0 ? Math.Clamp(slot.GimbalRatedThrustN / allRated, 0.0, 1.0) : 1.0;
        // Above 0.85 it is all gimbals: the gimbals' rated thrust and the engines' vacuum thrust need not be read at the same pressure, and a craft with fixed engines beside the gimballed ones sits well under this.
        if (share > 0.85)
            share = 1.0;
        var model = new double3(share * double3.Dot(deflect, mx), share * double3.Dot(deflect, my), 1.0 + share * double3.Dot(deflect, mz));
        // A deflection within 20 deg (the gimbals' travel), else not believed: a stale or mis-framed reading must not turn the estimate's thrust.
        double length = model.Length();
        return length > 0.0 && model.Z / length > Math.Cos(20.0 * Math.PI / 180.0) ? model / length : null;
    }

    /// <summary>Hands touchdown guidance the gimbals' lag behind their last command, model body axes (KsaGimbalControl.Slot.LagTorqueNm), or null when the last pass did not measure it.</summary>
    private static void NoteGimbalLag(Vehicle vehicle)
    {
        KsaGimbalControl.Slot slot = KsaGimbalControl.Diagnostics(vehicle);
        if (slot == null || !slot.LagKnown)
        {
            _s.Guidance.NoteGimbalLag(null);
            return;
        }
        KsaFrameBridge.BodyAxes(vehicle, out double3 mx, out double3 my, out double3 mz);
        double3 lag = slot.LagTorqueNm;
        _s.Guidance.NoteGimbalLag(new double3(double3.Dot(lag, mx), double3.Dot(lag, my), double3.Dot(lag, mz)));
    }

    private static void ApplyPlanCommand(Vehicle vehicle, IParentBody parent, double3 siteCci, double[] x,
                                         double now, double3 torqueModel, double thrustN)
    {
        // CLOSE THE LOOP ON THRUST.
        // The optimiser asks for newtons; KSA's throttle is a fraction of what the engines can produce AT THIS INSTANT, so the demand is divided by the vehicle's live capability rather than by the plan's Tmax.
        //
        // This is what makes the commanded thrust the delivered thrust regardless of engine performance.
        // The plan's Tmax is fixed at solve time and evaluated at the TARGET altitude, so it is deliberately conservative and drifts further from the truth the higher the vehicle is; dividing by it under-throttles by exactly that ratio the whole way down.
        // MPC cannot see this - re-solving fixes the state estimate, not the actuator mapping, so every replan is executed just as wrongly as the one before.
        // That is the shortfall that made the vehicle sink below its own plan until only a loop was feasible.
        double ambientPa = KsaEnginePerf.AmbientPressureAt(
            parent, siteCci.Length() - parent.MeanRadius + x[2]);
        double capability = KsaEnginePerf.ActiveThrustCapability(vehicle, ambientPa);

        // Invert the REAL thrust curve rather than dividing by full-throttle thrust.
        // Thrust is not proportional to throttle in an atmosphere - see KsaEnginePerf.ThrustAtThrottle - so demand/capability under-delivers by a near-constant amount, worst at low throttle, which is precisely where a descent spends its time.
        //
        // Falling back to the linear estimate when there is nothing to invert is not a nicety: before ignition capability is 0 and dividing gives NaN.
        double throttle = KsaEnginePerf.ThrottleForThrust(vehicle, thrustN, ambientPa);
        if (throttle < 0.0)
        {
            double denom = capability > 1.0 ? capability : _s.Guidance.Tmax;
            throttle = thrustN / denom;
        }
        throttle = Math.Clamp(throttle, 0.0, 1.0);
        throttle = EntryHandoffThrottle(throttle, now - _s.SixDofEntryBlendStart, _s.SixDofEntryBlendThrottle);

        // THE COAST BEFORE IGNITION (SixDofOwnsIgnition): the engine off, nothing on the gimbals, the plan's RCS torque alone. From the plan's ignition on, the engine is lit below and the coast is over for good.
        // NO LIGHT ON A POOR PLAN (StepCatchIgnitionHold): a held catch coasts on past its plan's ignition until a re-solve lights it or the coast runs out.
        bool coasting = _s.Guidance.InCoast || (_s.CatchIgnitionHolding && _s.Guidance.HasCoast && !_s.Guidance.EngineLit);
        if (coasting)
            throttle = 0.0;
        else if (_s.Guidance.HasCoast && !_s.Guidance.EngineLit)
        {
            _s.Guidance.EngineLit = true;
            _s.SixDofCoastPending = false;
            SixDofLog.Event(_s, now, $"IGNITION at alt {x[2]:F1} m, {Math.Sqrt(x[3] * x[3] + x[4] * x[4] + x[5] * x[5]):F1} m/s, {Math.Sqrt(x[0] * x[0] + x[1] * x[1]):F1} m from the target, LIT AGGRESSION {_s.SixDofAggression:F2}");
            GuidanceLog.Info(vehicle, FormattableString.Invariant($"Touchdown guidance ignition at {x[2]:F0} m, {Math.Sqrt(x[3] * x[3] + x[4] * x[4] + x[5] * x[5]):F0} m/s, {Math.Sqrt(x[0] * x[0] + x[1] * x[1]):F0} m from the target."));
        }
        // A PLAN WITHOUT A COAST BURNS FROM ITS FIRST NODE: this command lights the engine (EngineOn below), so the guidance is lit too, and a catch's re-solves get the
        //  lit ceiling (Ksa6DofGuidance.EngineLit, CatchThrustReserve.LitShare). Only the coast's ignition above had set it, so a wave-off's climb, a divert that can
        //  hover and a catch engaged in its burn planned under 1 - r to the end (2026-12-06 review, B5).
        else if (!_s.Guidance.HasCoast && !_s.Guidance.EngineLit)
            _s.Guidance.EngineLit = true;

        _s.CapabilityN = capability;
        // Saturation is the honest failure signal here: the plan is asking for more than the vehicle physically has, so the trajectory being flown is not the one that was planned, and no amount of feedback recovers it.
        _s.ThrustSaturated = capability > 1.0 && thrustN > capability;

        // Model body axes -> KSA body axes.
        // The allocator works in KSA's frame; a missed conversion here would put roll torque on the pitch axis.
        KsaFrameBridge.BodyAxes(vehicle, out double3 mx, out double3 my, out double3 mz);
        // THE TRIM BEFORE IGNITION: an off-centre engine choice needs its trim deflection (Ksa6DofGuidance.TrimTorquePerNewton) from the first instant it burns, and the gimbal takes its time to slew there (a 5 deg trim at 4 deg/s is over a second of an unheld moment). With no engine lit the allocator previews on every gimbal's Data.MaximumThrust, so the trim torque at that thrust puts the nozzles where the burn starts. The engine is off, so it costs nothing.
        double toIgnition = coasting ? _s.Guidance.TimeToIgnition(now) : double.NaN;
        // A CATCH'S GIMBAL AT IGNITION (Ksa6DofGuidance.IgnitionTorquePerNewton): the plan's ignition-node deflection, trim included, in place of the trim alone, so the flip starts with its planned torque.
        double3 trimPerN = _s.Guidance.TrimTorquePerNewton;
        double3 ignitionPerN = _s.Guidance.IgnitionTorquePerNewton;
        if (ignitionPerN.X != 0.0 || ignitionPerN.Y != 0.0)
            trimPerN = ignitionPerN;
        //  PER NEWTON OF EVERY ENGINE (2026-12-06 review, F61): both figures are the model's, whose thrust is that of all activated engines (Ksa6DofSetup.PlanningEngineThrust),
        //  so the torque is taken at that thrust; the allocator then divides it by the gimballed engines' alone, the deflection those must hold once lit. At the
        //  gimballed thrust (PlanningThrust) a craft with fixed engines lit beside its gimballed ones started short by that share. The same for a Starship, all gimballed.
        if (toIgnition <= TrimPrepositionLeadS && (trimPerN.X != 0.0 || trimPerN.Y != 0.0))
            torqueModel += trimPerN * Ksa6DofSetup.PlanningEngineThrust(vehicle);
        double3 torqueKsa = torqueModel.X * mx + torqueModel.Y * my + torqueModel.Z * mz;

        // Published for THIS vehicle.
        // The override used to be a single global target, so a second guided craft silently stole the first one's gimbals.
        // The roll the lateral torque brings with it (Ksa6DofGuidance.CoupledRollNm) is named apart, so the allocator solves it with pitch and yaw.
        KsaGimbalControl.SetLsq(vehicle, torqueKsa, _s.Guidance.CoupledRollNm * mz);
        FlyPlanRcs(vehicle, mx, my, mz);
        FlyPlanFins(vehicle);

        ref ManualControlInputs manual = ref ManualInputs(vehicle);
        // ENGINE STAYS LIT WHILE GUIDING.
        // This was `throttle > 0.02`, copied from the G-FOLD path where it is correct - that planner has NO thrust floor and plans genuine coasts, so a near-zero command means "actually stop burning".
        //
        // The 6-DOF model is the opposite: its throttle box guarantees T >= Tmin > 0, so it NEVER asks for a coast.
        // And KSA clamps a vehicle's MinimumThrottle as low as 0.01, so with the floor now read from the vehicle a perfectly normal min-fuel opening command of 1% fell below the 2% threshold and shut the engine down.
        // That loses THRUST AND TORQUE together - gimbals have no authority without thrust - so the vehicle went into free fall with no attitude control on the very first step.
        manual.EngineOn = !coasting;
        manual.EngineThrottle = (float)throttle;
        _s.LastThrottle = throttle;

        LogCycle(vehicle, parent, siteCci, x, now, thrustN, capability, throttle,
                 torqueModel, ambientPa);
    }

    // The first touchdown command carries the entry throttle. A short blend gives the new
    // tracker a continuous command as it takes the remainder of the burn.
    internal static double EntryHandoffThrottle(double planned, double elapsed, double carried)
    {
        const double blendSeconds = 0.4;
        if (!double.IsFinite(elapsed) || elapsed >= blendSeconds)
            return planned;
        double progress = Math.Clamp(elapsed / blendSeconds, 0.0, 1.0);
        double weight = progress * progress * (3.0 - 2.0 * progress);
        return carried + weight * (planned - carried);
    }

    /// <summary>
    /// Whether 6-DOF can plan for this craft from where it is now, and if not, why. Builds the same configuration the engage would, and throws it away.
    ///
    /// The deorbit handoff asks this before it hands over. A craft 6-DOF refuses - no thrust vectoring, a throttle floor it cannot land on - would otherwise be released on the next step with the engine lit and nothing steering it, where G-FOLD could have flown it.
    /// </summary>
    private static bool Can6DofTake(Vehicle vehicle, out string error)
    {
        // A measurement that throws is a craft 6-DOF cannot take either, and it must not take the handoff down with it.
        try
        {
            IParentBody parent = vehicle.Orbit.Parent;
            double3 siteCci = SiteDirCciAt(parent, 0) * (parent.MeanRadius + SiteTerrainHeight(parent));
            double[] x = KsaFrameBridge.ToModelState(vehicle, KsaFrameBridge.BuildSiteFrame(siteCci));
            return TryConfigure6Dof(vehicle, parent, siteCci, x, out _, out _, out _, out _, out error);
        }
        catch (Exception e)
        {
            error = e.Message;
            return false;
        }
    }

    /// <summary>
    /// The solver configuration for this craft landing at the site from state <paramref name="x"/>: the target state, the node count to engage with, and the model. False, with the reason, if the craft cannot be planned for.
    /// </summary>
    /// <param name="nodes">The node count to build with, overriding the engage choice; 0 for that choice.</param>
    private static bool TryConfigure6Dof(Vehicle vehicle, IParentBody parent, double3 siteCci, double[] x,
                                         out double[] xf, out int engageNodes,
                                         out Scvx6DofConfig cfg, out Dynamics6Dof.Params dyn, out string error,
                                         int nodes = 0, bool standby = false)
    {
        // THE AUTO THROTTLE FLOOR IS RESOLVED HERE, where it is consumed, and nowhere else.
        // KSA knows the vehicle's real minimum throttle; the 0.40 default is the Python test case's value, and overstating it is what makes an otherwise fine vehicle read as "over-powered" and the cold solve come back infeasible.
        //
        // A craft can engage without its page ever drawn, so a floor set by the draw would leave it planning against 0.40 and refusing to solve from states it handles easily.
        // Model values must not depend on which page is on screen.
        if (_s.SixDofFloorAuto)
            _s.SixDofThrottleFloor = Ksa6DofSetup.VehicleThrottleFloor(vehicle);

        // Target: the first contact over the pad, sinking at the touchdown rate, upright.
        // Mass is free, so the terminal state carries 13 of the 14 components.
        // Built BEFORE the config because the problem scaling is sized from the x0 -> xf extent.
        xf = PlanEndState(x);

        // Spread cold solves engage COARSE; everything else uses the configured count.
        // The ladder takes over from the first cycle, so this is a starting point rather than a choice about how the descent is flown.
        engageNodes = nodes > 0 ? nodes
            : _s.SixDofSpreadCold && !_s.SixDofFixedTime && !_s.SixDofGfoldSeed
            ? ColdNodesFor(_s.SixDofEntrySigmaSeed)
            : _s.SixDofNodes;

        // The aerodynamics the 3-DOF flies with, sampled now if nothing has yet.
        EnsureBoostbackAero(vehicle, parent);
        int coast = _s.SixDofCoastPending ? CoastIntervalsFor(engageNodes) : 0;
        return Ksa6DofSetup.TryBuild(vehicle, parent, siteCci, engageNodes, _s.SixDofTiltDeg,
                                      _s.SixDofThrottleFloor, _s.SixDofEntrySigmaSeed,
                                     _s.SixDofRateDampShare, _s.SixDofControlSmooth,
                                     SixDofProximalForBackend(),
                                     _s.SixDofGlideSlopeDeg, _s.SixDofVzEnabled && !CatchWaveOffClimbing ? _s.SixDofVzMaxMs : -1.0,
                                     x, xf, out cfg, out dyn, out error, LandingAccelLimitMs2,
                                     floorMargin: PlanFloorMarginFor(standby), aero: _s.Aero, bodyAero: _s.SixDofBodyAero,
                                     gimbalRateLimit: _s.SixDofGimbalRateLimit, rcs: PlanRcs(vehicle), rcsWeight: _s.SixDofRcsWeight, rateMaxDegS: _s.SixDofRateMaxDegS, changeWeight: _s.SixDofChangeWeight,
                                     coastIntervals: coast,
                                     scaleFrom: _s.SixDofCoastPending ? _s.SixDofCoastScaleState : null,
                                     momentLimiterPerPa: _s.MomentLimiterPerPa, torqueMargin: SixDofTorqueMarginNow, surfaceShare: _s.SixDofSurfaceShare,
                                     momentLimiterStiffnessPerPa: _s.MomentLimiterStiffnessPerPa,
                                     momentLimiterDampingPerPaMs: _s.MomentLimiterDampingPerPaMs,
                                     catchLayout: CatchLayoutNow(vehicle, parent),
                                     glideFunnelDeg: GlideFunnelDeg(), sideSpeedPerM: _s.SixDofSideSpeedPerM, lastSecondsSmooth: _s.SixDofLastSecondsSmooth,
                                     accelBiasUpMs2: PlanBiasUp(), descentFloor: !CatchWaveOffClimbing,
                                     reserveBrakeSpeedMs: ReserveBrake().SpeedMs, reserveBrakeMassKg: ReserveBrake().MassKg,
                                     ignitionSearched: IgnitionSearchApplies, engineLit: ManualInputs(vehicle).EngineOn, aoaLimitDeg: AoaLimitDegNow(x, ManualInputs(vehicle).EngineOn),
                                     glideCatch: GlideCatchNow);
    }

    /// <summary>
    /// A catch flown from a retro glide (CatchAim.FromGlide, set by entry guidance as it hands a catch to the standby, ThreeDof; cleared only by bellyflop): its plans
    /// keep the lit burn on the catch's axis (Ksa6DofSetup.TryBuild's glideCatch, Scvx6DofConfig.AxisConeB; 2026-12-13, the user: "it should approach / burn almost
    /// entirely along the catch axis for catches"). False for the Starship's bellyflop catch, whose problem is unchanged.
    /// </summary>
    private static bool GlideCatchNow => _s.Catch is { FromGlide: true };

    /// <summary>
    /// The coast's share of a plan's intervals when touchdown guidance takes the craft before ignition (SixDofOwnsIgnition): two fifths, as offline (--6dof-coast: 12 of 39 intervals for 5 s of coast, 20 of 49 for 10 s), leaving the burn at least as many intervals as it has on its own.
    /// </summary>
    internal static int CoastIntervalsFor(int nodes) => Math.Clamp((int)Math.Round(0.4 * (nodes - 1)), 1, Math.Max(nodes - 3, 1));

    /// <summary>
    /// Starts a G-FOLD descent for a craft in the air that touchdown guidance cannot plan for, or found no plan for, when G-FOLD can fly it (GfoldCanFly). The descent keeps a lit engine at its throttle, so a burn that was handed over does not stop. The landing phase it sets is what ApplyAutopilot reads as a hand-over, so the step does not release the craft and cut the engine. False when G-FOLD cannot fly the craft or the craft is not on its way down, and the caller then decides.
    /// </summary>
    private static bool FallBackToGfold(Vehicle vehicle, double now, string refusal)
    {
        // G-FOLD knows nothing of a catch: no end heading, no final braking limit, and an aim some twenty metres under its site. Touchdown guidance keeps a catch.
        if (_s.Catch != null || CatchWaveOffClimbing)
            return false;
        if (!CraftOnWayDown(vehicle) || !GfoldCanFly(vehicle, vehicle.Orbit.Parent, out _))
            return false;
        bool lit = ManualInputs(vehicle).EngineOn;
        // Touchdown guidance lets go first, with the engine as it is. The claim of the descent would otherwise end a flying one with a cut.
        Disengage6Dof(vehicle, cutEngine: false);
        BeginGfoldDescent(vehicle, now, lit, $"HANDOVER: G-FOLD. TOUCHDOWN: NO SOLUTION ({refusal}).");
        _s.UseSixDofLanding = false;
        _s.GfoldCuePending = true;
        _s.WarnLanding(_s.LandingStatus);
        GuidanceLog.Info(vehicle, $"Touchdown guidance has no plan for this craft ({refusal}). G-FOLD flies the descent.");
        return true;
    }

    /// <summary>
    /// What touchdown guidance does when its cold solve gives up while the craft is in the air; false on the ground, where guidance ends. G-FOLD takes the craft when it can fly it. Otherwise touchdown guidance keeps the craft, starts the cold solve again from the current state and flies the no-plan law at any height until a plan lands, so the engine is neither cut for the fall nor left at a throttle that no plan stands behind.
    /// </summary>
    private static bool KeepFlyingWithoutPlan(Vehicle vehicle, IParentBody parent, double3 siteCci, double[] x, double now, string why)
    {
        if (HasTouchedDown(vehicle) || _s.Guidance == null)
            return false;
        if (FallBackToGfold(vehicle, now, why))
            return true;

        var xf = PlanEndState(x);
        _s.Guidance.ColdIterationIntervalS = _s.SixDofThreaded ? 0.0 : _s.SixDofColdIntervalS;
        _s.Guidance.BeginCold(x, xf, Math.Clamp(RetrySigma(_s.Guidance), _s.Guidance.SigmaMin, _s.Guidance.SigmaMax), simNow: now);
        _s.SixDofRestartGeneration++;
        _s.Converging = true;
        _s.ColdFrames = 0;
        _s.SixDofNoPlanLaw = true;
        string text = $"TOUCHDOWN FOUND NO PLAN AT {x[2] - _s.VehicleHeightM:F0} m ({why}). IT KEEPS THE CRAFT AND SOLVES AGAIN.";
        SixDofLog.Event(_s, now, text);
        GuidanceLog.Info(vehicle, text);
        FlyLastPlanWhileConverging(vehicle, parent, siteCci, x, now);
        return true;
    }

    // The longest a solve may run without a plan for a craft in the air before G-FOLD is asked to take the craft, s. A cold solve that converges does so in one to four seconds, and one that is stuck after that stays stuck.
    private const double SixDofGfoldAfterS = 6.0;

    // The shortest time between two restarts after a fault, s. A fault that comes back sooner is not one a restart cures.
    private const double SixDofFaultRestartS = 1.0;

    /// <summary>
    /// What touchdown guidance does after a solver or step fault while the craft is in the air; false on the ground, where the caller ends guidance with the engine cut. G-FOLD takes the craft when it can fly it. Otherwise touchdown guidance engages again from the current state and flies the no-plan law until a plan lands. A second fault within SixDofFaultRestartS ends guidance with the engine as it is and says so, because a release with a cut would drop the craft.
    /// </summary>
    private static bool RestartAfterFault(Vehicle vehicle, string what, string error)
    {
        if (HasTouchedDown(vehicle))
            return false;
        double now = SimNow();
        if (FallBackToGfold(vehicle, now, error))
            return true;
        // A descent that touchdown guidance lit itself counts as a lit burn here, so a refused restart releases the craft with the engine as it is.
        bool took = _s.SixDofTookBurn || ManualInputs(vehicle).EngineOn;
        Disengage6Dof(vehicle, cutEngine: false);
        if (now - _s.SixDofFaultRestartTime < SixDofFaultRestartS)
        {
            EndTouchdownBadly(vehicle, what, error + " ENGINE UNCHANGED. FLY MANUALLY.");
            return true;
        }
        _s.SixDofFaultRestartTime = now;
        Engage6Dof(vehicle, tookBurn: took);
        _s.SixDofNoPlanLaw = true;
        _s.WarnError(error + " TOUCHDOWN STARTS AGAIN.");
        GuidanceLog.Info(vehicle, $"Touchdown guidance faulted in the air ({error}). It keeps the craft and starts again.");
        return true;
    }

    private static bool Engage6Dof(Vehicle vehicle, IParentBody parent, double3 siteCci,
                                   double[] x, double now)
    {
        if (!TryConfigure6Dof(vehicle, parent, siteCci, x, out double[] xf, out int engageNodes,
                              out Scvx6DofConfig cfg, out Dynamics6Dof.Params dyn, out string error))
        {
            if (!FallBackToGfold(vehicle, now, error))
            {
                // A burn that another mode handed over lit is not cut by the refusal, because the cut would drop the craft. The release leaves the engine as it is and the status says so.
                bool lit = _s.SixDofTookBurn && CraftOnWayDown(vehicle);
                if (lit)
                    _s.ReleaseWithoutEngineCut = true;
                EndTouchdownBadly(vehicle, "TOUCHDOWN: NO SOLUTION", "NO SOLUTION: " + error + (lit ? " ENGINE UNCHANGED. FLY MANUALLY." : ""));
            }
            return false;
        }

        _s.SixDofRestartGeneration++;
        _s.Guidance = new Ksa6DofGuidance(cfg, dyn, Ksa6DofSetup.LateralTorqueLead(vehicle))
        {
            FixedTime = _s.SixDofFixedTime,
            Inputs = Ksa6DofInputs.None.WithCatch(CatchCorridorNow(vehicle, parent, 0.0)),
        };

        // SEED FROM G-FOLD.
        // SCvx refines a reference rather than searching for one, so the seed decides how many iterations the cold solve needs and which local solution it walks toward.
        // G-FOLD solves the same landing under a convex 3-DOF model in a few milliseconds, with no initial guess of its own and no local minima, and its golden-section search over time of flight also supplies a burn time far better than a fixed guess.
        //
        // Strictly an optimisation: any failure falls back to the straight-line seed, because a worse guess is enormously better than not engaging.
        // SPREAD: start the cold solve and return.
        // Step6DofCore advances it a bounded slice at a time until the plan is flyable, so engaging costs a few milliseconds of this frame rather than the whole solve.
        if (_s.SixDofSpreadCold && !_s.SixDofFixedTime && !_s.SixDofGfoldSeed)
        {
            _s.Guidance.ColdIterationIntervalS = _s.SixDofThreaded ? 0.0 : _s.SixDofColdIntervalS;
            _s.Guidance.ColdSeedPath = _s.SixDofCoastPending ? EntrySeedPath(now) ?? BellyflopSeedPath(now) : null;
            _s.Guidance.BeginCold(x, xf, _s.SixDofEntrySigmaSeed, _s.SixDofCoastPending ? _s.SixDofCoastSeedS : double.NaN, now);
            _s.Converging = true;
            _s.Worker = _s.SixDofThreaded ? new Ksa6DofSolveWorker() : null;
            _s.ColdFrames = 0;
            _s.Active = true;
            _s.TouchdownArmed = false;
            _s.SixDofSeenDescending = _s.SixDofTookBurn;
            _s.SixDofToContact = false;
            _s.SixDofLogFaulted = false;
            ResetNodeLadderForBackend(ScvxUsesClarabel);
            _s.RefusalRun = 0;
            _s.PrevV = null;
            _s.Bias = default;
            _s.LastReplan = now;
            _s.DiagError("converging...");
            if (_s.SixDofLogging)
            {
                SixDofLog.Start(_s, vehicle.ToString(), parent.ToString());
                SixDofLog.Event(_s, now, $"ENGAGED (spread cold solve)  nodes {engageNodes}  " +
                                     $"sigma seed {_s.SixDofEntrySigmaSeed:F1} s  " +
                                     $"target alt {_s.SixDofTargetComAltM:F0} m  cadence {_s.SixDofReplanSec:F2} s");
            }
            return true;
        }

        bool ok = false;
        string seedNote = "";
        if (_s.SixDofGfoldSeed && !_s.SixDofFixedTime &&
            Ksa6DofGfoldSeed.TryBuild(x, xf, cfg, dyn, engageNodes,
                                      out double[] gx, out double[] gu, out double gSigma,
                                      out seedNote))
        {
            ok = _s.Guidance.PlanFromSeed(x, xf, gx, gu, gSigma, now);
            if (!ok)
                seedNote += $" (REJECTED: {_s.Guidance.Error}). RETRY FROM STRAIGHT-LINE SEED";
        }

        if (!ok)
        {
            ok = _s.SixDofFixedTime
                ? _s.Guidance.PlanSearch(x, xf, _s.SixDofEntrySigmaSeed, now, Math.Clamp(_s.SixDofSigmaSamples, 1, 12))
                : _s.Guidance.Plan(x, xf, _s.SixDofEntrySigmaSeed, now);
        }
        if (!ok)
        {
            EndTouchdownBadly(vehicle, "TOUCHDOWN: NO PLAN", "COLD SOLVE FAILED: " + _s.Guidance.Error);
            _s.Guidance = null;
            return false;
        }

        _s.Error = "";
        _s.Active = true;
        _s.Worker = _s.SixDofThreaded ? new Ksa6DofSolveWorker() : null;
        _s.TouchdownArmed = false;
        _s.SixDofSeenDescending = _s.SixDofTookBurn;
        _s.SixDofToContact = false;
        _s.SixDofLogFaulted = false;
        ResetNodeLadderForBackend(ScvxUsesClarabel);
        _s.LastReplan = now;
        _s.PrevV = null;
        _s.RefusalRun = 0;
        _s.Bias = default;

        if (_s.SixDofLogging)
        {
            SixDofLog.Start(_s, vehicle.ToString(), parent.ToString());
            SixDofLog.Event(_s, now,
                $"ENGAGED  nodes {engageNodes}  tilt {_s.SixDofTiltDeg:F0} deg  " +
                $"floor {_s.SixDofThrottleFloor:F2}  target alt {_s.SixDofTargetComAltM:F0} m  " +
                $"glideslope {_s.SixDofGlideSlopeDeg:F0} deg  " +
                $"vzMax {(_s.SixDofVzEnabled ? _s.SixDofVzMaxMs.ToString("F1") : "off")}  " +
                $"cadence {_s.SixDofReplanSec:F2} s  gates {(_s.SixDofNodeGates ? "on" : "off")}");
            SixDofLog.Event(_s, now,
                (seedNote.Length > 0 ? seedNote + "  |  " : "") +
                $"cold solve: {_s.Guidance.Status}, {_s.Guidance.LastIterations} iters, " +
                $"defect {_s.Guidance.DefectText}, sigma {_s.Guidance.Sigma:F1} s, " +
                $"Tmax {_s.Guidance.Tmax / 1e6:F2} MN");
            SixDofLog.PlanSnapshot(_s, now, _s.Guidance.Published);
        }
        return true;
    }

    // Thrust-to-weight at MINIMUM throttle is the number that decides it: the model's throttle box means the engine cannot go below Tmin while lit, so if Tmin exceeds weight the vehicle must tilt to shed the excess, and beyond the tilt limit no descent exists.
    // That single ratio explains infeasible solves, spiral trajectories, and the long solve times that come from retrying them.
    // StopM was measured in closed loop (Scvx.Console --mpc --grav, 300 m up at 50 m/s down): TWR 2.00 needs 127 m, 1.50 needs 255 m, 1.25 needs 510 m of the 300 m available.
    private static Ui.Logic.DescentFacts ReadDescentFacts(Vehicle vehicle)
    {
        IParentBody parent = vehicle.Orbit?.Parent;
        if (parent == null)
            return default;

        double3 siteCci = SiteDirCciAt(parent, 0) * (parent.MeanRadius + SiteTerrainHeight(parent));

        // Must use the SAME pressure-corrected thrust the planner does.
        // A readout of vacuum thrust while the plan uses something else hides the atmospheric shortfall: "max TWR" would look healthy because it quotes a number the vehicle can only reach in space.
        double ambientPa = KsaEnginePerf.AmbientPressureAt(
            parent, siteCci.Length() - parent.MeanRadius + _s.SixDofTargetComAltM);
        (double thrust, _) = KsaEnginePerf.AtPressure(vehicle, ambientPa);
        if (thrust <= 0.0)
            return default;

        double g = parent.Mu / (siteCci.Length() * siteCci.Length());
        double mass = vehicle.TotalMass;
        double craftFloor = Ksa6DofSetup.VehicleThrottleFloor(vehicle);
        double floor = _s.SixDofFloorAuto ? craftFloor : _s.SixDofThrottleFloor;
        // The floor as the thrust it really gives, as the plan now takes it (see Ksa6DofSetup.TryBuild).
        double floorFraction = Math.Clamp(KsaEnginePerf.ThrustAtThrottle(vehicle, floor, ambientPa) / thrust, 0.0, 1.0);
        Ksa6DofSetup.ThrottleMargin(thrust, floorFraction, mass, g,
                                    out double twrAtFloor, out double needTilt);
        double weight = mass * g;
        double twrAtCraftMin = weight > 0.0 ? KsaEnginePerf.ThrustAtThrottle(vehicle, vehicle.GetMinThrottle(), ambientPa) / weight : 0.0;

        double[] xNow = KsaFrameBridge.ToModelState(vehicle, KsaFrameBridge.BuildSiteFrame(siteCci));
        Orbit orbit = vehicle.Orbit;
        double3 r = orbit.StateVectors.PositionCci;
        return new Ui.Logic.DescentFacts(
            Known: true, ThrustN: thrust, VacuumN: KsaEnginePerf.AtPressure(vehicle, 0.0).thrust, WeightN: weight, GravityMs2: g, AmbientPa: ambientPa,
            Floor: floor, CraftFloor: craftFloor, TwrAtFloor: twrAtFloor, TwrAtCraftMin: twrAtCraftMin, NeedTiltDeg: needTilt, TiltLimitDeg: _s.SixDofTiltDeg,
            DescentMs: -xNow[5], AltToGoM: xNow[2] - _s.SixDofTargetComAltM, NoSteering: Ksa6DofSetup.GimbalLimitDeg(vehicle) <= 0.0 && !Ksa6DofSetup.RcsSteers(PlanRcs(vehicle)),
            SinkMs: -double3.Dot(orbit.StateVectors.VelocityCci, double3.Normalize(r)), HeightM: TerminalHeight(orbit, parent, parent.MeanRadius));
    }
}
