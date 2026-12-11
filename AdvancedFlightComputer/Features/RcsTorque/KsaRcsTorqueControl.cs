using System.Runtime.CompilerServices;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.RcsTranslation;
using Brutal.Numerics;
using KSA;

namespace AdvancedFlightComputer.Features.RcsTorque;

/// <summary>
/// Gives a craft a torque from its RCS thrusters, the cheapest way its layout allows, for any mode that wants one. The caller asks for a torque in the vehicle's assembly axes; this solves <see cref="RcsTorqueAllocator"/> for each thruster's duty on the main thread, and the vehicle worker turns the duties into pulses.
///
/// SEPARATE FROM THE STOCK FLIGHT COMPUTER. Nothing here reads its RCS mode, its thruster configuration, its authority figures or its attitude modes: the thrusters come from the craft's parts, their thrust and torque from their own nozzles (RcsWrenchTable.ComputeLive), and the state is keyed on FlightComputer.BurnPlan. The one point of contact is where the pulses are delivered. Each thruster's pulse lives in its module state (ThrusterControllerState.CommandPulseTime), which stock rewrites for every thruster on every control step, zero when it fires nothing, so the pulses are written after it: from VehicleCommandSink, after FlightComputer.ComputeControl, taking the longer of stock's pulse and this one.
///
/// WHY NOT STOCK'S RCS. Stock steers one axis at a time: every thruster tagged to an axis fires for the same time, t = impulse / that axis's authority, and only the tagged component of each thruster's torque counts (FlightComputer.SelectJetsToFire, ThrusterController.ComputeIntendedAction). It cannot be asked for a torque, it ignores what a thruster does to the other axes and the side force it brings, and it fires every tagged thruster whether or not a cheaper set would do.
///
/// PULSES, IN GAME TIME (RcsPulseScheduler). The vehicle worker plans each thruster's pulse at every run of the game's flight computer, which runs at each frame's start
/// and on a grid of 1 / MaxFlightComputerRate from it, whatever the frame's span:
///  - a DUTY is a sigma-delta: the on-time owed plus the duty's share of the time to the next run is fired once it reaches the thruster's shortest pulse, so a small duty
///    comes out as an occasional pulse of the right average, and a duty is what fires at any frame span;
///  - the attitude controller's PHASE PLANE (CommandPhasePlane) runs on the worker itself, at each run's state, and fires each impulse it asks for as one pulse sized to it
///    on a jet set (BuildJetSets), as stock's phase plane fires (FlightComputer.SelectJetsToFire).
/// What fired is counted on the worker and read back on the main thread after the join (TakeDelivered): the delivered impulse and propellant, not the commanded.
/// </summary>
internal static class KsaRcsTorqueControl
{
    /// <summary>The most on-time a duty may owe or be over-paid, s, beyond the thruster's shortest pulse (RcsPulseScheduler.PlanDuty): a tenth of a second, the old control period.</summary>
    internal const double PeriodSec = 0.1;

    /// <summary>The rows of pulse end times each thruster has on the worker: the phase plane's twelve jet sets (JetRow), then the duty's.</summary>
    private const int LawRows = 12, DutyRow = 12, Rows = 13;

    /// <summary>The jet set for an axis, a way (0 positive, 1 negative) and a strength (the cheapest, or the strongest: JetSets).</summary>
    internal static int JetRow(int axis, int way, bool strongest) => 4 * axis + 2 * way + (strongest ? 1 : 0);

    /// <summary>What the last command asked for and what its duties give, all in the caller's frame: torque N m, force N, propellant kg/s.</summary>
    internal readonly record struct Report(
        bool Active,
        double3 DemandNm, double3 GivenNm, double3 ForceN,
        double FlowKgS, double ShortfallNm, int Firing, int Thrusters);

    /// <summary>One published command, never edited after it is published, so the worker reads it whole: a set of duties, or the phase plane's law (Law).</summary>
    private sealed class Pulses
    {
        public readonly ThrusterController[] Modules;
        public readonly double[] Duty;
        public readonly Dictionary<ThrusterController, int> Index;
        /// <summary>Each thruster's shortest pulse, s, and its full-thrust torque (3 per thruster, the frame it was measured in) and flow, kg/s: what the delivered impulse is counted in.</summary>
        public readonly double[] MinPulseS;
        public readonly double[] Torque;
        public readonly double[] Flow;
        /// <summary>The phase plane's law, run at each run of the flight computer in place of the duties.</summary>
        public readonly PhasePlaneLaw? Law;

        public Pulses(ThrusterController[] modules, double[] duty, RcsTorqueAllocator alloc, Dictionary<ThrusterController, int>? sharedIndex = null)
        {
            Modules = modules;
            Duty = duty;
            Index = sharedIndex ?? IndexOf(modules);
            MinPulseS = MinPulses(modules);
            Torque = alloc.Torque;
            Flow = alloc.Flow;
        }

        public Pulses(PhasePlaneLaw law)
        {
            Modules = law.Jets.Modules;
            Duty = [];
            Index = law.Jets.Index;
            MinPulseS = law.Jets.MinPulseS;
            Torque = law.Jets.Torque;
            Flow = law.Jets.Flow;
            Law = law;
        }
    }

    private static Dictionary<ThrusterController, int> IndexOf(ThrusterController[] modules)
    {
        var index = new Dictionary<ThrusterController, int>(modules.Length, ReferenceEqualityComparer.Instance);
        for (int i = 0; i < modules.Length; i++)
            index[modules[i]] = i;
        return index;
    }

    private static double[] MinPulses(ThrusterController[] modules)
    {
        var min = new double[modules.Length];
        for (int i = 0; i < modules.Length; i++)
            min[i] = modules[i] != null ? Math.Max(modules[i].MinimumPulseTime, 0f) : 0.0;
        return min;
    }

    /// <summary>
    /// THE JET SETS the worker's phase plane fires: for each model axis and way two pure torques about it (JetRow), the CHEAPEST (RcsTorqueAllocator.Allocate at a tenth
    /// of the axis's reach) and the STRONGEST (at nearly the whole reach), each falling back to stock's jet selection where the programme gives under half its ask
    /// (JetMapDuties), with its duties scaled so the set's busiest thruster fires full and the torque about the axis those duties give. An impulse J about the axis is one
    /// pulse of J / that torque, each thruster firing its duty's share of it: on the cheapest set while that pulse ends by the flight computer's next grid point, on the
    /// strongest when it would not, as the programme itself adds thrusters for a torque the cheapest cannot give (and the phase plane brakes on the strongest's authority).
    /// Built on the main thread as the RCS's reach is measured (AttitudeController's SpareAccel), immutable after.
    /// </summary>
    internal sealed class JetSets
    {
        internal readonly ThrusterController[] Modules;
        internal readonly Dictionary<ThrusterController, int> Index;
        internal readonly int Count;
        /// <summary>12 rows of Count (JetRow): each set's duties, its busiest at 1.</summary>
        internal readonly double[] Duty;
        /// <summary>Each set's torque about its axis, N m, positive (0: the set cannot turn that way).</summary>
        internal readonly double[] SetTorqueNm;
        /// <summary>Each thruster's full-thrust torque in the model's axes (3 per thruster), N m, the same by axis (3 rows of Count), and its flow, kg/s.</summary>
        internal readonly double[] Torque, AxisTorque, Flow;
        internal readonly double[] MinPulseS;
        /// <summary>The smallest impulse each axis can be given, N m s (AttitudeController's RcsMinImpulseNms).</summary>
        internal readonly double3 MinImpulseNms;

        internal JetSets(ThrusterController[] modules, double[] duty, double[] setTorque, double[] torque, double[] flow, double3 minImpulse)
        {
            Modules = modules;
            Index = IndexOf(modules);
            Count = modules.Length;
            Duty = duty;
            SetTorqueNm = setTorque;
            Torque = torque;
            AxisTorque = new double[3 * Count];
            for (int i = 0; i < Count; i++)
                for (int a = 0; a < 3; a++)
                    AxisTorque[a * Count + i] = torque[3 * i + a];
            Flow = flow;
            MinPulseS = MinPulses(modules);
            MinImpulseNms = minImpulse;
        }
    }

    /// <summary>The share of each axis's reach the cheapest jet set is solved at: small, so no thruster's duty is held at full and the cheapest set is the one found; and the strongest's, nearly all of it.</summary>
    private const double JetSetShare = 0.1, JetSetStrongShare = 0.95;

    /// <summary>The jet sets for this allocator's columns (model axes) and thrusters; <paramref name="plus"/> and <paramref name="minus"/> each axis's reach each way, N m.</summary>
    internal static JetSets? BuildJetSets(RcsTorqueAllocator alloc, ThrusterController[] modules, double[] plus, double[] minus, double3 minImpulseNms)
    {
        if (alloc == null || modules == null || modules.Length != alloc.Count || alloc.Count == 0)
            return null;
        int n = alloc.Count;
        var duty = new double[LawRows * n];
        var setTorque = new double[LawRows];
        var scratch = new double[n];
        ReadOnlySpan<double> even = [1.0, 1.0, 1.0];
        for (int axis = 0; axis < 3; axis++)
            for (int way = 0; way < 2; way++)
                for (int strength = 0; strength < 2; strength++)
                {
                    int k = JetRow(axis, way, strength == 1);
                    double sign = way == 0 ? 1.0 : -1.0;
                    double reach = way == 0 ? plus[axis] : minus[axis];
                    if (!(reach > 0.0))
                        continue;
                    double ask = sign * (strength == 1 ? JetSetStrongShare : JetSetShare) * reach;
                    double dx = axis == 0 ? ask : 0.0, dy = axis == 1 ? ask : 0.0, dz = axis == 2 ? ask : 0.0;
                    Array.Clear(scratch);
                    RcsTorqueAllocator.Result r = alloc.Allocate(dx, dy, dz, even, scratch);
                    double got = !r.Solved ? 0.0 : sign * (axis == 0 ? r.TorqueX : axis == 1 ? r.TorqueY : r.TorqueZ);
                    if (!(got >= 0.5 * Math.Abs(ask)))
                        JetMapDuties(alloc, dx, dy, dz, scratch);
                    double busiest = 0.0;
                    for (int i = 0; i < n; i++)
                        busiest = Math.Max(busiest, scratch[i]);
                    if (!(busiest > 0.0))
                        continue;
                    double torque = 0.0;
                    for (int i = 0; i < n; i++)
                    {
                        double d = scratch[i] / busiest;
                        duty[k * n + i] = d;
                        torque += sign * alloc.Torque[3 * i + axis] * d;
                    }
                    setTorque[k] = torque > 0.0 ? torque : 0.0;
                }
        // A strongest set weaker than the cheapest (a programme that found nothing better) is the cheapest.
        for (int axis = 0; axis < 3; axis++)
            for (int way = 0; way < 2; way++)
            {
                int cheap = JetRow(axis, way, false), strong = JetRow(axis, way, true);
                if (setTorque[strong] < setTorque[cheap])
                {
                    setTorque[strong] = setTorque[cheap];
                    Array.Copy(duty, cheap * n, duty, strong * n, n);
                }
            }
        return new JetSets(modules, duty, setTorque, (double[])alloc.Torque.Clone(), (double[])alloc.Flow.Clone(), minImpulseNms);
    }

    /// <summary>
    /// THE PHASE PLANE'S LAW, one frame's, for the worker to run at every run of the flight computer (OnComputeControl): the target's axes in CCI at T0 and its turning
    /// rate (CCI), the model's axes (body coordinates) and inertia, each axis's phase plane, whether the RCS owns it (else the backup on the surfaces' axis, past its half
    /// band), each axis's epoch (a new one starts its state afresh) and the jet sets. Built by AttitudeController (BuildPhasePlaneLaw), immutable after.
    /// </summary>
    internal sealed class PhasePlaneLaw
    {
        internal readonly int Seq;
        internal readonly UniverseTime T0;
        internal readonly double3 C0, C1, C2, TargetRateCci, Mx, My, Mz, Inertia;
        internal readonly bool RollFree;
        internal readonly PhasePlaneRcs.Axis[] Axes;
        internal readonly bool[] Owns;
        internal readonly double[] BackupHalfBandRad;
        internal readonly int[] Epoch;
        internal readonly JetSets Jets;

        internal PhasePlaneLaw(int seq, UniverseTime t0, double3 c0, double3 c1, double3 c2, double3 targetRateCci, double3 mx, double3 my, double3 mz, double3 inertia,
                               bool rollFree, PhasePlaneRcs.Axis[] axes, bool[] owns, double[] backupHalfBandRad, int[] epoch, JetSets jets)
        {
            Seq = seq; T0 = t0; C0 = c0; C1 = c1; C2 = c2; TargetRateCci = targetRateCci; Mx = mx; My = my; Mz = mz; Inertia = inertia;
            RollFree = rollFree; Axes = axes; Owns = owns; BackupHalfBandRad = backupHalfBandRad; Epoch = epoch; Jets = jets;
        }
    }

    /// <summary>
    /// What the worker fired since the last call (TakeDelivered), in the frame the command's torque columns were measured in (the phase plane's: the model's axes):
    /// the impulse, N m s, the propellant, kg, over SpanS of game time; the flight computer's runs, the axes that fired as bits (x 1, y 2, z 4) and the impulse the phase plane
    /// asked at each frame's first run, N m s.
    /// </summary>
    internal readonly record struct Delivered(bool Known, double3 ImpulseNms, double PropellantKg, double SpanS, int Runs, int FiringBits, double3 AskedNms);

    private sealed class Slot
    {
        internal volatile Pulses? Cmd;
        internal volatile Vehicle? Owner;
        internal Report Last;

        /// <summary>Thrusters the worker matched to the published duties on its last pass: 0 with a command standing means the pulses are not reaching anything.</summary>
        internal volatile int Reached;

        // The worker's own (RcsPulseScheduler): each thruster's pulse end times on its rows (Rows x n, s on the worker's clock from Epoch), its on-time fired in all, the
        // duty's owed on-time and the duty in force, and when it last ran.
        internal ThrusterController[]? LastModules;
        internal double[] End = [];
        internal double[] OnTotal = [];
        internal double[] Owed = [];
        internal double[] DutyInForce = [];
        internal bool[] Flying = [];
        internal UniverseTime Epoch;
        internal bool EpochValid;
        internal double LastRunS = double.NaN;
        // The phase plane's state per axis, and the law epoch it was started on.
        internal readonly PhasePlaneRcs.State[] Pp = new PhasePlaneRcs.State[3];
        internal readonly int[] PpEpoch = [int.MinValue, int.MinValue, int.MinValue];
        // Counts for the main thread, which reads and clears them after the join (TakeDelivered).
        internal int Runs, FiringBits, AskedSeq = int.MinValue;
        internal double3 AskedNms;
        // The main thread's: what of OnTotal it has counted already, for which arrays, and when.
        internal double[] Counted = [];
        internal double[]? CountedFor;
        internal double CountedAtS = double.NaN;
    }

    /// <summary>Each craft's slot, keyed on FlightComputer.BurnPlan because it is unique per vehicle, shared with the worker copy, and never shared across Vehicle.Split.</summary>
    private static readonly ConditionalWeakTable<BurnPlan, Slot> ByBurnPlan = new();

    /// <summary>How many crafts have a command standing, so the worker looks for none when there are none.</summary>
    private static int _live;

    private static void Publish(Slot slot, Pulses? cmd)
    {
        Pulses? was = slot.Cmd;
        slot.Cmd = cmd;
        if (was == null && cmd != null)
            Interlocked.Increment(ref _live);
        else if (was != null && cmd == null)
            Interlocked.Decrement(ref _live);
    }

    internal static void Reset()
    {
        ByBurnPlan.Clear();
        Volatile.Write(ref _live, 0);
    }

    private static bool SameModules(ThrusterController[]? a, ThrusterController[] b)
    {
        if (a == null || a.Length != b.Length)
            return false;
        for (int i = 0; i < b.Length; i++)
        {
            if (!ReferenceEquals(a[i], b[i]))
                return false;
        }
        return true;
    }

    /// <summary>The craft's staged thrusters, from its parts.</summary>
    private static ThrusterController[] Thrusters(Vehicle vehicle)
    {
        Span<ThrusterController> all = vehicle.Parts.Modules.Get<ThrusterController>();
        int count = 0;
        foreach (ThrusterController t in all)
            if (t.IsActive)
                count++;
        var list = new ThrusterController[count];
        int i = 0;
        foreach (ThrusterController t in all)
            if (t.IsActive)
                list[i++] = t;
        return list;
    }

    /// <summary>
    /// The craft's staged RCS thrusters as an allocator in the frame (<paramref name="ax"/>, <paramref name="ay"/>, <paramref name="az"/>), unit vectors in vehicle assembly axes: each thruster's full-thrust force and torque about the live centre of mass, from its own nozzles' performance (RcsWrenchTable.ComputeLive). Null when the craft has none that can fire.
    /// </summary>
    internal static RcsTorqueAllocator? Measure(Vehicle vehicle, double3 ax, double3 ay, double3 az,
                                                out ThrusterController[] modules)
    {
        modules = [];
        if (vehicle?.Parts == null)
            return null;
        modules = Thrusters(vehicle);
        if (modules.Length == 0)
            return null;

        ReadOnlySpan<RocketState> rocketStates = RocketStates.Of(vehicle.Parts);
        float3 com = vehicle.TotalMassPropsAsmb.Offset;
        float ambient = vehicle.PhysicsEnvironment.AtmosphericPressure;
        var assembly = new RcsCtrlFrame(floatQuat.Identity);

        int n = modules.Length;
        var alloc = new RcsTorqueAllocator(n);
        int usable = 0;
        for (int i = 0; i < n; i++)
        {
            RcsWrenchTable.ComputeLive(modules[i], rocketStates, com, ambient, in assembly,
                out float3 force, out float3 torque, out float flow);
            var f = new double3(force.X, force.Y, force.Z);
            var t = new double3(torque.X, torque.Y, torque.Z);
            alloc.Force[3 * i] = double3.Dot(f, ax);
            alloc.Force[3 * i + 1] = double3.Dot(f, ay);
            alloc.Force[3 * i + 2] = double3.Dot(f, az);
            alloc.Torque[3 * i] = double3.Dot(t, ax);
            alloc.Torque[3 * i + 1] = double3.Dot(t, ay);
            alloc.Torque[3 * i + 2] = double3.Dot(t, az);
            bool live = flow > 0f && !force.IsExactlyZero() && float.IsFinite(flow);
            alloc.Flow[i] = live ? flow : 0.0;
            if (live)
                usable++;
        }
        return usable > 0 ? alloc : null;
    }

    /// <summary>
    /// The ROLL BALANCE's RCS terms (EntryLog's roll monitor), about <paramref name="axisAsmb"/> in assembly axes, N m: the torque the thrusters fire this step - each one's full-thrust torque times the share of <paramref name="stepS"/> its commanded pulse covers, whoever commanded it - and what all of them can give each way, every thruster that turns the craft that way at full thrust, as the stock flight computer counts its authority (ThrusterAuthority.TotalTorque). Main thread.
    /// </summary>
    internal static bool FiredTorqueAlong(Vehicle vehicle, double3 axisAsmb, double stepS,
                                          out double firedNm, out double maxPosNm, out double maxNegNm)
    {
        firedNm = maxPosNm = maxNegNm = 0.0;
        if (vehicle?.Parts == null)
            return false;
        ThrusterController[] modules = Thrusters(vehicle);
        if (modules.Length == 0
            || !ModuleStateful<ThrusterController, ThrusterControllerState, ThrusterControllerGlobalState, EmptyStruct>
                .TryGetFrom(vehicle.Parts.States, out var states))
            return false;
        ReadOnlySpan<RocketState> rocketStates = RocketStates.Of(vehicle.Parts);
        float3 com = vehicle.TotalMassPropsAsmb.Offset;
        float ambient = vehicle.PhysicsEnvironment.AtmosphericPressure;
        var assembly = new RcsCtrlFrame(floatQuat.Identity);
        double step = Math.Max(stepS, 1e-3);
        foreach (ThrusterController module in modules)
        {
            RcsWrenchTable.ComputeLive(module, rocketStates, com, ambient, in assembly,
                out float3 force, out float3 torque, out float flow);
            double along = double3.Dot(new double3(torque.X, torque.Y, torque.Z), axisAsmb);
            if (!double.IsFinite(along))
                continue;
            if (along > 0.0) maxPosNm += along;
            else maxNegNm -= along;
            ThrusterControllerState st = states.States[module.StatesIdx];
            double share = Math.Clamp(st.CommandPulseTime / step, 0.0, 1.0);
            if (st.IsPropellantAvailable && share > 0.0)
                firedNm += share * along;
        }
        return true;
    }

    /// <summary>
    /// The RCS's propellant flow this step, kg/s, and how many thrusters fire: each one's full flow times the share of <paramref name="stepS"/> its commanded pulse covers, whoever commanded it (stock's flight computer or this). Counts the same under either, so the two can be compared. Main thread.
    /// </summary>
    internal static bool FiredFlow(Vehicle vehicle, double stepS, out double flowKgS, out int firing)
    {
        flowKgS = 0.0;
        firing = 0;
        if (vehicle?.Parts == null)
            return false;
        ThrusterController[] modules = Thrusters(vehicle);
        if (modules.Length == 0
            || !ModuleStateful<ThrusterController, ThrusterControllerState, ThrusterControllerGlobalState, EmptyStruct>
                .TryGetFrom(vehicle.Parts.States, out var states))
            return false;
        ReadOnlySpan<RocketState> rocketStates = RocketStates.Of(vehicle.Parts);
        float3 com = vehicle.TotalMassPropsAsmb.Offset;
        float ambient = vehicle.PhysicsEnvironment.AtmosphericPressure;
        var assembly = new RcsCtrlFrame(floatQuat.Identity);
        double step = Math.Max(stepS, 1e-3);
        foreach (ThrusterController module in modules)
        {
            ThrusterControllerState st = states.States[module.StatesIdx];
            double share = Math.Clamp(st.CommandPulseTime / step, 0.0, 1.0);
            if (!st.IsPropellantAvailable || !(share > 0.0))
                continue;
            RcsWrenchTable.ComputeLive(module, rocketStates, com, ambient, in assembly, out _, out _, out float flow);
            if (!float.IsFinite(flow))
                continue;
            flowKgS += share * flow;
            firing++;
        }
        return true;
    }

    /// <summary>
    /// What the craft's RCS can do about each axis of the frame each way, into <paramref name="six"/> in the order +x, -x, +y, -y, +z, -z (RcsTorqueAllocator.Characterise). False when it has no usable thruster.
    /// </summary>
    internal static bool TryCharacterise(Vehicle vehicle, double3 ax, double3 ay, double3 az,
                                         Span<RcsTorqueAllocator.AxisAuthority> six)
    {
        six.Clear();
        RcsTorqueAllocator? alloc = Measure(vehicle, ax, ay, az, out _);
        if (alloc == null)
            return false;
        bool any = false;
        for (int axis = 0; axis < 3; axis++)
            for (int s = 0; s < 2; s++)
            {
                RcsTorqueAllocator.AxisAuthority a = alloc.Characterise(axis, s == 0 ? 1 : -1);
                six[2 * axis + s] = a;
                any |= a.MaxTorqueNm > 0.0;
            }
        return any;
    }

    /// <summary>
    /// Fire this craft's RCS for a torque, N m, in vehicle assembly axes, from now until the next command or <see cref="Release"/>. The frame (<paramref name="ax"/>, <paramref name="ay"/>, <paramref name="az"/>) is the one <paramref name="priority"/> weights the axes in: where the demand is out of reach, the axis with the smallest weight gives way first. Main thread; call it every step the torque is wanted.
    /// </summary>
    /// <param name="jetMapFallback">Where the programme gives under a tenth of the demand about its largest axis, fire as the stock flight computer's jet selection does instead: on each axis asked for, the thrusters that turn it the asked way, spill and all (JetMapDuties). For pulses that must land, as the phase plane's.</param>
    internal static Report Command(Vehicle vehicle, double3 torqueAsmb,
                                   double3 ax, double3 ay, double3 az, ReadOnlySpan<double> priority, bool jetMapFallback = false)
    {
        RcsTorqueAllocator? alloc;
        ThrusterController[] modules;
        using (new AdvancedFlightComputer.Core.PerfTracker.Scope("Rcs.Measure"))
            alloc = Measure(vehicle, ax, ay, az, out modules);
        return Command(vehicle, torqueAsmb, ax, ay, az, priority, alloc, modules, jetMapFallback);
    }

    /// <summary>
    /// Overload taking a pre-measured allocator and module list from <see cref="Measure"/> in the same frame (<paramref name="ax"/>, <paramref name="ay"/>, <paramref name="az"/>).
    /// </summary>
    /// <param name="jetMapFallback">As in the measuring overload: where the programme gives under a tenth of the demand, fire as stock's jet selection does (JetMapDuties).</param>
    internal static Report Command(Vehicle vehicle, double3 torqueAsmb,
                                   double3 ax, double3 ay, double3 az, ReadOnlySpan<double> priority,
                                   RcsTorqueAllocator? alloc, ThrusterController[] modules, bool jetMapFallback = false)
    {
        BurnPlan? plan = vehicle?.FlightComputer?.BurnPlan;
        if (vehicle == null || plan == null)
            return default;
        using var _perf = new AdvancedFlightComputer.Core.PerfTracker.Scope("Rcs.Command");
        Slot slot = ByBurnPlan.GetValue(plan, static _ => new Slot());
        slot.Owner = vehicle;
        if (alloc == null || modules.Length != alloc.Count)
        {
            Publish(slot, null);
            slot.Last = default;
            return default;
        }

        double dx = double3.Dot(torqueAsmb, ax), dy = double3.Dot(torqueAsmb, ay), dz = double3.Dot(torqueAsmb, az);
        var duty = new double[alloc.Count];
        RcsTorqueAllocator.Result r;
        using (new AdvancedFlightComputer.Core.PerfTracker.Scope("Rcs.Allocate"))
            r = alloc.Allocate(dx, dy, dz, priority, duty);
        // A demand the programme gave nothing of (unsolved, or under a tenth of it about its largest axis): its inputs, once a session, to rebuild offline (2026-11-22: a craft's y torque asked alone was never given).
        double asked = Math.Max(Math.Abs(dx), Math.Max(Math.Abs(dy), Math.Abs(dz)));
        double gotten = !r.Solved ? 0.0
            : Math.Abs(dx) >= asked ? r.TorqueX * Math.Sign(dx) : Math.Abs(dy) >= asked ? r.TorqueY * Math.Sign(dy) : r.TorqueZ * Math.Sign(dz);
        if (asked > 1000.0 && gotten < 0.1 * asked)
        {
            DumpRefusal(vehicle, alloc, dx, dy, dz, priority, r.Solved);
            if (jetMapFallback)
                r = JetMapDuties(alloc, dx, dy, dz, duty);
        }
        if (!r.Solved)
        {
            Publish(slot, null);
            slot.Last = default;
            return default;
        }

        Pulses? prev = slot.Cmd;
        Dictionary<ThrusterController, int>? sharedIndex =
            prev != null && SameModules(prev.Modules, modules) ? prev.Index : null;
        Publish(slot, new Pulses(modules, duty, alloc, sharedIndex));
        slot.Last = new Report(true, new double3(dx, dy, dz),
            new double3(r.TorqueX, r.TorqueY, r.TorqueZ), new double3(r.ForceX, r.ForceY, r.ForceZ),
            r.FlowKgS, r.ShortfallNm, r.Firing, alloc.Count);
        return slot.Last;
    }

    /// <summary>
    /// Publishes pre-solved per-thruster duties from a joint Fin+RCS allocation directly without re-running the RCS LP.
    /// </summary>
    internal static Report CommandDuties(Vehicle vehicle, double3 torqueAsmb,
                                         double3 ax, double3 ay, double3 az,
                                         RcsTorqueAllocator? alloc, ThrusterController[] modules,
                                         ReadOnlySpan<double> duties)
    {
        BurnPlan? plan = vehicle?.FlightComputer?.BurnPlan;
        if (vehicle == null || plan == null)
            return default;
        using var _perf = new AdvancedFlightComputer.Core.PerfTracker.Scope("Rcs.CommandDuties");
        Slot slot = ByBurnPlan.GetValue(plan, static _ => new Slot());
        slot.Owner = vehicle;
        if (alloc == null || modules.Length != alloc.Count || duties.Length < alloc.Count)
        {
            Publish(slot, null);
            slot.Last = default;
            return default;
        }

        double dx = double3.Dot(torqueAsmb, ax), dy = double3.Dot(torqueAsmb, ay), dz = double3.Dot(torqueAsmb, az);
        int n = alloc.Count;
        var duty = new double[n];
        double tx = 0, ty = 0, tz = 0, fx = 0, fy = 0, fz = 0, flow = 0;
        int firing = 0;
        for (int i = 0; i < n; i++)
        {
            double d = double.IsFinite(duties[i]) ? Math.Clamp(duties[i], 0.0, 1.0) : 0.0;
            if (d < RcsTorqueAllocator.DutyFloor || !(alloc.Flow[i] > 0.0))
                d = 0.0;
            duty[i] = d;
            if (d <= 0.0)
                continue;
            firing++;
            tx += alloc.Torque[3 * i] * d; ty += alloc.Torque[3 * i + 1] * d; tz += alloc.Torque[3 * i + 2] * d;
            fx += alloc.Force[3 * i] * d; fy += alloc.Force[3 * i + 1] * d; fz += alloc.Force[3 * i + 2] * d;
            flow += alloc.Flow[i] * d;
        }
        double sx = dx - tx, sy = dy - ty, sz = dz - tz;
        double shortfall = Math.Sqrt(sx * sx + sy * sy + sz * sz);

        Pulses? prev = slot.Cmd;
        Dictionary<ThrusterController, int>? sharedIndex =
            prev != null && SameModules(prev.Modules, modules) ? prev.Index : null;
        Publish(slot, new Pulses(modules, duty, alloc, sharedIndex));
        slot.Last = new Report(true, new double3(dx, dy, dz),
            new double3(tx, ty, tz), new double3(fx, fy, fz),
            flow, shortfall, firing, n);
        return slot.Last;
    }

    /// <summary>The share of an axis's strongest thruster a thruster must turn it by to be fired for it by JetMapDuties.</summary>
    private const double JetMapShare = 0.1;

    /// <summary>
    /// The stock flight computer's way of picking jets, over the allocator's columns: on each axis asked for, every thruster that turns it the asked way by at least JetMapShare of the strongest, at the one duty that gives the axis its demand between them (capped at full), whatever else they turn. Duties into <paramref name="duty"/>, and what they give.
    /// </summary>
    internal static RcsTorqueAllocator.Result JetMapDuties(RcsTorqueAllocator alloc, double dx, double dy, double dz, double[] duty)
    {
        Array.Clear(duty);
        int n = alloc.Count;
        double[] demand = { dx, dy, dz };
        for (int axis = 0; axis < 3; axis++)
        {
            double want = demand[axis];
            if (Math.Abs(want) < 1.0)
                continue;
            double strongest = 0.0;
            for (int i = 0; i < n; i++)
                if (alloc.Flow[i] > 0.0 && alloc.Torque[3 * i + axis] * Math.Sign(want) > strongest)
                    strongest = alloc.Torque[3 * i + axis] * Math.Sign(want);
            if (!(strongest > 0.0))
                continue;
            double sum = 0.0;
            for (int i = 0; i < n; i++)
                if (alloc.Flow[i] > 0.0 && alloc.Torque[3 * i + axis] * Math.Sign(want) >= JetMapShare * strongest)
                    sum += alloc.Torque[3 * i + axis] * Math.Sign(want);
            double d = Math.Min(Math.Abs(want) / sum, 1.0);
            for (int i = 0; i < n; i++)
                if (alloc.Flow[i] > 0.0 && alloc.Torque[3 * i + axis] * Math.Sign(want) >= JetMapShare * strongest)
                    duty[i] = Math.Min(duty[i] + d, 1.0);
        }
        double tx = 0, ty = 0, tz = 0, fx = 0, fy = 0, fz = 0, flow = 0;
        int firing = 0;
        for (int i = 0; i < n; i++)
        {
            if (!(duty[i] > 0.0))
                continue;
            firing++;
            tx += alloc.Torque[3 * i] * duty[i]; ty += alloc.Torque[3 * i + 1] * duty[i]; tz += alloc.Torque[3 * i + 2] * duty[i];
            fx += alloc.Force[3 * i] * duty[i]; fy += alloc.Force[3 * i + 1] * duty[i]; fz += alloc.Force[3 * i + 2] * duty[i];
            flow += alloc.Flow[i] * duty[i];
        }
        return new RcsTorqueAllocator.Result(true, tx, ty, tz, fx, fy, fz, flow,
            Math.Sqrt((dx - tx) * (dx - tx) + (dy - ty) * (dy - ty) + (dz - tz) * (dz - tz)), firing);
    }

    private static void DumpRefusal(Vehicle vehicle, RcsTorqueAllocator alloc, double dx, double dy, double dz, ReadOnlySpan<double> priority, bool solved)
    {
        var text = new System.Text.StringBuilder();
        text.Append(System.FormattableString.Invariant($"[AFC] RCS refused a torque on '{vehicle.Id}' ({(solved ? "solved, gave under a tenth" : "unsolved")}): demand {dx:F0} {dy:F0} {dz:F0} N m, priority"));
        foreach (double p in priority)
            text.Append(System.FormattableString.Invariant($" {p:G4}"));
        text.Append(System.FormattableString.Invariant($"; {alloc.Count} thrusters, torque x y z N m / flow kg/s:"));
        for (int i = 0; i < alloc.Count; i++)
            text.Append(System.FormattableString.Invariant($" [{alloc.Torque[3 * i]:G6} {alloc.Torque[3 * i + 1]:G6} {alloc.Torque[3 * i + 2]:G6} / {alloc.Flow[i]:G6}]"));
        LogHelper.WarnOnce($"rcs-refusal-{vehicle.Id}-{(solved ? "solved" : "unsolved")}", text.ToString());
    }

    /// <summary>Stop firing for this craft. The worker writes nothing more, so stock's own command (none, unless the player fires RCS) stands from the next step.</summary>
    internal static void Release(Vehicle vehicle)
    {
        BurnPlan? plan = vehicle?.FlightComputer?.BurnPlan;
        if (plan != null && ByBurnPlan.TryGetValue(plan, out Slot? slot))
        {
            Publish(slot, null);
            slot.Owner = null;
            slot.Last = default;
            slot.Reached = 0;
        }
    }

    /// <summary>The last command's report for this craft, for the log and the panel.</summary>
    internal static Report Last(Vehicle vehicle)
        => vehicle?.FlightComputer?.BurnPlan is { } plan && ByBurnPlan.TryGetValue(plan, out Slot? slot) ? slot.Last : default;

    /// <summary>How many thrusters the worker's last pass matched to this craft's duties (see Slot.Reached).</summary>
    internal static int Reached(Vehicle vehicle)
        => vehicle?.FlightComputer?.BurnPlan is { } plan && ByBurnPlan.TryGetValue(plan, out Slot? slot) ? slot.Reached : 0;

    /// <summary>
    /// Publishes the phase plane's law for this craft (see PhasePlaneLaw), from now until the next command or Release: the worker runs it at every run of the flight
    /// computer. Main thread; call it every frame the law flies.
    /// </summary>
    internal static void CommandPhasePlane(Vehicle vehicle, PhasePlaneLaw law)
    {
        BurnPlan? plan = vehicle?.FlightComputer?.BurnPlan;
        if (vehicle == null || plan == null || law?.Jets == null)
            return;
        Slot slot = ByBurnPlan.GetValue(plan, static _ => new Slot());
        slot.Owner = vehicle;
        Publish(slot, new Pulses(law));
    }

    /// <summary>
    /// What the worker fired for this craft's command since the last call: the on-time each thruster fired, to the frame's start now (its pulses still in flight counted to
    /// there), times its torque and flow (see Delivered). Main thread, between frames, while no worker runs. Nothing known without a command or before its first run.
    /// </summary>
    internal static Delivered TakeDelivered(Vehicle vehicle)
    {
        BurnPlan? plan = vehicle?.FlightComputer?.BurnPlan;
        if (plan == null || !ByBurnPlan.TryGetValue(plan, out Slot? st))
            return default;
        Pulses? cmd = st.Cmd;
        int runs = st.Runs, bits = st.FiringBits;
        double3 asked = st.AskedNms;
        st.Runs = 0;
        st.FiringBits = 0;
        st.AskedNms = default;
        if (cmd == null || !SameModules(st.LastModules, cmd.Modules) || !st.EpochValid || !double.IsFinite(st.LastRunS))
            return default;
        int n = cmd.Modules.Length;
        if (st.OnTotal.Length != n || cmd.Torque.Length < 3 * n || cmd.Flow.Length < n)
            return default;
        UniverseTime nowTime = Core.FrameClock.Current is { } frame ? frame.Start : Universe.GetElapsedTime();
        double now = Math.Max((nowTime - st.Epoch).Seconds(), st.LastRunS);
        bool fresh = !ReferenceEquals(st.CountedFor, st.OnTotal) || st.Counted.Length != n;
        if (fresh)
        {
            st.Counted = new double[n];
            st.CountedFor = st.OnTotal;
        }
        double tx = 0, ty = 0, tz = 0, kg = 0;
        for (int i = 0; i < n; i++)
        {
            // The rows in flight are queued on the thruster's one pulse (RcsPulseScheduler.FiredBetween), not fired side by side.
            double through = st.OnTotal[i] + RcsPulseScheduler.FiredBetween(st.End, Rows, n, i, st.LastRunS, now);
            double delta = fresh ? 0.0 : through - st.Counted[i];
            st.Counted[i] = through;
            if (!(delta > 0.0))
                continue;
            tx += cmd.Torque[3 * i] * delta;
            ty += cmd.Torque[3 * i + 1] * delta;
            tz += cmd.Torque[3 * i + 2] * delta;
            kg += cmd.Flow[i] * delta;
        }
        double span = fresh || !double.IsFinite(st.CountedAtS) ? 0.0 : now - st.CountedAtS;
        st.CountedAtS = now;
        return new Delivered(!fresh, new double3(tx, ty, tz), kg, span, runs, bits, asked);
    }

    /// <summary>
    /// Runs on the vehicle worker from VehicleCommandSink.Run, after stock has written this step's thruster commands: credits what fired since the last run, plans each
    /// thruster's pulse to the next (a duty's sigma-delta, or the phase plane's impulses: RcsPulseScheduler), and writes it into the thruster's module state.
    /// </summary>
    internal static void OnComputeControl(FlightComputer fc, in FlightComputerNavigation nav,
                                          ref FlightComputerOutput outputs, ref VehicleCommandSink.Receipt receipt)
    {
        if (Volatile.Read(ref _live) <= 0)
            return;

        if (fc.BurnPlan is not { } plan || !ByBurnPlan.TryGetValue(plan, out Slot? st))
            return;

        // ONE read of the published command.
        Pulses? cmd = st.Cmd;
        if (cmd == null)
        {
            st.LastModules = null;
            st.EpochValid = false;
            return;
        }
        // A craft out of control fires nothing, as with the player's inputs.
        Vehicle? owner = st.Owner;
        if (owner != null && (!CommsGate.HasControl(owner) || VehicleControlOwnership.KfsOwns(owner)))
            return;

        int n = cmd.Modules.Length;
        if (!SameModules(st.LastModules, cmd.Modules))
        {
            st.LastModules = cmd.Modules;
            st.End = new double[Rows * n];
            st.OnTotal = new double[n];
            st.Owed = new double[n];
            st.DutyInForce = new double[n];
            st.Flying = new bool[n];
            st.EpochValid = false;
            for (int a = 0; a < 3; a++)
                st.PpEpoch[a] = int.MinValue;
        }
        if (!st.EpochValid)
        {
            st.Epoch = nav.Time;
            st.EpochValid = true;
            st.LastRunS = double.NaN;
            Array.Fill(st.End, double.NegativeInfinity);
            Array.Clear(st.Owed);
            Array.Clear(st.DutyInForce);
        }
        double now = (nav.Time - st.Epoch).Seconds();
        // Time went back (a reload): what was in flight is dropped and the plan starts afresh.
        if (double.IsFinite(st.LastRunS) && now < st.LastRunS)
        {
            Array.Fill(st.End, double.NegativeInfinity);
            Array.Clear(st.Owed);
            st.LastRunS = double.NaN;
        }
        RcsPulseScheduler.Elapse(st.LastRunS, now, st.End, Rows, n, st.OnTotal, DutyRow, st.DutyInForce, st.Owed);
        st.LastRunS = now;
        st.Runs++;

        if (cmd.Law != null)
        {
            // The duty's row stops: the law fires on its own.
            for (int i = 0; i < n; i++)
            {
                st.End[DutyRow * n + i] = Math.Min(st.End[DutyRow * n + i], now);
                st.Owed[i] = 0.0;
                st.DutyInForce[i] = 0.0;
            }
            RunPhasePlane(st, cmd.Law, in nav, now, n);
        }
        else
        {
            for (int i = 0; i < LawRows * n; i++)
                st.End[i] = Math.Min(st.End[i], now);
            double horizon = Core.FrameClock.NextRunInS(nav.Time);
            RcsPulseScheduler.PlanDuty(now, horizon, cmd.Duty, cmd.MinPulseS, st.End.AsSpan(DutyRow * n, n), st.Owed, st.DutyInForce, PeriodSec);
        }

        int reached = 0;
        var enumerator = outputs.Thrusters.GetModulesAndNewStates().GetEnumerator();
        while (enumerator.MoveNext())
        {
            var current = enumerator.Current;
            // Commands for another set of thrusters (staging, a thruster run dry) find no match here and fire nothing until the next command.
            if (current.Module == null || !cmd.Index.TryGetValue(current.Module, out int i))
                continue;
            ref ThrusterControllerState state = ref current.State;
            reached++;
            if (!state.IsPropellantAvailable)
                continue;
            double left = 0.0;
            for (int k = 0; k < Rows; k++)
                left += Math.Max(st.End[k * n + i] - now, 0.0);
            if (left <= 1e-4)
                continue;
            if (left > state.CommandPulseTime)
            {
                state.CommandPulseTime = (float)left;
                state.CommandTime = nav.Time;
            }
            receipt.Command();
        }
        st.Reached = reached;
        // A run at the flight computer's next grid point (a wake shorter than the grid resolves to it): the law and the duties are planned at every run. A pulse ends on its
        // own; asking for a step at each pulse's end, as the first version did (down to 1 ms apart), made the game take several extra physics steps a period, and stutter.
        receipt.Wake(WakeS);
    }

    /// <summary>The wake asked for while a command stands, s: under the flight computer's grid, so it resolves to the grid's next point, and no finer than 10 ms.</summary>
    private const double WakeS = 0.01;

    /// <summary>
    /// The phase plane at this run (worker): the error to the law's target turned on to this instant (AttitudeController.AdvanceColumns, ErrorFromColumns), each axis's
    /// phase plane or backup on its own state, and for each axis that fires the impulse still wanted against what its jet set has in flight (RcsPulseScheduler.AxisImpulse),
    /// fired afresh as one pulse on the set when they differ by more than half the axis's smallest impulse (SizeSet). An axis that coasts ends its pulses.
    /// </summary>
    private static void RunPhasePlane(Slot st, PhasePlaneLaw law, in FlightComputerNavigation nav, double now, int n)
    {
        JetSets jets = law.Jets;
        if (jets.Count != n)
            return;
        double3 c0 = law.C0, c1 = law.C1, c2 = law.C2;
        Guidance.AttitudeController.AdvanceColumns(ref c0, ref c1, ref c2, law.TargetRateCci, (nav.Time - law.T0).Seconds());
        doubleQuat cci2Body = doubleQuat.Inverse(nav.Body2Cci);
        Guidance.AttitudeController.ErrorFromColumns(c0, c1, c2, cci2Body, law.Mz, law.RollFree, out _, out double3 thetaPoint, out double3 thetaRoll);
        double3 theta = thetaPoint + thetaRoll;
        double3 rateFromTarget = nav.BodyRates - law.TargetRateCci.Transform(cci2Body);
        for (int i = 0; i < n; i++)
        {
            bool flying = false;
            for (int k = 0; k < LawRows && !flying; k++)
                flying = st.End[k * n + i] > now + 1e-9;
            st.Flying[i] = flying;
        }
        bool firstOfLaw = law.Seq != st.AskedSeq;
        st.AskedSeq = law.Seq;
        double grid = Core.FrameClock.GridS;
        for (int a = 0; a < 3; a++)
        {
            if (law.Epoch[a] != st.PpEpoch[a])
            {
                st.Pp[a] = PhasePlaneRcs.State.Inside;
                st.PpEpoch[a] = law.Epoch[a];
            }
            double3 m = a == 0 ? law.Mx : a == 1 ? law.My : law.Mz;
            double inertia = a == 0 ? law.Inertia.X : a == 1 ? law.Inertia.Y : law.Inertia.Z;
            double angle = -double3.Dot(theta, m), rate = double3.Dot(rateFromTarget, m);
            PhasePlaneRcs.Axis p = law.Axes[a] with { StepS = grid };
            double dw, raw = 0.0;
            if (law.Owns[a])
                dw = PhasePlaneRcs.Step(p, angle, rate, ref st.Pp[a], out raw);
            else
                dw = p.AuthorityRadS2 > 0.0 ? PhasePlaneRcs.Backup(law.BackupHalfBandRad[a], p.RateBitRadS, angle, rate, ref st.Pp[a], out raw) : 0.0;
            // The cheapest set while its pulse for what is wanted ends by the next grid point, the strongest when it would not; the other strength's pulses end, the chosen
            // one being sized for all that is wanted.
            int way = dw >= 0.0 ? 0 : 1;
            double cheapTorque = jets.SetTorqueNm[JetRow(a, way, false)];
            bool strongest = !(cheapTorque > 0.0) || inertia * Math.Abs(raw) / cheapTorque > grid;
            int plusRow = JetRow(a, 0, strongest), minusRow = JetRow(a, 1, strongest);
            EndRow(st, JetRow(a, 0, !strongest), n, now);
            EndRow(st, JetRow(a, 1, !strongest), n, now);
            double minImpulse = a == 0 ? jets.MinImpulseNms.X : a == 1 ? jets.MinImpulseNms.Y : jets.MinImpulseNms.Z;
            bool fires = RcsPulseScheduler.FireAxis(now, dw, raw, inertia, minImpulse, jets.AxisTorque.AsSpan(a * n, n),
                jets.Duty.AsSpan(plusRow * n, n), jets.SetTorqueNm[plusRow], jets.Duty.AsSpan(minusRow * n, n), jets.SetTorqueNm[minusRow],
                jets.MinPulseS, st.Flying, st.End.AsSpan(plusRow * n, n), st.End.AsSpan(minusRow * n, n));
            if (!fires)
                continue;
            st.FiringBits |= 1 << a;
            if (firstOfLaw)
            {
                double want = Math.CopySign(inertia * Math.Abs(dw), dw);
                st.AskedNms += a == 0 ? new double3(want, 0, 0) : a == 1 ? new double3(0, want, 0) : new double3(0, 0, want);
            }
        }
    }

    private static void EndRow(Slot st, int row, int n, double now)
    {
        for (int i = 0; i < n; i++)
            st.End[row * n + i] = Math.Min(st.End[row * n + i], now);
    }
}
