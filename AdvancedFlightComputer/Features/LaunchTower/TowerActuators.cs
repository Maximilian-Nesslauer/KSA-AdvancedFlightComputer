using AdvancedFlightComputer.Core;
using Brutal.Logging;
using Brutal.Numerics;
using KSA;

namespace AdvancedFlightComputer.Features.LaunchTower;

/// <summary>
/// Moves the declared tower parts of every loaded craft, once a frame on the main thread, from the end of AFC's
/// shared vehicle tick (<see cref="SharedVehicleHooks.TickVehicles"/>, the postfix of Universe.ApplyVehicleSolvers).
/// That runs after the frame has waited for the vehicle solvers and before input events, PartTree.FlushDirtyDerived
/// and the next solve, so no worker reads a part while it is posed here, and a split in the input events builds the
/// new craft's compound from the posed colliders.
///
/// Each tower steps its limiter in sim seconds and poses its subparts when an actuator has moved by a quantum. A
/// subpart's pose is its rest pose (PositionParentAsmbSafe, Asmb2ParentAsmbSafe, which the Part constructor keeps)
/// moved by the composed displacement of <see cref="TowerKinematics"/>; then the part's bounds are recomputed and
/// every collider of the part is flagged, so Vehicle.UpdateColliderCompound refits the compound on the next solve, as
/// stock part animation and KSAero's surfaces do. A tower that moved in the last <see cref="AwakeHoldS"/> is in
/// <see cref="Awake"/>, which keeps its craft off rails (<see cref="TowerWakePatch"/>), and leaves it after that so
/// the craft can settle and sleep. Under time warp nothing moves and nothing is kept awake.
/// </summary>
internal static class TowerActuators
{
    /// <summary>The trees of the towers that moved lately. Written here, read by the wake postfix on the vehicle workers.</summary>
    internal static PartTree[] Awake = [];

    /// <summary>How long a tower stays awake after its last move, s of sim time.</summary>
    internal const double AwakeHoldS = 0.5;

    private static readonly List<PartTree> _awakeNext = new();
    private static readonly List<TowerHandle> _live = new();
    private static TowerHandle[] _liveSnapshot = [];
    private static double _lastSim = double.NaN;
    private static TowerRigid[] _scratch = new TowerRigid[8];

    /// <summary>The bound and refused towers seen in the last tick, in the order of the loaded craft.</summary>
    internal static ReadOnlySpan<TowerHandle> Live => _liveSnapshot;

    internal static bool HeldByWarp { get; private set; }

    internal static void Tick()
    {
        TowerPatches.LogFirstHits();
        CelestialSystem? system = Universe.CurrentSystem;
        double now = Universe.GetElapsedSeconds();
        double dt = double.IsNaN(_lastSim) || !double.IsFinite(now) ? 0.0 : Math.Max(0.0, now - _lastSim);
        _lastSim = now;
        // The editor has its own tree outside the system, and runs at sim speed 0, so it shows the rest pose.
        bool held = Universe.GetSimulationSpeed() != 1.0;
        HeldByWarp = held;

        _awakeNext.Clear();
        _live.Clear();
        ReadOnlySpan<Astronomical> bodies = system == null ? default : system.All.AsSpan();
        foreach (Astronomical body in bodies)
        {
            if (body is not Vehicle vehicle || vehicle.IsDisposed)
                continue;
            PartTree? tree = vehicle.Parts;
            if (tree == null || tree.IsDisposed)
                continue;
            ReadOnlySpan<Part> parts = tree.Parts;
            for (int i = 0; i < parts.Length; i++)
            {
                Part part = parts[i];
                if (part.IsSubPart || TowerRegistry.TowerOf(part.Template.Id) is not { } spec)
                    continue;
                TowerState s = TowerState.For(part, spec);
                _live.Add(new TowerHandle(vehicle, part, s));
                if (!s.Bound)
                    continue;
                StepTower(vehicle, s, dt, held, bodies);
                if (!held && now - s.LastMoveSim < AwakeHoldS && !_awakeNext.Contains(tree))
                    _awakeNext.Add(tree);
            }
        }

        if (!SameTrees(Awake, _awakeNext))
            Volatile.Write(ref Awake, _awakeNext.Count == 0 ? [] : _awakeNext.ToArray());
        if (!SameHandles(_liveSnapshot, _live))
            _liveSnapshot = _live.ToArray();
        TowerSeat.Tick();
    }

    private static void StepTower(Vehicle vehicle, TowerState s, double dt, bool held, ReadOnlySpan<Astronomical> bodies)
    {
        s.Held = held;
        // Only a tower that has somewhere to go pays for the look at the other craft.
        s.NearContact = !held && s.Busy && OtherCraftNear(vehicle, s.Part, bodies);
        bool moved = TowerLimiter.Step(s.Spec, s.Motion, dt, held, s.NearContact);
        if (moved)
            s.LastMoveSim = _lastSim;
        if (s.PoseDirty || PoseOwed(s))
            Pose(s);
    }

    private static bool PoseOwed(TowerState s)
    {
        for (int i = 0; i < s.Spec.Actuators.Length; i++)
            if (TowerLimiter.ShouldPose(s.Spec.Actuators[i], s.Applied[i], s.Motion.Current[i], s.Motion.Velocity[i]))
                return true;
        return false;
    }

    /// <summary>Poses a tower at its current values now, as a restore does before the first step.</summary>
    internal static void PoseNow(TowerState s)
    {
        if (s.Bound)
            Pose(s);
    }

    private static void Pose(TowerState s)
    {
        TowerSpec spec = s.Spec;
        int n = spec.Actuators.Length;
        Array.Copy(s.Motion.Current, s.Applied, n);
        if (_scratch.Length < n)
            _scratch = new TowerRigid[n];
        Span<TowerRigid> d = _scratch.AsSpan(0, n);
        TowerKinematics.Compose(spec.Actuators, s.Pivots, s.Applied, d);
        for (int i = 0; i < n; i++)
        {
            Part sub = s.Subparts[i];
            TowerVec3 position = d[i].Apply(TowerState.ToTower(sub.PositionParentAsmbSafe));
            doubleQuat rest = sub.Asmb2ParentAsmbSafe;
            TowerQuat turned = TowerQuat.Then(new TowerQuat(rest.X, rest.Y, rest.Z, rest.W), d[i].R);
            // Both setters clear the subpart's cached vehicle-frame values and invalidate its render transform. For a subpart they leave the aero mesh alone.
            sub.PositionParentAsmb = TowerState.ToGame(position);
            sub.Asmb2ParentAsmb = new doubleQuat(turned.X, turned.Y, turned.Z, turned.W);
        }

        Part part = s.Part;
        part.UpdateBounds();
        Span<ColliderModule> colliders = part.SubtreeModules.Get<ColliderModule>();
        for (int i = 0; i < colliders.Length; i++)
            colliders[i].NeedsColliderUpdate = true;

        // The vehicle-frame values of a part are caches that the first reader fills. Fill them here on the main thread, so the workers that refit the compound and draw the part only ever read them.
        for (int i = 0; i < n; i++)
        {
            Part sub = s.Subparts[i];
            _ = sub.PositionVehicleAsmb;
            _ = sub.Asmb2VehicleAsmb;
            _ = sub.MatrixAsmb2VehicleAsmb;
        }
        for (int i = 0; i < colliders.Length; i++)
        {
            _ = colliders[i].PositionVehicleAsmb;
            _ = colliders[i].Collider2VehicleAsmb;
        }
        s.PoseDirty = false;
        s.PoseCount++;
    }

    // Conservative: another craft's centre of mass, in the tower part's frame, inside the part's box grown by that craft's bounding sphere.
    private static bool OtherCraftNear(Vehicle tower, Part part, ReadOnlySpan<Astronomical> bodies)
    {
        (double3 min, double3 max) = part.BoundingBoxPartAsmb;
        if (!(min.X <= max.X))
            return false;
        foreach (Astronomical body in bodies)
        {
            if (body is not Vehicle other || other.IsDisposed || ReferenceEquals(other, tower) || !ReferenceEquals(other.Parent, tower.Parent))
                continue;
            double3 local = LaunchTowers.CceToTower(tower, part, other.GetPositionCce());
            double r = other.BoundingSphereRadiusBody;
            if (local.X >= min.X - r && local.X <= max.X + r
                && local.Y >= min.Y - r && local.Y <= max.Y + r
                && local.Z >= min.Z - r && local.Z <= max.Z + r)
                return true;
        }
        return false;
    }

    internal static void OnVehicleDisposed(Vehicle vehicle)
    {
        PartTree? tree = vehicle.Parts;
        PartTree[] awake = Awake;
        if (tree != null && Array.IndexOf(awake, tree) >= 0)
            Volatile.Write(ref Awake, Array.FindAll(awake, t => !ReferenceEquals(t, tree)));
        if (Array.Exists(_liveSnapshot, h => ReferenceEquals(h.Vehicle, vehicle)))
            _liveSnapshot = Array.FindAll(_liveSnapshot, h => !ReferenceEquals(h.Vehicle, vehicle));
        TowerSeat.OnVehicleDisposed(vehicle);
    }

    /// <summary>A save load or a system swap: the towers of the old world are gone, and the first tick of the new one takes no step.</summary>
    internal static void ResetWorldState()
    {
        Volatile.Write(ref Awake, []);
        _awakeNext.Clear();
        _live.Clear();
        _liveSnapshot = [];
        _lastSim = double.NaN;
        HeldByWarp = false;
        TowerSeat.Reset();
    }

    private static bool SameTrees(PartTree[] current, List<PartTree> next)
    {
        if (current.Length != next.Count)
            return false;
        for (int i = 0; i < current.Length; i++)
            if (!ReferenceEquals(current[i], next[i]))
                return false;
        return true;
    }

    private static bool SameHandles(TowerHandle[] current, List<TowerHandle> next)
    {
        if (current.Length != next.Count)
            return false;
        for (int i = 0; i < current.Length; i++)
            if (!ReferenceEquals(current[i].Vehicle, next[i].Vehicle) || !ReferenceEquals(current[i].Part, next[i].Part))
                return false;
        return true;
    }

    /// <summary>Whether any loaded craft holds a declared tower part. For the HOOKS OFF line while the feature is off.</summary>
    internal static bool AnyDeclaredTowerLoaded()
    {
        foreach (Astronomical body in LoadedVehicles.All)
        {
            if (body is Vehicle vehicle && !vehicle.IsDisposed && TowerRegistry.HoldsTower(vehicle.Parts))
                return true;
        }
        return false;
    }
}
