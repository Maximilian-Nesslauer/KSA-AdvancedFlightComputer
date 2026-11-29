using System.Runtime.CompilerServices;
using AdvancedFlightComputer.Core;
using Brutal.Logging;
using KSA;

namespace AdvancedFlightComputer.Features.LaunchTower;

/// <summary>Who set a tower's commands last. A manual move or a preset takes the tower back from a tracker, as the stock pilot does when overriding.</summary>
internal enum TowerOwner
{
    Manual,
    Preset,
    Tracker,
}

/// <summary>
/// The runtime state of one tower part: the subparts its actuators move, their pivots, the motion and the pose last
/// applied. It is keyed on the full <see cref="Part"/> object, so a rename, a split or a docking merge needs nothing,
/// because those move the same Part objects into a new tree. It binds on first use and never again: a part that does
/// not bind stays refused for the life of the part, with one log line. Main thread only.
/// </summary>
internal sealed class TowerState
{
    private static readonly ConditionalWeakTable<Part, TowerState> States = new();

    public readonly TowerSpec Spec;
    public readonly Part Part;

    /// <summary>The subpart each actuator moves, by actuator index. Empty when the part did not bind.</summary>
    public readonly Part[] Subparts;

    /// <summary>The pivot of each actuator, in the part's assembly frame.</summary>
    public readonly TowerVec3[] Pivots;

    public readonly TowerMotion Motion;

    /// <summary>The values the subparts are posed at now.</summary>
    public readonly double[] Applied;

    /// <summary>Why the part did not bind, or empty when it did.</summary>
    public readonly string Refused;

    public bool Bound => Refused.Length == 0;

    /// <summary>A pose is owed whatever the quanta say: after a restore or a bind.</summary>
    public bool PoseDirty;

    /// <summary>Sim time of the last step that moved an actuator.</summary>
    public double LastMoveSim = double.NegativeInfinity;

    /// <summary>Held by time warp in the last tick.</summary>
    public bool Held;

    /// <summary>Another loaded craft was near the tower in the last tick, so the contact rates applied.</summary>
    public bool NearContact;

    public TowerOwner Owner = TowerOwner.Manual;

    /// <summary>The token of the tracker that claimed the tower, while <see cref="Owner"/> is <see cref="TowerOwner.Tracker"/>.</summary>
    public object? OwnerToken;

    public int PoseCount;

    private TowerState(TowerSpec spec, Part part, Part[] subparts, TowerVec3[] pivots, string refused)
    {
        Spec = spec;
        Part = part;
        Subparts = subparts;
        Pivots = pivots;
        Refused = refused;
        Motion = new TowerMotion(spec.Actuators.Length);
        Applied = new double[spec.Actuators.Length];
    }

    /// <summary>Whether any actuator is moving or has a command it has not reached.</summary>
    public bool Busy
    {
        get
        {
            if (Motion.Moving)
                return true;
            for (int i = 0; i < Motion.Count; i++)
                if (Motion.Command[i] != Motion.Current[i])
                    return true;
            return false;
        }
    }

    /// <summary>The state of a declared tower part, bound on the first call.</summary>
    internal static TowerState For(Part part, TowerSpec spec)
    {
        if (States.TryGetValue(part, out TowerState? state) && ReferenceEquals(state.Spec, spec))
            return state;
        state = Bind(part, spec);
        States.AddOrUpdate(part, state);
        return state;
    }

    /// <summary>The state of a part that was already bound, or null.</summary>
    internal static TowerState? Existing(Part part) => States.TryGetValue(part, out TowerState? state) ? state : null;

    // Every actuator needs exactly one direct subpart with its template id. A part with a KeyframeAnimationModule is refused: stock ApplyAnimationTransforms puts every subpart outside its clip back to its rest pose whenever it applies, which would undo the poses.
    private static TowerState Bind(Part part, TowerSpec spec)
    {
        string where = $"tower part '{spec.PartId}' ({spec.Source})";
        if (part.SubtreeModules.Get<KeyframeAnimationModule>().Length > 0)
            return Refuse(part, spec, where, "it carries a part animation, which would undo the poses");

        ReadOnlySpan<Part> subParts = part.SubParts;
        var bound = new Part[spec.Actuators.Length];
        for (int i = 0; i < spec.Actuators.Length; i++)
        {
            ActuatorSpec actuator = spec.Actuators[i];
            Part? found = null;
            int count = 0;
            for (int k = 0; k < subParts.Length; k++)
            {
                if (!string.Equals(subParts[k].Template.Id, actuator.SubpartId, StringComparison.Ordinal))
                    continue;
                found ??= subParts[k];
                count++;
            }
            if (count != 1 || found == null)
                return Refuse(part, spec, where, count == 0
                    ? $"it has no subpart '{actuator.SubpartId}' for actuator {actuator.Name}"
                    : $"it has {count} subparts '{actuator.SubpartId}' for actuator {actuator.Name}, and one is needed");
            if (!ReferenceEquals(found.PartParent, part))
                return Refuse(part, spec, where, $"subpart '{actuator.SubpartId}' of actuator {actuator.Name} is not a direct subpart of the tower");
            bound[i] = found;
        }

        TowerVec3[] pivots = TowerKinematics.Pivots(spec.Actuators, i => ToTower(bound[i].PositionParentAsmbSafe));
        for (int i = 0; i < spec.Actuators.Length; i++)
        {
            ActuatorSpec actuator = spec.Actuators[i];
            // The exporter puts each moving object's origin on its pivot, so a declared pivot away from the rest position is most likely an axis or frame mistake.
            if (actuator.Kind == ActuatorKind.Hinge && actuator.Pivot is TowerVec3 declared
                && (declared - ToTower(bound[i].PositionParentAsmbSafe)).Length() > 0.01)
                LogHelper.WarnOnce($"launch-tower-pivot:{spec.PartId}:{actuator.Name}",
                    $"[AFC] Launch towers: actuator {actuator.Name} of {where} declares its pivot {(declared - ToTower(bound[i].PositionParentAsmbSafe)).Length():0.###} m from its subpart's rest position. The declared pivot is used.");
        }
        return new TowerState(spec, part, bound, pivots, "") { PoseDirty = false };
    }

    private static TowerState Refuse(Part part, TowerSpec spec, string where, string why)
    {
        LogHelper.WarnOnce($"launch-tower-bind:{spec.PartId}:{why}", $"[AFC] Launch towers: {where} is left as loaded, because {why}.");
        return new TowerState(spec, part, [], [], why);
    }

    internal static TowerVec3 ToTower(Brutal.Numerics.double3 v) => new(v.X, v.Y, v.Z);

    internal static Brutal.Numerics.double3 ToGame(TowerVec3 v) => new(v.X, v.Y, v.Z);

    /// <summary>Logs one line with what a restore changed from the saved values.</summary>
    internal void NoteRestored(string vehicleId, bool changed)
    {
        if (changed)
            DefaultCategory.Log.Info($"[AFC] Launch towers: the saved pose of tower '{Spec.Name}' on '{vehicleId}' was brought inside its ranges and interlocks.");
    }
}
