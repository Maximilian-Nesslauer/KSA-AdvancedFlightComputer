using System.Reflection;
using System.Runtime.CompilerServices;
using AdvancedFlightComputer.Features.LandingSites;
using Brutal.Logging;
using HarmonyLib;
using KSA;

namespace AdvancedFlightComputer.Core;

/// <summary>
/// LAUNCH CLAMPS: parts that hold a craft on the pad and stay behind at lift-off, as KSP's are (a launch mount, and the tower standing on it), declared by the
/// mods that add them in <see cref="FileName"/>. KSA has no clamp, so a mount is an ordinary part with a decoupler, and a craft built on it has the mount as its
/// ROOT. Everything that asks which side of a decoupler leaves then takes the mount's side as the craft: KSA's stage simulation drops the whole rocket at the
/// release (no stages after it, the mount's thousands of tonnes in every burn before it), AFC's control guard holds the release row because the control
/// would leave, and at the release the rocket becomes the new craft while the ascent stays on the mount (user's report, 2026-12-12: "rockets launching from
/// the tower ... the clearance on the decoupler and the way the solver calculates stages").
///
/// So a clamp is never a stage:
/// - THE ROCKET IS THE ROOT. A craft whose root is a clamp is rerooted onto the rocket's own control part (<see cref="TickVehicle"/>), as the editor's Reroot does
///   (PartTree.Reroot only relinks the tree; poses are in the craft's frame and do not move). The rocket is then the craft at every split, the release included.
/// - NO MASS IN ANY STAGE. The stage simulation drops the clamps before the first sequence (<see cref="SnapshotPatch"/>), and the ascent plans on the mass
///   without them (<see cref="FlyingMass"/>).
/// - RELEASED ON THRUST. A clamp's decoupler, staged by AutoStage or by hand, holds until the engines carry the rocket's weight (<see cref="DecouplePatch"/>,
///   <see cref="LaunchClampRules.ReleaseReady"/>): released before, it would drop the rocket onto the mount with the contacts along the release axis ignored.
/// </summary>
internal static class LaunchClamps
{
    public const string FileName = LaunchClampRules.FileName;

    private static volatile HashSet<string> _templates = new(StringComparer.Ordinal);

    internal static bool Any => _templates.Count > 0;

    internal static int Count => _templates.Count;

    internal static void Load() => LoadFrom(LandingSiteRegistry.EnabledModFolders());

    internal static void LoadFrom(IEnumerable<(string ModId, string Folder)> folders)
    {
        var found = new HashSet<string>(StringComparer.Ordinal);
        var notes = new List<string>();
        int files = 0;
        foreach ((string modId, string folder) in folders)
        {
            string path = Path.Combine(folder, FileName);
            if (!File.Exists(path))
                continue;
            files++;
            try
            {
                LaunchClampRules.Parse(File.ReadAllLines(path), $"{modId}/{FileName}", found, notes);
            }
            catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
            {
                notes.Add($"{modId}/{FileName} could not be read: {ex.Message}");
            }
        }
        foreach (string note in notes)
            DefaultCategory.Log.Warning("[AFC] Launch clamps: " + note);
        if (files > 0)
            DefaultCategory.Log.Info($"[AFC] Launch clamps: {found.Count} clamp part(s) read from {files} mod file(s).");
        _templates = found;
    }

    /// <summary>Whether <paramref name="part"/>'s full part is a declared clamp.</summary>
    internal static bool IsClamp(Part? part)
    {
        Part? full = part?.FullPart;
        return full?.Template != null && _templates.Contains(full.Template.Id);
    }

    /// <summary>Whether the tree holds a clamp.</summary>
    internal static bool HoldsClamp(PartTree? tree)
    {
        if (tree == null || !Any)
            return false;
        foreach (Part part in tree.Parts)
            if (IsClamp(part))
                return true;
        return false;
    }

    /// <summary>A decoupler that joins a clamp to the rocket: on the mount, or on the rocket's skirt facing the mount.</summary>
    internal static bool IsClampDecoupler(Decoupler? decoupler)
    {
        if (decoupler == null || !Any)
            return false;
        Part? near = decoupler.Parent?.FullPart;
        Part? far = decoupler.Connector?.Connection?.OtherPart(near);
        return near != null && far != null && IsClamp(near) != IsClamp(far);
    }

    /// <summary>The clamps' own mass, kg: their inert mass (they hold no propellant the rocket can use).</summary>
    internal static double ClampMassKg(Vehicle vehicle)
    {
        if (vehicle?.Parts == null || !Any)
            return 0.0;
        double mass = 0.0;
        foreach (Part part in vehicle.Parts.Parts)
            if (IsClamp(part))
                mass += part.ComputeSubtreeInertMass();
        return mass;
    }

    /// <summary>The craft's mass without its clamps, kg: what the rocket lifts. The craft's whole mass when it holds none.</summary>
    internal static double FlyingMass(Vehicle vehicle)
    {
        double total = vehicle.TotalMass;
        double clamps = ClampMassKg(vehicle);
        return clamps > 0.0 && clamps < total ? total - clamps : total;
    }

    // ------------------------------------------------------------------ the rocket as the root

    /// <summary>
    /// The part a clamped craft is rerooted onto: the one it is flown from (Vehicle.ControlPart) when that is on the rocket, else the rocket's control part
    /// furthest from the clamps along the tree, which on a stack is the top one, as a stack built on its own is rooted (a nose or a capsule). Null for none.
    /// </summary>
    internal static Part? RocketRoot(Vehicle vehicle)
    {
        Part? flownFrom = vehicle.ControlPart?.FullPart;
        if (flownFrom != null && !IsClamp(flownFrom) && ReferenceEquals(flownFrom.Tree, vehicle.Parts))
            return flownFrom;
        Part? best = null;
        int bestDepth = -1;
        var stack = new Stack<(Part Part, int Depth)>();
        stack.Push((vehicle.Parts.Root, 0));
        while (stack.Count > 0)
        {
            (Part part, int depth) = stack.Pop();
            if (!IsClamp(part) && depth > bestDepth && part.SubtreeModules.Get<KSA.Control>().Length > 0)
            {
                best = part;
                bestDepth = depth;
            }
            foreach (Part child in part.TreeChildren)
                stack.Push((child, depth + 1));
        }
        return best;
    }

    /// <summary>
    /// Main thread, after the solvers applied and before the input drain (SharedVehicleHooks.TickVehicles): reroots a craft whose root is a clamp onto its
    /// rocket (<see cref="RocketRoot"/>). A craft of clamps alone (the pad on its own) is left as it is.
    /// </summary>
    internal static void TickVehicle(Vehicle vehicle)
    {
        if (!Any || vehicle?.Parts?.Root is not { } root || !IsClamp(root))
            return;
        if (RocketRoot(vehicle) is not { } rocket)
            return;
        try
        {
            if (!vehicle.Parts.Reroot(rocket))
                return;
            vehicle.Parts.SequenceList.ResetCaches();
            Features.Guidance.GuidanceWindow.InvalidateStageModelFor(vehicle);
            DefaultCategory.Log.Info($"[AFC] Launch clamps: '{vehicle.Id}' was rooted on the clamp '{root.DisplayName}'; rerooted onto '{rocket.DisplayName}', so the clamps leave at lift-off and the rocket stays the craft.");
        }
        catch (Exception ex)
        {
            LogHelper.WarnOnce("clamp-reroot:" + ex.GetType().Name, $"[AFC] Launch clamps: could not reroot '{vehicle.Id}' onto its rocket: {ex.Message}");
        }
    }

    // ------------------------------------------------------------------ the release

    private sealed class Hold
    {
        public readonly List<Decoupler> Decouplers = new();
        public double ThrustAt = double.NaN, Thrust;
        public double LastLogAt = double.NegativeInfinity;
    }

    private static readonly ConditionalWeakTable<Vehicle, Hold> _holds = new();

    /// <summary>The rocket's weight on the pad, N: its mass without the clamps at the body's surface gravity where it stands.</summary>
    internal static double RocketWeightN(Vehicle vehicle)
    {
        if (vehicle.Orbit?.Parent is not IParentBody parent)
            return double.NaN;
        double r = vehicle.Orbit.StateVectors.PositionCci.Length();
        return r > 0.0 ? FlyingMass(vehicle) * parent.Mu / (r * r) : double.NaN;
    }

    /// <summary>
    /// Main thread, every frame (SharedVehicleHooks.TickVehicles): lets each held clamp go once the engines carry the rocket, by staging its decoupler again
    /// (Decoupler.SetIsActive queues the decouple for this frame's input drain, where <see cref="DecouplePatch"/> now passes it).
    /// </summary>
    internal static void TickRelease(Vehicle vehicle, double now)
    {
        if (!_holds.TryGetValue(vehicle, out Hold? hold) && !TryArmForAutoStage(vehicle, out hold))
            return;
        hold.Decouplers.RemoveAll(d => d.Connector?.Connection == null || !ReferenceEquals(d.Parent?.FullPart?.Tree, vehicle.Parts));
        if (hold.Decouplers.Count == 0)
        {
            _holds.Remove(vehicle);
            return;
        }
        double thrust = Features.Guidance.KsaEnginePerf.LiveEngineThrust(vehicle);
        double weight = RocketWeightN(vehicle);
        // The earlier sample the settling is judged against: between SettleS and twice that old, taken again when the thrust falls.
        if (double.IsNaN(hold.ThrustAt) || thrust < hold.Thrust || now - hold.ThrustAt > 2.0 * LaunchClampRules.SettleS)
        {
            hold.Thrust = thrust;
            hold.ThrustAt = now;
        }
        if (!LaunchClampRules.ReleaseReady(thrust, weight, hold.Thrust, now - hold.ThrustAt))
        {
            if (now - hold.LastLogAt >= 5.0)
            {
                hold.LastLogAt = now;
                DefaultCategory.Log.Info(FormattableString.Invariant(
                    $"[AFC] Launch clamps: '{vehicle.Id}' held: thrust {thrust / 1000.0:F0} kN of the rocket's weight {weight / 1000.0:F0} kN."));
            }
            return;
        }
        DefaultCategory.Log.Info(FormattableString.Invariant(
            $"[AFC] Launch clamps: '{vehicle.Id}' released at thrust {thrust / 1000.0:F0} kN, {thrust / weight:F2} x the rocket's weight ({hold.Decouplers.Count} clamp decoupler(s))."));
        AfcAlerts.Info("Launch clamps released", Brutal.Numerics.Color.Yellow, 3.0, vehicle);
        Decoupler[] go = hold.Decouplers.ToArray();
        _holds.Remove(vehicle);
        foreach (Decoupler decoupler in go)
        {
            _ready.Add(decoupler);
            decoupler.SetIsActive(vehicle, true);
        }
    }

    /// <summary>
    /// Under AutoStage, lit engines arm the clamps whatever row their decoupler is in: a release staged after the ignition row would otherwise never fire,
    /// since AutoStage stages again only when the thrust stops. Without AutoStage (a static fire, say) the clamps go only when their row is staged.
    /// </summary>
    private static bool TryArmForAutoStage(Vehicle vehicle, out Hold? hold)
    {
        hold = null;
        if (!Features.AutoStage.StagingDetector.IsArmed(vehicle) || !HoldsClamp(vehicle.Parts)
            || !(Features.Guidance.KsaEnginePerf.LiveEngineThrust(vehicle) > 0.0))
            return false;
        var decouplers = new List<Decoupler>();
        foreach (Decoupler decoupler in vehicle.Parts.Modules.Get<Decoupler>())
            if (decoupler.IsEnabled && decoupler.Connector?.Connection != null && IsClampDecoupler(decoupler))
                decouplers.Add(decoupler);
        if (decouplers.Count == 0)
            return false;
        hold = _holds.GetOrCreateValue(vehicle);
        hold.Decouplers.AddRange(decouplers);
        DefaultCategory.Log.Info($"[AFC] Launch clamps: '{vehicle.Id}' engines lit under AutoStage: {decouplers.Count} clamp decoupler(s) armed, released once the engines carry the rocket.");
        return true;
    }

    // Released clamps the next input drain lets through.
    private static readonly HashSet<Decoupler> _ready = new(ReferenceEqualityComparer.Instance);

    /// <summary>
    /// A prefix on Decoupler.Decouple(Vehicle), in the input drain: a clamp's decoupler staged before the engines carry the rocket is held (no split) and released
    /// later by <see cref="TickRelease"/>. Every other decouple goes through untouched.
    /// </summary>
    [HarmonyPatch]
    internal static class DecouplePatch
    {
        private static MethodBase? TargetMethod() => AccessTools.Method(typeof(Decoupler), nameof(Decoupler.Decouple), [typeof(Vehicle)]);

        private static bool Prefix(Decoupler __instance, Vehicle oldVehicle, ref Vehicle? __result)
        {
            try
            {
                if (!Any || !IsClampDecoupler(__instance))
                    return true;
                if (_ready.Remove(__instance))
                    return true;
                Vehicle vehicle = __instance.Parent.FullPart.Tree.OwningVehicle ?? oldVehicle;
                if (vehicle == null)
                    return true;
                Hold hold = _holds.GetOrCreateValue(vehicle);
                if (!hold.Decouplers.Contains(__instance))
                    hold.Decouplers.Add(__instance);
                DefaultCategory.Log.Info($"[AFC] Launch clamps: '{vehicle.Id}' clamp decoupler on '{__instance.Parent.FullPart.DisplayName}' staged; held until the engines carry the rocket.");
                __result = null;
                return false;
            }
            catch (Exception ex)
            {
                LogHelper.WarnOnce("clamp-decouple:" + ex.GetType().Name, $"[AFC] Launch clamps: the release check failed, the clamp goes now: {ex.Message}");
                return true;
            }
        }
    }

    /// <summary>
    /// A postfix on SequencePerformanceList.SnapshotJettisonSequences, the stage simulation's list of which parts leave at which sequence: a craft's clamps
    /// leave before the first (index 0), so no stage carries them. Only a craft that holds a clamp, and is rooted on its rocket (TickVehicle), is touched.
    /// </summary>
    [HarmonyPatch]
    internal static class SnapshotPatch
    {
        private static readonly AccessTools.FieldRef<SequencePerformanceList, PartTree>? Tree =
            AccessTools.DeclaredField(typeof(SequencePerformanceList), "_partTree") != null ? AccessTools.FieldRefAccess<SequencePerformanceList, PartTree>("_partTree") : null;

        private static readonly AccessTools.FieldRef<SequencePerformanceList, Dictionary<uint, int>>? Jettison =
            AccessTools.DeclaredField(typeof(SequencePerformanceList), "_jettisonSequenceIdx") != null
                ? AccessTools.FieldRefAccess<SequencePerformanceList, Dictionary<uint, int>>("_jettisonSequenceIdx") : null;

        private static MethodBase? TargetMethod() => AccessTools.DeclaredMethod(typeof(SequencePerformanceList), "SnapshotJettisonSequences", [typeof(int)]);

        private static bool Prepare() => Tree != null && Jettison != null && TargetMethod() != null;

        private static void Postfix(SequencePerformanceList __instance)
        {
            try
            {
                if (!Any)
                    return;
                PartTree tree = Tree!(__instance);
                if (tree?.Root == null || IsClamp(tree.Root))
                    return;
                Dictionary<uint, int> jettison = Jettison!(__instance);
                foreach (Part part in tree.Parts)
                    if (IsClamp(part))
                        jettison[part.InstanceId] = 0;
            }
            catch (Exception ex)
            {
                LogHelper.WarnOnce("clamp-snapshot:" + ex.GetType().Name, $"[AFC] Launch clamps: the stage model keeps the clamps' mass: {ex.Message}");
            }
        }
    }

    internal static void ApplyPatches(Harmony harmony)
    {
        harmony.CreateClassProcessor(typeof(DecouplePatch)).Patch();
        if (AccessTools.DeclaredMethod(typeof(SequencePerformanceList), "SnapshotJettisonSequences", [typeof(int)]) != null)
            harmony.CreateClassProcessor(typeof(SnapshotPatch)).Patch();
        else
            DefaultCategory.Log.Warning("[AFC] Launch clamps: the stage simulation's jettison list is not where it was; the stage model counts the clamps' mass until lift-off.");
    }
}
