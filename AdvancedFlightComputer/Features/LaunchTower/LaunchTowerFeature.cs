using AdvancedFlightComputer.Core;
using Brutal.Logging;
using HarmonyLib;

namespace AdvancedFlightComputer.Features.LaunchTower;

/// <summary>
/// The launch tower feature's two patch blocks and their lifecycle. Mod.cs applies them only when an enabled mod
/// declares a tower (<see cref="TowerRegistry.Any"/>), so without a declaration nothing is patched. The main block
/// is the wake postfix and the save sidecar; with it, <see cref="SharedVehicleHooks.LaunchTowerEnabled"/> lets the
/// shared tick move the towers. The aero block is its own owner, so a rename on the aero side costs only the cheap
/// tower mesh.
/// </summary>
internal static class LaunchTowerFeature
{
    /// <summary>Whether the tower craft gets its one-collider aero source.</summary>
    internal static bool AeroApplied { get; private set; }

    private static bool _subscribed;
    private static bool _hooksOffSaid;
    private static int _hooksOffFrames;

    internal static void ApplyPatches(Harmony harmony)
    {
        TowerPatches.ApplyWake(harmony);
        if (!_subscribed)
        {
            SaveLoadObserver.SaveLoaded += TowerSaveFile.OnSaveLoaded;
            SaveLoadObserver.SaveWritten += TowerSaveFile.OnSaveWritten;
            _subscribed = true;
        }
    }

    internal static void ApplyAeroPatches(Harmony harmony)
    {
        TowerPatches.ApplyAero(harmony);
        AeroApplied = true;
    }

    /// <summary>A failed block, or the unload: the tick stops, the save events are dropped and the world state is cleared.</summary>
    internal static void Disable()
    {
        SharedVehicleHooks.LaunchTowerEnabled = false;
        AeroApplied = false;
        if (_subscribed)
        {
            SaveLoadObserver.SaveLoaded -= TowerSaveFile.OnSaveLoaded;
            SaveLoadObserver.SaveWritten -= TowerSaveFile.OnSaveWritten;
            _subscribed = false;
        }
        TowerActuators.ResetWorldState();
    }

    /// <summary>The unload: also forgets the once-only lines and the patch counters.</summary>
    internal static void Reset()
    {
        Disable();
        TowerPatches.Reset();
        _hooksOffSaid = false;
        _hooksOffFrames = 0;
    }

    /// <summary>
    /// While the feature is off but a tower is declared: once a declared tower part is loaded, one log line says that
    /// its poses are not restored, so a tower standing in its rest pose has a reason in the log. A look every 300
    /// frames until it has spoken.
    /// </summary>
    internal static void WatchHooksOff()
    {
        if (_hooksOffSaid || ++_hooksOffFrames < 300)
            return;
        _hooksOffFrames = 0;
        if (!TowerActuators.AnyDeclaredTowerLoaded())
            return;
        _hooksOffSaid = true;
        DefaultCategory.Log.Warning("[AFC] TOWER HOOKS OFF: POSES NOT RESTORED. A declared launch tower is loaded, but the launch tower patches did not load, so its arms stand in their rest pose and the TOWER page cannot move them.");
    }
}
