using Brutal.Logging;
using KSA;

namespace AdvancedFlightComputer.Features.LaunchTower;

/// <summary>
/// The launch towers of every enabled mod, read once at load from the <see cref="TowerDeclarationFile.FileName"/> in
/// the mod's folder, as <c>LandingSiteRegistry</c> reads landing sites. AFC and a mod with towers do not reference each
/// other: without such a file there are no towers, and the feature patches nothing.
/// </summary>
internal static class TowerRegistry
{
    private static readonly object _gate = new();
    private static TowerSpec[] _all = [];
    private static Dictionary<string, TowerSpec> _byPart = new(StringComparer.Ordinal);

    internal static bool Any => _all.Length > 0;

    internal static IReadOnlyList<TowerSpec> All => _all;

    /// <summary>The tower declared for this full part template id, or null.</summary>
    internal static TowerSpec? TowerOf(string fullPartTemplateId)
    {
        Dictionary<string, TowerSpec> byPart = Volatile.Read(ref _byPart);
        return byPart.Count > 0 && byPart.TryGetValue(fullPartTemplateId, out TowerSpec? spec) ? spec : null;
    }

    /// <summary>
    /// Reads the declarations of the enabled mods that the game loaded. StarMap raises the all-mods-loaded hook after ModLibrary.LoadAll, so ModLibrary.Find gives each mod with the folder that Mod.MakeUsing read it from. Manifest order decides which mod keeps a part that two declare.
    /// </summary>
    internal static void Load()
    {
        var folders = new List<(string ModId, string Folder)>();
        ModManifest? manifest = ModLibrary.Manifest;
        if (manifest != null)
        {
            foreach (ModEntry entry in manifest.Mods)
            {
                if (entry.Enabled && !string.IsNullOrEmpty(entry.Id) && ModLibrary.Find(entry.Id) is { DirectoryPath.Length: > 0 } mod)
                    folders.Add((entry.Id, mod.DirectoryPath));
            }
        }
        LoadFrom(folders);
    }

    /// <summary>Replaces the towers with those declared in these folders, and logs one line per note. The parse itself is <see cref="TowerDeclarationFile.ReadFolders"/>, which the offline checks call directly.</summary>
    internal static void LoadFrom(IEnumerable<(string ModId, string Folder)> folders)
    {
        var notes = new List<string>();
        List<TowerSpec> towers = TowerDeclarationFile.ReadFolders(folders, notes, out int files);
        foreach (string note in notes)
            DefaultCategory.Log.Warning("[AFC] Launch towers: " + note);
        if (files > 0)
        {
            int actuators = towers.Sum(t => t.Actuators.Length);
            DefaultCategory.Log.Info($"[AFC] Launch towers: {towers.Count} tower(s) with {actuators} actuator(s) read from {files} mod file(s).");
        }
        Set(towers);
    }

    internal static void Reset() => Set([]);

    private static void Set(IReadOnlyList<TowerSpec> towers)
    {
        lock (_gate)
        {
            var byPart = new Dictionary<string, TowerSpec>(StringComparer.Ordinal);
            foreach (TowerSpec tower in towers)
                byPart.TryAdd(tower.PartId, tower);
            _all = byPart.Values.ToArray();
            Volatile.Write(ref _byPart, byPart);
        }
    }

    /// <summary>Whether <paramref name="tree"/> holds a declared tower part. Full parts only: tree.Parts holds subparts too, which AeroMeshSource.Gather skips the same way.</summary>
    internal static bool HoldsTower(PartTree? tree)
    {
        if (tree == null || _all.Length == 0)
            return false;
        foreach (Part part in tree.Parts)
            if (!part.IsSubPart && TowerOf(part.Template.Id) != null)
                return true;
        return false;
    }

    /// <summary>Whether every full part of <paramref name="tree"/> is a declared tower part, and there is at least one.</summary>
    internal static bool OnlyTowers(PartTree? tree)
    {
        if (tree == null || _all.Length == 0)
            return false;
        bool any = false;
        foreach (Part part in tree.Parts)
        {
            if (part.IsSubPart)
                continue;
            if (TowerOf(part.Template.Id) == null)
                return false;
            any = true;
        }
        return any;
    }
}
