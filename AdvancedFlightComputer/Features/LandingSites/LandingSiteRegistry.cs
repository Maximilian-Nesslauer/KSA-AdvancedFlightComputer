using Brutal.Logging;
using KSA;

namespace AdvancedFlightComputer.Features.LandingSites;

/// <summary>
/// The named landing sites of every enabled mod, read once at load from the <see cref="LandingSiteFile.FileName"/> in
/// the mod's folder. AFC and a mod that adds landing sites do not reference each other: without such a file the list
/// is empty and nothing changes. A site that names a system or a body that is not loaded is left out when the first
/// list is asked for in that system, with one log line.
/// </summary>
internal static class LandingSiteRegistry
{
    private static readonly object _gate = new();
    private static LandingSite[] _all = [];
    // The sites of the mods' files and the player's own (CustomTargetFile). _all is the two together.
    private static LandingSite[] _mods = [];
    private static List<LandingSite> _custom = new();
    private static object? _resolvedFor;
    private static Dictionary<string, LandingSite[]> _byBody = new(StringComparer.Ordinal);
    private static readonly HashSet<string> _logged = new(StringComparer.Ordinal);
    private static readonly Dictionary<string, LandingSite[]> NoSites = new(StringComparer.Ordinal);

    internal static IReadOnlyList<LandingSite> All => _all;

    /// <summary>
    /// Reads the site files of the enabled mods that the game loaded. StarMap raises the all-mods-loaded hook after ModLibrary.LoadAll, so ModLibrary.Find gives each mod with the folder that Mod.MakeUsing read it from, and a mod whose mod.toml the game refused has no sites either.
    /// </summary>
    internal static void Load()
    {
        LoadFrom(EnabledModFolders());
        LoadCustom();
    }

    /// <summary>The id and folder of every enabled mod the game loaded.</summary>
    internal static List<(string ModId, string Folder)> EnabledModFolders()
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
        return folders;
    }

    /// <summary>Replaces the sites with those in the site files of these folders. A file that cannot be read costs its own sites, not the load.</summary>
    internal static void LoadFrom(IEnumerable<(string ModId, string Folder)> folders)
    {
        var sites = new List<LandingSite>();
        var notes = new List<string>();
        int files = 0;
        foreach ((string modId, string folder) in folders)
        {
            string path = Path.Combine(folder, LandingSiteFile.FileName);
            if (!File.Exists(path))
                continue;
            files++;
            try
            {
                LandingSiteFile.Parse(File.ReadAllLines(path), $"{modId}/{LandingSiteFile.FileName}", sites, notes);
            }
            catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
            {
                notes.Add($"{modId}/{LandingSiteFile.FileName} could not be read: {ex.Message}");
            }
        }
        foreach (string note in notes)
            DefaultCategory.Log.Warning("[AFC] Landing sites: " + note);
        if (files > 0)
            DefaultCategory.Log.Info($"[AFC] Landing sites: {sites.Count} read from {files} mod file(s).");
        lock (_gate)
        {
            _mods = sites.ToArray();
            Join();
        }
    }

    internal static void Reset()
    {
        lock (_gate)
        {
            _mods = [];
            _custom = new List<LandingSite>();
            Join();
        }
    }

    // Under _gate. A custom target with the id of a mod's site is left out, as a repeated id is within one file.
    private static void Join()
    {
        var ids = new HashSet<string>(_mods.Select(s => s.Id), StringComparer.Ordinal);
        _all = _mods.Concat(_custom.Where(s => !ids.Contains(s.Id))).ToArray();
        Forget();
    }

    #region Custom targets

    internal static string CustomPath => Path.Combine(Constants.DocumentsFolderPath, "mods", "AdvancedFlightComputer", CustomTargetFile.FileName);

    /// <summary>The player's own targets, in the order they were added.</summary>
    internal static IReadOnlyList<LandingSite> Custom
    {
        get
        {
            lock (_gate)
                return _custom.ToArray();
        }
    }

    /// <summary>Whether <paramref name="site"/> is one of the player's own targets rather than a mod's.</summary>
    internal static bool IsCustom(LandingSite site) => site.Id.StartsWith(CustomTargetFile.IdPrefix, StringComparison.Ordinal) && site.Group == CustomTargetFile.Group;

    internal static void LoadCustom() => LoadCustomFrom(CustomPath);

    /// <summary>Reads the custom targets file. A missing file means no custom targets. A file that cannot be read leaves none and logs why.</summary>
    internal static void LoadCustomFrom(string path)
    {
        var notes = new List<string>();
        var sites = new List<LandingSite>();
        try
        {
            if (File.Exists(path))
                sites = CustomTargetFile.Read(File.ReadAllLines(path), CustomTargetFile.FileName, notes);
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            notes.Add($"{path} could not be read: {ex.Message}");
        }
        foreach (string note in notes)
            DefaultCategory.Log.Warning("[AFC] Custom targets: " + note);
        if (sites.Count > 0)
            DefaultCategory.Log.Info($"[AFC] Custom targets: {sites.Count} read.");
        lock (_gate)
        {
            _custom = sites;
            Join();
        }
    }

    /// <summary>Adds a custom target and writes the file. Returns empty, or why the file could not be written; the target is kept for this session either way.</summary>
    internal static string AddCustom(LandingSite site)
    {
        lock (_gate)
        {
            _custom.Add(site);
            Join();
        }
        return SaveCustom();
    }

    /// <summary>Removes the custom target <paramref name="id"/> and writes the file.</summary>
    internal static string RemoveCustom(string id)
    {
        lock (_gate)
        {
            if (_custom.RemoveAll(s => s.Id == id) == 0)
                return "";
            Join();
        }
        return SaveCustom();
    }

    internal static string SaveCustom() => SaveCustomTo(CustomPath);

    /// <summary>Writes the custom targets to <paramref name="path"/> through a temporary file, so a failed write leaves the old file whole.</summary>
    internal static string SaveCustomTo(string path)
    {
        LandingSite[] sites;
        lock (_gate)
            sites = _custom.ToArray();
        string temp = path + "." + Guid.NewGuid().ToString("N") + ".tmp";
        try
        {
            Directory.CreateDirectory(Path.GetDirectoryName(path)!);
            File.WriteAllLines(temp, CustomTargetFile.Write(sites));
            File.Move(temp, path, overwrite: true);
            return "";
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            DefaultCategory.Log.Warning($"[AFC] Custom targets: could not write {path}: {ex.Message}");
            return "COULD NOT SAVE: " + ex.Message;
        }
        finally
        {
            try
            {
                if (File.Exists(temp))
                    File.Delete(temp);
            }
            catch (IOException)
            {
            }
        }
    }

    #endregion

    private static void Forget()
    {
        _resolvedFor = null;
        _byBody = new Dictionary<string, LandingSite[]>(StringComparer.Ordinal);
        _logged.Clear();
    }

    /// <summary>The sites on <paramref name="parent"/> in the loaded system. The draw code asks every frame, so the answer is an array made once per system.</summary>
    internal static IReadOnlyList<LandingSite> On(IParentBody? parent)
    {
        if (parent == null || _all.Length == 0)
            return [];
        return Resolved(Universe.CurrentSystem).TryGetValue(parent.Id, out LandingSite[]? sites) ? sites : [];
    }

    // The sites whose system and body are loaded, by the id of the body, worked out once per system. The game looks a body up without regard to letter case (CelestialSystem.Get goes through KeyHash.Make), so a kept site takes the id of the body it found and the lists match it exactly.
    private static Dictionary<string, LandingSite[]> Resolved(CelestialSystem? system)
    {
        if (system == null)
            return NoSites;
        lock (_gate)
        {
            if (ReferenceEquals(_resolvedFor, system))
                return _byBody;
            var kept = new Dictionary<string, List<LandingSite>>(StringComparer.Ordinal);
            foreach (LandingSite site in _all)
            {
                IParentBody? body = system.Get(site.Body) as IParentBody;
                string why = site.System.Length > 0 && !string.Equals(site.System, system.Id, StringComparison.OrdinalIgnoreCase) ? $"is for the system '{site.System}'"
                    : body == null ? $"is on the body '{site.Body}', which the system has not"
                    : "";
                if (why.Length > 0)
                {
                    if (_logged.Add(site.Id + "\n" + system.Id))
                        DefaultCategory.Log.Info($"[AFC] Landing sites: '{site.Id}' ({site.Source}) {why}, so it is left out in '{system.Id}'.");
                    continue;
                }
                if (!kept.TryGetValue(body!.Id, out List<LandingSite>? list))
                    kept[body.Id] = list = new List<LandingSite>();
                list.Add(site with { Body = body.Id });
            }
            _byBody = kept.ToDictionary(pair => pair.Key, pair => pair.Value.ToArray(), StringComparer.Ordinal);
            _resolvedFor = system;
            return _byBody;
        }
    }

    /// <summary>The site that a target at this latitude and longitude on <paramref name="parent"/> is on, or null.</summary>
    internal static LandingSite? Holding(IParentBody? parent, double latDeg, double lonDeg)
        => parent == null ? null : LandingSiteRules.Holding(On(parent), latDeg, lonDeg, parent.MeanRadius);

    /// <summary>
    /// The height of a deck above the mean radius when the point is on a fixed site. The surface height query reads the sea under a deck that floats or stands in the water, so a fixed site gives its own height.
    /// </summary>
    internal static bool TryFixedHeight(IParentBody? parent, double latDeg, double lonDeg, out double heightM)
    {
        heightM = double.NaN;
        if (_all.Length == 0 || Holding(parent, latDeg, lonDeg) is not { Fixed: true } site)
            return false;
        heightM = site.HeightM;
        return true;
    }

    /// <summary><see cref="TryFixedHeight(IParentBody?, double, double, out double)"/> at a body-fixed (CCF) direction or position.</summary>
    internal static bool TryFixedHeight(IParentBody? parent, Brutal.Numerics.double3 ccf, out double heightM)
    {
        heightM = double.NaN;
        if (_all.Length == 0 || parent == null)
            return false;
        Brutal.Numerics.double3 lla = parent.GetLlaFromCcf(ccf);
        return TryFixedHeight(parent, lla.X, lla.Y, out heightM);
    }
}
