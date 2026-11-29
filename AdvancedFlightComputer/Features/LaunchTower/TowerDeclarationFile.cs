using System.Globalization;
using AdvancedFlightComputer.Features.LandingSites;

namespace AdvancedFlightComputer.Features.LaunchTower;

/// <summary>
/// Reads the launch tower declaration of a mod. The file is a format line and a list of [[tower]], [[actuator]],
/// [[interlock]] and [[preset]] tables with bare keys and string, number or true/false values, which is the TOML
/// subset that <see cref="LandingSiteFile"/> reads, with the same line helpers. Every table names the full part it
/// belongs to, and the tables of one part make one <see cref="TowerSpec"/>. A bad entry is left out with one note that
/// names the file and the line, and the parse never throws.
/// </summary>
internal static class TowerDeclarationFile
{
    public const string FileName = "AfcLaunchTowers.toml";
    public const int Format = 1;

    private const string TowerTable = "tower";
    private const string ActuatorTable = "actuator";
    private const string InterlockTable = "interlock";
    private const string PresetTable = "preset";

    private static readonly HashSet<string> TowerKeys = new(StringComparer.Ordinal)
    {
        "part", "name", "aero", "boosterAxisX", "boosterAxisY", "boosterAxisZ", "pad", "padClearM",
    };

    private static readonly HashSet<string> ActuatorKeys = new(StringComparer.Ordinal)
    {
        "part", "name", "label", "subpart", "kind", "axisX", "axisY", "axisZ", "pivotX", "pivotY", "pivotZ", "rides",
        "min", "max", "rate", "accel", "contactRate", "displayBase", "unit",
    };

    private static readonly HashSet<string> InterlockKeys = new(StringComparer.Ordinal)
    {
        "part", "guard", "guardClearMax", "guardClearMin", "blocks", "from", "to",
    };

    private static readonly HashSet<string> PresetKeys = new(StringComparer.Ordinal) { "part", "name", "values" };

    private sealed class Entry(string table, int line)
    {
        public readonly string Table = table;
        public readonly int Line = line;
        public readonly Dictionary<string, (string Value, bool Quoted)> Keys = new(StringComparer.Ordinal);
    }

    // One tower while its file is read: the tower table and the actuators, interlocks and presets that name its part.
    private sealed class Draft(string partId, string name, bool aero, TowerVec3? boosterAxis, string pad, double? padClearM)
    {
        public readonly string PartId = partId, Name = name, Pad = pad;
        public readonly bool Aero = aero;
        public readonly TowerVec3? BoosterAxis = boosterAxis;
        public readonly double? PadClearM = padClearM;
        public readonly List<(ActuatorSpec Spec, string Where)> Actuators = new();
        public readonly List<Entry> Interlocks = new();
        public readonly List<Entry> Presets = new();
    }

    /// <summary>
    /// Reads the declaration files in these folders in order, and gives the towers and one note per file, entry or
    /// line that was left out or partly read. A part that two mods declare keeps the first. A file that cannot be read
    /// costs its own towers, not the load.
    /// </summary>
    public static List<TowerSpec> ReadFolders(IEnumerable<(string ModId, string Folder)> folders, List<string> notes, out int files)
    {
        var towers = new List<TowerSpec>();
        files = 0;
        foreach ((string modId, string folder) in folders)
        {
            string path;
            try
            {
                path = Path.Combine(folder, FileName);
            }
            catch (ArgumentException)
            {
                continue;
            }
            if (!File.Exists(path))
                continue;
            files++;
            string source = $"{modId}/{FileName}";
            try
            {
                Parse(File.ReadAllLines(path), source, towers, notes);
            }
            catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
            {
                notes.Add($"{source} could not be read: {ex.Message}");
            }
        }
        return towers;
    }

    /// <summary>
    /// Adds the valid towers of <paramref name="lines"/> to <paramref name="into"/>, and one note per entry or line
    /// that was left out or partly read. A tower whose part <paramref name="into"/> already holds is left out.
    /// </summary>
    public static void Parse(IReadOnlyList<string> lines, string source, List<TowerSpec> into, List<string> notes)
    {
        var entries = new List<Entry>();
        Entry? entry = null;
        bool skipping = false;
        string? format = null;
        bool formatQuoted = false;
        int formatLine = 0;
        for (int i = 0; i < lines.Count; i++)
        {
            string line = LandingSiteFile.StripComment(lines[i]).Trim();
            int lineNumber = i + 1;
            if (line.Length == 0)
                continue;
            if (line[0] == '[')
            {
                string header = line.Replace(" ", "").Replace("\t", "");
                string? table = header switch
                {
                    "[[tower]]" => TowerTable,
                    "[[actuator]]" => ActuatorTable,
                    "[[interlock]]" => InterlockTable,
                    "[[preset]]" => PresetTable,
                    _ => null,
                };
                if (table == null)
                {
                    entry = null;
                    skipping = true;
                    notes.Add($"{source}:{lineNumber}: the table '{line}' is not one AFC reads ([[tower]], [[actuator]], [[interlock]] or [[preset]]), so its keys are ignored.");
                    continue;
                }
                entry = new Entry(table, lineNumber);
                entries.Add(entry);
                skipping = false;
                continue;
            }
            if (skipping)
                continue;
            if (!LandingSiteFile.TrySplit(line, out string key, out string value, out bool quoted))
            {
                notes.Add($"{source}:{lineNumber}: '{line}' is not key = value, so it is ignored.");
                continue;
            }
            if (entry == null)
            {
                if (key == "format")
                {
                    format = value.Trim();
                    formatQuoted = quoted;
                    formatLine = lineNumber;
                }
                else
                    notes.Add($"{source}:{lineNumber}: the key '{key}' outside any table is ignored.");
                continue;
            }
            if (entry.Keys.ContainsKey(key))
                notes.Add($"{source}:{lineNumber}: '{key}' is given twice in one table, the last value counts.");
            entry.Keys[key] = (value, quoted);
        }

        if (format == null)
            notes.Add($"{source}: the file has no 'format = {Format}' line, so it is read as format {Format}.");
        else if (formatQuoted || !int.TryParse(format, NumberStyles.Integer, CultureInfo.InvariantCulture, out int version) || version < 1)
        {
            notes.Add($"{source}:{formatLine}: format '{format}' is not a format number, so the file is ignored.");
            return;
        }
        else if (version != Format)
        {
            notes.Add($"{source}:{formatLine}: the file is format {version}, and this AFC reads format {Format}, so the file is ignored.");
            return;
        }

        var drafts = new List<Draft>();
        var leftOut = new HashSet<string>(StringComparer.Ordinal);
        foreach (Entry e in entries)
        {
            if (e.Table == TowerTable)
                ReadTower(e, source, into, drafts, leftOut, notes);
        }
        foreach (Entry e in entries)
        {
            if (e.Table == TowerTable)
                continue;
            string where = $"{source}:{e.Line}";
            string part = Text(e, "part");
            Draft? draft = drafts.Find(d => d.PartId == part);
            if (draft == null && leftOut.Contains(part))
                continue;
            if (draft == null)
            {
                notes.Add(part.Length == 0
                    ? $"{where}: a [[{e.Table}]] with no part is left out."
                    : $"{where}: a [[{e.Table}]] names the part '{part}', which no [[tower]] in this file declares, so it is left out.");
                continue;
            }
            switch (e.Table)
            {
                case ActuatorTable:
                    if (ReadActuator(e, where, draft, notes) is { } actuator)
                        draft.Actuators.Add((actuator, where));
                    break;
                case InterlockTable:
                    draft.Interlocks.Add(e);
                    break;
                case PresetTable:
                    draft.Presets.Add(e);
                    break;
            }
        }

        foreach (Draft draft in drafts)
        {
            ActuatorSpec[] actuators = SortByRides(draft, notes);
            var interlocks = new List<InterlockSpec>();
            foreach (Entry e in draft.Interlocks)
                if (ReadInterlock(e, $"{source}:{e.Line}", actuators, notes) is { } interlock)
                    interlocks.Add(interlock);
            var presets = new List<PresetSpec>();
            foreach (Entry e in draft.Presets)
            {
                string where = $"{source}:{e.Line}";
                if (ReadPreset(e, where, actuators, notes) is not { } preset)
                    continue;
                if (presets.Exists(p => p.Name == preset.Name))
                {
                    notes.Add($"{where}: the preset '{preset.Name}' is left out because an earlier preset of this tower has the same name.");
                    continue;
                }
                presets.Add(preset);
            }
            if (actuators.Length == 0)
                notes.Add($"{source}: the tower '{draft.Name}' ({draft.PartId}) has no actuator that AFC can move.");
            into.Add(new TowerSpec(draft.PartId, draft.Name, draft.Aero, draft.BoosterAxis, draft.Pad, draft.PadClearM,
                actuators, interlocks.ToArray(), presets.ToArray(), source));
        }
    }

    // A tower that is left out takes the tables that name its part with it, under its one note.
    private static void ReadTower(Entry e, string source, List<TowerSpec> into, List<Draft> drafts, HashSet<string> leftOut, List<string> notes)
    {
        string where = $"{source}:{e.Line}";
        string part = Text(e, "part");
        string name = Text(e, "name");
        string label = part.Length > 0 ? $"the tower '{part}'" : "a tower";
        var problems = new List<string>();
        if (part.Length == 0)
            problems.Add("no part");
        if (name.Length == 0)
            problems.Add("no name");
        bool aero = Bool(e, "aero", false, problems);
        TowerVec3? axis = OptionalTriple(e, "boosterAxis", problems);
        double? padClear = null;
        if (e.Keys.ContainsKey("padClearM"))
        {
            double clear = Number(e, "padClearM", problems);
            if (double.IsFinite(clear) && clear <= 0.0)
                problems.Add("a padClearM that is not above zero");
            padClear = clear;
        }
        const string WithTables = ", with the tables that name its part";
        if (problems.Count > 0)
        {
            if (part.Length > 0 && !drafts.Exists(d => d.PartId == part))
                leftOut.Add(part);
            notes.Add($"{where}: {label} is left out{(part.Length > 0 ? WithTables : "")}, because it has {string.Join(", ", problems)}.");
            return;
        }
        if (into.Find(t => t.PartId == part) is { } earlier)
        {
            leftOut.Add(part);
            notes.Add($"{where}: {label} is left out{WithTables}, because {earlier.Source} already declares that part.");
            return;
        }
        if (drafts.Exists(d => d.PartId == part))
        {
            notes.Add($"{where}: {label} is left out because an earlier [[tower]] in this file declares that part.");
            return;
        }
        Unknown(e, where, label, TowerKeys, notes);
        drafts.Add(new Draft(part, name, aero, axis, Text(e, "pad"), padClear));
    }

    private static ActuatorSpec? ReadActuator(Entry e, string where, Draft draft, List<string> notes)
    {
        string name = Text(e, "name");
        string label = name.Length > 0 ? $"the actuator '{name}'" : "an actuator";
        var problems = new List<string>();
        if (name.Length == 0)
            problems.Add("no name");
        else if (name.Contains('=') || name.Contains(';'))
            problems.Add("a name with '=' or ';', which a preset cannot name");
        string subpart = Text(e, "subpart");
        if (subpart.Length == 0)
            problems.Add("no subpart");
        string kindText = Text(e, "kind");
        ActuatorKind kind = ActuatorKind.Translate;
        if (kindText == "translate")
            kind = ActuatorKind.Translate;
        else if (kindText == "hinge")
            kind = ActuatorKind.Hinge;
        else
            problems.Add(kindText.Length == 0 ? "no kind" : $"kind '{kindText}', which is neither 'translate' nor 'hinge'");

        int before = problems.Count;
        TowerVec3? axisRaw = OptionalTriple(e, "axis", problems);
        TowerVec3 axis = TowerVec3.Zero;
        if (axisRaw is { } a)
        {
            double length = a.Length();
            if (length < 1e-9)
                problems.Add("an axis of zero length");
            else
                axis = a * (1.0 / length);
        }
        else if (problems.Count == before)
            problems.Add("no axis");
        before = problems.Count;
        TowerVec3? pivot = OptionalTriple(e, "pivot", problems);
        if (kind == ActuatorKind.Hinge && pivot == null && problems.Count == before)
            problems.Add("no pivot, which a hinge needs");

        double min = Number(e, "min", problems);
        double max = Number(e, "max", problems);
        if (double.IsFinite(min) && double.IsFinite(max) && !(min <= 0.0 && max >= 0.0 && min < max))
            problems.Add("a range that does not hold 0 (the rest pose) between a min below its max");
        double rate = Number(e, "rate", problems);
        if (double.IsFinite(rate) && rate <= 0.0)
            problems.Add("a rate that is not above zero");
        double accel = rate;
        if (e.Keys.ContainsKey("accel"))
        {
            accel = Number(e, "accel", problems);
            if (double.IsFinite(accel) && accel <= 0.0)
                problems.Add("an accel that is not above zero");
        }
        double? contactRate = null;
        if (e.Keys.ContainsKey("contactRate"))
        {
            double contact = Number(e, "contactRate", problems);
            if (double.IsFinite(contact) && contact <= 0.0)
                problems.Add("a contactRate that is not above zero");
            contactRate = contact;
        }
        double displayBase = 0.0;
        if (e.Keys.ContainsKey("displayBase"))
            displayBase = Number(e, "displayBase", problems);

        if (problems.Count == 0 && draft.Actuators.Exists(x => x.Spec.Name == name))
            problems.Add("the name of an earlier actuator of this tower");
        if (problems.Count == 0 && draft.Actuators.Exists(x => x.Spec.SubpartId == subpart))
            problems.Add($"the subpart of an earlier actuator of this tower ('{subpart}')");
        if (problems.Count > 0)
        {
            notes.Add($"{where}: {label} is left out because it has {string.Join(", ", problems)}.");
            return null;
        }
        Unknown(e, where, label, ActuatorKeys, notes);
        string unit = Text(e, "unit");
        if (unit.Length == 0)
            unit = kind == ActuatorKind.Translate ? "m" : "deg";
        string shown = Text(e, "label");
        return new ActuatorSpec(name, shown.Length > 0 ? shown : name, subpart, kind, axis, pivot, Text(e, "rides"), -1,
            min, max, rate, accel, contactRate, displayBase, unit);
    }

    // Parents first, in file order otherwise. An actuator that rides one that is not there, or that rides round in a loop, is left out with the actuators that ride on it.
    private static ActuatorSpec[] SortByRides(Draft draft, List<string> notes)
    {
        var kept = new List<(ActuatorSpec Spec, string Where)>(draft.Actuators);
        bool dropped = true;
        while (dropped)
        {
            dropped = false;
            for (int i = kept.Count - 1; i >= 0; i--)
            {
                (ActuatorSpec spec, string where) = kept[i];
                if (spec.Rides.Length == 0 || kept.Exists(k => k.Spec.Name == spec.Rides))
                    continue;
                bool wasDeclared = draft.Actuators.Exists(k => k.Spec.Name == spec.Rides);
                notes.Add(wasDeclared
                    ? $"{where}: the actuator '{spec.Name}' is left out because it rides '{spec.Rides}', which is left out."
                    : $"{where}: the actuator '{spec.Name}' is left out because it rides '{spec.Rides}', which this tower has not.");
                kept.RemoveAt(i);
                dropped = true;
            }
        }

        var sorted = new List<ActuatorSpec>(kept.Count);
        var placed = new HashSet<string>(StringComparer.Ordinal);
        bool progress = true;
        while (progress && sorted.Count < kept.Count)
        {
            progress = false;
            foreach ((ActuatorSpec spec, _) in kept)
            {
                if (placed.Contains(spec.Name) || (spec.Rides.Length > 0 && !placed.Contains(spec.Rides)))
                    continue;
                int parent = spec.Rides.Length == 0 ? -1 : sorted.FindIndex(s => s.Name == spec.Rides);
                sorted.Add(spec with { Parent = parent });
                placed.Add(spec.Name);
                progress = true;
            }
        }
        foreach ((ActuatorSpec spec, string where) in kept)
        {
            if (!placed.Contains(spec.Name))
                notes.Add($"{where}: the actuator '{spec.Name}' is left out because what it rides on rides round in a loop.");
        }
        return sorted.ToArray();
    }

    private static InterlockSpec? ReadInterlock(Entry e, string where, ActuatorSpec[] actuators, List<string> notes)
    {
        var problems = new List<string>();
        string guardName = Text(e, "guard"), blocksName = Text(e, "blocks");
        int guard = Index(actuators, guardName, "guard", problems);
        int blocks = Index(actuators, blocksName, "blocks", problems);
        if (guard >= 0 && guard == blocks)
            problems.Add("the same actuator as guard and blocks");
        bool hasMax = e.Keys.ContainsKey("guardClearMax"), hasMin = e.Keys.ContainsKey("guardClearMin");
        double clearAt = double.NaN;
        if (hasMax == hasMin)
            problems.Add("not exactly one of guardClearMax and guardClearMin");
        else
            clearAt = Number(e, hasMax ? "guardClearMax" : "guardClearMin", problems);
        double from = Number(e, "from", problems);
        double to = Number(e, "to", problems);
        if (double.IsFinite(from) && double.IsFinite(to) && from >= to)
            problems.Add("a from that is not below its to");
        if (problems.Count == 0)
        {
            ActuatorSpec g = actuators[guard];
            if (hasMax ? clearAt < g.Min : clearAt > g.Max)
                problems.Add($"a clear range that '{g.Name}' cannot reach");
        }
        string label = guardName.Length > 0 && blocksName.Length > 0 ? $"the interlock of '{guardName}' on '{blocksName}'" : "an interlock";
        if (problems.Count > 0)
        {
            notes.Add($"{where}: {label} is left out because it has {string.Join(", ", problems)}.");
            return null;
        }
        Unknown(e, where, label, InterlockKeys, notes);
        ActuatorSpec b = actuators[blocks];
        if (to <= b.Min || from >= b.Max)
            notes.Add($"{where}: {label} never holds '{b.Name}', because its band lies outside the range of '{b.Name}'.");
        return new InterlockSpec(guard, blocks, hasMax, clearAt, from, to);
    }

    private static PresetSpec? ReadPreset(Entry e, string where, ActuatorSpec[] actuators, List<string> notes)
    {
        string name = Text(e, "name");
        string label = name.Length > 0 ? $"the preset '{name}'" : "a preset";
        var problems = new List<string>();
        if (name.Length == 0)
            problems.Add("no name");
        if (!e.Keys.TryGetValue("values", out var raw) || !raw.Quoted)
            problems.Add(e.Keys.ContainsKey("values") ? "values that are not a string" : "no values");
        var values = new List<(int Actuator, double Value)>();
        if (problems.Count == 0)
        {
            foreach (string pair in raw.Value.Split(';'))
            {
                string item = pair.Trim();
                if (item.Length == 0)
                    continue;
                int eq = item.IndexOf('=');
                string actuator = eq > 0 ? item.Substring(0, eq).Trim() : "";
                string number = eq > 0 ? item.Substring(eq + 1).Trim() : "";
                if (actuator.Length == 0 || number.Length == 0)
                {
                    problems.Add($"'{item}', which is not NAME=value");
                    continue;
                }
                int index = Index(actuators, actuator, "a value for", problems);
                if (!TryNumber(number, out double value))
                {
                    problems.Add($"'{item}', whose value is not a number");
                    continue;
                }
                if (index < 0)
                    continue;
                ActuatorSpec a = actuators[index];
                if (value < a.Min || value > a.Max)
                    problems.Add($"{actuator} = {number}, outside {a.Min.ToString("R", CultureInfo.InvariantCulture)} to {a.Max.ToString("R", CultureInfo.InvariantCulture)}");
                else if (values.Exists(v => v.Actuator == index))
                    problems.Add($"{actuator} twice");
                else
                    values.Add((index, value));
            }
            if (problems.Count == 0 && values.Count == 0)
                problems.Add("no values");
        }
        if (problems.Count > 0)
        {
            notes.Add($"{where}: {label} is left out because it has {string.Join(", ", problems)}.");
            return null;
        }
        Unknown(e, where, label, PresetKeys, notes);
        return new PresetSpec(name, values.ToArray());
    }

    private static int Index(ActuatorSpec[] actuators, string name, string role, List<string> problems)
    {
        if (name.Length == 0)
        {
            problems.Add("no " + role);
            return -1;
        }
        for (int i = 0; i < actuators.Length; i++)
            if (actuators[i].Name == name)
                return i;
        problems.Add($"{role} '{name}', which is not an actuator of this tower");
        return -1;
    }

    private static void Unknown(Entry e, string where, string label, HashSet<string> known, List<string> notes)
    {
        var unknown = e.Keys.Keys.Where(k => !known.Contains(k)).ToList();
        if (unknown.Count > 0)
            notes.Add($"{where}: {label} has keys that AFC does not read: {string.Join(", ", unknown)}.");
    }

    private static string Text(Entry e, string key) => e.Keys.TryGetValue(key, out var v) ? v.Value.Trim() : "";

    private static bool TryNumber(string text, out double x)
        => double.TryParse(text.Replace("_", ""), NumberStyles.Float, CultureInfo.InvariantCulture, out x) && double.IsFinite(x);

    private static double Number(Entry e, string key, List<string> problems)
    {
        if (!e.Keys.TryGetValue(key, out var v))
        {
            problems.Add("no " + key);
            return double.NaN;
        }
        if (v.Quoted || !TryNumber(v.Value.Trim(), out double x))
        {
            problems.Add($"{key} '{v.Value}', which is not a number");
            return double.NaN;
        }
        return x;
    }

    private static bool Bool(Entry e, string key, bool fallback, List<string> problems)
    {
        if (!e.Keys.TryGetValue(key, out var v))
            return fallback;
        if (!v.Quoted && v.Value.Trim() == "true")
            return true;
        if (!v.Quoted && v.Value.Trim() == "false")
            return false;
        problems.Add($"{key} '{v.Value}', which is neither true nor false");
        return fallback;
    }

    // A vector written as stemX, stemY and stemZ: all three, or none.
    private static TowerVec3? OptionalTriple(Entry e, string stem, List<string> problems)
    {
        string kx = stem + "X", ky = stem + "Y", kz = stem + "Z";
        int given = (e.Keys.ContainsKey(kx) ? 1 : 0) + (e.Keys.ContainsKey(ky) ? 1 : 0) + (e.Keys.ContainsKey(kz) ? 1 : 0);
        if (given == 0)
            return null;
        if (given < 3)
        {
            problems.Add($"only some of {kx}, {ky} and {kz}");
            return null;
        }
        int before = problems.Count;
        double x = Number(e, kx, problems), y = Number(e, ky, problems), z = Number(e, kz, problems);
        return problems.Count > before ? null : new TowerVec3(x, y, z);
    }
}
