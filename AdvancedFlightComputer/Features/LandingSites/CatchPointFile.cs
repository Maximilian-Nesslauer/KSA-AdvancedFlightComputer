using System.Globalization;

namespace AdvancedFlightComputer.Features.LandingSites;

/// <summary>
/// A catch point that a mod declares for one of its parts in its <see cref="CatchPointFile.FileName"/>: the catch axis at
/// grade and its up direction in the part's assembly frame (KSA: +X up, +Y east, +Z north for a part placed upright), and
/// the range of catch heights above that point along up, NaN when the mod gives none. A vehicle has a catch point while
/// its tree holds a part of <see cref="PartId"/>.
/// </summary>
internal sealed record CatchPointSpec(
    string PartId,
    string Name,
    double PointX,
    double PointY,
    double PointZ,
    double UpX,
    double UpY,
    double UpZ,
    double HeightMinM,
    double HeightMaxM,
    string Source);

/// <summary>
/// Reads the catch point file of a mod: a list of [[catch]] tables in the same TOML subset as the landing site file. AFC
/// and the mod do not reference each other; the mod names its part template, and AFC finds the vehicles that carry it.
/// A bad entry is left out with one note that names the file and the line, and the parse never throws.
/// <code>
/// [[catch]]
/// part = "SomeMod_TowerA"   # part template id
/// name = "Tower A"          # optional
/// pointX = 0.0              # catch axis at grade, part frame, m
/// pointY = 0.0
/// pointZ = 0.0
/// upX = 1.0                 # optional, +X by default
/// heightMin = 35.0          # optional, m above the point along up
/// heightMax = 129.0
/// </code>
/// </summary>
internal static class CatchPointFile
{
    public const string FileName = "AfcCatchPoints.toml";

    private static readonly HashSet<string> KnownKeys = new(StringComparer.Ordinal)
    {
        "part", "name", "pointX", "pointY", "pointZ", "upX", "upY", "upZ", "heightMin", "heightMax",
    };

    /// <summary>Adds the valid catch points of <paramref name="lines"/> to <paramref name="into"/> and one note per entry or line that was left out or partly read.</summary>
    public static void Parse(IReadOnlyList<string> lines, string source, List<CatchPointSpec> into, List<string> notes)
    {
        Dictionary<string, (string Value, bool Quoted)>? entry = null;
        int entryLine = 0;
        bool skipping = false;
        for (int i = 0; i < lines.Count; i++)
        {
            string line = LandingSiteFile.StripComment(lines[i]).Trim();
            int lineNumber = i + 1;
            if (line.Length == 0)
                continue;
            if (line.Replace(" ", "").Replace("\t", "") == "[[catch]]")
            {
                Flush(entry, entryLine, source, into, notes);
                entry = new Dictionary<string, (string, bool)>(StringComparer.Ordinal);
                entryLine = lineNumber;
                skipping = false;
                continue;
            }
            if (line[0] == '[')
            {
                Flush(entry, entryLine, source, into, notes);
                entry = null;
                skipping = true;
                notes.Add($"{source}:{lineNumber}: the table '{line}' is not [[catch]], so its keys are ignored.");
                continue;
            }
            if (skipping)
                continue;
            if (entry == null)
            {
                notes.Add($"{source}:{lineNumber}: a key outside any [[catch]] table is ignored.");
                continue;
            }
            if (!LandingSiteFile.TrySplit(line, out string key, out string value, out bool quoted))
            {
                notes.Add($"{source}:{lineNumber}: '{line}' is not key = value, so it is ignored.");
                continue;
            }
            if (entry.ContainsKey(key))
                notes.Add($"{source}:{lineNumber}: '{key}' is given twice in one catch point, the last value counts.");
            entry[key] = (value, quoted);
        }
        Flush(entry, entryLine, source, into, notes);
    }

    private static void Flush(Dictionary<string, (string Value, bool Quoted)>? entry, int line, string source, List<CatchPointSpec> into, List<string> notes)
    {
        if (entry == null)
            return;
        string where = $"{source}:{line}";
        string part = entry.TryGetValue("part", out var p) ? p.Value.Trim() : "";
        string label = part.Length > 0 ? $"the catch point of '{part}'" : "a catch point";
        var problems = new List<string>();
        if (part.Length == 0)
            problems.Add("no part");
        double x = Number(entry, "pointX", double.NaN, problems);
        double y = Number(entry, "pointY", double.NaN, problems);
        double z = Number(entry, "pointZ", double.NaN, problems);
        double ux = Number(entry, "upX", 1.0, problems);
        double uy = Number(entry, "upY", 0.0, problems);
        double uz = Number(entry, "upZ", 0.0, problems);
        double upLength = Math.Sqrt(ux * ux + uy * uy + uz * uz);
        if (double.IsFinite(upLength) && upLength < 1e-9)
            problems.Add("an up direction of zero length");
        double low = Number(entry, "heightMin", double.NaN, problems);
        double high = Number(entry, "heightMax", double.NaN, problems);
        if (double.IsFinite(low) != double.IsFinite(high))
            problems.Add("only one of heightMin and heightMax");
        else if (double.IsFinite(low) && low > high)
            problems.Add("a heightMin above its heightMax");

        if (problems.Count > 0)
        {
            notes.Add($"{where}: {label} is left out because it has {string.Join(", ", problems)}.");
            return;
        }
        var unknown = entry.Keys.Where(k => !KnownKeys.Contains(k)).ToList();
        if (unknown.Count > 0)
            notes.Add($"{where}: {label} has keys that AFC does not read: {string.Join(", ", unknown)}.");
        string name = entry.TryGetValue("name", out var n) ? n.Value.Trim() : "";
        into.Add(new CatchPointSpec(part, name, x, y, z, ux / upLength, uy / upLength, uz / upLength, low, high, source));
    }

    // A missing key takes its fallback; NaN as the fallback makes the key required.
    private static double Number(Dictionary<string, (string Value, bool Quoted)> entry, string key, double fallback, List<string> problems)
    {
        if (!entry.TryGetValue(key, out var v))
        {
            if (double.IsNaN(fallback) && key.StartsWith("point", StringComparison.Ordinal))
                problems.Add("no " + key);
            return fallback;
        }
        if (v.Quoted || !double.TryParse(v.Value.Replace("_", ""), NumberStyles.Float, CultureInfo.InvariantCulture, out double x) || !double.IsFinite(x))
        {
            problems.Add($"{key} '{v.Value}', which is not a number");
            return double.NaN;
        }
        return x;
    }
}
