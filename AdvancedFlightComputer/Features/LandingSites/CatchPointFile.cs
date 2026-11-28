using System.Globalization;

namespace AdvancedFlightComputer.Features.LandingSites;

/// <summary>
/// A catch point that a mod declares for one of its parts in its <see cref="CatchPointFile.FileName"/>: the point a caught
/// craft's fitting arrives at and its up direction, in the part's assembly frame (KSA: +X up, +Y east, +Z north for a part
/// placed upright), and the range of catch heights above grade, NaN when the mod gives none. The part may be a subpart, and the
/// point then moves with it, as on a carriage that rides up a tower. A vehicle has a catch point while its tree holds a part of
/// <see cref="PartId"/>.
/// <para>
/// <see cref="LineX"/>..<see cref="LineZ"/> is the direction, in the same frame, that a caught craft's fitting line
/// (<see cref="CatchFittingSpec"/>) lies along, either way round; NaN when the catch takes any heading. <see cref="DivertSiteId"/>
/// is the landing site (an AfcLandingSites.toml id) a craft goes to when the catch waves it off; "" for the nearest pad.
/// </para>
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
    string Source)
{
    public double LineX { get; init; } = double.NaN;
    public double LineY { get; init; } = double.NaN;
    public double LineZ { get; init; } = double.NaN;
    public string DivertSiteId { get; init; } = "";

    /// <summary>Whether the catch takes the craft's fitting line along a direction.</summary>
    public bool HasLine => double.IsFinite(LineX) && double.IsFinite(LineY) && double.IsFinite(LineZ);
}

/// <summary>
/// The fitting a craft is caught by, which a mod declares for one of its parts in the same file: the point of the craft that
/// arrives at a catch point (for pins, on the craft's axis at their underside), in the part's assembly frame, and the direction
/// the pins lie along, NaN when there is none. A craft has a fitting while its tree holds a part of <see cref="PartId"/>.
/// </summary>
internal sealed record CatchFittingSpec(
    string PartId,
    string Name,
    double PointX,
    double PointY,
    double PointZ,
    double LineX,
    double LineY,
    double LineZ,
    string Source)
{
    public bool HasLine => double.IsFinite(LineX) && double.IsFinite(LineY) && double.IsFinite(LineZ);
}

/// <summary>
/// Reads the catch point file of a mod: [[catch]] tables for what catches and [[fitting]] tables for what is caught, in the same
/// TOML subset as the landing site file. AFC and the mod do not reference each other; the mod names its part templates, and AFC
/// finds the vehicles that carry them. A bad entry is left out with one note that names the file and the line, and the parse
/// never throws. Tables of other names belong to other readers of the file and are passed over without a note, and so is a
/// top-level <c>format</c> key.
/// <code>
/// format = 1                  # optional
///
/// [[catch]]
/// part = "SomeMod_Carriage"   # part template id; a subpart's carries the point with it
/// name = "Tower A"            # optional
/// pointX = 0.0                # where the caught craft's fitting arrives, part frame, m
/// pointY = 0.0
/// pointZ = 0.0
/// upX = 1.0                   # optional, +X by default
/// lineX = 0.0                 # optional: the craft's fitting line lies along this, either way round
/// lineY = 0.0
/// lineZ = 1.0
/// divertSite = "SomeMod.PadA" # optional: where a wave-off lands, else the nearest pad
/// heightMin = 35.0            # optional, m above grade, for the lists
/// heightMax = 129.0
///
/// [[fitting]]
/// part = "SomeMod_Nose"       # part template id on the caught craft
/// pointX = 2.9                # the point that arrives at the catch point, part frame, m
/// pointY = 0.0
/// pointZ = 0.0
/// lineX = 0.0                 # optional: the line the craft's pins lie along
/// lineY = 1.0
/// lineZ = 0.0
/// </code>
/// </summary>
internal static class CatchPointFile
{
    public const string FileName = "AfcCatchPoints.toml";

    private static readonly HashSet<string> KnownKeys = new(StringComparer.Ordinal)
    {
        "part", "name", "pointX", "pointY", "pointZ", "upX", "upY", "upZ", "lineX", "lineY", "lineZ", "divertSite", "heightMin", "heightMax",
    };

    private static readonly HashSet<string> KnownFittingKeys = new(StringComparer.Ordinal)
    {
        "part", "name", "pointX", "pointY", "pointZ", "lineX", "lineY", "lineZ",
    };

    /// <summary>Adds the valid catch points of <paramref name="lines"/> to <paramref name="into"/> and one note per entry or line that was left out or partly read. Fittings are read and dropped.</summary>
    public static void Parse(IReadOnlyList<string> lines, string source, List<CatchPointSpec> into, List<string> notes)
        => Parse(lines, source, into, new List<CatchFittingSpec>(), notes);

    /// <summary>Adds the valid catch points of <paramref name="lines"/> to <paramref name="into"/>, the valid fittings to <paramref name="fittings"/>, and one note per entry or line that was left out or partly read.</summary>
    public static void Parse(IReadOnlyList<string> lines, string source, List<CatchPointSpec> into, List<CatchFittingSpec> fittings, List<string> notes)
    {
        Dictionary<string, (string Value, bool Quoted)>? entry = null;
        bool fitting = false;
        int entryLine = 0;
        bool skipping = false;
        bool anyTable = false;
        void FlushEntry()
        {
            if (fitting)
                FlushFitting(entry, entryLine, source, fittings, notes);
            else
                Flush(entry, entryLine, source, into, notes);
        }
        for (int i = 0; i < lines.Count; i++)
        {
            string line = LandingSiteFile.StripComment(lines[i]).Trim();
            int lineNumber = i + 1;
            if (line.Length == 0)
                continue;
            string bare = line.Replace(" ", "").Replace("\t", "");
            if (bare is "[[catch]]" or "[[fitting]]")
            {
                FlushEntry();
                entry = new Dictionary<string, (string, bool)>(StringComparer.Ordinal);
                fitting = bare == "[[fitting]]";
                entryLine = lineNumber;
                skipping = false;
                anyTable = true;
                continue;
            }
            if (line[0] == '[')
            {
                // Another reader's table: the file is the declaring mod's, and it may describe the same parts for its own code.
                FlushEntry();
                entry = null;
                skipping = true;
                anyTable = true;
                continue;
            }
            if (skipping)
                continue;
            if (entry == null)
            {
                if (!anyTable && LandingSiteFile.TrySplit(line, out string topKey, out _, out _) && topKey == "format")
                    continue;
                notes.Add($"{source}:{lineNumber}: a key outside any [[catch]] or [[fitting]] table is ignored.");
                continue;
            }
            if (!LandingSiteFile.TrySplit(line, out string key, out string value, out bool quoted))
            {
                notes.Add($"{source}:{lineNumber}: '{line}' is not key = value, so it is ignored.");
                continue;
            }
            if (entry.ContainsKey(key))
                notes.Add($"{source}:{lineNumber}: '{key}' is given twice in one {(fitting ? "fitting" : "catch point")}, the last value counts.");
            entry[key] = (value, quoted);
        }
        FlushEntry();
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
        (double lx, double ly, double lz) = Line(entry, problems);

        if (problems.Count > 0)
        {
            notes.Add($"{where}: {label} is left out because it has {string.Join(", ", problems)}.");
            return;
        }
        var unknown = entry.Keys.Where(k => !KnownKeys.Contains(k)).ToList();
        if (unknown.Count > 0)
            notes.Add($"{where}: {label} has keys that AFC does not read: {string.Join(", ", unknown)}.");
        string name = entry.TryGetValue("name", out var n) ? n.Value.Trim() : "";
        string divert = entry.TryGetValue("divertSite", out var d) ? d.Value.Trim() : "";
        into.Add(new CatchPointSpec(part, name, x, y, z, ux / upLength, uy / upLength, uz / upLength, low, high, source)
        {
            LineX = lx,
            LineY = ly,
            LineZ = lz,
            DivertSiteId = divert,
        });
    }

    private static void FlushFitting(Dictionary<string, (string Value, bool Quoted)>? entry, int line, string source, List<CatchFittingSpec> into, List<string> notes)
    {
        if (entry == null)
            return;
        string where = $"{source}:{line}";
        string part = entry.TryGetValue("part", out var p) ? p.Value.Trim() : "";
        string label = part.Length > 0 ? $"the fitting of '{part}'" : "a fitting";
        var problems = new List<string>();
        if (part.Length == 0)
            problems.Add("no part");
        double x = Number(entry, "pointX", double.NaN, problems);
        double y = Number(entry, "pointY", double.NaN, problems);
        double z = Number(entry, "pointZ", double.NaN, problems);
        (double lx, double ly, double lz) = Line(entry, problems);
        if (problems.Count > 0)
        {
            notes.Add($"{where}: {label} is left out because it has {string.Join(", ", problems)}.");
            return;
        }
        var unknown = entry.Keys.Where(k => !KnownFittingKeys.Contains(k)).ToList();
        if (unknown.Count > 0)
            notes.Add($"{where}: {label} has keys that AFC does not read: {string.Join(", ", unknown)}.");
        string name = entry.TryGetValue("name", out var n) ? n.Value.Trim() : "";
        into.Add(new CatchFittingSpec(part, name, x, y, z, lx, ly, lz, source));
    }

    // The optional line: one or more of lineX, lineY and lineZ (the rest 0), made unit length; NaN for none.
    private static (double X, double Y, double Z) Line(Dictionary<string, (string Value, bool Quoted)> entry, List<string> problems)
    {
        if (!entry.ContainsKey("lineX") && !entry.ContainsKey("lineY") && !entry.ContainsKey("lineZ"))
            return (double.NaN, double.NaN, double.NaN);
        double lx = Number(entry, "lineX", 0.0, problems);
        double ly = Number(entry, "lineY", 0.0, problems);
        double lz = Number(entry, "lineZ", 0.0, problems);
        double length = Math.Sqrt(lx * lx + ly * ly + lz * lz);
        if (!double.IsFinite(length))
            return (double.NaN, double.NaN, double.NaN);
        if (length < 1e-9)
        {
            problems.Add("a line of zero length");
            return (double.NaN, double.NaN, double.NaN);
        }
        return (lx / length, ly / length, lz / length);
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
