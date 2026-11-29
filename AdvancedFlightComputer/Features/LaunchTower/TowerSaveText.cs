using System.Globalization;
using System.Text;
using AdvancedFlightComputer.Features.LandingSites;

namespace AdvancedFlightComputer.Features.LaunchTower;

/// <summary>One saved tower: the craft it was on, its full part, which of that craft's such parts it is, and its values by actuator name.</summary>
internal sealed record TowerSaveRecord(string Vehicle, string Part, int Ordinal, IReadOnlyList<(string Name, double Value)> Values);

/// <summary>
/// The text of the save sidecar <c>afc-launch-towers.toml</c>: a format line and one [[tower]] table per tower, with
/// its positions only, never its motion. Pure, so the round trip is checked offline. A record that cannot be read is
/// skipped with one note, and the parse never throws.
/// </summary>
internal static class TowerSaveText
{
    public const int Format = 1;

    private const string TowerTable = "tower";
    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    public static void Write(TextWriter writer, IEnumerable<TowerSaveRecord> records)
    {
        writer.WriteLine("# AdvancedFlightComputer launch tower poses of the craft in this save. Written with the save; only positions are kept, so a load starts nothing.");
        writer.WriteLine($"format = {Format.ToString(Inv)}");
        foreach (TowerSaveRecord record in records)
        {
            writer.WriteLine();
            writer.WriteLine("[[" + TowerTable + "]]");
            writer.WriteLine($"vehicle = {Quote(record.Vehicle)}");
            writer.WriteLine($"part = {Quote(record.Part)}");
            writer.WriteLine($"ordinal = {record.Ordinal.ToString(Inv)}");
            writer.WriteLine($"values = {Quote(Values(record.Values))}");
        }
    }

    /// <summary>"NAME=v;NAME=v", each value round-trippable.</summary>
    public static string Values(IEnumerable<(string Name, double Value)> values)
    {
        var sb = new StringBuilder();
        foreach ((string name, double value) in values)
        {
            if (sb.Length > 0)
                sb.Append(';');
            sb.Append(name).Append('=').Append(value.ToString("R", Inv));
        }
        return sb.ToString();
    }

    public static List<TowerSaveRecord> Parse(IReadOnlyList<string> lines, List<string> notes)
    {
        var records = new List<TowerSaveRecord>();
        string? format = null;
        Dictionary<string, (string Value, bool Quoted)>? current = null;
        int currentLine = 0;
        bool otherTable = false;
        for (int i = 0; i < lines.Count; i++)
        {
            string line = LandingSiteFile.StripComment(lines[i]).Trim();
            if (line.Length == 0)
                continue;
            if (line.StartsWith('['))
            {
                Close(current, currentLine, records, notes);
                current = null;
                otherTable = line != "[[" + TowerTable + "]]";
                if (otherTable)
                    notes.Add($"line {i + 1}: table {line} is not read");
                else
                {
                    current = new Dictionary<string, (string, bool)>(StringComparer.Ordinal);
                    currentLine = i + 1;
                }
                continue;
            }
            if (!LandingSiteFile.TrySplit(line, out string key, out string value, out bool quoted))
            {
                notes.Add($"line {i + 1}: not a key = value line");
                continue;
            }
            if (current != null)
                current[key] = (value, quoted);
            else if (!otherTable && key == "format")
                format = value;
        }
        Close(current, currentLine, records, notes);

        if (format != Format.ToString(Inv))
        {
            notes.Add($"the file has format {format ?? "none"} and this version reads format {Format.ToString(Inv)}, so no tower pose was restored");
            return new List<TowerSaveRecord>();
        }
        return records;
    }

    /// <summary>The values of "NAME=v;NAME=v" by name. A pair that does not read is left out with a note.</summary>
    public static List<(string Name, double Value)> ParseValues(string text, List<string> notes)
    {
        var values = new List<(string, double)>();
        foreach (string raw in text.Split(';', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries))
        {
            int eq = raw.IndexOf('=');
            if (eq < 1 || !double.TryParse(raw.AsSpan(eq + 1).Trim(), NumberStyles.Float, Inv, out double value) || !double.IsFinite(value))
            {
                notes.Add($"value '{raw}' does not read");
                continue;
            }
            values.Add((raw.Substring(0, eq).Trim(), value));
        }
        return values;
    }

    /// <summary>The saved values in the order of <paramref name="spec"/>'s actuators. An actuator the record does not name is NaN, which a restore reads as its rest pose; a name the spec does not know gets a note.</summary>
    public static double[] ByActuator(TowerSpec spec, IReadOnlyList<(string Name, double Value)> values, List<string> notes)
    {
        var saved = new double[spec.Actuators.Length];
        Array.Fill(saved, double.NaN);
        foreach ((string name, double value) in values)
        {
            int index = spec.IndexOf(name);
            if (index < 0)
                notes.Add($"tower '{spec.Name}' has no actuator {name}");
            else
                saved[index] = value;
        }
        return saved;
    }

    private static void Close(Dictionary<string, (string Value, bool Quoted)>? block, int line, List<TowerSaveRecord> records, List<string> notes)
    {
        if (block == null)
            return;
        string vehicle = Unquoted(block, "vehicle"), part = Unquoted(block, "part"), values = Unquoted(block, "values");
        if (vehicle.Length == 0 || part.Length == 0
            || !block.TryGetValue("ordinal", out var ordinalText) || ordinalText.Quoted
            || !int.TryParse(ordinalText.Value, NumberStyles.Integer, Inv, out int ordinal) || ordinal < 0)
        {
            notes.Add($"line {line}: a tower needs a vehicle, a part and an ordinal of 0 or more");
            return;
        }
        var valueNotes = new List<string>();
        List<(string, double)> parsed = ParseValues(values, valueNotes);
        foreach (string note in valueNotes)
            notes.Add($"line {line}: {note}");
        records.Add(new TowerSaveRecord(vehicle, part, ordinal, parsed));
    }

    // LandingSiteFile.TrySplit has undone the quotes and escapes already; a string key must have been quoted.
    private static string Unquoted(Dictionary<string, (string Value, bool Quoted)> block, string key)
        => block.TryGetValue(key, out var entry) && entry.Quoted ? entry.Value : "";

    private static string Quote(string value) => "\"" + value.Replace("\\", "\\\\").Replace("\"", "\\\"") + "\"";
}
