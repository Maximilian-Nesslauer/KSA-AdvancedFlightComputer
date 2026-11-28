using System.Globalization;
using System.Text;

namespace AdvancedFlightComputer.Features.LandingSites;

/// <summary>
/// The player's own targets, added in the TARGETS window and kept in <see cref="FileName"/> in the AFC mod folder. The file
/// is a landing site file (<see cref="LandingSiteFile"/>), so it reads with the same parse and its sites join the named
/// sites of the mods in every site list, in the group <see cref="Group"/>.
/// </summary>
internal static class CustomTargetFile
{
    public const string FileName = "afc-custom-targets.toml";
    public const string Group = "Custom";
    public const string IdPrefix = "AFC.Custom.";

    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    /// <summary>The lines of a file that holds <paramref name="sites"/>, in their order.</summary>
    public static List<string> Write(IEnumerable<LandingSite> sites)
    {
        var lines = new List<string>
        {
            "# AFC custom targets, written by the TARGETS window (AFC menu > TARGETS).",
            "# Each [[site]] is a landing site: id, name, body and latitude/longitude in degrees.",
        };
        foreach (LandingSite site in sites)
        {
            lines.Add("");
            lines.Add("[[site]]");
            lines.Add("id = " + Quote(site.Id));
            lines.Add("name = " + Quote(site.Name));
            lines.Add("group = " + Quote(Group));
            if (site.System.Length > 0)
                lines.Add("system = " + Quote(site.System));
            lines.Add("body = " + Quote(site.Body));
            lines.Add("latitude = " + site.LatDeg.ToString("R", Inv));
            lines.Add("longitude = " + site.LonDeg.ToString("R", Inv));
            if (site.Fixed)
            {
                lines.Add("height = \"fixed\"");
                lines.Add("heightAboveMeanRadius = " + site.HeightM.ToString("R", Inv));
            }
            if (site.UsableRadiusM != LandingSiteFile.DefaultUsableRadiusM)
                lines.Add("usableRadius = " + site.UsableRadiusM.ToString("R", Inv));
        }
        return lines;
    }

    /// <summary>Reads the custom targets back. Every site is put in <see cref="Group"/>, whatever the file says.</summary>
    public static List<LandingSite> Read(IReadOnlyList<string> lines, string source, List<string> notes)
    {
        var sites = new List<LandingSite>();
        LandingSiteFile.Parse(lines, source, sites, notes);
        for (int i = 0; i < sites.Count; i++)
            sites[i] = sites[i] with { Group = Group };
        return sites;
    }

    /// <summary>A new custom target on <paramref name="body"/>, with an id that none of <paramref name="existing"/> has. A blank name becomes "Target N".</summary>
    public static LandingSite Make(string name, string system, string body, double latDeg, double lonDeg, IEnumerable<LandingSite> existing, string source)
    {
        var ids = new HashSet<string>(existing.Select(s => s.Id), StringComparer.Ordinal);
        string trimmed = (name ?? "").Trim();
        int n = 1;
        while (trimmed.Length == 0 && ids.Contains(IdPrefix + Slug("Target " + n)))
            n++;
        if (trimmed.Length == 0)
            trimmed = "Target " + n;
        string stem = IdPrefix + Slug(trimmed);
        string id = stem;
        for (int k = 2; ids.Contains(id); k++)
            id = stem + "." + k.ToString(Inv);
        return new LandingSite(id, trimmed, Group, system ?? "", body, latDeg, LandingSiteFile.NormalizeLonDeg(lonDeg),
            false, double.NaN, LandingSiteFile.DefaultUsableRadiusM, source);
    }

    private static string Slug(string name)
    {
        var text = new StringBuilder(name.Length);
        foreach (char c in name)
            text.Append(char.IsLetterOrDigit(c) ? c : '_');
        return text.ToString();
    }

    private static string Quote(string text)
    {
        var quoted = new StringBuilder(text.Length + 2).Append('"');
        foreach (char c in text)
        {
            switch (c)
            {
                case '"': quoted.Append("\\\""); break;
                case '\\': quoted.Append("\\\\"); break;
                case '\n': quoted.Append("\\n"); break;
                case '\t': quoted.Append("\\t"); break;
                case '\r': break;
                default: quoted.Append(c); break;
            }
        }
        return quoted.Append('"').ToString();
    }
}
