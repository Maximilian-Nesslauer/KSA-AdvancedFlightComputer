using AdvancedFlightComputer.Features.LandingSites;

// The TARGETS window's files: custom targets written and read back unchanged (also through a file on disk, as across a
// restart of the game), their ids kept apart, and the catch point declarations that mods give.
internal static partial class Program
{
    private static void CustomTargetRoundTrip()
    {
        var existing = new List<LandingSite>();
        LandingSite a = CustomTargetFile.Make("Pad \"39A\" # east\\west", "SolLite", "Earth", 28.6082, -80.6041, existing, CustomTargetFile.FileName);
        existing.Add(a);
        LandingSite b = CustomTargetFile.Make("Pad \"39A\" # east\\west", "", "Earth", 28.5, 279.5, existing, CustomTargetFile.FileName);
        existing.Add(b);
        LandingSite c = CustomTargetFile.Make("  ", "", "Luna", -12.25, 181.0, existing, CustomTargetFile.FileName);
        existing.Add(c);

        Check("custom target ids differ", a.Id != b.Id && b.Id != c.Id && a.Id != c.Id, $"{a.Id} {b.Id} {c.Id}");
        Check("custom target ids carry the prefix", existing.TrueForAll(s => s.Id.StartsWith(CustomTargetFile.IdPrefix, StringComparison.Ordinal)));
        Check("a blank custom name becomes Target 1", c.Name == "Target 1", c.Name);
        Check("a custom longitude is normalised", Math.Abs(b.LonDeg - (-80.5)) < 1e-12 && Math.Abs(c.LonDeg - (-179.0)) < 1e-12, $"{b.LonDeg} {c.LonDeg}");

        List<string> lines = CustomTargetFile.Write(existing);
        var notes = new List<string>();
        List<LandingSite> back = CustomTargetFile.Read(lines, CustomTargetFile.FileName, notes);
        Check("custom targets read back without notes", notes.Count == 0, string.Join(" | ", notes));
        Check("custom targets read back whole", SameSites(existing, back), Describe(back));

        string folder = Path.Combine(Path.GetTempPath(), "afc-targets-check-" + Guid.NewGuid().ToString("N"));
        try
        {
            Directory.CreateDirectory(folder);
            string path = Path.Combine(folder, CustomTargetFile.FileName);
            File.WriteAllLines(path, lines);
            List<LandingSite> fromDisk = CustomTargetFile.Read(File.ReadAllLines(path), CustomTargetFile.FileName, notes);
            Check("custom targets survive a file on disk", SameSites(existing, fromDisk), Describe(fromDisk));

            // A second save of what was read gives the same file, so saving after a load changes nothing.
            Check("a re-save of read targets is the same file", CustomTargetFile.Write(fromDisk).SequenceEqual(lines));
        }
        finally
        {
            Directory.Delete(folder, recursive: true);
        }

        List<LandingSite> none = CustomTargetFile.Read(CustomTargetFile.Write([]), CustomTargetFile.FileName, notes);
        Check("no custom targets round trip to none", none.Count == 0, Describe(none));

        // Whatever group a hand-edited file gives, a custom target stays in the custom group.
        List<LandingSite> regrouped = CustomTargetFile.Read(
            ["[[site]]", "id = \"AFC.Custom.X\"", "name = \"X\"", "group = \"Other\"", "body = \"Earth\"", "latitude = 1", "longitude = 2"],
            CustomTargetFile.FileName, notes);
        Check("a custom target keeps the custom group", regrouped.Count == 1 && regrouped[0].Group == CustomTargetFile.Group, Describe(regrouped));
    }

    private static bool SameSites(List<LandingSite> expected, List<LandingSite> actual)
    {
        if (expected.Count != actual.Count)
            return false;
        for (int i = 0; i < expected.Count; i++)
        {
            LandingSite e = expected[i], a = actual[i];
            if (e.Id != a.Id || e.Name != a.Name || e.Group != a.Group || e.System != a.System || e.Body != a.Body
                || e.LatDeg != a.LatDeg || e.LonDeg != a.LonDeg || e.Fixed != a.Fixed || e.UsableRadiusM != a.UsableRadiusM)
                return false;
        }
        return true;
    }

    private static string Describe(List<LandingSite> sites)
        => string.Join(" | ", sites.Select(s => $"{s.Id} '{s.Name}' {s.Group} {s.System}/{s.Body} {s.LatDeg:R},{s.LonDeg:R}"));

    private static void CatchPointParseRules()
    {
        string[] lines =
        [
            "# A tower and two bad entries.",
            "[[catch]]",
            "part = \"SomeMod_TowerA\"",
            "name = \"Tower A\"",
            "pointX = 0.0",
            "pointY = 4.5",
            "pointZ = -2",
            "upX = 2.0",
            "heightMin = 35",
            "heightMax = 129",
            "colour = \"grey\"",
            "",
            "[[catch]]",
            "part = \"SomeMod_Mount\"",
            "pointX = 1",
            "pointY = 2",
            "pointZ = 3",
            "",
            "[[catch]]",
            "name = \"no part\"",
            "pointX = 0",
            "pointY = 0",
            "pointZ = 0",
            "",
            "[[catch]]",
            "part = \"SomeMod_Bad\"",
            "pointX = 0",
            "pointZ = 0",
            "heightMin = 10",
        ];
        var specs = new List<CatchPointSpec>();
        var notes = new List<string>();
        CatchPointFile.Parse(lines, "SomeMod/AfcCatchPoints.toml", specs, notes);
        Check("the valid catch points are read", specs.Count == 2, $"{specs.Count}: {string.Join(" | ", notes)}");
        if (specs.Count != 2)
            return;
        CatchPointSpec tower = specs[0];
        Check("a catch point keeps its part, name and point", tower.PartId == "SomeMod_TowerA" && tower.Name == "Tower A"
            && tower.PointX == 0.0 && tower.PointY == 4.5 && tower.PointZ == -2.0, $"{tower}");
        Check("a catch point's up is made unit length", Math.Abs(tower.UpX - 1.0) < 1e-12 && tower.UpY == 0.0 && tower.UpZ == 0.0, $"{tower}");
        Check("a catch point keeps its height range", tower.HeightMinM == 35.0 && tower.HeightMaxM == 129.0, $"{tower}");
        CatchPointSpec mount = specs[1];
        Check("a catch point without up or range takes +X and none", mount.UpX == 1.0 && double.IsNaN(mount.HeightMinM) && double.IsNaN(mount.HeightMaxM) && mount.Name == "", $"{mount}");
        Check("an unknown catch key is noted", notes.Exists(n => n.Contains("colour", StringComparison.Ordinal)), string.Join(" | ", notes));
        Check("a catch point with no part is left out", notes.Exists(n => n.Contains("no part", StringComparison.Ordinal)), string.Join(" | ", notes));
        Check("a catch point missing pointY and half a range is left out",
            notes.Exists(n => n.Contains("SomeMod_Bad", StringComparison.Ordinal) && n.Contains("no pointY", StringComparison.Ordinal) && n.Contains("only one of heightMin", StringComparison.Ordinal)),
            string.Join(" | ", notes));
    }
}
