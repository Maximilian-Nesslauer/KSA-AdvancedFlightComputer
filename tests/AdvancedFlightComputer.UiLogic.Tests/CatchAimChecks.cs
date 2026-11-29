using AdvancedFlightComputer.Features.LandingSites;

// A landing aimed at a catch point: its heights, final braking window and heading (CatchAimRules), the wave-off's divert site, and the
// fitting, line and divert keys of the catch point file.
internal static partial class Program
{
    private static void CatchAimRuleChecks()
    {
        Check("a fitting 21 m above the centre of mass plans the centre of mass 21 m under the catch point (zero/zero: the fitting on the catch)",
            Math.Abs(CatchAimRules.VehicleHeightM(21.0) - (-21.0)) < 1e-12, $"{CatchAimRules.VehicleHeightM(21.0)}");
        Check("the final braking limit is gravity plus 5 m/s^2", Math.Abs(CatchAimRules.FinalThrustAccelMs2(9.81) - 14.81) < 1e-12);
        Check("the final window covers its seconds of burn", CatchAimRules.FinalWindowNodes(30, 0, 29.0) == 5, $"{CatchAimRules.FinalWindowNodes(30, 0, 29.0)}");
        Check("the final window counts burn intervals only", CatchAimRules.FinalWindowNodes(31, 10, 10.0) == 9, $"{CatchAimRules.FinalWindowNodes(31, 10, 10.0)}");
        Check("a short burn's window is all of it", CatchAimRules.FinalWindowNodes(10, 0, 2.0) == 10, $"{CatchAimRules.FinalWindowNodes(10, 0, 2.0)}");
        Check("a plan that cannot be sized has no window", CatchAimRules.FinalWindowNodes(10, 0, 0.0) == 0 && CatchAimRules.FinalWindowNodes(2, 1, 5.0) == 0);

        // A fitting line along model +X, a catch line along the frame's +Y: a quarter turn, either way round.
        Check("the line yaw is found", CatchAimRules.LineBaseYaw(1.0, 0.0, 0.0, 1.0, out double baseYaw) && Math.Abs(baseYaw - Math.PI / 2) < 1e-12, $"{baseYaw}");
        Check("a vertical line has no yaw", !CatchAimRules.LineBaseYaw(0.05, 0.0, 0.0, 1.0, out _) && !CatchAimRules.LineBaseYaw(1.0, 0.0, 0.0, 0.1, out _));
        Check("the nearer of the two headings is taken", Math.Abs(CatchAimRules.NearestLineYaw(0.0, Math.PI / 2 - 0.1) - (Math.PI / 2 - 0.1)) < 1e-12
            && Math.Abs(CatchAimRules.Wrap(CatchAimRules.NearestLineYaw(Math.PI, Math.PI / 2 - 0.1) - (-Math.PI / 2 - 0.1))) < 1e-9);
        double far = CatchAimRules.NearestLineYaw(3.0, 0.0);
        Check("a heading near pi takes the line's pi side", Math.Abs(CatchAimRules.Wrap(far - Math.PI)) < 1e-12, $"{far}");
        Check("the turn to the line is never more than a quarter", AllTurnsQuarter());

        var pads = new List<LandingSite>
        {
            Site("Mod.PadFar", 26.0100, -97.0, "Mod"),
            Site("Mod.PadNear", 26.0005, -97.0, "Mod"),
            Site(CustomTargetFile.IdPrefix + "1", 26.0001, -97.0, CustomTargetFile.Group),
            Site("Mod.PadAway", 30.0, -97.0, "Mod"),
        };
        Func<LandingSite, bool> isPad = s => !s.Id.StartsWith(CustomTargetFile.IdPrefix, StringComparison.Ordinal);
        const double earth = 6.371e6;
        Check("a wave-off diverts to the nearest pad", CatchAimRules.DivertSite(pads, "", isPad, 26.0, -97.0, earth)?.Id == "Mod.PadNear");
        Check("the catch's own divert site wins", CatchAimRules.DivertSite(pads, "Mod.PadFar", isPad, 26.0, -97.0, earth)?.Id == "Mod.PadFar");
        Check("a divert site the body has not falls back to the nearest pad", CatchAimRules.DivertSite(pads, "Mod.Missing", isPad, 26.0, -97.0, earth)?.Id == "Mod.PadNear");
        Check("a player's own target is not a pad to divert to", CatchAimRules.DivertSite([pads[2]], "", isPad, 26.0, -97.0, earth) == null);
        Check("a pad too far away is not diverted to", CatchAimRules.DivertSite([pads[3]], "", isPad, 26.0, -97.0, earth) == null);
        Check("no sites, no divert", CatchAimRules.DivertSite([], "", isPad, 26.0, -97.0, earth) == null);
    }

    private static bool AllTurnsQuarter()
    {
        for (double current = -3.1; current < 3.2; current += 0.37)
            for (double baseYaw = -3.0; baseYaw < 3.1; baseYaw += 0.41)
            {
                double yaw = CatchAimRules.NearestLineYaw(current, baseYaw);
                double turn = Math.Abs(CatchAimRules.Wrap(yaw - current));
                double offLine = Math.Abs(Math.Sin(yaw - baseYaw));
                if (turn > Math.PI / 2 + 1e-9 || offLine > 1e-9)
                    return false;
            }
        return true;
    }

    private static LandingSite Site(string id, double lat, double lon, string group)
        => new(id, id, group, "", "Earth", lat, lon, false, double.NaN, 20.0, "test");

    private static void CatchFittingParseRules()
    {
        string[] lines =
        [
            "format = 1",
            "",
            "[[catch]]",
            "part = \"SomeMod_Carriage\"",
            "pointX = 0",
            "pointY = 32",
            "pointZ = 0",
            "lineZ = 2",
            "divertSite = \"SomeMod.PadA\"",
            "",
            "[[fitting]]",
            "part = \"SomeMod_Nose\"",
            "name = \"pins\"",
            "pointX = 2.939",
            "pointY = 0",
            "pointZ = 0",
            "lineY = 1",
            "",
            "[[catchPoint]]",
            "part = \"SomeMod_Nose\"",
            "pinReachM = 4.936",
            "",
            "[[fitting]]",
            "part = \"SomeMod_Bad\"",
            "pointX = 1",
            "pointY = 0",
            "pointZ = 0",
            "lineX = 0",
            "lineY = 0",
            "lineZ = 0",
        ];
        var specs = new List<CatchPointSpec>();
        var fittings = new List<CatchFittingSpec>();
        var notes = new List<string>();
        CatchPointFile.Parse(lines, "SomeMod/AfcCatchPoints.toml", specs, fittings, notes);
        Check("a catch point and a fitting are read", specs.Count == 1 && fittings.Count == 1, $"{specs.Count} {fittings.Count}: {string.Join(" | ", notes)}");
        if (specs.Count != 1 || fittings.Count != 1)
            return;
        CatchPointSpec c = specs[0];
        Check("a catch point's line is made unit length", c.HasLine && c.LineX == 0.0 && c.LineY == 0.0 && c.LineZ == 1.0, $"{c.LineX} {c.LineY} {c.LineZ}");
        Check("a catch point keeps its divert site", c.DivertSiteId == "SomeMod.PadA", c.DivertSiteId);
        CatchFittingSpec f = fittings[0];
        Check("a fitting keeps its part, name, point and line", f.PartId == "SomeMod_Nose" && f.Name == "pins" && f.PointX == 2.939 && f.HasLine && f.LineY == 1.0, $"{f}");
        Check("another reader's table and the format key pass without a note",
            !notes.Exists(n => n.Contains("catchPoint", StringComparison.Ordinal) || n.Contains("pinReachM", StringComparison.Ordinal) || n.Contains(":1:", StringComparison.Ordinal)),
            string.Join(" | ", notes));
        Check("a fitting with a zero line is left out", notes.Exists(n => n.Contains("SomeMod_Bad", StringComparison.Ordinal) && n.Contains("zero length", StringComparison.Ordinal)), string.Join(" | ", notes));
        var plain = new List<CatchPointSpec>();
        CatchPointFile.Parse(["[[catch]]", "part = \"P\"", "pointX = 0", "pointY = 0", "pointZ = 0"], "x", plain, new List<string>());
        Check("a catch point without a line takes any heading", plain.Count == 1 && !plain[0].HasLine && plain[0].DivertSiteId == "");
    }
}
