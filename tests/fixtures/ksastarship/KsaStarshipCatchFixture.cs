using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// A real catch point file for the checks: AfcCatchPoints.toml as KSAStarship's Bundle writes it for its tower OLIT-1 (a copy, tests/fixtures/ksastarship; refresh it
/// from KSAStarship's mod folder when Bundle changes), read by AFC's own parser, and its keep-out boxes placed as the tower stood in the save the 2026-11-28 catch
/// flights flew from (bellyflop_catch_high: the site craft unturned, so tower +Y is east and +Z north; the carriage at rest, the catch point 120 m above the tower's
/// foot). The part placements are KSAStarship's mod/KSAStarbaseAssets.xml subpart transforms (Rotation as KSA's XYZ radians: R = Rz Ry Rx) and the mount-to-tower
/// connectors (the tower's foot 32 m from the mount's axis, frames aligned). AFC itself finds these from the game's part transforms (CatchPointRegistry); here they
/// are written out, so the checks can place the boxes without the game.
/// </summary>
internal static class KsaStarshipCatchFixture
{
    public const string FileName = "AfcCatchPoints.ksastarship.toml";

    /// <summary>
    /// KSAStarship's file of 2026-11-28 (the arms at 10.5 m, the funnel 0.5 m, an upright window of 3 deg, an envelope of 5 m/s^2; tests/fixtures/ksastarship/
    /// AfcCatchPoints.20261128.toml), which the replays of the 2026-11-28 and early 2026-11-29 flights were built on (--catch-replay, --catch-flown, --catch-stall):
    /// they reproduce those flights on the corridor they flew, whatever the tower declares now.
    /// </summary>
    public const string FileName20261128 = "AfcCatchPoints.ksastarship-20261128.toml";

    /// <summary>A fixture file next to the check's binary.</summary>
    public static string PathOf(string name) => Path.Combine(AppContext.BaseDirectory, "fixtures", name);

    public sealed record Loaded(List<CatchPointSpec> Catches, List<CatchFittingSpec> Fittings, List<KeepOutSpec> KeepOuts, List<string> Notes);

    /// <summary>The file next to the check's binary (both test projects copy it there), or <paramref name="path"/>.</summary>
    public static Loaded Load(string? path = null)
    {
        path ??= Path.Combine(AppContext.BaseDirectory, "fixtures", FileName);
        var catches = new List<CatchPointSpec>();
        var fittings = new List<CatchFittingSpec>();
        var keepOuts = new List<KeepOutSpec>();
        var notes = new List<string>();
        CatchPointFile.Parse(File.ReadAllLines(path), "KSAStarship/" + CatchPointFile.FileName, catches, fittings, keepOuts, notes);
        return new Loaded(catches, fittings, keepOuts, notes);
    }

    private sealed record Placement(double[] Position, double[,] R);

    // The parts' frames in the tower's (KSA +X up), from mod/KSAStarbaseAssets.xml. The carriage rides +X by the CARRIAGE actuator's value.
    private static Dictionary<string, Placement> Placements(double carriageM) => new(StringComparer.Ordinal)
    {
        ["KSAStarbase_Prefab_TowerA"] = new([0.0, 0.0, 0.0], Euler(0.0, 0.0, 0.0)),
        ["KSAStarbase_Subpart_Carriage"] = new([120.0 + carriageM, 8.6267, 0.0], Euler(3.1416, 0.0, 1.5708)),
        ["KSAStarbase_Subpart_QdArm"] = new([91.0, 0.2828, -13.2936], Euler(-3.1416, 1.3963, 1.5708)),
        // The mount is the site craft's root; the tower's _connectorMount (tower Y 9.5) on its _connectorTower (mount Y -22.5): the mount's axis at tower Y 32.
        ["KSAStarbase_Prefab_MountA"] = new([0.0, 32.0, 0.0], Euler(0.0, 0.0, 0.0)),
    };

    /// <summary>KSA's XYZ-radians rotation: about X, then Y, then Z (fixed axes).</summary>
    public static double[,] Euler(double x, double y, double z)
    {
        double cx = Math.Cos(x), sx = Math.Sin(x), cy = Math.Cos(y), sy = Math.Sin(y), cz = Math.Cos(z), sz = Math.Sin(z);
        double[,] rx = { { 1, 0, 0 }, { 0, cx, -sx }, { 0, sx, cx } };
        double[,] ry = { { cy, 0, sy }, { 0, 1, 0 }, { -sy, 0, cy } };
        double[,] rz = { { cz, -sz, 0 }, { sz, cz, 0 }, { 0, 0, 1 } };
        return Mul(rz, Mul(ry, rx));
    }

    private static double[,] Mul(double[,] a, double[,] b)
    {
        var c = new double[3, 3];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                for (int k = 0; k < 3; k++)
                    c[i, j] += a[i, k] * b[k, j];
        return c;
    }

    private static double[] Apply(double[,] r, double x, double y, double z)
        => [r[0, 0] * x + r[0, 1] * y + r[0, 2] * z, r[1, 0] * x + r[1, 1] * y + r[1, 2] * z, r[2, 0] * x + r[2, 1] * y + r[2, 2] * z];

    // Tower frame to the site frame of the plans (x east, y north, z up): east is tower +Y, north tower +Z, up tower +X.
    private static double[] TowerToSite(double[] v) => [v[1], v[2], v[0]];

    /// <summary>The catch, its open side and its boxes in the site frame about the catch point, and the boxes left out for a part with no placement here.</summary>
    public sealed record Placed(CatchPointSpec Catch, CatchCorridorSpec Spec, double[] Open, double[] CatchTower, double[] LineSite, double[] UpSite, List<string> Unplaced);

    /// <summary>The catch named <paramref name="catchName"/> placed with its boxes; the corridor spec built from its keys as the flight builds it (CatchApproach.CatchCorridorSpecNow).</summary>
    public static Placed Place(Loaded f, string catchName = "OLIT-1", double carriageM = 0.0)
    {
        CatchPointSpec s = f.Catches.First(c => c.Name == catchName);
        Dictionary<string, Placement> at = Placements(carriageM);
        Placement cp = at[s.PartId];
        double[] PointTower(Placement p, double x, double y, double z)
        {
            double[] r = Apply(p.R, x, y, z);
            return [p.Position[0] + r[0], p.Position[1] + r[1], p.Position[2] + r[2]];
        }
        double[] catchTower = PointTower(cp, s.PointX, s.PointY, s.PointZ);
        double[] catchSite = TowerToSite(catchTower);
        double[] open = TowerToSite(Apply(cp.R, s.OpenX, s.OpenY, s.OpenZ));
        double h = Math.Sqrt(open[0] * open[0] + open[1] * open[1]);
        open = [open[0] / h, open[1] / h, 0.0];
        double[] line = TowerToSite(Apply(cp.R, s.LineX, s.LineY, s.LineZ));
        double[] up = TowerToSite(Apply(cp.R, s.UpX, s.UpY, s.UpZ));
        var boxes = new List<CatchSiteBox>();
        var unplaced = new List<string>();
        foreach (KeepOutSpec k in f.KeepOuts)
        {
            if (k.CatchName.Length > 0 && k.CatchName != catchName)
                continue;
            if (!at.TryGetValue(k.PartId, out Placement? p))
            {
                unplaced.Add($"{k.Label} on {k.PartId}");
                continue;
            }
            double[] c = TowerToSite(PointTower(p, k.CenterX, k.CenterY, k.CenterZ));
            double[] u = TowerToSite(Apply(p.R, k.UpX, k.UpY, k.UpZ));
            double[] a = TowerToSite(Apply(p.R, k.AlongX, k.AlongY, k.AlongZ));
            boxes.Add(new CatchSiteBox(k.Label, [c[0] - catchSite[0], c[1] - catchSite[1], c[2] - catchSite[2]], a, u, k.HalfAlongM, k.HalfAcrossM, k.HalfUpM, k.MarginM) { ApproachOnly = k.ApproachOnly });
        }
        // As CatchApproach.CatchCorridorSpecNow builds it: AFC's own late tilt price where the file declares no upright window.
        CatchCorridorSpec spec = CatchAimRules.WithLateTilt(new CatchCorridorSpec
        {
            FunnelR0 = s.Funnel?.RadiusM ?? double.NaN,
            FunnelS0 = s.Funnel?.Slope ?? double.NaN,
            FunnelNeckM = s.Funnel?.NeckM ?? 0.0,
            FunnelTopM = s.Funnel?.TopM ?? double.NaN,
            FunnelRTopM = s.Funnel?.RadiusTopM ?? double.NaN,
            CaptureAlongM = s.Capture?.AlongM ?? double.NaN,
            CaptureAcrossM = s.Capture?.AcrossM ?? double.NaN,
            CaptureBandBottomM = s.Capture?.BandBottomM ?? double.NaN,
            CaptureBandTopM = s.Capture?.BandTopM ?? double.NaN,
            UprightTiltDeg = s.UprightTiltDeg,
            UprightAboveM = s.UprightAboveM,
            UprightRampM = s.UprightRampM,
            ApproachDecelMs2 = s.ApproachDecelMs2,
            ApproachEndSpeedMs = s.ApproachEndSpeedMs,
            Boxes = boxes.ToArray(),
        });
        return new Placed(s, spec, open, catchTower, line, up, unplaced);
    }
}
