using AdvancedFlightComputer.Features.LandingSites;

// A landing aimed at a catch point: its heights, final braking window and heading (CatchAimRules), the wave-off's divert site, and the
// fitting, line and divert keys of the catch point file.
internal static partial class Program
{
    private static void CatchAimRuleChecks()
    {
        Check("a fitting 21 m above the centre of mass plans the centre of mass 21 m under the catch point (zero/zero: the fitting on the catch)",
            Math.Abs(CatchAimRules.VehicleHeightM(21.0) - (-21.0)) < 1e-12, $"{CatchAimRules.VehicleHeightM(21.0)}");

        // The stall rule's measures (SixDof.StopIfStalledOnCatch): the pins' twist off the line, modulo pi, and where the fitting stands against the catch point.
        Check("a fitting line on the catch's line has no twist, either way round",
            CatchAimRules.LineTwistDeg(Math.PI / 2, Math.PI / 2) < 1e-9 && CatchAimRules.LineTwistDeg(-Math.PI / 2, Math.PI / 2) < 1e-9);
        Check("a twist is read modulo pi and never over 90 deg",
            Math.Abs(CatchAimRules.LineTwistDeg(Math.PI / 2 + 0.1, -Math.PI / 2) - 0.1 * 180 / Math.PI) < 1e-9
            && Math.Abs(CatchAimRules.LineTwistDeg(0.0, Math.PI / 2) - 90.0) < 1e-9 && Math.Abs(CatchAimRules.LineTwistDeg(Math.PI / 2 - 0.2, Math.PI / 2) - 11.459) < 1e-3);
        Check("no twist without a heading", double.IsNaN(CatchAimRules.LineTwistDeg(double.NaN, 0.0)));
        CatchAimRules.FittingOffsets(0.3, -0.4, -13.0, 1, 0, 0, 0, 13.4, out double upAbove, out double upOff);
        Check("upright, the fitting stands straight over the centre of mass", Math.Abs(upAbove - 0.4) < 1e-12 && Math.Abs(upOff - 0.5) < 1e-12, $"{upAbove} {upOff}");
        // Tilted 2 deg about site +x: the thrust axis leans toward -y.
        double h = Math.PI / 180.0;
        CatchAimRules.FittingOffsets(0.0, 0.0, -13.0, Math.Cos(h), Math.Sin(h), 0, 0, 13.0, out double tiltAbove, out double tiltOff);
        Check("tilted, the fitting is lower and off the axis by the lean",
            Math.Abs(tiltAbove - (13.0 * Math.Cos(2 * h) - 13.0)) < 1e-12 && Math.Abs(tiltOff - 13.0 * Math.Sin(2 * h)) < 1e-12, $"{tiltAbove} {tiltOff}");
        // THE CRADLE latches the pins' place (CatchAim.CradleAt): leaning 4 deg, a 12.83 m fitting stands 0.89 m across from the centre of mass.
        double h4 = 2.0 * Math.PI / 180.0;
        bool at = CatchAimRules.FittingAt(1.0, 2.0, -12.83, Math.Cos(h4), Math.Sin(h4), 0, 0, 12.83, out double fx, out double fy, out double fz);
        Check("the cradle's place is the fitting's, the lean across from the centre of mass",
            at && Math.Abs(fx - 1.0) < 1e-12 && Math.Abs(fy - (2.0 - 12.83 * Math.Sin(2 * h4))) < 1e-12 && Math.Abs(12.83 * Math.Sin(2 * h4) - 0.895) < 1e-3
            && Math.Abs(fz - (12.83 * Math.Cos(2 * h4) - 12.83)) < 1e-12, $"{fx} {fy} {fz}");
        CatchAimRules.FittingOffsets(1.0 - fx, 2.0 - fy, -12.83, Math.Cos(h4), Math.Sin(h4), 0, 0, 12.83, out _, out double sameOff);
        Check("the stall gate reads a ship still where it touched as on the cradle's centre", sameOff < 1e-12, $"{sameOff}");
        Check("no fitting place without a fitting height or a quaternion",
            !CatchAimRules.FittingAt(0, 0, 0, 1, 0, 0, 0, double.NaN, out _, out _, out _) && !CatchAimRules.FittingAt(0, 0, 0, 0, 0, 0, 0, 12.0, out _, out _, out _));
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
        BellyflopWingLineChecks();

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

    // THE WINGS ALONG THE CATCH'S LINE IN BELLYFLOP (CatchAimRules.BellyflopNoseHeading, BellyflopYawRef, TurnedHeading), checked against the geometry of a vertical
    // belly-first fall as bellyflop's model builds it (BellyflopModel.Axes at zero pitch and bank): the belly along the fall, the span belly x nose, and the yaw psi
    // turning the bearing about the fall, n = b cos psi + (f x b) sin psi.
    private static void BellyflopWingLineChecks()
    {
        const double deg = Math.PI / 180.0;
        // The 2026-11-29 catches: the bearing 44 deg (from the south-west), the rails north-south, the pins along the span (either sign of the belly).
        bool okE = CatchAimRules.BellyflopNoseHeading(0.0, 1.0, 0.0, 1.0, 44 * deg, out double noseE);
        bool okW = CatchAimRules.BellyflopNoseHeading(0.0, -1.0, 0.0, -1.0, 44 * deg, out double noseW);
        Check("a Starship coming in on 44 deg to north-south rails points its nose east, whichever way the belly and the lines are signed",
            okE && okW && Math.Abs(noseE) < 1e-12 && Math.Abs(noseW) < 1e-12, $"{noseE / deg} {noseW / deg}");
        double refE = CatchAimRules.BellyflopYawRef(44 * deg, noseE, 90 * deg);
        Check("its yaw reference is 44 deg off the bearing", Math.Abs(refE - 44 * deg) < 1e-12, $"{refE / deg}");
        Check("a vertical fitting or catch line gives no nose heading", !CatchAimRules.BellyflopNoseHeading(0.1, 0.1, 0.0, 1.0, 0.0, out _)
            && !CatchAimRules.BellyflopNoseHeading(0.0, 1.0, 0.1, 0.1, 0.0, out _) && !CatchAimRules.BellyflopNoseHeading(0.0, 1.0, 0.0, 1.0, double.NaN, out _));
        Check("no nose heading, no yaw reference (the nose along the bearing)", CatchAimRules.BellyflopYawRef(0.5, double.NaN, 90 * deg) == 0.0
            && CatchAimRules.BellyflopYawRef(double.NaN, 0.5, 90 * deg) == 0.0);
        // A catch bellyflop overflies prefers the heading toward the catch from the aim (open east: west, 180 deg): 136 deg from the bearing, held to the yaw limit.
        CatchAimRules.BellyflopNoseHeading(0.0, 1.0, 0.0, 1.0, Math.PI, out double noseOver);
        double refOver = CatchAimRules.BellyflopYawRef(44 * deg, noseOver, 90 * deg);
        Check("an overflown catch's nose points at the catch, its yaw held to the limit", Math.Abs(CatchAimRules.Wrap(noseOver - Math.PI)) < 1e-12 && Math.Abs(refOver + 90 * deg) < 1e-12,
            $"{noseOver / deg} {refOver / deg}");
        Check("every bearing, line and fitting lays the fitting line on the catch's line within a quarter turn of the bearing", AllWingLines(), wingLineWhy);

        // The touchdown plan's end heading (2 atan2(qz, qw)) once the nose has turned: in the 10:50 flight the pins (model +X) read -44 deg with the nose at 46; turned to east, -90,
        // the heading every plan of those flights ended at, and the one of the two the touchdown's choice (NearestLineYaw) then keeps.
        double turned = CatchAimRules.TurnedHeading(-44 * deg, 46 * deg, 0.0);
        Check("the heading once turned is the heading now plus the nose's turn left", Math.Abs(turned + 90 * deg) < 1e-12, $"{turned / deg}");
        Check("the touchdown end heading chosen from it is the same", Math.Abs(CatchAimRules.Wrap(CatchAimRules.NearestLineYaw(turned, Math.PI / 2) + 90 * deg)) < 1e-12);
        Check("no heading once turned without the headings", double.IsNaN(CatchAimRules.TurnedHeading(double.NaN, 0.0, 0.0)) && double.IsNaN(CatchAimRules.TurnedHeading(0.0, 0.0, double.NaN)));
        Check("a turn about the vertical moves 2 atan2(qz, qw) by the turn, whatever the attitude", YawShiftHolds(), yawShiftWhy);
        // The heading read off the pins themselves (CatchAimRules.BodyXHeading, model body +X): upright it is 2 atan2(qz, qw); belly first, banked, it stays the pins'
        // heading where 2 atan2(qz, qw) takes the bank in full; a turn about the vertical moves it by the turn.
        Check("the pins' heading is the touchdown plan's heading upright and belly first unbanked, and bank does not move it", BodyXHeadingHolds(), bodyXWhy);
        Check("no pins' heading with the pins near the vertical", double.IsNaN(CatchAimRules.BodyXHeading(Math.Cos(Math.PI / 4), 0.0, -Math.Sin(Math.PI / 4), 0.0))
            && double.IsNaN(CatchAimRules.BodyXHeading(0.0, 0.0, 0.0, 0.0)));
    }

    private static string wingLineWhy = "", yawShiftWhy = "", bodyXWhy = "";

    /// <summary>Hamilton product a x b, scalar first.</summary>
    private static (double W, double X, double Y, double Z) QMul((double W, double X, double Y, double Z) a, (double W, double X, double Y, double Z) b)
        => (a.W * b.W - a.X * b.X - a.Y * b.Y - a.Z * b.Z,
            a.W * b.X + a.X * b.W + a.Y * b.Z - a.Z * b.Y,
            a.W * b.Y - a.X * b.Z + a.Y * b.W + a.Z * b.X,
            a.W * b.Z + a.X * b.Y - a.Y * b.X + a.Z * b.W);

    private static (double W, double X, double Y, double Z) QAxis(double ax, double ay, double az, double angle)
        => (Math.Cos(0.5 * angle), ax * Math.Sin(0.5 * angle), ay * Math.Sin(0.5 * angle), az * Math.Sin(0.5 * angle));

    private static bool BodyXHeadingHolds()
    {
        const double deg = Math.PI / 180.0;
        for (double h = -170; h < 180; h += 29)
        {
            var up = QAxis(0, 0, 1, h * deg);
            double upright = CatchAimRules.BodyXHeading(up.W, up.X, up.Y, up.Z);
            double neg = CatchAimRules.BodyXHeading(-up.W, -up.X, -up.Y, -up.Z);
            if (Math.Abs(CatchAimRules.Wrap(upright - 2.0 * Math.Atan2(up.Z, up.W))) > 1e-9 || Math.Abs(CatchAimRules.Wrap(neg - upright)) > 1e-12)
            {
                bodyXWhy = $"upright at {h}: {upright / deg}";
                return false;
            }
            // Belly first: Rz(h) Rx(theta - 90), the nose (model z) pitched theta above the horizontal about the pins, then banked by beta about the nose.
            foreach (double theta in new[] { 0.0, 15.0, 36.0 })
            {
                var belly = QMul(up, QAxis(1, 0, 0, (theta - 90) * deg));
                double measure = 2.0 * Math.Atan2(belly.Z, belly.W);
                double pins = CatchAimRules.BodyXHeading(belly.W, belly.X, belly.Y, belly.Z);
                if (Math.Abs(CatchAimRules.Wrap(pins - h * deg)) > 1e-9 || Math.Abs(CatchAimRules.Wrap(measure - h * deg)) > 1e-9)
                {
                    bodyXWhy = $"belly first at {h}, pitch {theta}: pins {pins / deg}, 2 atan2 {measure / deg}";
                    return false;
                }
                foreach (double beta in new[] { -60.0, -20.0, 10.0, 45.0 })
                {
                    var banked = QMul(belly, QAxis(0, 0, 1, beta * deg));
                    double pinsB = CatchAimRules.BodyXHeading(banked.W, banked.X, banked.Y, banked.Z);
                    // The pins in the site frame, Rz(h) (cos b, sin b sin theta, -sin b cos theta): off h by atan(tan b sin theta), none flat; 2 atan2(qz, qw) off it by b.
                    double expect = h * deg + Math.Atan(Math.Tan(beta * deg) * Math.Sin(theta * deg));
                    double measureB = 2.0 * Math.Atan2(banked.Z, banked.W);
                    if (Math.Abs(CatchAimRules.Wrap(pinsB - expect)) > 1e-9 || Math.Abs(CatchAimRules.Wrap(measureB - h * deg - beta * deg)) > 1e-9)
                    {
                        bodyXWhy = $"banked at {h}, pitch {theta}, bank {beta}: pins {pinsB / deg} against {expect / deg}, 2 atan2 {measureB / deg}";
                        return false;
                    }
                    // A turn about the vertical moves it by the turn.
                    var turned = QMul(QAxis(0, 0, 1, 50 * deg), banked);
                    double pinsT = CatchAimRules.BodyXHeading(turned.W, turned.X, turned.Y, turned.Z);
                    if (Math.Abs(CatchAimRules.Wrap(pinsT - pinsB - 50 * deg)) > 1e-9)
                    {
                        bodyXWhy = $"turned at {h}, pitch {theta}, bank {beta}: {pinsT / deg} from {pinsB / deg}";
                        return false;
                    }
                }
            }
        }
        return true;
    }

    private static bool AllWingLines()
    {
        const double deg = Math.PI / 180.0;
        for (double bearing = -175; bearing < 180; bearing += 23)
            for (double catchHdg = -170; catchHdg < 180; catchHdg += 31)
                for (double phi = -160; phi < 180; phi += 37)
                {
                    double b = bearing * deg, c = catchHdg * deg, p = phi * deg;
                    if (!CatchAimRules.BellyflopNoseHeading(Math.Cos(p), Math.Sin(p), Math.Cos(c), Math.Sin(c), b, out double nose))
                    {
                        wingLineWhy = $"none at bearing {bearing} line {catchHdg} phi {phi}";
                        return false;
                    }
                    double yaw = CatchAimRules.BellyflopYawRef(b, nose, 90 * deg);
                    // The model's nose at that yaw, falling vertically: n = b cos psi + (f x b) sin psi, f = (0, 0, -1), so f x b = (by, -bx, 0).
                    double bx = Math.Cos(b), by = Math.Sin(b);
                    double nx = bx * Math.Cos(yaw) + by * Math.Sin(yaw), ny = by * Math.Cos(yaw) - bx * Math.Sin(yaw);
                    // The span, belly x nose with the belly down: (ny, -nx, 0). The fitting line cos(phi) nose + sin(phi) span.
                    double lx = Math.Cos(p) * nx + Math.Sin(p) * ny, ly = Math.Cos(p) * ny - Math.Sin(p) * nx;
                    double offLine = Math.Abs(Math.Sin(Math.Atan2(ly, lx) - c));
                    double noseOff = Math.Abs(CatchAimRules.Wrap(Math.Atan2(ny, nx) - nose));
                    if (offLine > 1e-9 || noseOff > 1e-9 || Math.Abs(yaw) > 90 * deg + 1e-9)
                    {
                        wingLineWhy = $"bearing {bearing} line {catchHdg} phi {phi}: off the line {offLine}, nose off {noseOff}, yaw {yaw / deg}";
                        return false;
                    }
                }
        return true;
    }

    private static bool YawShiftHolds()
    {
        var rng = new Random(7);
        for (int i = 0; i < 200; i++)
        {
            double w = rng.NextDouble() - 0.5, x = rng.NextDouble() - 0.5, y = rng.NextDouble() - 0.5, z = rng.NextDouble() - 0.5;
            double m = Math.Sqrt(w * w + x * x + y * y + z * z);
            (w, x, y, z) = (w / m, x / m, y / m, z / m);
            double turn = (rng.NextDouble() - 0.5) * 2.0 * Math.PI;
            // (cos t/2, 0, 0, sin t/2) x q, Hamilton.
            double c = Math.Cos(0.5 * turn), s = Math.Sin(0.5 * turn);
            double w2 = c * w - s * z, z2 = c * z + s * w;
            double shift = CatchAimRules.Wrap(2.0 * Math.Atan2(z2, w2) - 2.0 * Math.Atan2(z, w) - turn);
            if (Math.Abs(shift) > 1e-9)
            {
                yawShiftWhy = $"off by {shift}";
                return false;
            }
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
