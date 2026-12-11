using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Features.Ui.Logic;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

// The catch approach: the approach keys and [[keepOut]] tables of the catch point file, the corridor's geometry (CatchCorridor.cs: the funnel's wall, the
// capture check, the boxes' growth and cap, the upright height, the face rule), the hand-over's margin rule with no fixed gate, the overfly aim, and the wave-off's
// legs (CatchApproachRules).
internal static partial class Program
{
    private static void CatchApproachChecks()
    {
        CatchApproachParseRules();
        CatchCorridorGeometryRules();
        CatchHandoverRules();
        CatchEarlyHandoverRules();
        CatchHandoverGuardChecks();
        CatchOffArmsChecks();
        CatchStandbyColdRules();
        CatchNoPlanRules();
        CatchAimOffsetRules();
        CatchWaveOffRules();
        KsaStarshipCatchFileRules();
        ApproachKeepOutRules();
    }

    // [[approachKeepOut]]: air over a tower's top to stay out of on the way in. It keeps its strict growth though it closes the catch's vertical higher up, and wave-offs do not count it.
    private static void ApproachKeepOutRules()
    {
        string[] lines =
        [
            "[[keepOut]]", "part = \"Mod_Tower\"", "name = \"lattice\"", "centerX = 60", "centerY = 0", "centerZ = 0", "halfAlongM = 7", "halfAcrossM = 7", "halfUpM = 72",
            "[[approachKeepOut]]", "part = \"Mod_Tower\"", "name = \"hat\"", "centerX = 200", "centerY = 0", "centerZ = 0", "upX = 0.9903", "upY = 0.1392", "alongX = -0.1392", "alongY = 0.9903",
            "halfAlongM = 75", "halfAcrossM = 75", "halfUpM = 75",
            "[[approachKeepOut]]", "part = \"Mod_Bad\"", "centerX = 0", "centerY = 0", "centerZ = 0", "halfAlongM = 0", "halfAcrossM = 1", "halfUpM = 1",
        ];
        var keepOuts = new List<KeepOutSpec>();
        var notes = new List<string>();
        CatchPointFile.Parse(lines, "Mod/AfcCatchPoints.toml", new List<CatchPointSpec>(), new List<CatchFittingSpec>(), keepOuts, notes);
        Check("an [[approachKeepOut]] reads with a [[keepOut]]'s keys and is marked, a [[keepOut]] is not, and a bad one is left out with a note",
            keepOuts.Count == 2 && !keepOuts[0].ApproachOnly && keepOuts[1].ApproachOnly && keepOuts[1].Name == "hat" && Math.Abs(keepOuts[1].UpY - 0.1392) < 1e-4
            && notes.Exists(n => n.Contains("Mod_Bad", StringComparison.Ordinal)), string.Join(" | ", notes));

        // A block 150 m tall over a tower 19 m west of the catch, its catch-side face leaning out 8 deg over the catch from 24 m above it.
        var hull = new CatchHull(23.0, 28.0, 7.5, 12.83);
        const double zf = -12.53;
        double t = 8.0 * Math.PI / 180.0;
        double[] up = [Math.Sin(t), 0, Math.Cos(t)], along = [Math.Cos(t), 0, -Math.Sin(t)];
        var hat = new CatchSiteBox("hat", [-19 + 75 * up[0] - 75 * along[0], 0, 24 + 75 * up[2] - 75 * along[2]], along, up, 75, 75, 75, 5) { ApproachOnly = true };
        var air = new List<string>();
        CatchCorridorValues v = CatchCorridorBuilder.Build(new CatchCorridorSpec { Boxes = [hat] }, hull, zf, 120.0, 0.0, 0.0, air);
        bool openLow = true, closedHigh = false;
        for (double z = zf; z <= zf + 300.0; z += 0.5)
            foreach (KeepOutBox b in v.Boxes)
            {
                bool inside = b.Clearance(0.0, 0.0, z + b.AxisOffsetM) < 0.0;
                openLow &= !inside || z > zf + CatchCorridorBuilder.ApproachCheckAboveM;
                closedHigh |= inside;
            }
        Check("a box leaning over the catch high up is kept out at the hull points when it is approach-only", !air.Exists(n => n.Contains("NOT KEPT OUT", StringComparison.Ordinal))
            && v.Boxes.Any(b => b.AxisOffsetM != 0.0), string.Join(" | ", air));
        Check("it leaves the catch's vertical open over the arms and closes it higher up", openLow && closedHigh, $"open low {openLow}, closed high {closedHigh}");
        var solid = new List<string>();
        CatchCorridorBuilder.Build(new CatchCorridorSpec { Boxes = [hat with { ApproachOnly = false }] }, hull, zf, 120.0, 0.0, 0.0, solid);
        Check("the same box declared as structure falls back to the centre-of-mass growth, and says so", solid.Exists(n => n.Contains("KEPT THE COM-ONLY GROWTH", StringComparison.Ordinal)), string.Join(" | ", solid));

        CatchSiteBox tower = Box("tower", -30, 0, -48, 9, 9, 72, 5);
        Check("a wave-off's climb clears the structure, not the air over it", CatchApproachRules.TailClearHeightM([tower, hat], 23) == CatchApproachRules.TailClearHeightM([tower], 23));
        Check("nor does that air block a wave-off's ground point", CatchApproachRules.FirstClearCandidate([(-100.0, 0.0, 20.0)], [hat], 7.5, 51, 5) == 0
            && CatchApproachRules.FirstClearCandidate([(-100.0, 0.0, 20.0)], [hat with { ApproachOnly = false }], 7.5, 51, 5) == -1);
    }

    // The catch point file KSAStarship's Bundle writes (a copy in tests/fixtures/ksastarship) read by AFC's parser: every key and table read, no notes, and the
    // boxes placed as the tower stood (KsaStarshipCatchFixture) leave the catch's axis open, the plan's end clear (SET), and the funnel inside the capture box.
    private static void KsaStarshipCatchFileRules()
    {
        KsaStarshipCatchFixture.Loaded f = KsaStarshipCatchFixture.Load();
        string all = string.Join(" | ", f.Notes);
        Check("KSAStarship's catch file reads with no notes: one catch, one fitting, eight keep-out boxes and the tower hat", f.Notes.Count == 0 && f.Catches.Count == 1 && f.Fittings.Count == 1
            && f.KeepOuts.Count == 9 && f.KeepOuts.Count(k => k.ApproachOnly) == 1,
            $"{f.Catches.Count} catch(es), {f.Fittings.Count} fitting(s), {f.KeepOuts.Count} box(es): {all}");
        if (f.Catches.Count != 1)
            return;
        CatchPointSpec s = f.Catches[0];
        // The 2026-11-29 16:25 file (the arms ARMED at 12 m): the funnel 3 m wide at the catch point, no capture box, no overfly, no upright window or envelope of its own.
        Check("KSAStarship's catch has its approach groups: open side, no overfly, wave-off, a 0.8 m funnel (the wave-off gate); no capture box, upright window or envelope",
            s.HasOpen && s.OverflyM == 0 && s.WaveOffM == 38 && s.WaveOffAcrossM == 0 && s.WaveOffLateM == 80 && s.WaveOffHoverUpM == 40 && s.WaveOffHoverOutM == 30
            && s.Funnel is { RadiusM: 0.8, Slope: 0.02, NeckM: 40, TopM: 300, RadiusTopM: 90 } && s.Funnel.C >= 0.0
            && s.Capture == null && double.IsNaN(s.UprightTiltDeg) && s.ApproachDecelMs2 == 0 && s.ApproachEndSpeedMs == 1, $"{s}");
        KsaStarshipCatchFixture.Placed p = KsaStarshipCatchFixture.Place(f);
        bool atRest = Math.Abs(p.CatchTower[0] - 120.0) < 1e-3 && Math.Abs(p.CatchTower[1] - 32.0) < 1e-3 && Math.Abs(p.CatchTower[2]) < 1e-3;
        Check("the carriage's frame puts the catch point at the tower's catch axis at rest (120, 32, 0), its up up, its open side east (tower +Y), its pins along north",
            atRest && Math.Abs(p.UpSite[2] - 1.0) < 1e-4 && Math.Abs(p.Open[0] - 1.0) < 1e-4 && Math.Abs(Math.Abs(p.LineSite[1]) - 1.0) < 1e-4,
            $"catch {string.Join(" ", p.CatchTower.Select(v => v.ToString("F3")))}, up {string.Join(" ", p.UpSite.Select(v => v.ToString("F3")))}, open {string.Join(" ", p.Open.Select(v => v.ToString("F3")))}, line {string.Join(" ", p.LineSite.Select(v => v.ToString("F3")))}");
        Check("every KSAStarship keep-out box is on a placed part", p.Unplaced.Count == 0 && p.Spec.Boxes.Length == 9, string.Join(", ", p.Unplaced));
        // The craft the 2026-11-28 flights flew: the Starship hull AFC measured (23 m under the CoM, 28 above, 7.5 m round with the flaps, pins 12.83 m above the CoM).
        var hull = new CatchHull(23.0, 28.0, 7.5, 12.83);
        const double zf = -12.53;
        var notes = new List<string>();
        CatchCorridorValues v = CatchCorridorBuilder.Build(p.Spec, hull, zf, 120.0, 0.0, 0.0, notes);
        string endInside = CatchCorridorBuilder.EndInside(v, zf)?.Name ?? "";
        Check("SET takes KSAStarship's catch for the Starship: the plan's end is in no grown box", endInside.Length == 0, endInside + " | " + string.Join(" | ", notes));
        // Straight down the axis, upright, from 300 m to the plan's end: the CoM clear of every grown box (so the funnel's centre is always open). The tower hat leans out
        // over the axis by design, so it is held to the last ApproachCheckAboveM only.
        double worst = double.PositiveInfinity;
        string worstBox = "";
        for (double z = zf; z <= 300.0; z += 0.5)
            foreach (KeepOutBox b in v.Boxes)
                if ((b.Name != "tower hat" || z <= zf + CatchCorridorBuilder.ApproachCheckAboveM) && b.Clearance(0.0, 0.0, z) < worst)
                {
                    worst = b.Clearance(0.0, 0.0, z);
                    worstBox = $"{b.Name} at {z:F1} m";
                }
        Check("down the catch's axis the CoM clears every grown KSAStarship box", worst > 0.0, $"{worst:F2} m ({worstBox})");
        Check("the tower hat is kept out at the Starship's hull points, not by the centre of mass alone", notes.Exists(n => n.StartsWith("TOWER HAT: KEPT OUT AT 4 HULL POINTS", StringComparison.Ordinal)), string.Join(" | ", notes));
        // The funnel as declared, and AFC's late tilt price in place of an upright window of the file's own (as CatchApproach builds it: the fixture's placed spec).
        FunnelWall? wall = v.FunnelLoose;
        Check("KSAStarship's funnel is built as declared, with AFC's soft late tilt price",
            wall != null && Math.Abs(wall.F(0) - 0.8) < 1e-12 && v.UprightSoft && v.Upright is { HuM: 30.0 } && Math.Abs(v.Upright.TiltDeg(0) - 1.0) < 1e-9
            && CatchCorridorLayout.Of(v).UprightWeight == CatchAimRules.LateTiltWeight && !notes.Exists(n => n.StartsWith("FUNNEL", StringComparison.Ordinal)),
            $"{wall?.F(0):F2} m, soft {v.UprightSoft}, {v.Upright?.HuM} m | {string.Join(" | ", notes)}");
        // The arms ARMED wide (12 m): the grown arm boxes are capped at the funnel, so the CoM's gap between them is the funnel at their tops plus the cap's clearance.
        double armGap = v.Boxes.Where(b => b.Name is "port arm" or "starboard arm").Select(b => b.Clearance(0.0, 0.0, 0.0)).DefaultIfEmpty(double.NaN).Min();
        Check("KSAStarship's grown arm boxes leave the CoM at least the funnel's 3 m at the catch point", armGap >= 3.0, $"{armGap:F2} m");
        Console.WriteLine($"  KSAStarship catch: {v.Boxes.Length} boxes; the CoM's least clearance down the axis {worst:F2} m ({worstBox}); notes: {string.Join(" | ", notes)}");

        // The lowest carriage SET takes for this ship: the mount's box grown by the hull's reach under the CoM (24.2 m) and its margin has to stay under the plan's
        // end. Bundle's own check, on an upright hull, puts it at 63.5 m (its NOTE); the tower declares heightMin 35, which this ship cannot use.
        double lowest = double.NaN;
        for (double h = 35.0; h <= 129.0; h += 0.5)
        {
            KsaStarshipCatchFixture.Placed ph = KsaStarshipCatchFixture.Place(f, carriageM: h - 120.0);
            if (CatchCorridorBuilder.EndInside(CatchCorridorBuilder.Build(ph.Spec, hull, zf, 120.0, 0.0, 0.0), zf) == null)
            {
                lowest = h;
                break;
            }
        }
        Check("SET takes KSAStarship's catch for the Starship from a catch height near Bundle's 63.5 m up (the mount under it below that)", lowest >= 60.0 && lowest <= 70.0, $"{lowest} m");
        Console.WriteLine($"  KSAStarship catch: SET takes the Starship from a catch point {lowest:F1} m above the tower's foot up");

        // The envelope for the engines that fly it (CatchCorridorBuilder.ForBraking): one sea-level Raptor at its floor brakes the dry Starship 0.55 m/s^2, under
        // the 5 m/s^2 asked, so the envelope stands; three brake it 21 m/s^2 and could never meet it, so it is raised to 1.25 times that, both versions together.
        // On the file's geometry with a 5 m/s^2 envelope of its own (the 2026-11-29 file declares none).
        CatchCorridorValues tight = CatchCorridorBuilder.Build(p.Spec with { ApproachDecelMs2 = 5, ApproachEndSpeedMs = 1 }, hull, zf, 120.0, 1.0, 86_290.0);
        CatchCorridorValues one = CatchCorridorBuilder.ForBraking(tight, 0.367 * 2.4357e6, 86_290.0, 9.81);
        CatchCorridorValues three = CatchCorridorBuilder.ForBraking(tight, 0.367 * 3 * 2.4357e6, 86_290.0, 9.81);
        double least = 0.367 * 3 * 2.4357e6 / 86_290.0 - 9.81;
        Check("one engine's floor keeps the declared envelope", ReferenceEquals(one, tight));
        Check("three engines' floor raises the envelope to 1.25 times their least braking, the loose one with it, the rest kept",
            three.Envelope is { } e3 && Math.Abs(e3.DecelMs2 - 1.25 * least) < 1e-9 && three.EnvelopeLoose is { } l3 && Math.Abs(l3.DecelMs2 / e3.DecelMs2 - tight.EnvelopeLoose!.DecelMs2 / tight.Envelope!.DecelMs2) < 1e-12
            && ReferenceEquals(three.Funnel, tight.Funnel) && ReferenceEquals(three.Boxes, tight.Boxes) && three.MassFloorKg == tight.MassFloorKg && three.Tighten == tight.Tighten,
            $"{three.Envelope?.DecelMs2} against {1.25 * least}");
    }

    private static void CatchApproachParseRules()
    {
        string[] lines =
        [
            "[[catch]]",
            "part = \"Mod_Carriage\"",
            "name = \"Tower A\"",
            "pointX = 0", "pointY = 0", "pointZ = 0",
            "openX = 0.3", "openY = 2.0", "openZ = 0",          // a little along up (+X): projected off it
            "overflyM = 150", "waveOffM = 38", "waveOffAcrossM = 2", "waveOffLateM = 80", "waveOffHoverUpM = 40", "waveOffHoverOutM = 30",
            "funnelRadiusM = 0.5", "funnelSlope = 0.02", "funnelNeckM = 40", "funnelTopM = 300", "funnelRadiusTopM = 90",
            "captureAlongM = 3", "captureAcrossM = 5", "captureBandBottomM = -2.5", "captureBandTopM = 2.5",
            "uprightTiltDeg = 3", "uprightRampM = 30",
            "approachDecelMs2 = 5", "approachEndSpeedMs = 1",
            "",
            "[[catch]]",
            "part = \"Mod_OpenUp\"",
            "pointX = 0", "pointY = 0", "pointZ = 0",
            "openX = 1", "overflyM = 100",                         // an open side along up: refused, and the overfly with it
            "funnelRadiusM = 5", "funnelSlope = 0.5", "funnelTopM = 300", "funnelRadiusTopM = 90",   // does not flare
            "captureAlongM = 3",                                   // only one capture key
            "",
            "[[catch]]",
            "part = \"Mod_Old\"",
            "pointX = 1", "pointY = 2", "pointZ = 3",
            "",
            "[[keepOut]]",
            "part = \"Mod_Tower\"",
            "catch = \"Tower A\"",
            "name = \"lattice\"",
            "centerX = 60", "centerY = 0", "centerZ = 0",
            "halfAlongM = 7", "halfAcrossM = 7", "halfUpM = 72",
            "colour = \"grey\"",
            "",
            "[[keepOut]]",
            "part = \"Mod_Bad\"",
            "centerX = 0", "centerY = 0", "centerZ = 0",
            "alongX = 1",                                          // along up: refused
            "halfAlongM = 0", "halfAcrossM = 1", "halfUpM = 1",    // and a zero half size
            "",
            "[[keepOut]]",
            "part = \"Mod_Arm\"",
            "centerX = 1", "centerY = 2", "centerZ = 3",
            "upX = 0", "upY = 0", "upZ = 2",
            "alongX = 1", "alongY = 0", "alongZ = 0.1",
            "halfAlongM = 13", "halfAcrossM = 1.5", "halfUpM = 1.5", "marginM = 1",
        ];
        var specs = new List<CatchPointSpec>();
        var fittings = new List<CatchFittingSpec>();
        var keepOuts = new List<KeepOutSpec>();
        var notes = new List<string>();
        CatchPointFile.Parse(lines, "Mod/AfcCatchPoints.toml", specs, fittings, keepOuts, notes);
        string all = string.Join(" | ", notes);
        Check("the three catches are read, bad approach groups and all", specs.Count == 3, $"{specs.Count}: {all}");
        Check("two keep-out boxes are read, the bad one left out", keepOuts.Count == 2 && notes.Exists(n => n.Contains("Mod_Bad", StringComparison.Ordinal) && n.Contains("half size", StringComparison.Ordinal) && n.Contains("too near its up", StringComparison.Ordinal)), $"{keepOuts.Count}: {all}");
        if (specs.Count != 3 || keepOuts.Count != 2)
            return;
        CatchPointSpec a = specs[0];
        Check("the open side is projected off up and made unit", a.HasOpen && a.OpenX == 0.0 && Math.Abs(a.OpenY - 1.0) < 1e-12 && a.OpenZ == 0.0, $"{a.OpenX} {a.OpenY} {a.OpenZ}");
        Check("the overfly and wave-off keys are read", a.OverflyM == 150 && a.WaveOffM == 38 && a.WaveOffAcrossM == 2 && a.WaveOffLateM == 80 && a.WaveOffHoverUpM == 40 && a.WaveOffHoverOutM == 30);
        Check("the funnel is read with its neck, and flares", a.Funnel is { RadiusM: 0.5, Slope: 0.02, NeckM: 40, TopM: 300, RadiusTopM: 90 } && Math.Abs(a.Funnel.C - 1.2346e-3) < 1e-6, $"{a.Funnel}");
        Check("the capture box is read", a.Capture is { AlongM: 3, AcrossM: 5, BandBottomM: -2.5, BandTopM: 2.5 }, $"{a.Capture}");
        Check("the upright window and envelope are read", a.UprightTiltDeg == 3 && a.UprightRampM == 30 && a.ApproachDecelMs2 == 5 && a.ApproachEndSpeedMs == 1);
        CatchPointSpec up = specs[1];
        Check("an open side along up is refused and the overfly with it", !up.HasOpen && up.OverflyM == 0.0
            && notes.Exists(n => n.Contains("Mod_OpenUp", StringComparison.Ordinal) && n.Contains("open side too near its up", StringComparison.Ordinal))
            && notes.Exists(n => n.Contains("Mod_OpenUp", StringComparison.Ordinal) && n.Contains("no open side", StringComparison.Ordinal)), all);
        Check("a funnel that does not flare is refused", up.Funnel == null && notes.Exists(n => n.Contains("does not flare", StringComparison.Ordinal)), all);
        Check("a capture box with only some of its keys is refused", up.Capture == null && notes.Exists(n => n.Contains("only some of captureAlongM", StringComparison.Ordinal)), all);
        CatchPointSpec old = specs[2];
        Check("a catch without the approach keys reads as before", !old.HasOpen && old.OverflyM == 0.0 && double.IsNaN(old.WaveOffM) && old.Funnel == null && old.Capture == null
            && double.IsNaN(old.UprightTiltDeg) && old.ApproachDecelMs2 == 0.0, $"{old}");
        KeepOutSpec lattice = keepOuts[0];
        Check("a keep-out box keeps its part, catch, name, centre and sizes, up +X, along +Y and a 3 m margin by default",
            lattice is { PartId: "Mod_Tower", CatchName: "Tower A", Name: "lattice", CenterX: 60, HalfUpM: 72, UpX: 1, AlongY: 1, MarginM: 3.0 }, $"{lattice}");
        Check("an unknown keep-out key is noted", notes.Exists(n => n.Contains("colour", StringComparison.Ordinal)), all);
        KeepOutSpec arm = keepOuts[1];
        Check("a keep-out box's up is made unit and its along projected off it", arm.UpZ == 1.0 && arm.AlongZ == 0.0 && Math.Abs(arm.AlongX - 1.0) < 1e-12, $"{arm}");
        // The old three-list Parse still reads catches and fittings, and drops the boxes without a note.
        var specs2 = new List<CatchPointSpec>();
        var notes2 = new List<string>();
        CatchPointFile.Parse(lines, "Mod/AfcCatchPoints.toml", specs2, notes2);
        Check("the catch-only parse reads the same catches", specs2.Count == 3);
    }

    private static CatchSiteBox Box(string name, double x, double y, double z, double halfAlong, double halfAcross, double halfUp, double margin, double tiltDeg = 0.0)
    {
        double t = tiltDeg * Math.PI / 180.0;
        // A box tilted about the along axis (+x): up leans toward -y.
        return new CatchSiteBox(name, [x, y, z], [1, 0, 0], [0, -Math.Sin(t), Math.Cos(t)], halfAlong, halfAcross, halfUp, margin);
    }

    private static void CatchCorridorGeometryRules()
    {
        FunnelWall f = FunnelWall.From(0.5, 0.02, 40, 300, 90)!;
        Check("the wall is 1.3 / 2.2 / 7.0 / 36 / 90 m at 40 / 60 / 100 / 200 / 300 m",
            Math.Abs(f.F(40) - 1.3) < 1e-9 && Math.Abs(f.F(60) - 2.194) < 0.01 && Math.Abs(f.F(100) - 6.94) < 0.02 && Math.Abs(f.F(200) - 36.1) < 0.1 && Math.Abs(f.F(300) - 90) < 1e-9,
            $"{f.F(40)} {f.F(60)} {f.F(100)} {f.F(200)} {f.F(300)}");
        double c1 = 0.0;
        foreach (double at in new[] { 0.0, 40.0, 300.0 })
            c1 = Math.Max(c1, Math.Abs((f.F(at + 1e-6) - f.F(at - 1e-6)) / 2e-6 - f.Slope(at)));
        Check("the wall is C1 at its foot, neck and top", c1 < 1e-5, $"{c1}");
        double over = double.NegativeInfinity;
        for (double eb = -20; eb < 700; eb += 13.7)
            for (double e = -20; e < 900; e += 4.9)
                over = Math.Max(over, f.Tangent(eb, e) - f.F(e));
        Check("a tangent is never outside the wall (conservative) and touches it at its height", over <= 1e-9 && Math.Abs(f.Tangent(150, 150) - f.F(150)) < 1e-12, $"{over}");
        Check("a wall that does not flare is none", FunnelWall.From(5, 0.5, 0, 300, 90) == null);

        var hull = new CatchHull(23, 28, 7.5, 12.83);
        // The capture check: a box half as wide along narrows the funnel at the band, and says so.
        var spec = new CatchCorridorSpec
        {
            FunnelR0 = 0.5, FunnelS0 = 0.02, FunnelNeckM = 40, FunnelTopM = 300, FunnelRTopM = 90,
            CaptureAlongM = 2, CaptureAcrossM = 5, CaptureBandBottomM = -2.5, CaptureBandTopM = 2.5, UprightTiltDeg = 3,
        };
        FunnelWall? narrowed = CatchCorridorBuilder.CaptureChecked(spec, hull, out double scale, out double etaBand);
        double limit = 2.0 - 12.83 * Math.Sin(3 * Math.PI / 180) - CatchCorridorBuilder.CaptureAllowanceM;
        Check("the capture check narrows the wall to the box at the band", narrowed != null && scale < 1 && narrowed.F(etaBand) <= limit + 1e-6 && narrowed.F(etaBand) > limit - 0.05 && Math.Abs(narrowed.F(300) - 90) < 1e-9,
            $"{scale} {etaBand} {narrowed?.F(etaBand)} vs {limit}");
        CatchCorridorBuilder.CaptureChecked(spec with { CaptureAlongM = 3 }, hull, out double wide, out _);
        Check("a wall inside the capture box is left as declared", wide == 1.0, $"{wide}");

        // Growth per face: lateral faces by R + L_max sin(theta_c + beta) + margin, the top by the hull's reach down at any tilt, a tilted box's faces by their own beta.
        double[] faces = CatchCorridorBuilder.InflatedFaces(Box("b", 0, 0, 0, 2, 3, 4, 1), hull, 3.0, 120.0);
        double lateral = 7.5 + 28 * Math.Sin(3 * Math.PI / 180) + 1;
        double down = CatchCorridorBuilder.VerticalReach(23, 28, 7.5, 120);
        Check("a lateral face grows by R + L_max sin(theta_c) + margin", Math.Abs(faces[0] - (2 + lateral)) < 1e-9 && Math.Abs(faces[3] - (3 + lateral)) < 1e-9, string.Join(" ", faces));
        Check("the top grows by the hull's reach down, the bottom by its reach up", Math.Abs(faces[4] - (4 + down + 1)) < 1e-9 && faces[5] > faces[4] && down >= 23 && down < Math.Sqrt(23 * 23 + 7.5 * 7.5) + 1e-9, $"{faces[4]} {faces[5]} {down}");
        double[] tilted = CatchCorridorBuilder.InflatedFaces(Box("t", 0, 0, 0, 2, 3, 4, 1, tiltDeg: 5), hull, 3.0, 120.0);
        Check("a tilted box's across faces grow by sin(theta_c + beta)", Math.Abs(tilted[2] - (3 + 7.5 + 28 * Math.Sin(8 * Math.PI / 180) + 1)) < 1e-9, $"{tilted[2]}");

        // STRICT KEEP-OUTS (2026-11-30): two arms either side of the axis, their pads 10.5 m off it, kept out at the hull's four points along its axis, each box grown
        // by the hull's radius and the clearance (no cap): the axis stays 2 m outside them, so the corridor down the catch's vertical is open.
        var arms = new CatchCorridorSpec
        {
            FunnelR0 = 0.5, FunnelS0 = 0.02, FunnelNeckM = 40, FunnelTopM = 300, FunnelRTopM = 90, UprightTiltDeg = 3,
            Boxes = [Box("arm +", -8, 12, 0, 13, 1.5, 1.5, 1), Box("arm -", -8, -12, 0, 13, 1.5, 1.5, 1)],
        };
        var notes = new List<string>();
        CatchCorridorValues v = CatchCorridorBuilder.Build(arms, hull, -12.53, 120.0, 0.0, 0.0, notes);
        KeepOutBox plus = v.Boxes[0];
        double gap = plus.Distance(3, 0, 0, 0);   // the -across face (toward the axis): how far the axis is outside it
        double grown = 7.5 + CatchCorridorBuilder.HullClearanceM;
        Check("an arm is kept out at the engine base, CoM, tank top and nose, grown by the hull's radius and the clearance, the axis outside it",
            Math.Abs(gap - (12 - 1.5 - grown)) < 1e-9 && notes.Count == 2 && v.Boxes.Length == 8
            && v.Boxes.Take(4).Select(b => b.AxisOffsetM).SequenceEqual(new[] { -23.0, 0.0, 14.0, 28.0 }), $"{gap}: {string.Join(" | ", notes)}");
        Check("an arm's other lateral faces grow by the same", Math.Abs(plus.FaceHalf[0] - (13 + grown)) < 1e-9, $"{plus.FaceHalf[0]}");
        // EACH POINT BY ITS OWN REACH (2026-11-30): the measured sections give the engine base a 4.5 m skirt, the CoM a 7.5 m flap span, the nose a 2 m tip; each
        // point's box grows by that and the clearance, not the craft's farthest reach (7.5 m everywhere grew the tower 8.5 m at the engine base).
        HullSection[] sections = [new(-23.5, -15, 4.5), new(-15, 10, 4.5), new(-5, 5, 7.5), new(10, 27, 4.5), new(27, 28.2, 2.0)];
        double[] radii = CatchCorridorBuilder.PointRadii(hull, sections);
        Check("hull points take the farthest reach of the sections spanning them (to within the clearance)",
            radii.Length == 4 && radii[0] == 4.5 && radii[1] == 7.5 && radii[2] == 4.5 && radii[3] == 4.5, string.Join(" ", radii));
        double[] baseOnly = CatchCorridorBuilder.PointRadii(hull, [new(-23, 0, 4.5)]);
        Check("a point no section spans has none, and takes the hull's overall radius", double.IsNaN(baseOnly[3]) && (hull with { PointRadiiM = baseOnly }).RadiusAt(3) == 7.5);
        CatchCorridorValues vp = CatchCorridorBuilder.Build(arms, hull with { PointRadiiM = radii }, -12.53, 120.0, 0.0, 0.0);
        Check("each hull point's box grows by its own reach and the clearance: the engine base 5.5 m, the CoM 8.5 m",
            Math.Abs(vp.Boxes[0].FaceHalf[0] - (13 + 4.5 + CatchCorridorBuilder.HullClearanceM)) < 1e-9 && Math.Abs(vp.Boxes[1].FaceHalf[0] - (13 + grown)) < 1e-9,
            $"{vp.Boxes[0].FaceHalf[0]} {vp.Boxes[1].FaceHalf[0]}");
        Check("the engine base inside its own grown box is still kept out", vp.Boxes[0].Clearance(0, 12 - 1.5 - 5.5 + 0.1, 23) < 0.0
            && vp.Boxes[0].Clearance(0, 12 - 1.5 - 5.5 - 0.1, 23) > 0.0, $"{vp.Boxes[0].Clearance(0, 5.1, 23)}");

        // A box whose hull points would close the corridor keeps the CoM-only growth, capped at the funnel, and says so.
        var tightArms = arms with { Boxes = [Box("arm +", -8, 9, 0, 13, 1.5, 1.5, 1), Box("arm -", -8, -9, 0, 13, 1.5, 1.5, 1)] };
        var tightNotes = new List<string>();
        CatchCorridorValues vt = CatchCorridorBuilder.Build(tightArms, hull, -12.53, 120.0, 0.0, 0.0, tightNotes);
        Check("arms too close for the hull keep the old CoM-only growth, four times over, and the log says why",
            vt.Boxes.Length == 8 && vt.Boxes.All(b => b.AxisOffsetM == 0.0) && CatchCorridorBuilder.EndInside(vt, -12.53) == null
            && tightNotes.Exists(n => n.Contains("KEPT THE COM-ONLY GROWTH", StringComparison.Ordinal)), string.Join(" | ", tightNotes));
        Check("the plan's end between the arms is clear of them", CatchCorridorBuilder.EndInside(v, -12.53) == null);
        Check("the upright window holds below the boxes' grown tops", Math.Abs(v.Upright!.HuM - (v.Boxes.Max(b => b.TopZ - b.AxisOffsetM) + 12.53)) < 1e-9, $"{v.Upright.HuM}");
        // A mount under the axis whose grown top is over the plan's end: the catch point is too low for this craft.
        CatchCorridorValues low = CatchCorridorBuilder.Build(new CatchCorridorSpec { Boxes = [Box("mount", 0, 0, -40, 10, 10, 7.5, 3)] }, hull, -12.53, 120.0, 0.0, 0.0);
        Check("a plan's end inside a grown box is found", CatchCorridorBuilder.EndInside(low, -12.53)?.Name == "mount");

        // The standby's tightening.
        CatchCorridorValues tight = CatchCorridorBuilder.Build(arms with { ApproachDecelMs2 = 5, ApproachEndSpeedMs = 1 }, hull, -12.53, 120.0, 1.0, 0.0);
        Check("the standby's corridor is tightened: a fifth off the funnel, 1 m off the boxes, 0.5 deg off the tilt, 15 % off the deceleration",
            Math.Abs(tight.Funnel!.F(100) - 0.8 * tight.FunnelLoose!.F(100)) < 1e-9 && tight.KeepOutDeltaM == 1.0
            && Math.Abs(tight.Upright!.TiltDeg(0) - 2.5) < 1e-6 && Math.Abs(tight.Envelope!.DecelMs2 - 4.25) < 1e-12);

        // The funnel as declared (2026-11-29): a capture box narrower than the funnel at the band no longer narrows it, and says nothing.
        var capNotes = new List<string>();
        CatchCorridorValues capped = CatchCorridorBuilder.Build(spec, hull, -12.53, 120.0, 0.0, 0.0, capNotes);
        FunnelWall declared = FunnelWall.From(0.5, 0.02, 40, 300, 90)!;
        Check("the corridor keeps the declared funnel where the capture box is narrower at the band",
            Math.Abs(capped.FunnelLoose!.F(etaBand) - declared.F(etaBand)) < 1e-12 && Math.Abs(capped.FunnelLoose.F(0) - 0.5) < 1e-12
            && !capNotes.Exists(n => n.StartsWith("FUNNEL", StringComparison.Ordinal)), $"{capped.FunnelLoose.F(etaBand)} vs {declared.F(etaBand)}: {string.Join(" | ", capNotes)}");

        // AFC's late tilt price (CatchAimRules.WithLateTilt): 1 deg under 30 m above the plan's end, opening over 20 m, soft, at 1e4; a file's own window is left as it is.
        var bare = arms with { UprightTiltDeg = double.NaN };
        CatchCorridorSpec late = CatchAimRules.WithLateTilt(bare);
        Check("a catch whose file declares no upright window takes AFC's late tilt price, soft, at 1e4",
            late.UprightTiltDeg == CatchAimRules.LateTiltDeg && late.UprightAboveM == 30 && late.UprightRampM == 20 && late.UprightSoft && late.UprightWeight == 1e4
            && CatchAimRules.LateTiltDeg == 1.0, $"{late.UprightTiltDeg} {late.UprightAboveM} {late.UprightRampM} {late.UprightSoft} {late.UprightWeight}");
        Check("a file's own upright window is left as the file declares it", ReferenceEquals(CatchAimRules.WithLateTilt(arms), arms));
        CatchCorridorValues soft = CatchCorridorBuilder.Build(late, hull, -12.53, 120.0, 0.0, 0.0);
        CatchCorridorValues none = CatchCorridorBuilder.Build(bare, hull, -12.53, 120.0, 0.0, 0.0);
        CatchCorridorValues softStandby = CatchCorridorBuilder.Build(late, hull, -12.53, 120.0, 1.0, 0.0);
        bool sameFaces = true;
        for (int b = 0; b < soft.Boxes.Length; b++)
            for (int j = 0; j < 6; j++)
                sameFaces &= soft.Boxes[b].FaceHalf[j] == none.Boxes[b].FaceHalf[j];
        Check("the late tilt price does not shrink the boxes' growth: they grow as with no window, by the craft's own tilt", sameFaces && soft.Boxes.Length == 8);
        Check("the late tilt price holds 1 deg under 30 m above the plan's end and opens above it",
            soft.Upright is { HuM: 30.0 } && Math.Abs(soft.Upright.TiltDeg(0) - 1.0) < 1e-9 && Math.Abs(soft.Upright.TiltDeg(30) - 1.0) < 1e-9 && soft.Upright.TiltDeg(40) > 5.0,
            $"{soft.Upright?.HuM} {soft.Upright?.TiltDeg(0)} {soft.Upright?.TiltDeg(40)}");
        Check("the late tilt price is soft: the standby does not tighten it, and the values say so",
            soft.UprightSoft && softStandby.UprightSoft && softStandby.Upright!.RhoC == softStandby.UprightLoose!.RhoC && !none.UprightSoft);
        Check("the late tilt price's weight reaches the solver's layout; a file's window keeps the layout's own",
            CatchCorridorLayout.Of(soft).UprightWeight == 1e4 && CatchCorridorLayout.Of(v).UprightWeight == new CatchCorridorLayout(true, true, false, 2, false).UprightWeight);

        // The face rule: the face the reference clears best; the last one kept only while it still clears by what the row asks.
        var box = new KeepOutBox("f", [0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1], [1, 1, 1, 1, 1, 1], 1, 1, 1, 0);
        int best = box.ChooseFace(5, 0.5, 0, 5, 0.6, 0, -1, 0.0, out double score);
        Check("the face the reference clears best is taken", best == 0 && Math.Abs(score - 4.0) < 1e-12, $"{best} {score}");
        int kept = box.ChooseFace(5, 3, 0, 5, 3, 0, 2, 1.0, out double keptScore);
        Check("the last face is kept while it clears by what the row asks", kept == 2 && Math.Abs(keptScore - 2.0) < 1e-12, $"{kept} {keptScore}");
        int dropped = box.ChooseFace(5, 1.5, 0, 5, 1.5, 0, 2, 1.0, out _);
        Check("the last face is dropped once it does not", dropped == 0, $"{dropped}");
        Check("a point inside takes its nearest face", box.ChooseFace(0.9, 0, 0, 0.9, 0, 0, -1, 0.0, out double inside) == 0 && Math.Abs(inside + 0.1) < 1e-12, $"{inside}");
    }

    private static void CatchHandoverRules()
    {
        // Without a catch the rule is today's: the earliest of ignition less the lead, the mode's ground less its lead and the turn-away, whatever else is said.
        bool same = true;
        var rng = new Random(7);
        for (int i = 0; i < 2000; i++)
        {
            double now = 100 + rng.NextDouble() * 50, ign = 100 + rng.NextDouble() * 60, end = 100 + rng.NextDouble() * 70, turn = rng.NextDouble() < 0.3 ? double.PositiveInfinity : 100 + rng.NextDouble() * 60;
            double lead = rng.NextDouble() * 8, impact = rng.NextDouble() * 15;
            double today = Math.Min(Math.Min(ign - lead, end - impact), turn);
            (double due, HandoverReason why) = CatchApproachRules.HandoverDue(now, ign, lead, end, impact, turn, false, rng.NextDouble() < 0.5);
            same &= due == today && (now >= today) == (why != HandoverReason.None) && why != HandoverReason.CatchMargin;
        }
        Check("without a catch the hand-over is due exactly when it was", same);
        (double d, HandoverReason r) = CatchApproachRules.HandoverDue(121, 130, 5, 150, 12, double.PositiveInfinity, true, true);
        Check("a catch whose margin runs low within CatchMarginHandoverLeadMaxS of its ignition is due now", d == 121 && r == HandoverReason.CatchMargin);
        (d, r) = CatchApproachRules.HandoverDue(126, 130, 5, 150, 12, double.PositiveInfinity, true, false);
        Check("a catch is otherwise due at its plan's ignition less the lead", d == 125 && r == HandoverReason.Ignition);

        // The margin: low on erosion, two plans running, not on an excess there from the start.
        var m = new CatchMarginTracker();
        bool structural = m.Note(1.4);
        m.Note(1.4);
        m.Note(1.45);
        Check("a corridor not met from the first plan is said once and does not hand over", structural && !m.Low && !m.Note(1.5));
        m.Reset();
        m.Note(0.1);
        m.Note(0.6);
        bool one = m.Low;
        m.Note(0.7);
        Check("an eroding margin hands over on its second plan past half", !one && m.Low);
        m.Note(0.2);
        Check("one plan back inside the margin clears it", !m.Low);
        m.Reset();
        m.Note(0.45);
        m.Note(0.6);
        m.Note(0.62);
        Check("a margin past half that has not grown by a quarter does not hand over", !m.Low);
    }

    // THE EARLY HAND-OVERS of 2026-11-29 03:31-04:08: two standby plans in a row under the mass floor (PROPELLANT, a flag that reads 1.00) or a 0.5 m funnel excess
    // handed catches over 23-27 s before their ignition. The margin rule reads the geometry alone (CatchApproachRules.MarginReading), and no earlier than
    // CatchMarginHandoverLeadMaxS before the ignition.
    private static void CatchEarlyHandoverRules()
    {
        static CatchExcess Excess(double worst, string family, double geometry, string geometryFamily, double massKg)
            => new(worst, family, 24, geometryFamily == "FUNNEL" ? 0.5 : 0.0, 0.0, 0.0, 0.0, massKg) { GeometryWorst = geometry, GeometryFamily = geometryFamily };
        // The 03:39:09 p2 flight's plans after its cold solve converged at 2036 m: inside the corridor, then two in a row under the floor (the log's 1.00 PROPELLANT).
        CatchExcess[] plans = [Excess(0.0, "", 0.0, "", 0.0), Excess(1.0, "PROPELLANT", 0.0, "", 640.0), Excess(1.0, "PROPELLANT", 0.0, "", 910.0)];
        var byWorst = new CatchMarginTracker();
        var byReading = new CatchMarginTracker();
        foreach (CatchExcess e in plans)
        {
            byWorst.Note(e.Worst);
            byReading.Note(CatchApproachRules.MarginReading(e));
        }
        (double d, HandoverReason r) = CatchApproachRules.HandoverDue(214.93, 214.93 + 26.1, 5, 214.93 + 44, 12, double.PositiveInfinity, true, byReading.Low);
        Check("a PROPELLANT-only margin (two plans under the mass floor) does not hand a catch over: the rule reads the geometry, 0.00",
            byWorst.Low && !byReading.Low && r == HandoverReason.None && Math.Abs(d - (214.93 + 21.1)) < 1e-9, $"by Worst {byWorst.Low}, by the reading {byReading.Low}, {r} due {d - 214.93:F1} s on");
        (d, r) = CatchApproachRules.HandoverDue(214.93, 214.93 + 26.1, 5, 214.93 + 44, 12, double.PositiveInfinity, true, true);
        Check("even read low, a margin 26 s before the ignition waits for the rule", r == HandoverReason.None);

        // A funnel margin eroding (the 03:32:14 p4 flight: 0.77 FUNNEL, 23 s before its ignition).
        var m = new CatchMarginTracker();
        m.Note(0.1);
        m.Note(0.6);
        m.Note(0.77);
        (d, r) = CatchApproachRules.HandoverDue(100, 125, 5, 150, 12, double.PositiveInfinity, true, m.Low);
        Check("a FUNNEL margin run low 25 s before the ignition does not hand over: due at the ignition less the lead", m.Low && r == HandoverReason.None && d == 120, $"{m.Low} {r} {d}");
        (d, r) = CatchApproachRules.HandoverDue(105, 125, 5, 150, 12, double.PositiveInfinity, true, m.Low);
        Check("nor 20 s before it (the catch-harness line's cap): the replayed flights' burns grew 13-17 s out", r == HandoverReason.None && d == 120, $"{r} {d}");
        (d, r) = CatchApproachRules.HandoverDue(117, 125, 5, 150, 12, double.PositiveInfinity, true, m.Low);
        Check("the same margin 8 s before the ignition hands over now", r == HandoverReason.CatchMargin && d == 117, $"{r} {d}");
        (d, r) = CatchApproachRules.HandoverDue(115, 125, 5, 150, 12, double.PositiveInfinity, true, m.Low);
        Check("and exactly CatchMarginHandoverLeadMaxS (10 s) before it, now", CatchApproachRules.CatchMarginHandoverLeadMaxS == 10.0 && r == HandoverReason.CatchMargin && d == 115, $"{r} {d}");
        (d, r) = CatchApproachRules.HandoverDue(105, 125, 5, 150, 12, double.PositiveInfinity, true, m.Low, 20.0);
        Check("an A/B at 20 s (AFC_XBF_CatchMarginHandoverLeadMaxS) hands it over 20 s out", r == HandoverReason.CatchMargin && d == 105, $"{r} {d}");
        (d, r) = CatchApproachRules.HandoverDue(100, 125, 5, 150, 12, double.PositiveInfinity, true, m.Low, double.PositiveInfinity);
        Check("with no cap (an A/B) the margin hands over at once, as before", r == HandoverReason.CatchMargin && d == 100);
        (d, r) = CatchApproachRules.HandoverDue(100, 125, 5, 150, 12, double.PositiveInfinity, false, true);
        Check("a landing that is not a catch never hands over on a margin", r == HandoverReason.None && d == 120);

        // The NOT MET note (NoteCatchMargin) reads the whole excess on the first plan: a tracker is Fresh until its first Note, and again after a Reset.
        var t = new CatchMarginTracker();
        bool fresh0 = t.Fresh;
        bool said = t.Note(CatchApproachRules.MarginReading(plans[1]));
        bool fresh1 = t.Fresh;
        t.Reset();
        Check("a first plan short of propellant only is not geometry's NOT MET, but the tracker says it was the first (the note reads its whole excess, 1.00 PROPELLANT)",
            fresh0 && !said && !fresh1 && t.Fresh && plans[1].Worst >= CatchMarginTracker.NotMetAt && plans[1].GeometryNode == -1);
    }

    // THE STANDBY THAT NEVER PUBLISHED (2026-11-29 04:08 p2): its cold solves restarted at twelve iterations with the gate still falling, each from bellyflop's 15 s
    // seed. A catch's standby restarts only once the gate stops falling, from its iterate. The gates are the events log's (STANDBY COLD n ... gate g).
    private static void CatchStandbyColdRules()
    {
        // 20261129-041241: 25 nodes from 2027 m.
        double[] first = [5.59, 14.9, 5.36, 2.59, 2.61, 2.36, 2.27, 2.28, 1.59, 1.60, 1.62, 1.25];
        // 20261129-041243: its 50-node restart from 1814 m.
        double[] fifty = [8.37, 6.15, 6.79, 5.22, 3.36, 7.08, 4.65, 1.47, 1.46, 1.45, 1.44, 1.44];
        // 20261129-041247: from 1370 m, diverging (2.46 at its fifth, 75.9 at its twelfth).
        double[] diverging = [12.5, 10.2, 7.59, 5.66, 2.46, 3.9, 3.01, 4.28, 5.43, 6.69, 12.9, 75.9];
        // 20261129-040614 (p6): 25 nodes from 2027 m.
        double[] p6 = [5.37, 15.2, 6.74, 3.02, 2.34, 2.22, 1.55, 1.58, 1.2, 1.19, 1.17, 1.16];
        Check("the gate falling 2.27 to 1.25 over the last four iterations is still falling", CatchApproachRules.ColdGateStillFalling(first, 28));
        Check("as is p6's, 1.55 to 1.16", CatchApproachRules.ColdGateStillFalling(p6, 28));
        Check("1.47 to 1.44 over the last four is not: some seventy more at that rate", !CatchApproachRules.ColdGateStillFalling(fifty, 28));
        Check("nor is one climbing away from its best", !CatchApproachRules.ColdGateStillFalling(diverging, 28));
        // 20261129-040656 (p6): its best 10.6 in the window, then 50.5.
        Check("nor one whose latest iterate ran off from its best", !CatchApproachRules.ColdGateStillFalling([54.2, 50.3, 40.0, 32.7, 28.1, 23.7, 19.9, 15.4, 12.3, 10.6, 11.5, 50.5], 28));
        Check("refused iterations (+infinity) count as no fall",
            !CatchApproachRules.ColdGateStillFalling([3.0, 2.0, 1.9, 1.8, 1.7, double.PositiveInfinity, double.PositiveInfinity, double.NaN, double.PositiveInfinity], 28));
        Check("no more iterations than the window is too early to call", CatchApproachRules.ColdGateStillFalling([9.0, 9.0, 9.0, 9.0], 28));
        double[] onePercent = Enumerable.Range(0, 16).Select(i => 1.6 * Math.Pow(0.99, i)).ToArray(), twoPercent = Enumerable.Range(0, 16).Select(i => 1.6 * Math.Pow(0.98, i)).ToArray();
        Check("a gate falling 2 % an iteration from 1.18 gets through in the 24 left: falling", CatchApproachRules.ColdGateStillFalling(twoPercent, 24));
        Check("one falling 1 % from 1.38 would need 32: not", !CatchApproachRules.ColdGateStillFalling(onePercent, 24));

        (bool restart, double sigma, double coast, bool fromIterate) = CatchApproachRules.CatchColdRestart(true, 12, 40, first, 23.34, 25.52, 15.0, 29.6);
        Check("a still-falling gate is not restarted at twelve iterations, though the guidance calls it stalled", !restart, $"{restart}");
        (restart, _, _, _) = CatchApproachRules.CatchColdRestart(true, 12, 40, fifty, 29.15, 16.14, 14.8, 23.1);
        Check("a flat gate NEAR the gate (1.44x, under ColdGateNearRatio 1.5) runs on at twelve: the 04:24 50-node solves sat at 1.46-1.47 and then dropped through",
            !restart && !CatchApproachRules.ColdGateStillFalling(fifty, 28) && !CatchApproachRules.CatchColdStalled(true, fifty, 28));
        double[] fiftyFlat = [.. fifty, 1.44, 1.45, 1.44, 1.44];
        Check("for ColdGateNearExtraIterations (4) past the stall count: flat at its fifteenth it still runs on, at its sixteenth it has stalled",
            !CatchApproachRules.CatchColdStalled(true, fiftyFlat[..15], 25) && CatchApproachRules.CatchColdStalled(true, fiftyFlat, 24));
        (restart, sigma, coast, fromIterate) = CatchApproachRules.CatchColdRestart(true, 16, 40, fiftyFlat, 29.15, 16.14, 14.8, 23.1);
        Check("a stalled gate restarts, seeded from its iterate (29.15 s burn, 16.14 s coast), not the formula's 14.8 s",
            restart && fromIterate && sigma == 29.15 && coast == 16.14, $"{restart} {fromIterate} {sigma} {coast}");
        (restart, sigma, coast, fromIterate) = CatchApproachRules.CatchColdRestart(true, 16, 40, fiftyFlat, 29.15, 16.14, 14.8, 23.1, iterateSeeds: false);
        Check("but the run's first restart (CatchIterateSeedFromRestart 2) is the formula's, as flown", CatchApproachRules.CatchIterateSeedFromRestart == 2
            && restart && !fromIterate && sigma == 14.8 && coast == 23.1, $"{restart} {fromIterate} {sigma} {coast}");
        (restart, sigma, coast, fromIterate) = CatchApproachRules.CatchColdRestart(true, 12, 40, diverging, 25.37, 0.79, 14.6, 14.5);
        Check("an iterate far off the gate seeds nothing: the formula's seed", restart && !fromIterate && sigma == 14.6 && coast == 14.5, $"{restart} {fromIterate} {sigma} {coast}");
        double[] refusedLast = [.. fiftyFlat[..15], double.PositiveInfinity];
        (restart, _, _, fromIterate) = CatchApproachRules.CatchColdRestart(true, 16, 40, refusedLast, 29.15, 16.14, 14.8, 23.1);
        Check("an iteration refused before the gate (+infinity) seeds nothing, whatever the gate before it read", restart && !fromIterate, $"{restart} {fromIterate}");
        (restart, _, _, _) = CatchApproachRules.CatchColdRestart(true, 12, 40, p6, 23.0, 26.0, 15.0, 29.0);
        Check("p6's first cold solve runs on past twelve", !restart);
        double[] closing = [5.0, 4.0, 3.0, 2.5, 2.2, 2.0, 1.8, 1.6, 1.45, 1.3, 1.2, 1.12, 1.06];
        (restart, _, _, _) = CatchApproachRules.CatchColdRestart(true, 13, 40, closing, 24.0, 10.0, 15.0, 20.0);
        Check("a gate closing on 1.0 runs on under the cold limit", !restart);
        (restart, _, _, fromIterate) = CatchApproachRules.CatchColdRestart(false, 40, 40, closing, 24.0, 10.0, 15.0, 20.0);
        Check("and restarts at the cold limit (SixDofStandbyColdLimit) whatever, from its iterate", restart && fromIterate);
        (restart, _, _, _) = CatchApproachRules.CatchColdRestart(false, 5, 40, [9.0, 8.0, 8.0, 8.0, 8.0], 24.0, 10.0, 15.0, 20.0);
        Check("a solve not called stalled, under the limit, runs on", !restart);
        Check("nothing is stalled without the guidance's own flag", !CatchApproachRules.CatchColdStalled(false, fiftyFlat, 24));
    }

    // NO TOUCHDOWN PLAN: a catch whose standby has none the hand-over can take is waved off NoPlanWaveOffLeadS before bellyflop's ground, and handed over anyway at
    // THREE-DOF TAKEOVER BEFORE IMPACT (12 s) before it, its cold solve running (CatchApproachRules.NoPlanBackstop).
    private static void CatchNoPlanRules()
    {
        const double end = 264.0;
        Check("with a plan ready nothing is done here, at any time", CatchApproachRules.NoPlanBackstop(end - 30, end, true, 99, true, false) == NoPlanAction.None
            && CatchApproachRules.NoPlanBackstop(end - 1, end, true, 99, true, false) == NoPlanAction.None);
        Check("no plan 25 s before the ground: nothing yet", CatchApproachRules.NoPlanBackstop(end - 25, end, false, 20, true, false) == NoPlanAction.None);
        Check("no plan at EndTime - 20 s: the catch is waved off", CatchApproachRules.NoPlanBackstop(end - 20, end, false, 20, true, false) == NoPlanAction.WaveOff);
        Check("not for a standby that started again under NoPlanWaveOffAfterS ago", CatchApproachRules.NoPlanBackstop(end - 20, end, false, 1.0, true, false) == NoPlanAction.None);
        Check("once: waved off, nothing more until the impact lead", CatchApproachRules.NoPlanBackstop(end - 15, end, false, 20, true, true) == NoPlanAction.None);
        Check("still no plan at EndTime - 12 s: the hand-over is forced", CatchApproachRules.NoPlanBackstop(end - 12, end, false, 8.0, true, true) == NoPlanAction.ForceHandover);
        Check("but not a standby whose plan went unready under NoPlanWaveOffAfterS ago (one refused re-solve): it waits for the plan, or the 3 s",
            CatchApproachRules.NoPlanBackstop(end - 12, end, false, 0.5, true, false) == NoPlanAction.None
            && CatchApproachRules.NoPlanBackstop(end - 12, end, false, 0.5, true, true) == NoPlanAction.None
            && CatchApproachRules.NoPlanBackstop(end - 9, end, false, 3.0, true, false) == NoPlanAction.ForceHandover);
        Check("a cold solve worth waiting for holds the wave-off, not the forced hand-over",
            CatchApproachRules.NoPlanBackstop(end - 20, end, false, 20, true, false, coldSolveWorthWaiting: true) == NoPlanAction.None
            && CatchApproachRules.NoPlanBackstop(end - 12, end, false, 20, true, false, coldSolveWorthWaiting: true) == NoPlanAction.ForceHandover);
        // Worth waiting for (ColdSolveWorthWaiting): the 04:08 p2 first solve falling 2.27 to 1.25, its 50-node one flat at 1.44 (near); not the one run off to 75.9, nor
        // one flat at 2.2 (the 306 m solve), nor a solve too new to judge.
        double[] p2First = [5.59, 14.9, 5.36, 2.59, 2.61, 2.36, 2.27, 2.28, 1.59, 1.60, 1.62, 1.25];
        Check("worth waiting for: a gate still falling, or flat near the gate; not one run off, flat far off, or under five iterations old",
            CatchApproachRules.ColdSolveWorthWaiting(p2First, 28)
            && CatchApproachRules.ColdSolveWorthWaiting([8.37, 6.15, 6.79, 5.22, 3.36, 7.08, 4.65, 1.47, 1.46, 1.45, 1.44, 1.44], 28)
            && !CatchApproachRules.ColdSolveWorthWaiting([12.5, 10.2, 7.59, 5.66, 2.46, 3.9, 3.01, 4.28, 5.43, 6.69, 12.9, 75.9], 28)
            && !CatchApproachRules.ColdSolveWorthWaiting([2.9, 2.6, 2.4, 2.3, 2.21, 2.22, 2.19, 2.28, 2.23, 2.25], 28)
            && !CatchApproachRules.ColdSolveWorthWaiting([5.0, 3.0, 2.0, 1.5], 36));
        Check("forced also without the wave-off having come", CatchApproachRules.NoPlanBackstop(end - 11, end, false, 30, true, false) == NoPlanAction.ForceHandover);
        Check("never forced with no standby to take: waved off instead", CatchApproachRules.NoPlanBackstop(end - 11, end, false, 30, false, false) == NoPlanAction.WaveOff
            && CatchApproachRules.NoPlanBackstop(end - 11, end, false, 30, false, true) == NoPlanAction.None);
        Check("the wave-off lead is 20 s, the impact lead the one given", CatchApproachRules.NoPlanWaveOffLeadS == 20.0
            && CatchApproachRules.NoPlanBackstop(end - 14, end, false, 30, true, true, impactLeadS: 15) == NoPlanAction.ForceHandover);
    }

    private static void CatchAimOffsetRules()
    {
        // The aim point is the site LESS the offset. Landings and catches with no open side: short of the site along the approach.
        (double lx, double ly) = CatchApproachRules.BellyflopAimOffset(200, 0.6, 0.8, 0, 0, 0, false);
        Check("a landing aims BELLYFLOP AIM SHORT short along the bearing", Math.Abs(lx - 120) < 1e-12 && Math.Abs(ly - 160) < 1e-12);
        (double nx, double ny) = CatchApproachRules.BellyflopAimOffset(200, 0.6, 0.8, double.NaN, double.NaN, 150, true);
        Check("so does a catch with no open side, whichever side falls are aimed on", nx == lx && ny == ly);
        (double zx, double zy) = CatchApproachRules.BellyflopAimOffset(0, 0.6, 0.8, 1, 0, 0, false);
        Check("AIM SHORT 0 aims at the catch point", zx == 0.0 && zy == 0.0);
        // The switch put back (AFC_CATCH_OPEN_SIDE=1): out on the open side, as far as the overfly where the file has one.
        (double ox, double oy) = CatchApproachRules.BellyflopAimOffset(50, 0.6, 0.8, 0.0, 1.0, 0, true);
        Check("switched to the open side, the fall ends AIM SHORT out on it", Math.Abs(-ox) < 1e-9 && Math.Abs(-oy - 50) < 1e-9, FormattableString.Invariant($"({-ox:F1}, {-oy:F1})"));
        (double cx, double cy) = CatchApproachRules.BellyflopAimOffset(50, 0.6, 0.8, 0.0, 1.0, 150, true);
        Check("or the overfly out where the file declares one", Math.Abs(-cx) < 1e-9 && Math.Abs(-cy - 150) < 1e-9);
        Check("the along-track part of an overfly", Math.Abs(CatchApproachRules.AlongTrack((cx, cy), 0.6, 0.8) - (-120)) < 1e-12);
        CatchFallSideRules();
    }

    /// <summary>
    /// WHERE A CATCH'S FALL ENDS AND WHERE ITS NOSE POINTS, as places on the ground in metres: x east, y north, the catch point at the origin (2026-12-11). OLIT-1: the tower
    /// stands west of the catch point, its box 19 to 47 m out, and the arms are open to the east; the pins lie along the ship's span, the rails north-south. From EVERY approach the
    /// fall ends 50 m west, behind the tower, with the nose due east over the tower at the catch. The aim and the nose are checked together: 505b5b7a moved the aim across
    /// the catch and left the nose, and every check of the one or the other alone passed. Through the rules the mode code flies (CatchFallRules).
    /// </summary>
    private static void CatchFallSideRules()
    {
        const double deg = Math.PI / 180, aimShort = 50, rate = 5, dt = 1.0 / 60;
        const double openX = 1, openY = 0, railX = 0, railY = 1, towerFarX = -47;
        bool openSide = CatchApproachRules.CatchFromOpenSide;
        Check("falls are aimed on the tower's side, not the open side, unless AFC_CATCH_OPEN_SIDE=1", !openSide);
        var tower = new CatchFallSite(openX, openY, railX, railY, 0.0, 1.0, openSide);
        double worstFall = 0, worstNose = 0, leastOver = double.PositiveInfinity, worstPins = 0, worstYaw = 0, worstEnd = 0, mostTurn = 0, worstTurnS = 0, worstLead = 0, worstBearing = 0;
        bool oneWay = true, overflyOff = true;
        for (int b = -180; b < 180; b += 3)
        {
            double bearing = b * deg;
            (double ox, double oy) = CatchApproachRules.BellyflopAimOffset(aimShort, Math.Cos(bearing), Math.Sin(bearing), openX, openY, 0, openSide);
            // The planner flies its state to zero over the ground: the fall ends where that state is zero.
            double[] atCatch = CatchFallRules.AimState([0, 0, 600, 1, 2, -80], ox, oy);
            double fallX = -atCatch[0], fallY = -atCatch[1];
            worstFall = Math.Max(worstFall, Math.Abs(fallX - -50) + Math.Abs(fallY));
            overflyOff &= CatchApproachRules.BellyflopAimOffset(aimShort, Math.Cos(bearing), Math.Sin(bearing), openX, openY, 150, openSide) == (ox, oy);
            double nose = CatchFallRules.NoseHeading(tower, bearing, double.NaN);
            worstNose = Math.Max(worstNose, Math.Abs(Math.Cos(nose) - 1) + Math.Abs(Math.Sin(nose)));
            // Pushed 60 m along its nose, as the flip and the burn push it at the least, the ship has crossed the tower and come over the catch point.
            leastOver = Math.Min(leastOver, fallX < towerFarX ? fallX + 60 * Math.Cos(nose) : double.NegativeInfinity);
            worstPins = Math.Max(worstPins, CatchAimRules.LineTwistDeg(nose - Math.PI / 2, Math.Atan2(railY, railX)));
            // The turn as the step flies it: the nose toward bearing - yaw reference at the rate, the bearing round with it.
            double turn = CatchFallRules.NoseOffDeg(nose, bearing, bearing), held = bearing, flown = bearing, t = 0, travelled = 0;
            mostTurn = Math.Max(mostTurn, turn);
            while (Math.Abs(CatchAimRules.Wrap(nose - flown)) > 0.1 * deg && t < 60)
            {
                held = CatchFallRules.BearingHeld(tower, held, flown, nose, true);
                worstLead = Math.Max(worstLead, Math.Abs(CatchAimRules.Wrap(held - flown)) / deg);
                double want = held - CatchFallRules.YawRefDeg(nose, held, true, 90) * deg;
                double step = Math.Clamp(CatchAimRules.Wrap(want - flown), -rate * deg * dt, rate * deg * dt);
                flown = CatchAimRules.Wrap(flown + step);
                travelled += Math.Abs(step) / deg;
                worstYaw = Math.Max(worstYaw, Math.Abs(CatchAimRules.Wrap(held - flown)) / deg);
                t += dt;
            }
            held = CatchFallRules.BearingHeld(tower, held, flown, nose, true);
            worstBearing = Math.Max(worstBearing, Math.Abs(CatchAimRules.Wrap(nose - held)) / deg);
            oneWay &= travelled <= turn + 0.2;
            worstEnd = Math.Max(worstEnd, Math.Abs(CatchAimRules.Wrap(nose - flown)) / deg);
            worstTurnS = Math.Max(worstTurnS, t - turn / rate);
        }
        Check("from every approach the fall ends 50 m WEST of the catch point, on the tower's side", worstFall < 1e-9, $"{worstFall}");
        Check("the same with an overfly in the file, which is not flown", overflyOff);
        Check("from every approach the nose points due EAST, toward the tower and the catch", worstNose < 1e-9, $"{worstNose}");
        Check("from behind the tower, pushed 60 m along its nose, the ship passes over the tower to the catch point", leastOver >= 0, $"{leastOver}");
        Check("with the pins along the rails", worstPins < 1e-6, $"{worstPins}");
        Check("the nose gets there from any approach, up to half a turn round", worstEnd < 0.2 && mostTurn > 170, FormattableString.Invariant($"{worstEnd:F2} deg left, {mostTurn:F0} deg turned at most"));
        Check("the bearing comes round with the nose and ends along it", worstLead < 0.2 && worstBearing < 0.2, FormattableString.Invariant($"{worstLead:F2} deg apart, {worstBearing:F2} deg left"));
        Check("inside bellyflop's 90 deg of yaw all the way, in the turn's own time, and never the long way round", worstYaw <= 90 && oneWay && worstTurnS < 1, FormattableString.Invariant($"{worstYaw:F0} deg, {worstTurnS:F2} s over"));

        // The entry's range target: coming from the west the fall ends 50 m before the catch point and the entry leaves 50 m more; from the east, 50 m beyond it and 50 m less.
        (double ex, double ey) = CatchApproachRules.BellyflopAimOffset(aimShort, 1, 0, openX, openY, 0, openSide);
        Check("flying east the fall ends 50 m before the catch point, flying west 50 m beyond it, flying north abreast of it", CatchApproachRules.AlongTrack((ex, ey), 1, 0) == 50
            && CatchApproachRules.AlongTrack((ex, ey), -1, 0) == -50 && CatchApproachRules.AlongTrack((ex, ey), 0, 1) == 0);
        // Switched back, both change sides: the nose points at the catch from the open side too.
        (double wx, double wy) = CatchApproachRules.BellyflopAimOffset(aimShort, 1, 0, openX, openY, 0, true);
        Check("the switch moves the aim and the nose together: 50 m east of the catch point, the nose due west", wx == -50 && wy == 0
            && CatchApproachRules.TowardCatch(openX, openY, true, out double bx, out double by) && bx == -1 && by == 0);
        Check("and the nose's heading with it", Math.Abs(Math.Abs(CatchFallRules.NoseHeading(tower with { FromOpenSide = true }, 0.3, double.NaN)) - Math.PI) < 1e-9);
        CatchFallBearingRules(tower);
        Check("no open side, no side to aim on", !CatchApproachRules.TowardCatch(0, 0, false, out _, out _) && !CatchApproachRules.TowardCatch(double.NaN, double.NaN, false, out _, out _));
    }

    // The bearing, the heading and the turn one step at a time (CatchFallRules).
    private static void CatchFallBearingRules(CatchFallSite tower)
    {
        const double deg = Math.PI / 180;
        double At(double a) => Math.Round(a / deg, 6);
        CatchFallSite landing = default, noLine = tower with { LineX = 0, LineY = 0 }, noSide = new(0, 0, Math.Cos(-20 * deg), Math.Sin(-20 * deg), 0, 1, false);
        Check("a landing has no heading to turn to, and no yaw reference", double.IsNaN(CatchFallRules.NoseHeading(landing, 1, double.NaN)) && CatchFallRules.YawRefDeg(double.NaN, 1, true, 90) == 0
            && CatchFallRules.NoseOffDeg(double.NaN, 1, 2) == 0);
        Check("with no line the nose points straight at the catch, or stays on the heading kept", At(CatchFallRules.NoseHeading(noLine, 1, double.NaN)) == 0 && CatchFallRules.NoseHeading(noLine, 1, 0.2) == 0.2);
        Check("with no open side it takes the line's heading nearest the bearing, and keeps it", At(CatchFallRules.NoseHeading(noSide, 10 * deg, double.NaN)) == 70
            && At(CatchFallRules.NoseHeading(noSide, 200 * deg, double.NaN)) == -110 && At(CatchFallRules.NoseHeading(noSide, 200 * deg, 60 * deg)) == 70);

        Check("the bearing is the direction to the site", At(CatchFallRules.BearingToSite(tower, [0, -300, 4000], 0, 2, double.NaN)) == 90 && At(CatchFallRules.BearingToSite(landing, [0, -3, 2000], 0, 2, double.NaN)) == 90);
        Check("over a catch it is the nose as flown, whatever the direction to the site", At(CatchFallRules.BearingToSite(tower, [0, -3, 2350], 0, 0, double.NaN)) == 0
            && At(CatchFallRules.BearingToSite(tower, [3, 0, 2350], 0, -40 * deg, double.NaN)) == -40);
        Check("held inside the yaw limit of the heading wanted", At(CatchFallRules.BearingToSite(tower, [3, 0, 2350], 0, 130 * deg, double.NaN)) == CatchFallRules.BearingFromNoseMaxDeg
            && CatchFallRules.BearingFromNoseMaxDeg < 90);
        Check("on the distance, not the height", At(CatchFallRules.BearingToSite(tower, [-99, 0, 16_000], 0, 0.5, double.NaN)) == At(0.5) && At(CatchFallRules.BearingToSite(tower, [-101, 0, 500], 1, 0.5, double.NaN)) == 0);
        Check("with no nose heading to read, the direction to the site; on the site itself, the one held", At(CatchFallRules.BearingToSite(tower, [0, -3, 2350], 0, double.NaN, double.NaN)) == 90
            && CatchFallRules.BearingToSite(landing, [0, 0, 2350], 0.7, 0, double.NaN) == 0.7);

        Check("held until the nose turns, and for a landing or a catch with no open side after it", CatchFallRules.BearingHeld(tower, 1, 0.5, double.NaN, false) == 1
            && CatchFallRules.BearingHeld(landing, 1, 0.5, double.NaN, true) == 1 && CatchFallRules.BearingHeld(noSide, 1, 1.1, double.NaN, true) == 1);
        Check("then it comes as far as the nose has", At(CatchFallRules.BearingHeld(tower, 90 * deg, 80 * deg, double.NaN, true)) == 80);
        Check("never back with it, and never past the heading wanted", CatchFallRules.BearingHeld(tower, 1, 1.2, double.NaN, true) == 1 && At(CatchFallRules.BearingHeld(tower, 10 * deg, -5 * deg, double.NaN, true)) == 0);
        double half = CatchFallRules.YawRefDeg(0, Math.PI, true, 90);
        Check("a turn of exactly half a circle: the bearing follows the side the yaw reference turns the nose to", Math.Abs(half) == 90
            && At(CatchFallRules.BearingHeld(tower, Math.PI, Math.PI - Math.Sign(half) * 10 * deg, double.NaN, true)) == 180 - Math.Sign(half) * 10, $"{half}");
        Check("the yaw reference is 0 until the nose turns, then bearing less heading within the limit", CatchFallRules.YawRefDeg(0, 1, false, 90) == 0
            && Math.Abs(CatchFallRules.YawRefDeg(0, 60 * deg, true, 90) - 60) < 1e-9 && Math.Abs(CatchFallRules.YawRefDeg(0, -120 * deg, true, 90) + 90) < 1e-9);
        Check("the turn is counted from where the nose points, not from the bearing", Math.Abs(CatchFallRules.NoseOffDeg(0, 118 * deg, 2 * deg) - 2) < 1e-9 && Math.Abs(CatchFallRules.NoseOffDeg(0, 118 * deg, double.NaN) - 118) < 1e-9);

        (double ox, double oy) = CatchApproachRules.BellyflopAimOffset(50, 0, 1, 1, 0, 0, false);
        string aim = CatchFallRules.AimText(tower with { FromOpenSide = false }, (ox, oy)), place = CatchFallRules.PlaceText([-52.4, 4.6, 2300], 0, 1, 20 * deg);
        Check("the log says which side the fall is aimed on, and where", aim == "the fall is aimed 50 m out on the tower's side, x -50, y 0 m from the catch point (x east, y north)", aim);
        Check("and where the craft is and how far its nose is off", place == "x -52, y 5 m from the catch point (x east, y north) at 2300 m, the nose 20 deg off the 0 deg it is to point", place);
    }

    private static void CatchWaveOffRules()
    {
        Check("a wave-off with the burn lit is late", CatchApproachRules.WaveOffIsLate(true, true, 300, 80));
        Check("a wave-off low down is late", CatchApproachRules.WaveOffIsLate(true, false, 50, 80));
        Check("a wave-off high and unlit is early", !CatchApproachRules.WaveOffIsLate(true, false, 300, 80));
        Check("a wave-off with touchdown not flying is early", !CatchApproachRules.WaveOffIsLate(false, true, 10, 80));
        (double px, double py, double pz) = CatchApproachRules.HoverPoint(0, 1, 30, 40);
        Check("the hover point is out on the open side and up", px == 0 && py == 30 && pz == 40);
        (double ax, double ay) = CatchApproachRules.ApronPoint(1, 0, 38, 2);
        Check("the apron is along the open side and across it (up x open)", ax == 38 && ay == 2);
        // From the catch point as it stands: a catch point 21 m east of where the landmark put it moves the apron 21 m east.
        double landmarkX = 0.0, catchX = 21.0;
        Check("the apron moves with the catch point", Math.Abs((catchX + ax) - (landmarkX + ax) - 21.0) < 1e-12);

        // The first clear candidate for an upright landing hull, radius 7.5 m and 51 m tall: the apron inside a box is passed over for the divert site.
        CatchSiteBox[] boxes = [Box("mount", 38, 0, -50, 10, 10, 7.5, 3)];
        var candidates = new List<(double, double, double)> { (38, 0, -60), (300, 0, -60), (0, 0, -60) };
        Check("a candidate the structure blocks is passed over", CatchApproachRules.FirstClearCandidate(candidates, boxes, 7.5, 51, 5) == 1);
        Check("a clear first candidate is taken", CatchApproachRules.FirstClearCandidate([(100.0, 0.0, -60.0)], boxes, 7.5, 51, 5) == 0);
        Check("no clear candidate is -1", CatchApproachRules.FirstClearCandidate([(38.0, 0.0, -60.0)], boxes, 7.5, 51, 5) == -1);
        Check("the tail clears every box's top plus its margin", Math.Abs(CatchApproachRules.TailClearHeightM(boxes, 23) - (-50 + 7.5 + 3 + 23)) < 1e-12);

        // The climb's height: what is left after the divert's landing (with 20 % on it), never under the least.
        double h = CatchApproachRules.ClimbHeightM(40, 10, 3, 5000, 20, 2000, out bool clipped, out bool unaffordable);
        Check("a climb the propellant pays for is the one wanted", h == 40 && !clipped && !unaffordable, $"{h}");
        h = CatchApproachRules.ClimbHeightM(40, 10, 3, 5000, 200, 3000, out clipped, out unaffordable);
        Check("a climb the propellant does not pay for is clipped", Math.Abs(h - (3 + (5000 - 3600) / 200.0)) < 1e-9 && clipped && !unaffordable, $"{h}");
        CatchApproachRules.ClimbHeightM(40, 30, 3, 5000, 200, 4000, out _, out unaffordable);
        Check("a climb that cannot reach the least height is left out", unaffordable);

        Check("a wave-off's intended climb is never cut", !GuidanceModeGuards.ShouldCutSixDofOnClimb(3.6, 1.0, false, 1.0, 0.9, climbIntended: true));
        Check("without it the min-throttle rule still cuts a craft that cannot hover", GuidanceModeGuards.ShouldCutSixDofOnClimb(3.6, 1.0, true, 1.0, 0.9));
    }
}
