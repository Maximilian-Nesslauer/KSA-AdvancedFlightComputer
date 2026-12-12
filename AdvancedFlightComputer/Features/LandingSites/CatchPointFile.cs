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

    /// <summary>
    /// The open side: the horizontal direction, part frame, from the catcher's structure toward the side a craft may come in from and leave by (for chopsticks,
    /// from the tower toward the arm tips), projected normal to up and made unit length; NaN when the catch declares none. The overfly and wave-off keys need it.
    /// </summary>
    public double OpenX { get; init; } = double.NaN;
    public double OpenY { get; init; } = double.NaN;
    public double OpenZ { get; init; } = double.NaN;

    /// <summary>Whether the catch declares its open side.</summary>
    public bool HasOpen => double.IsFinite(OpenX) && double.IsFinite(OpenY) && double.IsFinite(OpenZ);

    /// <summary>How far past the catch point, along the open side, bellyflop aims a craft's fall, m; 0 for BELLYFLOP AIM SHORT. Not flown while falls are aimed on the tower's side (CatchApproachRules.CatchFromOpenSide).</summary>
    public double OverflyM { get; init; }

    /// <summary>Where a waved-off craft lands: this far from the catch point along the open side and across it (up x open), m, on the ground; NaN when not given (the divert site or the nearest pad then).</summary>
    public double WaveOffM { get; init; } = double.NaN;
    public double WaveOffAcrossM { get; init; }

    /// <summary>A wave-off is LATE, and climbs first, with the landing burn lit or the CoM under this height above the catch point, m.</summary>
    public double WaveOffLateM { get; init; } = 80.0;

    /// <summary>A late wave-off climbs to rest with its CoM this far above the catch point and this far out along the open side, m.</summary>
    public double WaveOffHoverUpM { get; init; } = 40.0;
    public double WaveOffHoverOutM { get; init; } = 30.0;

    /// <summary>The approach funnel's wall (CatchCorridor.cs FunnelWall), or null for none.</summary>
    public CatchFunnelSpec? Funnel { get; init; }

    /// <summary>The catcher's tolerance on the catch point's place while the craft's hull is in a band above it, or null for none.</summary>
    public CatchCaptureSpec? Capture { get; init; }

    /// <summary>The tilt limit where the hull can reach a keep-out box, deg; NaN for none. Below <see cref="UprightAboveM"/> (CoM above the plan's end; 0 for the height the boxes give), opening over <see cref="UprightRampM"/> above it.</summary>
    public double UprightTiltDeg { get; init; } = double.NaN;
    public double UprightAboveM { get; init; }
    public double UprightRampM { get; init; } = 30.0;

    /// <summary>The approach speed envelope: the sink allowed at each height, sqrt(v_e^2 + 2 a_e h) from the plan's floor; a_e 0 for none.</summary>
    public double ApproachDecelMs2 { get; init; }
    public double ApproachEndSpeedMs { get; init; } = 1.0;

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

/// <summary>A catch's approach funnel as declared: the CoM's radius from the catch's vertical at the bottom and its slope there, the neck it stays narrow up to, and the radius at the top of the flare, all at the craft's fitting's height above the catch point, m.</summary>
internal sealed record CatchFunnelSpec(double RadiusM, double Slope, double NeckM, double TopM, double RadiusTopM)
{
    /// <summary>The flare's coefficient c = (rTop - r0 - s0 H) / (H - neck)^2; the wall flares (is convex) when it is at least 0.</summary>
    public double C => (RadiusTopM - RadiusM - Slope * TopM) / ((TopM - NeckM) * (TopM - NeckM));

    /// <summary>
    /// funnelOpenFlare: how many times as far the funnel's wall is from its catch-point radius on the catch's open side as on the far side (1, the default: round).
    /// The CoM may come down off the axis on that side and come in late; the far side's wall and the catch point's radius are as declared (FunnelWall.OpenK). Needs
    /// the catch's open side.
    /// </summary>
    public double OpenFlare { get; init; } = 1.0;
}

/// <summary>The catcher's tolerance on the catch point's lateral place while any of a craft's hull is between BandBottomM and BandTopM above it: AlongM along the open side and AcrossM across it, m.</summary>
internal sealed record CatchCaptureSpec(double AlongM, double AcrossM, double BandBottomM, double BandTopM);

/// <summary>
/// A keep-out box a mod declares for one of its parts (any vehicle near a catch point): its centre, up and along axes (across = up x along) and half sizes in the
/// part's assembly frame, and the clearance AFC keeps on top of the craft's own size. <see cref="CatchName"/> limits it to the catch of that name; "" for every catch.
/// </summary>
internal sealed record KeepOutSpec(
    string PartId,
    string CatchName,
    string Name,
    double CenterX, double CenterY, double CenterZ,
    double UpX, double UpY, double UpZ,
    double AlongX, double AlongY, double AlongZ,
    double HalfAlongM, double HalfAcrossM, double HalfUpM,
    double MarginM,
    string Source)
{
    /// <summary>
    /// Declared as [[approachKeepOut]]: air the craft stays out of on the way in (over a tower's top), not structure. The approach's plans keep out of it; a wave-off,
    /// which climbs clear of the structure, does not count it.
    /// </summary>
    public bool ApproachOnly { get; init; }

    /// <summary>The name the logs show.</summary>
    public string Label => Name.Length > 0 ? Name : PartId;
}

/// <summary>
/// Reads the catch point file of a mod: [[catch]] tables for what catches, [[fitting]] tables for what is caught and [[keepOut]] tables for the structure a
/// craft must keep clear of, in the same TOML subset as the landing site file. AFC and the mod do not reference each other; the mod names its part templates,
/// and AFC finds the vehicles that carry them. A bad entry is left out with one note that names the file and the line, a bad group of a catch's approach keys
/// is left out with one note and the rest of the catch kept, and the parse never throws. Tables of other names belong to other readers of the file and are passed
/// over without a note, and so is a top-level <c>format</c> key.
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
/// # The approach, all optional (CatchCorridor.cs). Funnel heights are the craft's fitting above the catch point.
/// openX = 0.0                 # the open side: part frame, from the structure toward where a craft comes in and leaves
/// openY = 1.0
/// openZ = 0.0
/// overflyM = 150              # bellyflop aims a fall this far past the catch point along the open side (read, but off: CatchApproachRules.CatchFromOpenSide)
/// waveOffM = 38               # a waved-off craft lands this far out along the open side...
/// waveOffAcrossM = 0          # ...and this far across it, from the catch point as it stands
/// waveOffLateM = 80           # a wave-off with the burn lit or the CoM under this (m above the catch point) climbs first...
/// waveOffHoverUpM = 40        # ...to rest with its CoM this far above the catch point...
/// waveOffHoverOutM = 30       # ...and this far out along the open side
/// funnelRadiusM = 0.5         # the CoM's radius from the catch's vertical at the bottom, m
/// funnelSlope = 0.02          # its widening there, dr/dh
/// funnelNeckM = 40            # it stays that narrow up to here, then flares
/// funnelTopM = 300            # the flare ends here; straight above at its slope there
/// funnelRadiusTopM = 90       # the radius at funnelTopM
/// captureAlongM = 3           # the catcher's tolerance on the catch point along the open side...
/// captureAcrossM = 5          # ...and across it...
/// captureBandBottomM = -2.5   # ...while any of the hull is in this band above the catch point
/// captureBandTopM = 2.5
/// uprightTiltDeg = 3          # the tilt limit where the hull can reach a keep-out box
/// uprightAboveM = 0           # that height, CoM above the plan's end; 0: from the boxes
/// uprightRampM = 30           # the limit opens to the craft's own over this many metres above it
/// approachDecelMs2 = 5        # the sink allowed is sqrt(v^2 + 2 a h) from the plan's floor; 0 = off
/// approachEndSpeedMs = 1      # v, the sink allowed at the floor
///
/// [[keepOut]]
/// part = "SomeMod_Tower"      # part or subpart template id on ANY vehicle within 2 km of the catch; the box moves with it
/// catch = "Tower A"           # optional: only for the catch of this name; "" for every catch
/// name = "tower lattice"      # optional, for the logs
/// centerX = 60.0              # box centre, part frame, m
/// centerY = 0.0
/// centerZ = 0.0
/// upX = 1.0                   # the box's up axis, part frame (+X by default)
/// alongX = 0.0                # a second axis, made normal to up (+Y by default); across = up x along
/// alongY = 1.0
/// halfAlongM = 7.0            # half sizes, m, all above 0
/// halfAcrossM = 7.0
/// halfUpM = 72.0
/// marginM = 5.0               # the clearance AFC keeps on top of the craft's own size (3 by default)
///
/// [[approachKeepOut]]         # the same keys as [[keepOut]]: air to stay out of on the approach, not structure. It may lean out
/// part = "SomeMod_Tower"      # over the catch well above it, so a craft comes in from outside it; a wave-off does not climb over it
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
        "openX", "openY", "openZ", "overflyM", "waveOffM", "waveOffAcrossM", "waveOffLateM", "waveOffHoverUpM", "waveOffHoverOutM",
        "funnelRadiusM", "funnelSlope", "funnelNeckM", "funnelTopM", "funnelRadiusTopM", "funnelOpenFlare",
        "captureAlongM", "captureAcrossM", "captureBandBottomM", "captureBandTopM",
        "uprightTiltDeg", "uprightAboveM", "uprightRampM", "approachDecelMs2", "approachEndSpeedMs",
    };

    private static readonly HashSet<string> KnownFittingKeys = new(StringComparer.Ordinal)
    {
        "part", "name", "pointX", "pointY", "pointZ", "lineX", "lineY", "lineZ",
    };

    private static readonly HashSet<string> KnownKeepOutKeys = new(StringComparer.Ordinal)
    {
        "part", "catch", "name", "centerX", "centerY", "centerZ", "upX", "upY", "upZ", "alongX", "alongY", "alongZ",
        "halfAlongM", "halfAcrossM", "halfUpM", "marginM",
    };

    /// <summary>The clearance a keep-out box gets when its table gives none, m.</summary>
    public const double DefaultKeepOutMarginM = 3.0;

    /// <summary>Adds the valid catch points of <paramref name="lines"/> to <paramref name="into"/> and one note per entry or line that was left out or partly read. Fittings and keep-out boxes are read and dropped.</summary>
    public static void Parse(IReadOnlyList<string> lines, string source, List<CatchPointSpec> into, List<string> notes)
        => Parse(lines, source, into, new List<CatchFittingSpec>(), new List<KeepOutSpec>(), notes);

    /// <summary>Adds the valid catch points of <paramref name="lines"/> to <paramref name="into"/>, the valid fittings to <paramref name="fittings"/>, and one note per entry or line that was left out or partly read. Keep-out boxes are read and dropped.</summary>
    public static void Parse(IReadOnlyList<string> lines, string source, List<CatchPointSpec> into, List<CatchFittingSpec> fittings, List<string> notes)
        => Parse(lines, source, into, fittings, new List<KeepOutSpec>(), notes);

    /// <summary>Adds the valid catch points, fittings and keep-out boxes of <paramref name="lines"/> to their lists, and one note per entry, group or line that was left out or partly read.</summary>
    public static void Parse(IReadOnlyList<string> lines, string source, List<CatchPointSpec> into, List<CatchFittingSpec> fittings, List<KeepOutSpec> keepOuts, List<string> notes)
    {
        Dictionary<string, (string Value, bool Quoted)>? entry = null;
        string table = "";
        int entryLine = 0;
        bool skipping = false;
        bool anyTable = false;
        void FlushEntry()
        {
            if (table == "fitting")
                FlushFitting(entry, entryLine, source, fittings, notes);
            else if (IsBox(table))
                FlushKeepOut(entry, entryLine, source, keepOuts, notes, approachOnly: table == "approachKeepOut");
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
            if (bare is "[[catch]]" or "[[fitting]]" or "[[keepOut]]" or "[[approachKeepOut]]")
            {
                FlushEntry();
                entry = new Dictionary<string, (string, bool)>(StringComparer.Ordinal);
                table = bare[2..^2];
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
                notes.Add($"{source}:{lineNumber}: a key outside any [[catch]], [[fitting]], [[keepOut]] or [[approachKeepOut]] table is ignored.");
                continue;
            }
            if (!LandingSiteFile.TrySplit(line, out string key, out string value, out bool quoted))
            {
                notes.Add($"{source}:{lineNumber}: '{line}' is not key = value, so it is ignored.");
                continue;
            }
            if (entry.ContainsKey(key))
                notes.Add($"{source}:{lineNumber}: '{key}' is given twice in one {(table == "fitting" ? "fitting" : IsBox(table) ? "keep-out box" : "catch point")}, the last value counts.");
            entry[key] = (value, quoted);
        }
        FlushEntry();
    }

    private static bool IsBox(string table) => table is "keepOut" or "approachKeepOut";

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
        var spec = new CatchPointSpec(part, name, x, y, z, ux / upLength, uy / upLength, uz / upLength, low, high, source)
        {
            LineX = lx,
            LineY = ly,
            LineZ = lz,
            DivertSiteId = divert,
        };
        into.Add(Approach(entry, spec, where, label, notes));
    }

    // The approach keys (CatchPointSpec.OpenX on), in groups: a bad group is left out with one note naming why, and the rest of the catch is kept.
    private static CatchPointSpec Approach(Dictionary<string, (string Value, bool Quoted)> entry, CatchPointSpec spec, string where, string label, List<string> notes)
    {
        void Drop(string group, List<string> why) => notes.Add($"{where}: {label} keeps its other keys, but its {group} is left out because it has {string.Join(", ", why)}.");
        bool Has(params string[] keys) => keys.Any(entry.ContainsKey);

        // The open side, projected normal to up.
        string[] openKeys = ["openX", "openY", "openZ"];
        if (Has(openKeys))
        {
            var why = new List<string>();
            double ox = Number(entry, "openX", 0.0, why), oy = Number(entry, "openY", 0.0, why), oz = Number(entry, "openZ", 0.0, why);
            double along = ox * spec.UpX + oy * spec.UpY + oz * spec.UpZ;
            double px = ox - along * spec.UpX, py = oy - along * spec.UpY, pz = oz - along * spec.UpZ;
            double length = Math.Sqrt(ox * ox + oy * oy + oz * oz), across = Math.Sqrt(px * px + py * py + pz * pz);
            if (why.Count == 0 && !(across > 0.2 * length && length > 1e-9))
                why.Add("an open side too near its up");
            if (why.Count > 0)
                Drop("open side", why);
            else
                spec = spec with { OpenX = px / across, OpenY = py / across, OpenZ = pz / across };
        }

        // Where the craft goes and what it does on a wave-off, and its overfly: they need the open side.
        string[] sideKeys = ["overflyM", "waveOffM", "waveOffAcrossM", "waveOffLateM", "waveOffHoverUpM", "waveOffHoverOutM"];
        if (Has(sideKeys))
        {
            var why = new List<string>();
            if (!spec.HasOpen)
                why.Add("no open side");
            double overfly = Number(entry, "overflyM", 0.0, why), off = Number(entry, "waveOffM", double.NaN, why, required: false);
            double offAcross = Number(entry, "waveOffAcrossM", 0.0, why), late = Number(entry, "waveOffLateM", spec.WaveOffLateM, why);
            double hoverUp = Number(entry, "waveOffHoverUpM", spec.WaveOffHoverUpM, why), hoverOut = Number(entry, "waveOffHoverOutM", spec.WaveOffHoverOutM, why);
            if (overfly < 0 || off < 0 || late < 0 || hoverUp < 0 || hoverOut < 0)
                why.Add("a negative distance");
            if (why.Count > 0)
                Drop("overfly and wave-off", why);
            else
                spec = spec with { OverflyM = overfly, WaveOffM = off, WaveOffAcrossM = offAcross, WaveOffLateM = late, WaveOffHoverUpM = hoverUp, WaveOffHoverOutM = hoverOut };
        }

        // The funnel: its four keys together, and the neck if given; it must flare.
        string[] funnelKeys = ["funnelRadiusM", "funnelSlope", "funnelTopM", "funnelRadiusTopM"];
        if (Has(funnelKeys) || Has("funnelNeckM"))
        {
            var why = new List<string>();
            if (!funnelKeys.All(entry.ContainsKey))
                why.Add("only some of funnelRadiusM, funnelSlope, funnelTopM and funnelRadiusTopM");
            double r0 = Number(entry, "funnelRadiusM", double.NaN, why, required: false), s0 = Number(entry, "funnelSlope", double.NaN, why, required: false);
            double neck = Number(entry, "funnelNeckM", 0.0, why), top = Number(entry, "funnelTopM", double.NaN, why, required: false);
            double rTop = Number(entry, "funnelRadiusTopM", double.NaN, why, required: false);
            double openFlare = Number(entry, "funnelOpenFlare", 1.0, why);
            if (why.Count == 0)
            {
                if (!(r0 > 0.0)) why.Add("a funnelRadiusM that is not above 0");
                if (!(s0 >= 0.0)) why.Add("a negative funnelSlope");
                if (!(top > 0.0)) why.Add("a funnelTopM that is not above 0");
                if (!(neck >= 0.0) || !(neck < top)) why.Add("a funnelNeckM not from 0 to under funnelTopM");
                if (!(openFlare >= 1.0) || !double.IsFinite(openFlare)) why.Add("a funnelOpenFlare under 1");
            }
            var funnel = new CatchFunnelSpec(r0, s0, neck, top, rTop) { OpenFlare = openFlare };
            if (why.Count == 0 && !(funnel.C >= 0.0))
                why.Add("a wall that does not flare (c < 0: funnelRadiusTopM under funnelRadiusM + funnelSlope * funnelTopM)");
            if (why.Count > 0)
                Drop("funnel", why);
            else
                spec = spec with { Funnel = funnel };
        }

        // The capture box: four keys or none.
        string[] captureKeys = ["captureAlongM", "captureAcrossM", "captureBandBottomM", "captureBandTopM"];
        if (Has(captureKeys))
        {
            var why = new List<string>();
            if (!captureKeys.All(entry.ContainsKey))
                why.Add("only some of captureAlongM, captureAcrossM, captureBandBottomM and captureBandTopM");
            double along = Number(entry, "captureAlongM", double.NaN, why, required: false), across = Number(entry, "captureAcrossM", double.NaN, why, required: false);
            double bottom = Number(entry, "captureBandBottomM", double.NaN, why, required: false), topBand = Number(entry, "captureBandTopM", double.NaN, why, required: false);
            if (why.Count == 0 && (!(along > 0.0) || !(across > 0.0)))
                why.Add("a capture half-width that is not above 0");
            if (why.Count == 0 && !(topBand > bottom))
                why.Add("a band whose top is not above its bottom");
            if (why.Count > 0)
                Drop("capture box", why);
            else
                spec = spec with { Capture = new CatchCaptureSpec(along, across, bottom, topBand) };
        }

        // The upright window.
        string[] uprightKeys = ["uprightTiltDeg", "uprightAboveM", "uprightRampM"];
        if (Has(uprightKeys))
        {
            var why = new List<string>();
            double tilt = Number(entry, "uprightTiltDeg", double.NaN, why, required: false), above = Number(entry, "uprightAboveM", 0.0, why);
            double ramp = Number(entry, "uprightRampM", spec.UprightRampM, why);
            if (why.Count == 0 && !(tilt >= 0.0 && tilt < 45.0))
                why.Add("an uprightTiltDeg not from 0 to under 45");
            if (why.Count == 0 && (!(above >= 0.0) || !(ramp > 0.0)))
                why.Add("a negative uprightAboveM or an uprightRampM not above 0");
            if (why.Count > 0)
                Drop("upright window", why);
            else
                spec = spec with { UprightTiltDeg = tilt, UprightAboveM = above, UprightRampM = ramp };
        }

        // The speed envelope.
        string[] envelopeKeys = ["approachDecelMs2", "approachEndSpeedMs"];
        if (Has(envelopeKeys))
        {
            var why = new List<string>();
            double decel = Number(entry, "approachDecelMs2", 0.0, why), end = Number(entry, "approachEndSpeedMs", spec.ApproachEndSpeedMs, why);
            if (why.Count == 0 && (!(decel >= 0.0) || !(end >= 0.5)))
                why.Add("a negative approachDecelMs2 or an approachEndSpeedMs under 0.5");
            if (why.Count > 0)
                Drop("speed envelope", why);
            else
                spec = spec with { ApproachDecelMs2 = decel, ApproachEndSpeedMs = end };
        }
        return spec;
    }

    private static void FlushKeepOut(Dictionary<string, (string Value, bool Quoted)>? entry, int line, string source, List<KeepOutSpec> into, List<string> notes, bool approachOnly)
    {
        if (entry == null)
            return;
        string where = $"{source}:{line}";
        string part = entry.TryGetValue("part", out var p) ? p.Value.Trim() : "";
        string label = part.Length > 0 ? $"the keep-out box of '{part}'" : "a keep-out box";
        var problems = new List<string>();
        if (part.Length == 0)
            problems.Add("no part");
        double cx = Number(entry, "centerX", double.NaN, problems), cy = Number(entry, "centerY", double.NaN, problems), cz = Number(entry, "centerZ", double.NaN, problems);
        double ux = Number(entry, "upX", 1.0, problems), uy = Number(entry, "upY", 0.0, problems), uz = Number(entry, "upZ", 0.0, problems);
        // The along axis, +Y unless any of its keys is given.
        bool anyAlong = entry.ContainsKey("alongX") || entry.ContainsKey("alongY") || entry.ContainsKey("alongZ");
        double ax = Number(entry, "alongX", 0.0, problems), ay = Number(entry, "alongY", anyAlong ? 0.0 : 1.0, problems), az = Number(entry, "alongZ", 0.0, problems);
        double ha = Number(entry, "halfAlongM", double.NaN, problems), hc = Number(entry, "halfAcrossM", double.NaN, problems), hu = Number(entry, "halfUpM", double.NaN, problems);
        double margin = Number(entry, "marginM", DefaultKeepOutMarginM, problems);
        double upLength = Math.Sqrt(ux * ux + uy * uy + uz * uz);
        double alongLength = Math.Sqrt(ax * ax + ay * ay + az * az);
        double px = double.NaN, py = double.NaN, pz = double.NaN, across = 0.0;
        if (problems.Count == 0)
        {
            if (!(upLength > 1e-9))
                problems.Add("an up of zero length");
            else
            {
                ux /= upLength; uy /= upLength; uz /= upLength;
                double dot = ax * ux + ay * uy + az * uz;
                px = ax - dot * ux; py = ay - dot * uy; pz = az - dot * uz;
                across = Math.Sqrt(px * px + py * py + pz * pz);
                if (!(alongLength > 1e-9) || !(across > 0.2 * alongLength))
                    problems.Add("an along axis of zero length or too near its up");
            }
            if (!(ha > 0.0) || !(hc > 0.0) || !(hu > 0.0))
                problems.Add("a half size that is not above 0");
            if (!(margin >= 0.0))
                problems.Add("a negative marginM");
        }
        if (problems.Count > 0)
        {
            notes.Add($"{where}: {label} is left out because it has {string.Join(", ", problems)}.");
            return;
        }
        var unknown = entry.Keys.Where(k => !KnownKeepOutKeys.Contains(k)).ToList();
        if (unknown.Count > 0)
            notes.Add($"{where}: {label} has keys that AFC does not read: {string.Join(", ", unknown)}.");
        string catchName = entry.TryGetValue("catch", out var c) ? c.Value.Trim() : "";
        string name = entry.TryGetValue("name", out var n) ? n.Value.Trim() : "";
        into.Add(new KeepOutSpec(part, catchName, name, cx, cy, cz, ux, uy, uz, px / across, py / across, pz / across, ha, hc, hu, margin, source) { ApproachOnly = approachOnly });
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
    private static double Number(Dictionary<string, (string Value, bool Quoted)> entry, string key, double fallback, List<string> problems, bool? required = null)
    {
        if (!entry.TryGetValue(key, out var v))
        {
            if (double.IsNaN(fallback) && (required ?? (key.StartsWith("point", StringComparison.Ordinal) || key.StartsWith("center", StringComparison.Ordinal) || key.StartsWith("half", StringComparison.Ordinal))))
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
