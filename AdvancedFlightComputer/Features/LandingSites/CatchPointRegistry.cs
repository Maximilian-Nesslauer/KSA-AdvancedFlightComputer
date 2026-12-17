using AdvancedFlightComputer.Core;
using Brutal.Logging;
using Brutal.Numerics;
using KSA;

namespace AdvancedFlightComputer.Features.LandingSites;

/// <summary>
/// One vehicle's catch point where it stands now: the part it is on, the point's latitude, longitude and altitude above the mean radius of its body, and its
/// up and line directions in the body-fixed frame (CCF); the line is NaN when the catch has none.
/// </summary>
internal sealed record CatchTarget(
    Vehicle Vehicle,
    CatchPointSpec Spec,
    uint PartId,
    IParentBody Body,
    double LatDeg,
    double LonDeg,
    double AltitudeM)
{
    /// <summary>The name a list shows: the declaration's name, or the vehicle's.</summary>
    public string Name => Spec.Name.Length > 0 ? Spec.Name : Vehicle.Id;

    /// <summary>The catch point in CCF, m.</summary>
    public double3 PointCcf { get; init; }

    /// <summary>The catch's up in CCF, a unit vector.</summary>
    public double3 UpCcf { get; init; }

    /// <summary>The catch's line in CCF, a unit vector, or NaN for none (<see cref="CatchPointSpec.HasLine"/>).</summary>
    public double3 LineCcf { get; init; } = new(double.NaN, double.NaN, double.NaN);

    /// <summary>The catch's open side in CCF, a unit vector normal to its up, or NaN for none (<see cref="CatchPointSpec.HasOpen"/>).</summary>
    public double3 OpenCcf { get; init; } = new(double.NaN, double.NaN, double.NaN);

    /// <summary>The keep-out boxes round the catch where they stand now (TryLocate only; empty from InSession).</summary>
    public IReadOnlyList<LocatedBox> KeepOuts { get; init; } = [];
}

/// <summary>A keep-out box where it stands now: its centre and three unit axes (up, along, across = up x along) in CCF, its raw half sizes and its margin, m.</summary>
internal sealed record LocatedBox(string Name, double3 CenterCcf, double3 UpCcf, double3 AlongCcf, double3 AcrossCcf,
                                  double HalfAlongM, double HalfAcrossM, double HalfUpM, double MarginM)
{
    /// <summary>Air to keep out of on the approach, not structure (KeepOutSpec.ApproachOnly).</summary>
    public bool ApproachOnly { get; init; }
}

/// <summary>
/// The catch points that enabled mods declare in their <see cref="CatchPointFile.FileName"/>, read once at load, and the
/// vehicles of the session that carry one. A vehicle has a catch point while its tree holds a part of a declared template,
/// a subpart included. The fittings of the same files say where a craft is caught (<see cref="FittingOf"/>).
/// AFC and the mod do not reference each other.
/// </summary>
internal static class CatchPointRegistry
{
    private static readonly object _gate = new();
    private static Dictionary<string, CatchPointSpec[]> _byPart = new(StringComparer.Ordinal);
    private static Dictionary<string, CatchFittingSpec[]> _fittingsByPart = new(StringComparer.Ordinal);
    private static Dictionary<string, KeepOutSpec[]> _keepOutsByPart = new(StringComparer.Ordinal);

    /// <summary>How far from a catch point a vehicle's keep-out boxes count, m: the structure round a catch is often several vehicles (a tower, its launch mount).</summary>
    internal const double KeepOutRangeM = 2000.0;

    // Subparts nest a few levels at most; the bound keeps a malformed tree from running away.
    private const int MaxSubpartDepth = 8;

    internal static int Count
    {
        get
        {
            lock (_gate)
                return _byPart.Values.Sum(specs => specs.Length);
        }
    }

    internal static int FittingCount
    {
        get
        {
            lock (_gate)
                return _fittingsByPart.Values.Sum(specs => specs.Length);
        }
    }

    internal static void Load() => LoadFrom(LandingSiteRegistry.EnabledModFolders());

    /// <summary>Replaces the declarations with those in the catch point files of these folders. A file that cannot be read costs its own entries.</summary>
    internal static void LoadFrom(IEnumerable<(string ModId, string Folder)> folders)
    {
        var specs = new List<CatchPointSpec>();
        var fittings = new List<CatchFittingSpec>();
        var keepOuts = new List<KeepOutSpec>();
        var notes = new List<string>();
        int files = 0;
        foreach ((string modId, string folder) in folders)
        {
            string path = Path.Combine(folder, CatchPointFile.FileName);
            if (!File.Exists(path))
                continue;
            files++;
            try
            {
                CatchPointFile.Parse(File.ReadAllLines(path), $"{modId}/{CatchPointFile.FileName}", specs, fittings, keepOuts, notes);
            }
            catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
            {
                notes.Add($"{modId}/{CatchPointFile.FileName} could not be read: {ex.Message}");
            }
        }
        foreach (string note in notes)
            DefaultCategory.Log.Warning("[AFC] Catch points: " + note);
        if (files > 0)
            DefaultCategory.Log.Info($"[AFC] Catch points: {specs.Count} catch point(s), {fittings.Count} fitting(s) and {keepOuts.Count} keep-out box(es) read from {files} mod file(s).");
        lock (_gate)
        {
            _byPart = specs.GroupBy(s => s.PartId, StringComparer.Ordinal).ToDictionary(g => g.Key, g => g.ToArray(), StringComparer.Ordinal);
            _fittingsByPart = fittings.GroupBy(s => s.PartId, StringComparer.Ordinal).ToDictionary(g => g.Key, g => g.ToArray(), StringComparer.Ordinal);
            _keepOutsByPart = keepOuts.GroupBy(s => s.PartId, StringComparer.Ordinal).ToDictionary(g => g.Key, g => g.ToArray(), StringComparer.Ordinal);
        }
    }

    internal static void Reset()
    {
        lock (_gate)
        {
            _byPart = new Dictionary<string, CatchPointSpec[]>(StringComparer.Ordinal);
            _fittingsByPart = new Dictionary<string, CatchFittingSpec[]>(StringComparer.Ordinal);
            _keepOutsByPart = new Dictionary<string, KeepOutSpec[]>(StringComparer.Ordinal);
        }
    }

    /// <summary>The catch points of every vehicle of the loaded system, where each stands now. Empty when no mod declares one.</summary>
    internal static List<CatchTarget> InSession()
    {
        var found = new List<CatchTarget>();
        Dictionary<string, CatchPointSpec[]> byPart;
        lock (_gate)
            byPart = _byPart;
        if (byPart.Count == 0)
            return found;
        foreach (Astronomical astronomical in LoadedVehicles.All)
        {
            if (astronomical is not Vehicle vehicle || vehicle is KittenEva || vehicle.IsDisposed
                || vehicle.Orbit?.Parent is not IParentBody body)
                continue;
            foreach (Part part in AllParts(vehicle))
            {
                if (part.Template == null || !byPart.TryGetValue(part.Template.Id, out CatchPointSpec[]? specs))
                    continue;
                foreach (CatchPointSpec spec in specs)
                    found.Add(Where(vehicle, body, part, spec));
            }
        }
        return found;
    }

    /// <summary>
    /// Where the catch point <paramref name="spec"/> on part <paramref name="partId"/> of <paramref name="vehicle"/> stands now, for a catch aimed at it. False when the
    /// vehicle is gone, has left its body, or no longer has that part.
    /// </summary>
    internal static bool TryLocate(Vehicle vehicle, uint partId, CatchPointSpec spec, out CatchTarget target)
    {
        target = null!;
        if (vehicle == null || vehicle.IsDisposed || vehicle.Orbit?.Parent is not IParentBody body)
            return false;
        foreach (Part part in AllParts(vehicle))
        {
            if (part.InstanceId != partId || part.Template == null || part.Template.Id != spec.PartId)
                continue;
            target = Where(vehicle, body, part, spec);
            target = target with { KeepOuts = KeepOutsNear(body, target) };
            return true;
        }
        return false;
    }

    /// <summary>
    /// The keep-out boxes round a catch where they stand now: every declared box on a part (or subpart) of any vehicle of the same body within <see cref="KeepOutRangeM"/>
    /// of the catch point, the catcher's own included, whose catch name is "" or the catch's. The structure a craft must keep clear of is often more than the catcher.
    /// </summary>
    private static IReadOnlyList<LocatedBox> KeepOutsNear(IParentBody body, CatchTarget target)
    {
        Dictionary<string, KeepOutSpec[]> byPart;
        lock (_gate)
            byPart = _keepOutsByPart;
        if (byPart.Count == 0)
            return [];
        var found = new List<LocatedBox>();
        foreach (Astronomical astronomical in LoadedVehicles.All)
        {
            if (astronomical is not Vehicle vehicle || vehicle is KittenEva || vehicle.IsDisposed || !ReferenceEquals(vehicle.Orbit?.Parent, body))
                continue;
            double3 at = vehicle.Orbit.StateVectors.PositionCci.Transform(body.GetCci2Ccf());
            if ((at - target.PointCcf).Length() > KeepOutRangeM)
                continue;
            foreach (Part part in AllParts(vehicle))
            {
                if (part.Template == null || !byPart.TryGetValue(part.Template.Id, out KeepOutSpec[]? specs))
                    continue;
                foreach (KeepOutSpec k in specs)
                {
                    if (k.CatchName.Length > 0 && !string.Equals(k.CatchName, target.Spec.Name, StringComparison.Ordinal))
                        continue;
                    double3 center = PointCcf(vehicle, body, part, new double3(k.CenterX, k.CenterY, k.CenterZ));
                    double3 up = DirectionCcf(vehicle, body, part, new double3(k.UpX, k.UpY, k.UpZ));
                    double3 along = DirectionCcf(vehicle, body, part, new double3(k.AlongX, k.AlongY, k.AlongZ));
                    double3 across = double3.Cross(up, along);
                    if (!double.IsFinite(center.X) || !double.IsFinite(up.X) || !double.IsFinite(along.X) || across.Length() < 0.5)
                        continue;
                    found.Add(new LocatedBox(k.Label, center, up, along, double3.Normalize(across), k.HalfAlongM, k.HalfAcrossM, k.HalfUpM, k.MarginM) { ApproachOnly = k.ApproachOnly });
                }
            }
        }
        return found;
    }

    /// <summary>The fitting <paramref name="vehicle"/> is caught by: the first part of its tree, subparts included, whose template a file declares a fitting for. False for none.</summary>
    internal static bool FittingOf(Vehicle vehicle, out Part part, out CatchFittingSpec fitting)
    {
        part = null!;
        fitting = null!;
        Dictionary<string, CatchFittingSpec[]> byPart;
        lock (_gate)
            byPart = _fittingsByPart;
        if (vehicle == null || vehicle.IsDisposed || byPart.Count == 0)
            return false;
        foreach (Part p in AllParts(vehicle))
        {
            if (p.Template == null || !byPart.TryGetValue(p.Template.Id, out CatchFittingSpec[]? specs) || specs.Length == 0)
                continue;
            part = p;
            fitting = specs[0];
            return true;
        }
        return false;
    }

    /// <summary>
    /// Whether <paramref name="target"/>'s catch point stands on a launch clamp (Core.LaunchClamps): a tower built into the craft with its mount, which stays on the
    /// pad at lift-off and becomes a craft of its own. RETURN TO offers such a tower to the craft's own boosters.
    /// </summary>
    internal static bool OnLaunchClamp(CatchTarget target)
    {
        if (target?.Vehicle == null || target.Vehicle.IsDisposed || !Core.LaunchClamps.Any)
            return false;
        foreach (Part part in AllParts(target.Vehicle))
            if (part.InstanceId == target.PartId)
                return Core.LaunchClamps.IsClamp(part);
        return false;
    }

    /// <summary>
    /// Finds the catch point on part <paramref name="partId"/> with <paramref name="spec"/> on whichever craft holds that part now: a tower that left with the launch
    /// mount at lift-off is on a new craft, the same part (instance ids survive a split). False when no craft holds it.
    /// </summary>
    internal static bool TryLocateAnywhere(Vehicle hint, uint partId, CatchPointSpec spec, out CatchTarget target)
    {
        if (TryLocate(hint, partId, spec, out target))
            return true;
        foreach (CatchTarget found in InSession())
            if (found.PartId == partId && ReferenceEquals(found.Spec, spec))
                return TryLocate(found.Vehicle, partId, spec, out target);
        return false;
    }

    /// <summary>
    /// Whether the stage rooted at <paramref name="root"/> (that part and every part under it in the tree, subparts included) carries a fitting: what RETURN TO asks
    /// before it offers a booster a catch. The whole stack's own fitting is the first in tree order, often the ship's, so the booster's must be looked for under its root.
    /// </summary>
    internal static bool StageHasFitting(Part root)
    {
        Dictionary<string, CatchFittingSpec[]> byPart;
        lock (_gate)
            byPart = _fittingsByPart;
        if (root == null || byPart.Count == 0)
            return false;
        var stack = new Stack<(Part Part, int Depth)>();
        stack.Push((root, 0));
        while (stack.Count > 0)
        {
            (Part part, int depth) = stack.Pop();
            if (part.Template != null && byPart.TryGetValue(part.Template.Id, out CatchFittingSpec[]? specs) && specs.Length > 0)
                return true;
            if (depth < MaxSubpartDepth)
                foreach (Part sub in part.SubParts)
                    stack.Push((sub, depth + 1));
            foreach (Part child in part.TreeChildren)
                stack.Push((child, 0));
        }
        return false;
    }

    /// <summary>The fitting's point in the vehicle's assembly frame (the body frame), m, from the vehicle's origin, and its line there (NaN for none).</summary>
    internal static (double3 Point, double3 Line) FittingInVehicle(Part part, CatchFittingSpec fitting)
    {
        double3 point = part.PositionVehicleAsmb + new double3(fitting.PointX, fitting.PointY, fitting.PointZ).Transform(part.Asmb2VehicleAsmb);
        double3 line = fitting.HasLine
            ? new double3(fitting.LineX, fitting.LineY, fitting.LineZ).Transform(part.Asmb2VehicleAsmb)
            : new double3(double.NaN, double.NaN, double.NaN);
        return (point, line);
    }

    // The parts of a tree and every subpart under each, depth first.
    private static IEnumerable<Part> AllParts(Vehicle vehicle)
    {
        var stack = new Stack<(Part Part, int Depth)>();
        Part[] top = vehicle.Parts.Parts.ToArray();
        for (int i = top.Length - 1; i >= 0; i--)
            stack.Push((top[i], 0));
        while (stack.Count > 0)
        {
            (Part part, int depth) = stack.Pop();
            yield return part;
            if (depth >= MaxSubpartDepth)
                continue;
            Part[] subs = part.SubParts.ToArray();
            for (int i = subs.Length - 1; i >= 0; i--)
                stack.Push((subs[i], depth + 1));
        }
    }

    private static CatchTarget Where(Vehicle vehicle, IParentBody body, Part part, CatchPointSpec spec)
    {
        double3 ccf = PointCcf(vehicle, body, part, spec);
        double3 lla = body.GetLlaFromCcf(ccf);
        double3 up = DirectionCcf(vehicle, body, part, new double3(spec.UpX, spec.UpY, spec.UpZ));
        double3 line = spec.HasLine
            ? DirectionCcf(vehicle, body, part, new double3(spec.LineX, spec.LineY, spec.LineZ))
            : new double3(double.NaN, double.NaN, double.NaN);
        return new CatchTarget(vehicle, spec, part.InstanceId, body, lla.X, LandingSiteFile.NormalizeLonDeg(lla.Y), ccf.Length() - body.MeanRadius)
        {
            PointCcf = ccf,
            UpCcf = up,
            LineCcf = line,
            OpenCcf = spec.HasOpen ? DirectionCcf(vehicle, body, part, new double3(spec.OpenX, spec.OpenY, spec.OpenZ)) : new double3(double.NaN, double.NaN, double.NaN),
        };
    }

    // A direction of the part's assembly frame in the body-fixed frame, through the same transforms as the point.
    private static double3 DirectionCcf(Vehicle vehicle, IParentBody body, Part part, double3 local)
    {
        double3 d = local.Transform(part.Asmb2VehicleAsmb).Transform(vehicle.GetAsmb2Cci()).Transform(body.GetCci2Ccf());
        double length = d.Length();
        return length > 1e-12 ? d * (1.0 / length) : new double3(double.NaN, double.NaN, double.NaN);
    }

    // The point in the part's assembly frame, carried into the vehicle's assembly frame, measured from the centre of mass the orbit's position is of, and turned into the body-fixed frame.
    private static double3 PointCcf(Vehicle vehicle, IParentBody body, Part part, CatchPointSpec spec)
        => PointCcf(vehicle, body, part, new double3(spec.PointX, spec.PointY, spec.PointZ));

    private static double3 PointCcf(Vehicle vehicle, IParentBody body, Part part, double3 local)
    {
        double3 inVehicle = part.PositionVehicleAsmb + local.Transform(part.Asmb2VehicleAsmb);
        float3 comF = vehicle.CenterOfMassAsmbF;
        double3 fromCom = inVehicle - new double3(comF.X, comF.Y, comF.Z);
        double3 cci = vehicle.Orbit.StateVectors.PositionCci + fromCom.Transform(vehicle.GetAsmb2Cci());
        return cci.Transform(body.GetCci2Ccf());
    }
}
