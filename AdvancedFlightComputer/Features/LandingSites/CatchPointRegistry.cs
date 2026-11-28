using AdvancedFlightComputer.Core;
using Brutal.Logging;
using Brutal.Numerics;
using KSA;

namespace AdvancedFlightComputer.Features.LandingSites;

/// <summary>One vehicle's catch point where it stands now: the part it is on, and the point's latitude, longitude and altitude above the mean radius of its body.</summary>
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
}

/// <summary>
/// The catch points that enabled mods declare in their <see cref="CatchPointFile.FileName"/>, read once at load, and the
/// vehicles of the session that carry one. A vehicle has a catch point while its tree holds a part of a declared template.
/// AFC and the mod do not reference each other.
/// </summary>
internal static class CatchPointRegistry
{
    private static readonly object _gate = new();
    private static Dictionary<string, CatchPointSpec[]> _byPart = new(StringComparer.Ordinal);

    internal static int Count
    {
        get
        {
            lock (_gate)
                return _byPart.Values.Sum(specs => specs.Length);
        }
    }

    internal static void Load() => LoadFrom(LandingSiteRegistry.EnabledModFolders());

    /// <summary>Replaces the declarations with those in the catch point files of these folders. A file that cannot be read costs its own entries.</summary>
    internal static void LoadFrom(IEnumerable<(string ModId, string Folder)> folders)
    {
        var specs = new List<CatchPointSpec>();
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
                CatchPointFile.Parse(File.ReadAllLines(path), $"{modId}/{CatchPointFile.FileName}", specs, notes);
            }
            catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
            {
                notes.Add($"{modId}/{CatchPointFile.FileName} could not be read: {ex.Message}");
            }
        }
        foreach (string note in notes)
            DefaultCategory.Log.Warning("[AFC] Catch points: " + note);
        if (files > 0)
            DefaultCategory.Log.Info($"[AFC] Catch points: {specs.Count} read from {files} mod file(s).");
        lock (_gate)
            _byPart = specs.GroupBy(s => s.PartId, StringComparer.Ordinal).ToDictionary(g => g.Key, g => g.ToArray(), StringComparer.Ordinal);
    }

    internal static void Reset()
    {
        lock (_gate)
            _byPart = new Dictionary<string, CatchPointSpec[]>(StringComparer.Ordinal);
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
            foreach (Part part in vehicle.Parts.Parts)
            {
                if (part.Template == null || !byPart.TryGetValue(part.Template.Id, out CatchPointSpec[]? specs))
                    continue;
                foreach (CatchPointSpec spec in specs)
                {
                    double3 lla = body.GetLlaFromCcf(PointCcf(vehicle, body, part, spec));
                    found.Add(new CatchTarget(vehicle, spec, part.InstanceId, body, lla.X, LandingSiteFile.NormalizeLonDeg(lla.Y), lla.Z));
                }
            }
        }
        return found;
    }

    // The point in the part's assembly frame, carried into the vehicle's assembly frame, measured from the centre of mass the orbit's position is of, and turned into the body-fixed frame.
    private static double3 PointCcf(Vehicle vehicle, IParentBody body, Part part, CatchPointSpec spec)
    {
        var local = new double3(spec.PointX, spec.PointY, spec.PointZ);
        double3 inVehicle = part.PositionVehicleAsmb + local.Transform(part.Asmb2VehicleAsmb);
        float3 comF = vehicle.CenterOfMassAsmbF;
        double3 fromCom = inVehicle - new double3(comF.X, comF.Y, comF.Z);
        double3 cci = vehicle.Orbit.StateVectors.PositionCci + fromCom.Transform(vehicle.GetAsmb2Cci());
        return cci.Transform(body.GetCci2Ccf());
    }
}
