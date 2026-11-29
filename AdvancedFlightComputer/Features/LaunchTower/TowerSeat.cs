using AdvancedFlightComputer.Core;
using Brutal.Logging;
using Brutal.Numerics;
using KSA;

namespace AdvancedFlightComputer.Features.LaunchTower;

/// <summary>Whether SEAT TOWER may run for a tower now, why not, and how far the booster axis is from the pad.</summary>
internal readonly record struct SeatCheck(bool Can, string Why, double OffsetM, string Pad);

/// <summary>
/// SEAT TOWER. A launch puts the craft's centre of mass over its landmark; the tower is launched once at its own plain
/// landmark beside the pad, and this moves it so the declared booster axis stands over the pad landmark. It is one
/// Vehicle.TeleportToLocation, whose latitude and longitude are the pad's, shifted by the axis-to-centre-of-mass
/// offset: a launched craft's assembly frame is +X up, +Y east, +Z north, and the teleport puts the craft in that
/// frame, so the offset's Y and Z are east and north. The height comes from the craft's collider box, which the
/// teleport reads. It runs only from the button, and only while the tower stands alone and still on the ground near
/// the pad with no other craft at the pad, so it never teleports into a stack. Requests are carried out in the tower
/// tick, on the main thread.
/// </summary>
internal static class TowerSeat
{
    /// <summary>The farthest the booster axis may be from the pad, m.</summary>
    internal const double SeatRangeM = 150.0;

    /// <summary>No other craft may be this close to the pad, m.</summary>
    internal const double PadClearM = 60.0;

    /// <summary>Two towers whose axes are this close to one pad stand at the same pad, m.</summary>
    internal const double SamePadM = 100.0;

    /// <summary>The axis counts as seated within this distance of the pad, m.</summary>
    internal const double SeatedM = 0.05;

    private static readonly List<TowerHandle> _requests = new();

    internal static void Request(TowerHandle t)
    {
        foreach (TowerHandle r in _requests)
            if (ReferenceEquals(r.Part, t.Part))
                return;
        _requests.Add(t);
    }

    internal static void Tick()
    {
        if (_requests.Count == 0)
            return;
        foreach (TowerHandle t in _requests)
        {
            SeatCheck check = Check(t);
            if (!check.Can)
            {
                DefaultCategory.Log.Warning($"[AFC] Launch towers: SEAT TOWER for '{t.Vehicle.Id}' did not run: {check.Why}.");
                continue;
            }
            TrySeat(t);
        }
        _requests.Clear();
    }

    internal static void OnVehicleDisposed(Vehicle vehicle) => _requests.RemoveAll(r => ReferenceEquals(r.Vehicle, vehicle));

    internal static void Reset() => _requests.Clear();

    /// <summary>Whether <paramref name="t"/> may be seated now. The reason is upper case for the page.</summary>
    internal static SeatCheck Check(TowerHandle t)
    {
        TowerSpec spec = t.Spec;
        Vehicle vehicle = t.Vehicle;
        if (!t.Usable)
            return new SeatCheck(false, "TOWER NOT BOUND", double.NaN, spec.Pad);
        if (spec.BoosterAxis is null || spec.Pad.Length == 0)
            return new SeatCheck(false, "THE DECLARATION NAMES NO PAD OR BOOSTER AXIS", double.NaN, spec.Pad);
        if (!TryPad(vehicle, spec, out _, out double3 padCce))
            return new SeatCheck(false, $"PAD '{spec.Pad}' IS NOT ON THIS BODY", double.NaN, spec.Pad);
        double offset = HorizontalDistance(AxisCce(t), padCce);
        if (!TowerRegistry.OnlyTowers(vehicle.Parts))
            return new SeatCheck(false, "THE TOWER IS PART OF A CRAFT: LAUNCH IT ON ITS OWN", offset, spec.Pad);
        if (!vehicle.Situation.HasTerrainContact() || vehicle.GetSurfaceSpeed() >= 0.5)
            return new SeatCheck(false, "THE TOWER IS NOT STANDING STILL ON THE GROUND", offset, spec.Pad);
        if (!(offset <= SeatRangeM))
            return new SeatCheck(false, $"THE TOWER IS {offset:0} M FROM {spec.Pad.ToUpperInvariant()}, MORE THAN {SeatRangeM:0} M", offset, spec.Pad);
        // Another tower counts too: a seat must never put one tower into another.
        if (CraftAtPad(vehicle, padCce, towersToo: true) is { } craft)
            return new SeatCheck(false, $"'{craft.Id}' IS WITHIN {PadClearM:0} M OF THE PAD", offset, spec.Pad);
        return new SeatCheck(true, "", offset, spec.Pad);
    }

    /// <summary>A craft other than a tower that stands within <see cref="PadClearM"/> of the tower's pad (its bounding sphere counted), or null: a stack on the pad.</summary>
    internal static Vehicle? CraftAtPad(TowerHandle t)
        => t.Spec.Pad.Length > 0 && TryPad(t.Vehicle, t.Spec, out _, out double3 padCce) ? CraftAtPad(t.Vehicle, padCce, towersToo: false) : null;

    private static Vehicle? CraftAtPad(Vehicle tower, double3 padCce, bool towersToo)
    {
        foreach (Astronomical other in LoadedVehicles.All)
        {
            if (other is not Vehicle craft || craft.IsDisposed || ReferenceEquals(craft, tower) || !ReferenceEquals(craft.Parent, tower.Parent))
                continue;
            if (HorizontalDistance(craft.GetPositionCce(), padCce) < PadClearM + craft.BoundingSphereRadiusBody
                && (towersToo || !TowerRegistry.OnlyTowers(craft.Parts)))
                return craft;
        }
        return null;
    }

    /// <summary>Another usable tower whose booster axis stands within <see cref="SamePadM"/> of the same pad, or null.</summary>
    internal static TowerHandle? OtherTowerAtPad(TowerHandle t)
    {
        if (t.Spec.Pad.Length == 0 || t.Spec.BoosterAxis is null || !TryPad(t.Vehicle, t.Spec, out _, out double3 padCce))
            return null;
        if (HorizontalDistance(AxisCce(t), padCce) > SamePadM)
            return null;
        foreach (TowerHandle other in LaunchTowers.Loaded)
        {
            if (ReferenceEquals(other.Part, t.Part) || !other.Usable || other.Spec.BoosterAxis is null
                || !string.Equals(other.Spec.Pad, t.Spec.Pad, StringComparison.Ordinal) || !ReferenceEquals(other.Vehicle.Parent, t.Vehicle.Parent))
                continue;
            if (HorizontalDistance(AxisCce(other), padCce) <= SamePadM)
                return other;
        }
        return null;
    }

    private static void TrySeat(TowerHandle t)
    {
        Vehicle vehicle = t.Vehicle;
        if (!TryPad(vehicle, t.Spec, out Celestial? body, out _) || body!.GetLocation(t.Spec.Pad) is not { } site)
            return;
        // The axis in the craft's assembly frame, from its centre of mass; after the teleport X is up, Y east and Z north.
        double3 axis = LaunchTowers.TowerToVehicleAsmb(t.Part, TowerState.ToGame(t.Spec.BoosterAxis!.Value));
        double3 off = axis - vehicle.CenterOfMassAsmb;
        double lat = site.Latitude.ToDegrees();
        double lon = site.Longitude.ToDegrees();
        double r = body.MeanRadius;
        double latDeg = lat - off.Z / r * (180.0 / Math.PI);
        double lonDeg = lon - off.Y / (r * Math.Cos(lat * (Math.PI / 180.0))) * (180.0 / Math.PI);
        if (!double.IsFinite(latDeg) || !double.IsFinite(lonDeg))
            return;
        vehicle.TeleportToLocation(body, latDeg, lonDeg);
        DefaultCategory.Log.Info($"[AFC] Launch towers: SEAT TOWER moves '{vehicle.Id}' so its booster axis stands on '{t.Spec.Pad}' (offset {off.Y:0.00} m east, {off.Z:0.00} m north of its centre of mass).");
    }

    // The pad landmark on the tower's body, as a point of that body's CCE frame at its mean radius.
    private static bool TryPad(Vehicle vehicle, TowerSpec spec, out Celestial? body, out double3 padCce)
    {
        padCce = default;
        body = vehicle.Parent as Celestial;
        if (body == null || spec.Pad.Length == 0)
            return false;
        LocationReference? site = body.GetLocation(spec.Pad);
        if (site == null)
        {
            LogHelper.WarnOnce($"launch-tower-pad:{spec.PartId}:{body.Id}",
                $"[AFC] Launch towers: tower '{spec.Name}' ({spec.Source}) names pad '{spec.Pad}', which is no landmark of {body.Id}, so SEAT TOWER cannot run there.");
            return false;
        }
        padCce = body.MeanRadius * body.GetDirCcfFromLatLon(site.Latitude.ToDegrees(), site.Longitude.ToDegrees()).Transform(body.GetCcf2Cce());
        return true;
    }

    private static double3 AxisCce(TowerHandle t) => LaunchTowers.TowerToCce(t, TowerState.ToGame(t.Spec.BoosterAxis!.Value));

    // The distance along the ground: the part of the separation across the pad's vertical.
    private static double HorizontalDistance(double3 pointCce, double3 padCce)
    {
        double3 up = padCce.Normalized();
        double3 d = pointCce - padCce;
        return (d - double3.Dot(d, up) * up).Length();
    }
}
