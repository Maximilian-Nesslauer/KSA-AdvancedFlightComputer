namespace AdvancedFlightComputer.Features.LaunchTower;

/// <summary>How an actuator moves its subpart: metres along its axis, or degrees right-handed about its axis through its pivot.</summary>
internal enum ActuatorKind
{
    Translate,
    Hinge,
}

/// <summary>
/// One moving subpart of a tower part, as a mod declares it in its <see cref="TowerDeclarationFile.FileName"/>. Every
/// coordinate is in the full part's assembly frame (KSA +X up, metres), and the axis is a unit vector. A value is an
/// offset from the prefab's rest pose, so 0 is the pose as loaded and <see cref="Min"/> &lt;= 0 &lt;= <see cref="Max"/>.
/// <see cref="Parent"/> is the index of the actuator this one rides on, in the tower's own list, which holds parents
/// before the actuators that ride on them, or -1.
/// </summary>
internal sealed record ActuatorSpec(
    string Name,
    string Label,
    string SubpartId,
    ActuatorKind Kind,
    TowerVec3 Axis,
    TowerVec3? Pivot,
    string Rides,
    int Parent,
    double Min,
    double Max,
    double Rate,
    double Accel,
    double? ContactRate,
    double DisplayBase,
    string Unit)
{
    /// <summary>The value the page shows for <paramref name="value"/>.</summary>
    public double Display(double value) => DisplayBase + value;

    /// <summary>The speed limit, in units per second, while another vehicle is near the tower or not.</summary>
    public double RateLimit(bool nearContact)
        => nearContact && ContactRate is double contact ? Math.Min(Rate, contact) : Rate;

    public double Clamp(double value) => double.IsFinite(value) ? Math.Clamp(value, Min, Max) : 0.0;
}

/// <summary>
/// A rule between two actuators of one tower. The guard is clear while its value is at most <see cref="ClearAt"/>
/// (or at least it, when <see cref="ClearBelow"/> is false). While the guard is not clear, the blocked actuator may not
/// go into the band between <see cref="From"/> and <see cref="To"/>; while the blocked actuator is in the band, the
/// guard may not move away from clear. The ends of the band count as outside it, so the blocked actuator may wait at
/// an end.
/// </summary>
internal sealed record InterlockSpec(int Guard, int Blocks, bool ClearBelow, double ClearAt, double From, double To)
{
    public bool GuardClear(double guardValue) => ClearBelow ? guardValue <= ClearAt : guardValue >= ClearAt;

    public bool InBand(double blockedValue) => blockedValue > From && blockedValue < To;
}

/// <summary>A named set of commands. Each pair is an actuator index and a value inside that actuator's range.</summary>
internal sealed record PresetSpec(string Name, (int Actuator, double Value)[] Values);

/// <summary>
/// A tower part and everything AFC moves on it. <see cref="PartId"/> is the full part's template id. The booster
/// axis is the point at grade, in the part's assembly frame, that SEAT TOWER puts over the <see cref="Pad"/>
/// landmark. <see cref="Aero"/> false means the part gives no aero mesh of its own.
/// </summary>
internal sealed record TowerSpec(
    string PartId,
    string Name,
    bool Aero,
    TowerVec3? BoosterAxis,
    string Pad,
    double? PadClearM,
    ActuatorSpec[] Actuators,
    InterlockSpec[] Interlocks,
    PresetSpec[] Presets,
    string Source)
{
    /// <summary>The index of the actuator named <paramref name="name"/>, or -1. Names are matched exactly.</summary>
    public int IndexOf(string name)
    {
        for (int i = 0; i < Actuators.Length; i++)
            if (string.Equals(Actuators[i].Name, name, StringComparison.Ordinal))
                return i;
        return -1;
    }

    public PresetSpec? Preset(string name)
    {
        foreach (PresetSpec preset in Presets)
            if (string.Equals(preset.Name, name, StringComparison.Ordinal))
                return preset;
        return null;
    }
}
