using KSA;

namespace AdvancedFlightComputer.Api;

/// <summary>
/// For other mods: tell AFC's landing guidance that something outside the craft has it, or has given up on it. A mod that holds or catches craft (a cradle, a
/// clamp, arms on a tower) reports on each frame it knows, and AFC reads the report in the same frame's guidance step. AFC names no other mod and needs none; the
/// other mod binds <see cref="Report"/> by reflection, so neither references the other.
/// <para>
/// <b><see cref="Held"/></b>: the craft is held by something else. AFC treats it as a touchdown: it cuts the engines, stops steering (gimbals, RCS and its own
/// attitude hold are let go) and ends the landing, exactly as it does on ground contact.
/// </para>
/// <para>
/// <b><see cref="WaveOff"/></b>: the capture the craft was flying to was abandoned. While the craft's LAND AT is a catch point (AFC menu > TARGETS > CATCHES), AFC
/// gives the catch up and diverts to the catch's own divert site (its <c>divertSite</c> in AfcCatchPoints.toml), else the nearest pad within 3 km of the catch point,
/// else the ground under the catch point, the way it would after a pick from the LAND AT list. Without a catch it changes nothing.
/// </para>
/// <para>
/// <b><see cref="Cradled"/></b>: a pad of the catcher bears on the craft and the catcher has taken the craft's place as its new centre (it closes on the craft where
/// it is, not where it meant to catch it). AFC holds the craft there: from the first report its plan ends upright under where the craft's catch fitting (its pins) was, it keeps
/// descending at its touchdown sink, and it cuts nothing; Held still ends the landing. Report it on every frame it holds, as Held. A sender reports it only when
/// <see cref="KindsKnown"/> is 3 or more (read by reflection): an AFC without that field knows kinds 1 and 2 only and refuses it.
/// </para>
/// Main thread only: call from a game-loop hook, such as a Universe.ApplyVehicleSolvers postfix, which runs ahead of AFC's step in the same frame.
/// </summary>
public static class ExternalContact
{
    /// <summary>The version of this contract. A breaking change bumps it and adds a new method beside <see cref="Report"/>.</summary>
    public const int SchemaVersion = 1;

    /// <summary>The craft is held by something else: cut the engines, stop steering, end the landing.</summary>
    public const int Held = 1;

    /// <summary>The capture was abandoned: abandon the approach to it.</summary>
    public const int WaveOff = 2;

    /// <summary>A pad bears on the craft and the catcher has re-centred on it: hold the craft where it is across, keep descending, cut nothing.</summary>
    public const int Cradled = 3;

    /// <summary>
    /// The highest kind this AFC takes (1 to KindsKnown). New in the kinds after <see cref="WaveOff"/>; <see cref="SchemaVersion"/> stays 1, so a sender that checks
    /// it exactly still binds. A sender reads this by reflection and treats a missing field as 2.
    /// </summary>
    public const int KindsKnown = ContactBook<Vehicle>.MaxKind;

    /// <summary>The longest one report holds, s; a longer <c>validForS</c> is cut to this.</summary>
    public const double MaxValidForS = ContactBook<Vehicle>.MaxValidForS;

    private static readonly ContactBook<Vehicle> Book = new();

    /// <summary>
    /// Reports <paramref name="kind"/> (<see cref="Held"/>, <see cref="WaveOff"/> or <see cref="Cradled"/>) for <paramref name="vehicle"/>, holding for <paramref name="validForS"/> seconds of
    /// sim time (at most <see cref="MaxValidForS"/>). Report again on every frame it is still true: a report that is not renewed lapses, so a sender that stops or
    /// faults never leaves a craft marked. A null vehicle, an unknown kind or a time that is not positive is ignored.
    /// </summary>
    public static void Report(Vehicle vehicle, int kind, double validForS)
        => Book.Report(vehicle, kind, Universe.GetElapsedSeconds(), validForS);

    /// <summary>Whether some mod reports that <paramref name="vehicle"/> is held now.</summary>
    internal static bool IsHeld(Vehicle vehicle) => Book.Holds(vehicle, Held, Universe.GetElapsedSeconds());

    /// <summary>Whether some mod reports a wave-off for <paramref name="vehicle"/> now.</summary>
    internal static bool IsWaveOff(Vehicle vehicle) => Book.Holds(vehicle, WaveOff, Universe.GetElapsedSeconds());

    /// <summary>Whether some mod reports that its catcher has re-centred on <paramref name="vehicle"/> now.</summary>
    internal static bool IsCradled(Vehicle vehicle) => Book.Holds(vehicle, Cradled, Universe.GetElapsedSeconds());

    /// <summary>Marks the wave-off of <paramref name="vehicle"/> handled; only a new report raises it again.</summary>
    internal static void ConsumeWaveOff(Vehicle vehicle) => Book.Consume(vehicle, WaveOff);

    internal static void Forget(Vehicle vehicle) => Book.Clear(vehicle);
}
