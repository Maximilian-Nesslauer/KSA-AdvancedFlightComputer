using System;
using System.Collections.Generic;
using System.Linq;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>An event of a solved plan with what <see cref="PlanQuantity"/> needs to read it.</summary>
/// <param name="At">What the craft aims at there.</param>
/// <param name="End">The state about the centre of the leg into the event, flown from the start of that leg. Null at the departure, and where the leg ends in the air.</param>
public sealed record PlanVisit(PlanSystem System, PlanSolution Solution, int Index, PlanEvent Event, PlanBody Body, FlownStop At, (V3 R, V3 V)? End)
{
    public PlanStop Stop => Solution.Stops[Index];
    public PlanLeg? Into => Index > 0 ? Solution.Legs[Index - 1] : null;
    public PlanLeg? Away => Index < Solution.Legs.Count ? Solution.Legs[Index] : null;
    public double Time => Into?.Arrive ?? Away!.Depart;

    /// <summary>The body the leg ends at moves on its own, and is not the centre.</summary>
    public bool Meets => Into is { } leg && (leg.Centre == null || leg.Centre != Body);

    /// <summary>The speed far from the body, km/s, from the flown leg.</summary>
    public double? Far => Meets && End is { } end ? (end.V - Body.Orbit.At(Time).V).Length : null;

    /// <summary>The speed at the top of the air, km/s.</summary>
    public double? AtAir => Body.EntryAlt > 0.0 && Far is { } v ? Math.Sqrt(v * v + PlanCosts.EscapeSq(Body, Body.Radius + Body.EntryAlt)) : null;
}

/// <summary>A number of an event that can have a limit: how to read it from a solved plan, and what the event asks of it.</summary>
/// <param name="Unit">Dates have "date" and are days on the clock of the plan.</param>
/// <param name="Read">The value, or null where the event has none.</param>
/// <param name="Asked">The least and the most allowed, where null is open.</param>
/// <param name="Tolerance">How far outside still holds.</param>
public sealed record PlanQuantity(string Name, string Unit, Func<PlanVisit, double?> Read, Func<PlanVisit, (double? Least, double? Most)> Asked, Func<PlanVisit, double> Tolerance);

/// <summary>What a quantity is in a solved plan, against its limits.</summary>
public sealed record PlanReading(int Event, PlanQuantity Quantity, double Value, double? Least, double? Most, double Tolerance)
{
    /// <summary>How far the value lies outside, or 0.</summary>
    public double Off => double.IsNaN(Value) ? double.PositiveInfinity : Math.Max(0.0, Math.Max((Least ?? Value) - Value, Value - (Most ?? Value)));

    /// <summary>The limit it breaks, or the nearest one.</summary>
    public double Limit => Least is { } least && (Most is not { } most || Math.Abs(Value - least) <= Math.Abs(Value - most)) ? least : Most ?? Value;

    public bool Holds => Off <= Tolerance;

    /// <summary>The moon in the way, for <see cref="PlanCheck.OtherMoon"/>, and when the craft comes into its sphere of influence.</summary>
    public string Moon { get; init; } = "";
    public double At { get; init; }
}

/// <summary>
/// Reads the quantities of a solved plan again and holds them against what the events ask. It flies each leg from its start and takes the aims from <see cref="PlanFlight"/>, so it finds what the solver
/// moved, clamped or priced. It reports, and changes nothing.
/// </summary>
public static class PlanCheck
{
    private const double Minute = 1.0 / 1440.0;

    private static double Length(PlanVisit v) => Math.Max(1.0, 1e-3 * v.Body.Radius);

    private static Func<PlanVisit, double> Always(double value) => _ => value;

    private static Bound? Of(PlanVisit v, LimitOn on) => v.Event.Limits[on];

    private static (double?, double?) Asked(PlanVisit v, LimitOn on) => Of(v, on) is { } bound ? (bound.Least, bound.Most) : (null, null);

    // The turn of an angle that lies nearest to the middle of its range.
    private static double NearRange(double value, Bound? range)
    {
        if (range is not { } r)
            return value;
        double from = r.Least ?? r.Most ?? value, middle = from + 0.5 * Turn((r.Most ?? from) - from, 360.0);
        return middle + Wrap(value - middle, 360.0);
    }

    private static bool Orbits(PlanVisit v) => v.Index > 0 && v.Event is { Then: Outcome.Orbit, Dips: false } && !v.Stop.Direct && !v.Body.Craft;

    // The solver picks the apoapsis on the way to a moon, unless the event sets it.
    private static bool PicksAp(PlanVisit v) => PlanEdit.PicksOrbit(v.System, v.Solution.Plan, v.Index);

    // The craft meets the moon before the periapsis of its way in, or leaves without one.
    private static bool Never(PlanVisit v) => v.Stop.Direct && (v.Away is not { } away || away.Arrive < v.At.T || away.Centre != v.Body);

    private static double Plane(PlanVisit v) => Acos(v.Body.ToBody(v.At.Normal).Z) / Deg;

    private static (double Shallow, double Steep)? Angles(PlanVisit v)
    {
        if (v.Stop.Land is not { Mode: not LandingMode.Orbit } land)
            return null;
        if (v.Body.Air == null || v.Event.Ship is not { } ship || v.Event.SetAngles)
            return (v.Event.Fpa, v.Event.FpaMax);
        EntryAngles a = v.Body.Air.For(ship).At(v.AtAir ?? land.EntrySpeed);
        return (a.Shallow, a.Steep);
    }

    private static Aerocapture? Air(PlanVisit v) => v.Index > 0 && v.Far is { } far ? Aerocapture.Of(v.Body, v.Stop.Flown(v.Event), far) : null;

    private static (double Low, double High)? PassAir(PlanVisit v) => v.Stop.Air != V3.Zero && v.Far is { } far ? PlanAir.Window(v.Body, v.Event, far, v.Stop.Air.Length) : null;

    /// <summary>When the craft is over the site or in the air above it.</summary>
    private static double Landing(PlanVisit v) => v.Stop.Land?.Orbit?.PassAt ?? v.Time + (v.Stop.Land?.Shift ?? 0.0);

    private static V3 Sun(PlanVisit v) => v.Body.ToBody(-v.Body.FromStar(Landing(v))).Unit();

    public static IReadOnlyList<PlanQuantity> Quantities { get; } = new PlanQuantity[]
    {
        new("DEPART", "date", v => v.Index == 0 ? v.Time : null, v => Of(v, LimitOn.Time) is { } at ? (at.Least, at.Most) : (v.Solution.Plan.Earliest, v.Solution.Plan.Earliest + v.Solution.Plan.Window), Always(Minute)),
        new("ARRIVE", "date", v => v.Index > 0 ? v.Time : null, v => Asked(v, LimitOn.Time), Always(Minute)),
        // From the end of the drag passes on, as the solver counts it.
        new("STAY", "d", v => v.Index > 0 && v.Event.Stops && !v.Stop.Direct && v.Away is { } away ? away.Depart - v.Time - (v.Stop.BrakeDays ?? 0.0) : null, v => Asked(v, LimitOn.Stay), Always(Minute)),
        new("TIME AFTER BRAKING", "d", v => v.Away is { } away && v.Stop.BrakeDays is { } days ? away.Depart - v.Time - days : null, _ => (0.0, null), Always(Minute)),
        new("FULL TURNS", "", v => v.Into is { } leg && v.Event.MostTurns != null ? Math.Abs(leg.Turns) : null, v => (null, v.Event.MostTurns), Always(0.0)),
        // The search has bodies as points, so a share of the sphere of influence is near enough.
        new("MISS", "km", v => v.Meets && v.End is { } end ? (end.R - v.Body.Orbit.At(v.Time).R).Length : null, _ => (null, 0.0),
            v => Math.Max(v.Body.Sphere > 0.0 ? 0.01 * v.Body.Sphere : 10.0, 1e-5 * v.Into!.To.Length)),
        // The price of a flyby has its periapsis from the turn between the legs.
        new("PE ALT", "km", v => v.Event.Then == Outcome.PassOn && v.Stop.PeRadius > 0.0 ? v.Stop.PeRadius - v.Body.Radius : v.At.Pe > 0.0 && v.Index > 0 && !v.Body.Craft && !Never(v) ? v.At.Pe - v.Body.Radius : null, v =>
            v.Stop.Direct ? (v.Body.EntryAlt, null) : PassAir(v) is { } window ? (window.Low, window.High) : v.Event.Then == Outcome.PassOn ? Asked(v, LimitOn.Pe) : Orbits(v) ? (v.Event.Pe, v.Event.Pe)
                : Air(v) is { } air ? (Math.Min(air.PeLow, air.PeHigh), Math.Max(air.PeLow, air.PeHigh)) : (null, null), Length),
        new("AP ALT", "km", v => Orbits(v) && v.At.Ap > 0.0 ? v.At.Ap - v.Body.Radius : null, v => PicksAp(v) ? (null, null) : (Math.Max(v.Event.Pe, v.Event.Ap), Math.Max(v.Event.Pe, v.Event.Ap)), Length),
        new("INC", "deg", v => v.Index > 0 && v.At.Normal != V3.Zero && !v.Stop.Direct ? Plane(v) : null,
            v => v.Event.Then is Outcome.Orbit or Outcome.PassOn ? Asked(v, LimitOn.Inc) : (null, null), Always(0.05)),
        // Counted on from the least, because the range may pass 0.
        new("LAN", "deg", v => v.Index > 0 && v.At.Normal != V3.Zero && !v.Stop.Direct ? NearRange(PlanLimits.Lan(v.Body.ToBody(v.At.Normal)), Of(v, LimitOn.Lan)) : null,
            v => v.Event.Then is Outcome.Orbit or Outcome.PassOn && Of(v, LimitOn.Lan) is { } lan ? (lan.Least, lan.Least is { } from && lan.Most is { } to ? from + Turn(to - from, 360.0) : lan.Most) : (null, null), Always(0.05)),
        new("TOUR PE ALT", "km", v => v.Stop.Revs != null ? v.Stop.PhasePe : null, v => (v.Event.TourPe, v.Event.TourPe), Length),
        new("V INF", "km/s", v => v.Far, v => Asked(v, LimitOn.Speed), Always(1e-3)),
        new("DV", "m/s", v => v.Stop.Dv, v => Asked(v, LimitOn.Burn), Always(1.0)),
        new("ENTRY WINDOW", "km", v => Air(v)?.WindowKm ?? (v.Stop.Air != V3.Zero ? v.Stop.WindowKm : null), _ => (0.1, null), Always(0.0)),
        new("ENTRY SPEED", "km/s", v => v.Stop.Land is { Mode: not LandingMode.Orbit } land ? v.AtAir ?? land.EntrySpeed : null, v => (null, v.Event.EntryVMax), Always(1e-3)),
        new("ENTRY ANGLE", "deg", v => Angles(v) != null ? v.Stop.Land!.Site?.Fpa : null, v => Angles(v) is { } a ? (a.Shallow, a.Steep) : (null, null), Always(0.05)),
        new("SITE MISS", "km", v => v.Stop.Land is not { } land ? null : land.Site is not { } site || !land.Ok ? double.NaN
            : Acos(V3.Dot(site.P.Unit(), PlanCosts.Direction(v.Body.Spin(Landing(v)) + v.Event.Lon, v.Event.Lat))) * v.Body.Radius, _ => (null, 0.0), v => 5e-3 * v.Body.Radius),
        new("PASS", "h", v => v.Stop.Land?.Orbit is { } o ? (o.PassAt - o.CaptureAt) * 24.0 : null, v => (v.Event.PassMin, v.Event.PassMax), Always(24.0 * Minute)),
        new("SUN ELEVATION", "deg", v => v.Stop.Land is { Ok: true, Site: { } site } ? PlanCosts.SunElevation(site.P, Sun(v)) : null,
            v => v.Event.Light == LightLimit.Require ? (v.Event.SunElMin, null) : (null, null), Always(0.5)),
        new("SOLAR TIME", "h", v => v.Stop.Land is { Ok: true, Site: { } site } ? MidDay(v.Event) + Wrap(PlanCosts.SolarTime(v.Body, site.P, Sun(v)) - MidDay(v.Event), 24.0) : null,
            v => v.Event.Light == LightLimit.Require ? (v.Event.LstFrom, v.Event.LstTo + (v.Event.LstTo < v.Event.LstFrom ? 24.0 : 0.0)) : (null, null), Always(0.05)),
        new("RENDEZVOUS", "h", v => v.Stop.Meet is { } m ? m.T * 24.0 : null, v => (null, v.Event.RdvMax), Always(24.0 * Minute)),
    };

    /// <summary>How near the way to an event comes to a moon that the plan does not name there, when it goes through the sphere of influence. No limit of the event has a part in it.</summary>
    public static readonly PlanQuantity OtherMoon = new("OTHER MOON", "km", _ => null, _ => (null, null), Always(0.0));

    // The middle of the times asked for, which can go past midnight.
    private static double MidDay(PlanEvent e) => 0.5 * (e.LstFrom + e.LstTo + (e.LstTo < e.LstFrom ? 24.0 : 0.0));

    /// <summary>Every quantity of every event that has a value.</summary>
    public static IReadOnlyList<PlanReading> Read(PlanSystem system, PlanSolution s)
    {
        var found = new List<PlanReading>();
        if (!s.Ok)
            return found;
        IReadOnlyList<FlownStop> aims = PlanFlight.Of(system, s, "").Stops;
        for (int i = 0; i < s.Plan.Events.Count; i++)
        {
            PlanEvent e = s.Plan.Events[i];
            var v = new PlanVisit(system, s, i, e, system[e.Body], aims[i], i > 0 ? End(s.Legs[i - 1]) : null);
            foreach (PlanQuantity q in Quantities)
            {
                if (q.Read(v) is not { } value)
                    continue;
                (double? least, double? most) = q.Asked(v);
                found.Add(new PlanReading(i, q, value, least, most, q.Tolerance(v)));
            }
            // The coast that a craft is on already is no part of the answer.
            if (i > 0 && !(i == 1 && s.Plan.UnderWay && system[s.Plan.Events[0].Body].Craft) && PlanStray.Of(system, s.Legs[i - 1], system[s.Plan.Events[i - 1].Body], v.Body) is { } stray)
                found.Add(new PlanReading(i, OtherMoon, stray.Distance, stray.Moon.Sphere, null, 0.0) { Moon = stray.Moon.Name, At = stray.T });
        }
        return found;
    }

    /// <summary>The limits a solved plan does not hold.</summary>
    public static IReadOnlyList<PlanReading> Breaches(PlanSystem system, PlanSolution s) => Read(system, s).Where(r => !r.Holds).ToArray();

    // From the start of a leg over its burn to its end.
    private static (V3 R, V3 V)? End(PlanLeg leg)
    {
        if (leg.Entry != null)
            return null;
        return leg.Flown();
    }
}
