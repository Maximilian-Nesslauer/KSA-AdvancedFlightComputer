using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json.Serialization;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>What an event can hold a limit on. Saved plans have the names.</summary>
public enum LimitOn { Time, Stay, Pe, Inc, Lan, TourPe, Speed, Burn }

/// <summary>The least and the most a quantity may be, where null is open. Both the same is one value.</summary>
public readonly record struct Bound(double? Least, double? Most)
{
    public static Bound At(double value) => new(value, value);

    [JsonIgnore] public bool IsSet => Least is { } a && Most is { } b && a == b;
    [JsonIgnore] public bool IsOpen => Least == null && Most == null;

    /// <summary>How far a value lies outside, or 0.</summary>
    public double Off(double value) => Math.Max(0.0, Math.Max((Least ?? value) - value, value - (Most ?? value)));

    /// <summary>The nearest value inside.</summary>
    public double Clamp(double value) => Math.Min(Math.Max(value, Least ?? value), Most ?? double.PositiveInfinity);

    /// <summary><see cref="Off"/> for an angle, whose range runs on from the least to the most and may pass 0. Deg.</summary>
    public double OffAngle(double value)
    {
        double a = Least ?? Most ?? value, b = Most ?? Least ?? value;
        return Turn(value - a, 360.0) <= (a == b ? 0.0 : Turn(b - a, 360.0)) ? 0.0 : Math.Min(Math.Abs(Wrap(value - a, 360.0)), Math.Abs(Wrap(value - b, 360.0)));
    }

    public override string ToString() => FormattableString.Invariant($"{Least:R}..{Most:R}");
}

/// <summary>The limits of an event: each quantity is free, set to a value, or inside a bound. It never changes in place.</summary>
public sealed class LimitSet : IEquatable<LimitSet>
{
    public static LimitSet None { get; } = new(new SortedDictionary<LimitOn, Bound>());

    /// <summary>The quantities that are not free.</summary>
    public IReadOnlyDictionary<LimitOn, Bound> All { get; }

    [JsonConstructor]
    public LimitSet(IReadOnlyDictionary<LimitOn, Bound> all) => All = new SortedDictionary<LimitOn, Bound>(all.ToDictionary(x => x.Key, x => x.Value));

    /// <summary>The bound of a quantity, or null while it is free.</summary>
    public Bound? this[LimitOn on] => All.TryGetValue(on, out Bound b) ? b : null;

    public LimitSet With(LimitOn on, Bound? bound)
    {
        var all = new SortedDictionary<LimitOn, Bound>(All.ToDictionary(x => x.Key, x => x.Value));
        if (bound is { IsOpen: false } b)
            all[on] = b;
        else
            all.Remove(on);
        return new LimitSet(all);
    }

    public bool Equals(LimitSet? other) => other != null && All.SequenceEqual(other.All);

    public override bool Equals(object? other) => Equals(other as LimitSet);

    public override int GetHashCode() => All.Aggregate(17, (h, x) => HashCode.Combine(h, x.Key, x.Value));

    public override string ToString() => string.Join(",", All.Select(x => x.Key + "=" + x.Value));
}

/// <summary>A quantity that the page can free, set or limit at an event.</summary>
/// <param name="CanSet">One value makes sense.</param>
/// <param name="CanLimit">A least or a most makes sense.</param>
/// <param name="Free">The bound that stays while the quantity is free, such as the lowest safe altitude, or null.</param>
public sealed record LimitRow(LimitOn On, string Name, string Unit, bool CanSet, bool CanLimit, double Step, double Lowest, double Highest, Bound? Free = null)
{
    /// <summary>The states the page offers, in its order.</summary>
    public IReadOnlyList<LimitState> States { get; } = On switch
    {
        LimitOn.TourPe => new[] { LimitState.Free, LimitState.Set },
        LimitOn.Speed or LimitOn.Burn => new[] { LimitState.Free, LimitState.Max },
        // The range of an angle runs on through 0, so one end alone says nothing.
        LimitOn.Lan => new[] { LimitState.Free, LimitState.Set, LimitState.Range },
        // The lowest safe altitude always holds.
        LimitOn.Pe => new[] { LimitState.Free, LimitState.Set, LimitState.Min, LimitState.Range },
        _ => new[] { LimitState.Free, LimitState.Set, LimitState.Min, LimitState.Max, LimitState.Range },
    };

    public LimitState StateOf(Bound? bound)
    {
        if (bound is not { IsOpen: false } b || b == Free || (On == LimitOn.Stay && b is { Least: 0.0, Most: null }))
            return LimitState.Free;
        return b.IsSet ? LimitState.Set : b.Most == null ? LimitState.Min : b.Least == null ? LimitState.Max : LimitState.Range;
    }

    /// <summary>The bound that a new state starts from: what was typed before where it fits, else the value of the solution, so the first solve changes little.</summary>
    public Bound? Start(LimitState state, Bound? was, double value)
    {
        Bound? now = StateOf(was) == LimitState.Free ? null : was;
        value = Inside(value);
        // The free bound itself would read as free again.
        if (state == LimitState.Min && now == null && Free?.Least is { } safe && value < safe + Step)
            value = safe + Step;
        double grain = Unit == "date" ? 0.0 : 0.1 * Step, wide = Unit == "date" || On == LimitOn.Stay ? 10.0 : 10.0 * Step;
        double Down(double x) => Inside(grain > 0.0 ? Math.Round(Math.Floor(x / grain + 1e-6) * grain, 6) : x);
        double Up(double x) => Inside(grain > 0.0 ? Math.Round(Math.Ceiling(x / grain - 1e-6) * grain, 6) : x);
        return state switch
        {
            LimitState.Set => Bound.At(now?.Least ?? now?.Most ?? Inside(grain > 0.0 ? Math.Round(Math.Round(value / grain) * grain, 6) : value)),
            LimitState.Min => new Bound(now?.Least ?? Down(value), null),
            LimitState.Max => new Bound(null, now?.Most ?? Up(value)),
            LimitState.Range when On == LimitOn.Lan => new Bound(Turn(Math.Floor(value) - wide, 360.0), Turn(Math.Ceiling(value) + wide, 360.0)),
            LimitState.Range => new Bound(now is { IsSet: false, Least: { } least } ? least : Down(value - wide), now is { IsSet: false, Most: { } most } ? most : Up(value + wide)) is var range && range.Least > range.Most ? new Bound(range.Most, range.Least) : range,
            _ => Free,
        };
    }

    /// <summary>The bound with one end typed again. Where it passes the other end, that one moves on with it, so that the range stays a range.</summary>
    public Bound Typed(Bound was, double? least, double? most)
    {
        if (On == LimitOn.Lan)
            return new Bound(least ?? was.Least, most ?? was.Most);
        double end = Inside((least ?? most)!.Value);
        if ((least != null ? was.Most : was.Least) is not { } other)
            return least != null ? new Bound(end, null) : new Bound(null, end);
        double wide = was.Most is { } top && was.Least is { } low && top > low ? top - low : Step;
        if (least != null && end >= other)
            other = Inside(end + wide);
        else if (least == null && end <= other)
            other = Inside(end - wide);
        // At the end of the scale there is no room beyond, so the typed end gives way by a step.
        if (other == end)
            return least != null ? new Bound(Inside(end - Step), end) : new Bound(end, Inside(end + Step));
        return least != null ? new Bound(end, other) : new Bound(other, end);
    }

    private double Inside(double x) => Math.Clamp(x, Math.Max(Lowest, Free?.Least ?? Lowest), Highest);

    /// <summary>Why the quantity has its value, in a word: the solver picked it, or which limit holds it.</summary>
    public string Why(Bound? bound, PlanReading reading)
    {
        LimitState state = StateOf(bound);
        if (!reading.Holds)
            return "OFF LIMIT";
        if (state == LimitState.Set)
            return "SET";
        double near = Math.Max(reading.Tolerance, 1e-3 * Math.Abs(reading.Value));
        if (Unit == "date")
            near = reading.Tolerance;
        bool low = reading.Least is { } least && reading.Value - least <= near, high = reading.Most is { } most && most - reading.Value <= near;
        return low ? state == LimitState.Free ? "AT LOWEST" : "AT MIN" : high ? "AT MAX" : state == LimitState.Free ? "FREE" : "INSIDE";
    }
}

/// <summary>How the page holds a quantity: the solver picks it, one value, or a bound on either side.</summary>
public enum LimitState { Free, Set, Min, Max, Range }

/// <summary>A limit that the user turned on, and the event without it.</summary>
/// <param name="Quantity">The name that <see cref="PlanCheck"/> reads it by.</param>
public sealed record ActiveLimit(int Event, string Quantity, Func<PlanEvent, PlanEvent> Without)
{
    public MissionPlan Drop(MissionPlan plan) => plan.With(Event, Without(plan.Events[Event]));
}

/// <summary>The quantities of each event that can have a limit, and what the search counts for a broken one.</summary>
public static class PlanLimits
{
    // The search follows these down to the limit. They are far above what any plan can save by breaking it, and PlanCheck judges the end.
    private const double PerDeg = 2000.0, PerKmS = 200000.0, PerBurn = 200.0;

    /// <summary>The lowest altitude for a pass that the event does not limit, km.</summary>
    public static double SafeAlt(PlanBody body) => PlanEdit.Make(body, GoalChoice.Flyby).MinAlt;

    public static IReadOnlyList<LimitRow> Rows(PlanSystem system, MissionPlan plan, int index)
    {
        PlanEvent e = plan.Events[index];
        PlanBody b = system[e.Body];
        var rows = new List<LimitRow>();
        bool last = index == plan.Last;
        if (index > 0 || !e.FromSite || e.LiftOff == LiftOff.Best)
            rows.Add(new(LimitOn.Time, index == 0 ? "DEPART" : "ARRIVE", "date", true, true, 1.0, 0.0, 1e9));
        if (index == 0)
            return rows;
        // In the air the window has the periapsis.
        if (e.Then == Outcome.PassOn && e.Means != Means.Air && !b.Craft)
            rows.Add(new(LimitOn.Pe, "PE ALT", "km", true, true, 50.0, 0.0, 1e7, new Bound(SafeAlt(b), null)));
        if (e.Then is Outcome.PassOn or Outcome.Orbit && !b.Craft)
        {
            rows.Add(new(LimitOn.Inc, "INC", "deg", true, true, 1.0, 0.0, 180.0));
            rows.Add(new(LimitOn.Lan, "LAN", "deg", true, true, 1.0, 0.0, 360.0));
        }
        if (PlanEdit.IsRoot(system, plan, index) && e.Then == Outcome.Orbit)
            rows.Add(new(LimitOn.TourPe, "TOUR PE ALT", "km", true, false, 1000.0, 0.0, 1e9));
        if (!last && e.Stops)
            rows.Add(new(LimitOn.Stay, "STAY", "d", true, true, 1.0, 0.0, 20000.0));
        if (!PlanEdit.IsReturn(system, plan, index) && !b.Craft)
            rows.Add(new(LimitOn.Speed, "V INF", "km/s", false, true, 0.1, 0.0, 200.0));
        rows.Add(new(LimitOn.Burn, "DV", "m/s", false, true, 10.0, 0.0, 1e6));
        return rows;
    }

    /// <summary>Every limit of the plan that can go: the ones of the page, and those of the landing.</summary>
    public static IReadOnlyList<ActiveLimit> Active(PlanSystem system, MissionPlan plan)
    {
        var found = new List<ActiveLimit>();
        for (int i = 0; i < plan.Events.Count; i++)
        {
            PlanEvent e = plan.Events[i];
            foreach (LimitRow row in Rows(system, plan, i))
            {
                if (e.Limits[row.On] is { } bound && bound != row.Free && !(row.On == LimitOn.Stay && bound is { Least: 0.0 or null, Most: null }))
                    found.Add(new ActiveLimit(i, row.Name, x => x with { Limits = x.Limits.With(row.On, row.Free) }));
            }
            if (e.Then != Outcome.Ground)
                continue;
            if (!e.FromOrbit)
                found.Add(new ActiveLimit(i, "ENTRY SPEED", x => x with { EntryVMax = 1000.0 }));
            if (e.Light == LightLimit.Require)
            {
                found.Add(new ActiveLimit(i, "SOLAR TIME", x => x with { LstFrom = 0.0, LstTo = 24.0 }));
                found.Add(new ActiveLimit(i, "SUN ELEVATION", x => x with { SunElMin = -90.0 }));
            }
        }
        return found;
    }

    /// <summary>What a speed far from the body over its limit counts, m/s.</summary>
    internal static double Fast(PlanEvent e, double speed) => e.Limits[LimitOn.Speed] is { } bound ? PerKmS * bound.Off(speed) : 0.0;

    internal static double Burnt(PlanEvent e, double dv) => e.Limits[LimitOn.Burn] is { } bound ? PerBurn * bound.Off(dv) : 0.0;

    /// <summary>What a plane this far outside its limits counts, m/s.</summary>
    internal static double Tilted(double offDeg) => PerDeg * offDeg;

    /// <summary>The event limits the plane of its orbit or pass.</summary>
    internal static bool HasPlane(PlanEvent e) => e.Limits[LimitOn.Inc] != null || e.Limits[LimitOn.Lan] != null;

    /// <summary>The longitude of the ascending node of a plane, deg. Body frame.</summary>
    public static double Lan(V3 normal) => Turn(Math.Atan2(normal.X, -normal.Y) / Deg, 360.0);

    /// <summary>The normal of the plane of the lowest inclination through a velocity. Body frame.</summary>
    public static V3 Lowest(V3 v) => Basis(v.Unit()).U;

    /// <summary>
    /// The plane through a velocity that holds the limits of an event and is nearest to a wanted one, or to the one of the lowest inclination. Where none holds them it is the one that breaks them least. Body frame.
    /// </summary>
    /// <returns>The normal, and how far the plane is outside, deg.</returns>
    public static (V3 Normal, double OffDeg) Plane(V3 v, PlanEvent e, V3? wanted = null)
    {
        V3 axis = v.Unit();
        double least = Math.Abs(Asin(axis.Z)) / Deg;
        (V3 u, V3 w) = Basis(axis);
        V3 like = wanted is { } n && (n - axis * V3.Dot(n, axis)) is var flat && flat.Length > 1e-9 ? flat.Unit() : u;
        if (!HasPlane(e))
            return (like, 0.0);
        Bound? inc = e.Limits[LimitOn.Inc], lan = e.Limits[LimitOn.Lan];
        double Outside(V3 x) => (inc?.Off(Acos(x.Z) / Deg) ?? 0.0) + (lan is { } l && Math.Sqrt(x.X * x.X + x.Y * x.Y) > 1e-9 ? l.OffAngle(Lan(x)) : 0.0);
        (V3 Normal, double Off, double Turn) best = (like, Outside(like), 0.0);
        void Try(V3 x)
        {
            double off = Outside(x), turn = 1.0 - V3.Dot(x, like);
            if (off < best.Off - 1e-7 || (off < best.Off + 1e-7 && turn < best.Turn - 1e-9))
                best = (x, off, turn);
        }
        foreach (double? edge in new[] { inc?.Least, inc?.Most })
        {
            if (edge is not { } want)
                continue;
            double c = Math.Clamp(Math.Cos(Math.Max(least, Math.Min(180.0 - least, want)) * Deg) / Math.Cos(least * Deg), -1.0, 1.0), s = Math.Sqrt(Math.Max(0.0, 1.0 - c * c));
            Try(u * c + w * s);
            Try(u * c - w * s);
        }
        foreach (double? edge in new[] { lan?.Least, lan?.Most })
        {
            if (edge is not { } want)
                continue;
            V3 x = V3.Cross(new V3(Math.Cos(want * Deg), Math.Sin(want * Deg), 0.0), axis);
            if (x.Length < 1e-9)
                continue;
            x = x.Unit();
            Try(x);
            Try(-x);
        }
        return (best.Normal, best.Off);
    }
}
