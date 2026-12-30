using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json.Serialization;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>A burn on the way, away from every body. Vectors as in the leg that holds it.</summary>
/// <param name="Share">The part of the flight time before the burn.</param>
/// <param name="Kick">What the leg leaves its first body with beyond the velocity that would reach the next body without a burn, km/s.</param>
public sealed record PlanBurn(double T, V3 Position, V3 Before, V3 After, double Share, V3 Kick)
{
    public V3 Change => After - Before;
    public double Dv => Change.Length * 1000.0;
}

/// <summary>A piece of one conic.</summary>
/// <param name="Days">Counts the full turns on the way, or 0 for an arc known to have none.</param>
internal readonly record struct PlanArc(V3 From, V3 Velocity, V3 To, double Mu, double Days = 0.0)
{
    /// <summary>The angle flown about the centre, deg, and the lowest radius on the way, km.</summary>
    public (double AngleDeg, double Lowest) Sweep()
    {
        (V3 ev, double p, V3 w) = Conic();
        double angle = Angle(w, ev.Length, p) / PlanMath.Deg, first = PlanMath.Turn(Math.Atan2(V3.Dot(w, V3.Cross(ev, From)), V3.Dot(ev, From)) / PlanMath.Deg, 360.0);
        return (angle, first + angle >= 360.0 ? p / (1.0 + ev.Length) : Math.Min(From.Length, To.Length));
    }

    // About the normal of the coast, so a coast that flies the other way round counts forward too.
    private double Angle(V3 normal, double e, double p)
    {
        double angle = PlanMath.Turn(Math.Atan2(V3.Dot(normal, V3.Cross(From, To)), V3.Dot(From, To)), 2.0 * Math.PI);
        if (Days <= 0.0 || e >= 1.0)
            return angle;
        double a = p / (1.0 - e * e);
        return angle + 2.0 * Math.PI * Math.Floor(Days / (2.0 * Math.PI * Math.Sqrt(a * a * a / Mu) / PlanMath.DayS));
    }

    public double Apoapsis()
    {
        (V3 ev, double p, _) = Conic();
        double e = ev.Length;
        return e < 1.0 ? p / (1.0 - e) : double.PositiveInfinity;
    }

    private (V3 E, double P, V3 W) Conic()
    {
        V3 h = V3.Cross(From, Velocity);
        return (V3.Cross(Velocity, h) * (1.0 / Mu) - From.Unit(), V3.Dot(h, h) / Mu, h.Unit());
    }

    public V3[] Path(int steps)
    {
        (V3 ev, double p, V3 w) = Conic();
        double e = ev.Length, angle = Angle(w, e, p), first = Math.Atan2(V3.Dot(w, V3.Cross(ev, From)), V3.Dot(ev, From));
        V3 u = From.Unit(), v = V3.Cross(w, u);
        var path = new V3[steps + 1];
        for (int i = 0; i <= steps; i++)
        {
            double a = angle * i / steps;
            path[i] = (u * Math.Cos(a) + v * Math.Sin(a)) * (p / (1.0 + e * Math.Cos(first + a)));
        }
        return path;
    }
}

/// <summary>A part of an orbit about the centre before a transfer, from one apsis to another.</summary>
/// <param name="From">Days on the clock of the plan, as <paramref name="To"/>.</param>
/// <param name="ToPeriapsis">A unit vector, as <paramref name="Normal"/>.</param>
/// <param name="Start">The true anomaly it begins at, rad. It goes on to <paramref name="End"/>, with the full turns left out.</param>
public sealed record PlanLead(double From, double To, V3 ToPeriapsis, V3 Normal, double Pe, double Ap, double Start, double End)
{
    public V3[] Path(double mu, int steps)
    {
        double e = (Ap - Pe) / (Ap + Pe), p = Pe * (1.0 + e);
        V3 along = V3.Cross(Normal, ToPeriapsis);
        var path = new V3[steps + 1];
        for (int i = 0; i <= steps; i++)
        {
            double nu = Start + (End - Start) * i / steps;
            path[i] = (ToPeriapsis * Math.Cos(nu) + along * Math.Sin(nu)) * (p / (1.0 + e * Math.Cos(nu)));
        }
        return path;
    }
}

/// <summary>A coast between two events, with at most one burn on the way. Vectors are in the common frame about <see cref="Centre"/>, or about the star when it is null.</summary>
public sealed class PlanLeg
{
    public double Depart, Arrive;
    public V3 From, Velocity, To;
    /// <summary>Velocity against the body left and the body reached. Null at an end that is an orbit about the centre itself.</summary>
    public V3? Leaving, Arriving;
    public PlanBody? Centre;
    public double Mu;
    public PlanBurn? Burn;
    /// <summary>A correction before <see cref="Burn"/>, on a leg that was solved again in flight. Null on any other leg. Its share and kick say nothing.</summary>
    public PlanBurn? Trim;
    /// <summary>What the burns on the way cost, m/s.</summary>
    public double BurnDv => (Trim?.Dv ?? 0.0) + (Burn?.Dv ?? 0.0);
    /// <summary>Full turns about the centre between two bodies, as <see cref="PlanMath.Lambert"/> counts them.</summary>
    public int Turns;
    /// <summary>The orbits from the capture up to the burn at <see cref="Depart"/>, when the leg starts from an orbit about the centre.</summary>
    public IReadOnlyList<PlanLead> Lead = Array.Empty<PlanLead>();

    // A return from a moon to an orbit about the parent
    [JsonInclude] internal V3 ToPeriapsis, Normal;
    [JsonInclude] internal double PeSpeed;
    [JsonInclude] internal Meeting? Meet;
    [JsonInclude] internal ReturnEntry? Entry;

    public double Days => Arrive - Depart;
    /// <summary>When the craft starts on this leg: at the capture before it, or at its burn.</summary>
    public double Begins => Lead.Count > 0 ? Lead[0].From : Depart;

    // The coasts between the burns on the way.
    private PlanArc[] Arcs()
    {
        if ((Trim ?? Burn) is not { } first)
            return new[] { new PlanArc(From, Velocity, To, Mu, Turns != 0 ? Days : 0.0) };
        var start = new PlanArc(From, Velocity, first.Position, Mu, first.T - Depart);
        PlanBurn last = Burn ?? first;
        var end = new PlanArc(last.Position, last.After, To, Mu, Arrive - last.T);
        return ReferenceEquals(last, first) ? new[] { start, end } : new[] { start, new PlanArc(first.Position, first.After, last.Position, Mu, last.T - first.T), end };
    }

    /// <summary>The state at the end, flown from the start over the burns.</summary>
    internal (V3 R, V3 V) Flown()
    {
        (V3 r, V3 v, double t) = (From, Velocity, Depart);
        foreach (PlanBurn burn in new[] { Trim, Burn }.OfType<PlanBurn>())
        {
            (r, v) = PlanMath.Coast(r, v, burn.T - t, Mu);
            (v, t) = (v + burn.Change, burn.T);
        }
        return PlanMath.Coast(r, v, Arrive - t, Mu);
    }

    /// <summary>The angle flown about the centre, deg, and the lowest radius on the way, km.</summary>
    public (double AngleDeg, double Lowest) Sweep()
    {
        (double angle, double lowest) = (0.0, double.PositiveInfinity);
        foreach (PlanArc arc in Arcs())
        {
            (double more, double low) = arc.Sweep();
            (angle, lowest) = (angle + more, Math.Min(lowest, low));
        }
        return (angle, lowest);
    }

    /// <summary>The apoapsis radius of the coast, up to its burn when it has one, or infinity when it escapes.</summary>
    public double Apoapsis() => Arcs()[0].Apoapsis();

    /// <summary>The apoapsis radius of the coast after the burn, or null without one.</summary>
    public double? ApoapsisAfter() => Arcs() is { Length: > 1 } arcs ? arcs[^1].Apoapsis() : null;

    /// <summary>Points along the coast, evenly spaced in angle on each side of a burn.</summary>
    public V3[] Path(int steps) => Path(Arcs(), steps);

    private static V3[] Path(ReadOnlySpan<PlanArc> arcs, int steps)
    {
        if (arcs.Length == 1)
            return arcs[0].Path(steps);
        double before = arcs[0].Sweep().AngleDeg, after = 0.0;
        foreach (PlanArc arc in arcs[1..])
            after += arc.Sweep().AngleDeg;
        double share = before / Math.Max(before + after, 1e-9);
        int first = Math.Clamp((int)Math.Round(steps * share), 1, Math.Max(1, steps - 1));
        V3[] a = arcs[0].Path(first), b = Path(arcs[1..], Math.Max(1, steps - first));
        var path = new V3[a.Length + b.Length - 1];
        a.CopyTo(path, 0);
        Array.Copy(b, 1, path, a.Length, b.Length - 1);
        return path;
    }

    /// <summary>The whole way from the capture before the leg: the points of <see cref="Lead"/>, and then those of the coast.</summary>
    public V3[] Whole(int steps)
    {
        if (Lead.Count == 0)
            return Path(steps);
        var points = new List<V3>();
        foreach (PlanLead lead in Lead)
            points.AddRange(lead.Path(Mu, steps));
        points.AddRange(Path(steps));
        return points.ToArray();
    }

    internal PlanLeg Copy() => (PlanLeg)MemberwiseClone();

    /// <summary>A point about halfway, on the longer side of a burn.</summary>
    public V3 Middle() => Arcs().MaxBy(arc => arc.Days).Path(2)[1];
}

internal sealed record ReturnEntry(double T, V3 Velocity, V3 Towards, double Radius, Landing Land, double Penalty);

/// <summary>What the solver found for one event. Delta-v in m/s, times in days on the clock of the plan.</summary>
public sealed class PlanStop
{
    public double T;
    public double Dv, Penalty;
    /// <summary>The share of the arrival and of the departure, when the craft stops here and goes on.</summary>
    public double? ArriveDv, DepartDv;
    public double? DepartAt;
    public double? CaptureDv, RaiseDv, BrakeDays;
    /// <summary>The apoapsis altitude that the solver picked for a pass through the air, or null.</summary>
    public double? AirAp;
    /// <summary>The orbit for the way on to a moon takes the engine, although the event asks for air: the air or the craft is not known.</summary>
    public bool NoAir;
    /// <summary>The event as the solver has it.</summary>
    internal PlanEvent Flown(PlanEvent e) => AirAp is { } ap ? e with { Ap = ap } : NoAir ? e with { Means = Means.Engine } : e;
    /// <summary>See <see cref="ArrivalCost.WindowKm"/>.</summary>
    public double? WindowKm;
    /// <summary>See <see cref="PlanHeat.Of"/>, with a nose of 1 m. NaN until somebody asks.</summary>
    [JsonInclude] internal double Heat = double.NaN;
    public Landing? Land;
    public Meeting? Meet;
    /// <summary>The craft goes past this body straight to its moon.</summary>
    public bool Direct;
    /// <summary>The orbit about this body after a return from a moon, or the one the solver picked to go on to a moon from.</summary>
    public HeldOrbit? Orbit;

    // Flyby
    public double PeRadius, TurnDeg, ShortDv;
    /// <summary>The plane of a pass whose event limits it, body frame, or zero.</summary>
    public V3 PassNormal;
    /// <summary>The velocity far from the body after a pass through the air, before the burn that does the rest. Zero for another pass.</summary>
    public V3 Air;

    // Departure from a parent orbit to a moon: phasing first
    public int? Revs;
    public double PhaseAp, PhasePe, PhaseDv, PlaneDv, TransferDv;

    /// <summary>The position of the body, or of its parent, about the star.</summary>
    public V3 FromStar;

    /// <summary>The capture burn alone, without the plane change of a rendezvous, the deorbit of a landing and the departure.</summary>
    internal double Capture() => Land != null ? Land.CaptureDv : Meet != null ? Math.Abs(Meet.CaptureDv) : CaptureDv ?? ArriveDv ?? Dv - (DepartDv ?? 0.0);

    internal void Take(in ArrivalCost a)
    {
        Dv = a.Dv;
        Penalty = a.Penalty;
        Land = a.Land;
        Meet = a.Meet;
        Orbit = a.Orbit;
        WindowKm = a.WindowKm;
        if (a.Braked)
        {
            CaptureDv = a.CaptureDv;
            RaiseDv = a.RaiseDv;
            BrakeDays = a.BrakeDays;
        }
    }

    internal void Take(in FlybyCost f)
    {
        Dv = f.Dv;
        PeRadius = f.PeRadius;
        TurnDeg = f.TurnDeg;
        ShortDv = f.ShortDv;
        PassNormal = f.Normal;
        Air = f.Air;
        WindowKm = f.WindowKm;
        Penalty = f.Penalty;
    }

    internal PlanStop Copy() => (PlanStop)MemberwiseClone();
}

/// <summary>Total delta-v by departure and first arrival date, for the picture. Null for a plan that goes from a moon to the star.</summary>
public sealed record PlanChart(double DepartFrom, double DepartTo, double ArriveFrom, double ArriveTo, int Rows, int Columns, float[] Dv)
{
    /// <summary>The value of a cell without a transfer.</summary>
    public const float None = 1e8f;

    /// <summary>The same chart with something added to every way through.</summary>
    public PlanChart Plus(double dv) => this with { Dv = Dv.Select(x => x >= None ? x : x + (float)dv).ToArray() };
}

public sealed class PlanSolution
{
    /// <summary>When the craft is on a leg. Where it crosses the sphere of influence of a planet, one leg ends and the next begins there, though the first aims at the planet itself.</summary>
    public (double From, double To) Span(int leg)
    {
        double from = Stops[leg].Direct ? Stops[leg].T : Legs[leg].Begins, to = Stops[leg + 1].Direct ? Stops[leg + 1].T : Legs[leg].Arrive;
        return (from, Math.Max(from, to));
    }

    public string Failure { get; init; } = "";
    public bool Ok => Failure.Length == 0;
    public required MissionPlan Plan { get; init; }
    public IReadOnlyList<PlanLeg> Legs { get; init; } = Array.Empty<PlanLeg>();
    public IReadOnlyList<PlanStop> Stops { get; init; } = Array.Empty<PlanStop>();
    /// <summary>All burns: those at the events and those on the legs.</summary>
    public double Dv { get; init; }
    public double Penalty { get; init; }
    public PlanChart? Chart { get; init; }
    /// <summary>The coasts about planets, for a solve that starts from this one.</summary>
    public IReadOnlyList<TourWay> Tours { get; init; } = Array.Empty<TourWay>();

    /// <summary>What <see cref="PlanCheck"/> found outside the limits. The answer is the nearest plan then, and not one to fly.</summary>
    public IReadOnlyList<PlanReading> Broken { get; internal set; } = Array.Empty<PlanReading>();
    /// <summary>Solved, inside every limit.</summary>
    public bool Holds => Ok && Broken.Count == 0;

    /// <summary>The same solution as the answer to another plan.</summary>
    internal PlanSolution For(MissionPlan plan) => new() { Failure = Failure, Plan = plan, Legs = Legs, Stops = Stops, Dv = Dv, Penalty = Penalty, Chart = Chart, Tours = Tours, Broken = Broken };

    public static PlanSolution Fail(MissionPlan plan, string why) => new() { Plan = plan, Failure = why };
}
