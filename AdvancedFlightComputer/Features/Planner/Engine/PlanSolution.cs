using System;
using System.Collections.Generic;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>A coast between two events. Vectors are in the common frame about <see cref="Centre"/>, or about the star when it is null.</summary>
public sealed class PlanLeg
{
    public double Depart, Arrive;
    public V3 From, Velocity, To;
    /// <summary>Velocity against the body left and the body reached. Null at an end that is an orbit about the centre itself.</summary>
    public V3? Leaving, Arriving;
    public PlanBody? Centre;
    public double Mu;

    // A return from a moon to an orbit about the parent
    internal V3 ToPeriapsis, Normal;
    internal double PeSpeed;
    internal Meeting? Meet;
    internal ReturnEntry? Entry;

    public double Days => Arrive - Depart;

    /// <summary>The angle flown about the centre, deg, and the lowest radius on the way, km.</summary>
    public (double AngleDeg, double Lowest) Sweep()
    {
        (V3 ev, double p, V3 w) = Conic();
        double angle = Angle(w) / PlanMath.Deg, first = PlanMath.Turn(Math.Atan2(V3.Dot(w, V3.Cross(ev, From)), V3.Dot(ev, From)) / PlanMath.Deg, 360.0);
        return (angle, first + angle >= 360.0 ? p / (1.0 + ev.Length) : Math.Min(From.Length, To.Length));
    }

    // About the normal of the coast, so a coast that flies the other way round counts forward too.
    private double Angle(V3 normal) => PlanMath.Turn(Math.Atan2(V3.Dot(normal, V3.Cross(From, To)), V3.Dot(From, To)), 2.0 * Math.PI);

    /// <summary>The apoapsis radius of the coast, or infinity when it escapes.</summary>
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

    /// <summary>Points along the coast, evenly spaced in angle.</summary>
    public V3[] Path(int steps)
    {
        (V3 ev, double p, V3 w) = Conic();
        double angle = Angle(w), e = ev.Length, first = Math.Atan2(V3.Dot(w, V3.Cross(ev, From)), V3.Dot(ev, From));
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
    public Landing? Land;
    public Meeting? Meet;
    /// <summary>The orbit about the parent after a return from a moon.</summary>
    public HeldOrbit? Orbit;

    // Flyby
    public double PeRadius, TurnDeg, ShortDv;

    // Departure from a parent orbit to a moon: phasing first
    public int? Revs;
    public double PhaseAp, PhasePe, PhaseDv, PlaneDv, TransferDv;

    /// <summary>The position of the body, or of its parent, about the star.</summary>
    public V3 FromStar;

    internal void Take(in ArrivalCost a)
    {
        Dv = a.Dv;
        Penalty = a.Penalty;
        Land = a.Land;
        Meet = a.Meet;
        Orbit = a.Orbit;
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
    }

    internal PlanStop Copy() => (PlanStop)MemberwiseClone();
}

/// <summary>Total delta-v by departure and first arrival date, for the picture. Empty for a plan that starts to a moon.</summary>
public sealed record PlanChart(double DepartFrom, double DepartTo, double ArriveFrom, double ArriveTo, int Rows, int Columns, float[] Dv)
{
    /// <summary>The value of a cell without a transfer.</summary>
    public const float None = 1e8f;
}

public sealed class PlanSolution
{
    public string Failure { get; init; } = "";
    public bool Ok => Failure.Length == 0;
    public required MissionPlan Plan { get; init; }
    public IReadOnlyList<PlanLeg> Legs { get; init; } = Array.Empty<PlanLeg>();
    public IReadOnlyList<PlanStop> Stops { get; init; } = Array.Empty<PlanStop>();
    public double Dv { get; init; }
    public double Penalty { get; init; }
    public PlanChart? Chart { get; init; }

    public static PlanSolution Fail(MissionPlan plan, string why) => new() { Plan = plan, Failure = why };
}
