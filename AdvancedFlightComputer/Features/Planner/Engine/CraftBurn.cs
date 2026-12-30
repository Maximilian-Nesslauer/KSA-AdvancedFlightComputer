using System;
using System.Collections.Generic;
using System.Linq;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>The burn that leaves a stop, as the craft makes it: where it is then, how it moves before it, and what it adds. Km and km/s about <see cref="Centre"/> in the common frame, days.</summary>
/// <param name="Stop">The event it leaves from.</param>
/// <param name="Phasing">A burn before the departure itself, so the way out does not start here.</param>
/// <param name="Cut">Where the engine stops and how the craft moves then, when the game has flown the burn ahead. A long burn ends far from the place of the instant one. Null for an instant burn.</param>
public sealed record CraftBurn(string Centre, int Stop, double T, V3 R, V3 V, V3 Change, bool Phasing = false, (V3 R, V3 V)? Cut = null)
{
    /// <summary>Where the coast after the burn starts.</summary>
    public (V3 R, V3 V) Out => Cut ?? (R, V + Change);
    public double Dv => Change.Length * 1000.0;

    /// <summary>The same burn in another frame.</summary>
    internal CraftBurn In(Func<V3, V3> frame) => this with { R = frame(R), V = frame(V), Change = frame(Change), Cut = Cut is { } c ? (frame(c.R), frame(c.V)) : null };

    /// <summary>The burn on the orbit it was worked out for. Null when it is not a departure, or when the craft was elsewhere or past it.</summary>
    /// <param name="from">The state the search read, and not the one of now: during the burn and after it, that one has the change in it already.</param>
    public static CraftBurn? Of(PlanSystem system, PlanFlight flight, NextBurn burn, in CraftState from)
    {
        if (burn.Kind is not (NextKind.Departure or NextKind.Phasing) || from.Centre != burn.Centre || !(burn.T > from.T) || system.Find(from.Centre) is not { Mu: > 0.0 } b)
            return null;
        (V3 r, V3 v) = Coast(from.R, from.V, burn.T - from.T, b.Mu);
        return new CraftBurn(from.Centre, flight.LeavesFrom(burn), burn.T, r, v, burn.Change, burn.Kind == NextKind.Phasing);
    }

    /// <summary>The same burn for a picture, within a pixel of it.</summary>
    public bool Like(CraftBurn? other) => other != null && Centre == other.Centre && Stop == other.Stop && Phasing == other.Phasing && Math.Abs(T - other.T) < 1.0 / DayS
        && (R - other.R).Length < 1e-4 * R.Length && (Out.R - other.Out.R).Length < 1e-4 * R.Length && (Out.V - other.Out.V).Length < 1e-4 * Out.V.Length;

    /// <summary>A burn in the flight plan of the craft that is this one with the burn time worked in, or a little changed by the player, and not one for something else.</summary>
    public bool Near(CraftBurn other)
    {
        const double NearS = 600.0, Share = 0.1, LeastMs = 5.0;
        return Centre == other.Centre && Math.Abs(T - other.T) < NearS / DayS && (Change - other.Change).Length * 1000.0 < LeastMs + Share * Dv;
    }

    /// <summary>A burn that has started still counts as running. Its time lies in its middle, so the second half belongs to it. One that stops short can stand in the flight plan for good, so it does not count for longer.</summary>
    public static bool Runs(double ignitionS, double middleS, double nowS) => nowS - middleS < 1.2 * Math.Max(0.0, middleS - ignitionS) + 10.0;

    /// <summary>How much of a burn is in the coast the craft is on, as a share of what the whole burn changes. The clock can be far on, so it goes by the momentum and the shape, which stay on a coast.</summary>
    /// <param name="before">The coast before the burn, about the same body.</param>
    public static double Share(double mu, in CraftState before, double t, V3 change, in CraftState now)
    {
        (V3 r, V3 v) = PlanMath.Coast(before.R, before.V, t - before.T, mu);
        return Apart(mu, before.R, before.V, now.R, now.V) / Math.Max(1e-12, Apart(mu, before.R, before.V, r, v + change));
    }

    /// <summary>How far two coasts about one body are from each other, as a share of the momentum, with the change of the eccentricity vector.</summary>
    public static double Apart(double mu, V3 r0, V3 v0, V3 r1, V3 v1)
    {
        V3 h0 = V3.Cross(r0, v0), h1 = V3.Cross(r1, v1);
        return (h1 - h0).Length / h0.Length + (V3.Cross(v1, h1) * (1.0 / mu) - r1.Unit() - V3.Cross(v0, h0) * (1.0 / mu) + r0.Unit()).Length;
    }

    /// <summary>The coast after the burn gets out of the sphere of the body. A burn that does not is only the first part of a departure.</summary>
    public bool Escapes(PlanBody b)
    {
        (_, _, double pe, double e) = Shape(Out.R, Out.V, b.Mu);
        return e >= 1.0 || (b.Sphere > 0.0 && pe * (1.0 + e) / (1.0 - e) > b.Sphere);
    }

    /// <summary>The coast after the burn as a pass, or null on a closed orbit. In the frame the burn is given in.</summary>
    public PlanPass? Way(double mu)
    {
        (V3 toPe, V3 normal, double pe, double e) = Shape(Out.R, Out.V, mu);
        if (!(e > 1.0 + 1e-9))
            return null;
        double far = Math.Sqrt(mu * (e - 1.0) / pe), ni = Math.Acos(-1.0 / e);
        return new PlanPass(mu, (toPe * Math.Cos(ni) + V3.Cross(normal, toPe) * Math.Sin(ni)) * far, normal, toPe, pe, Inbound: false);
    }

    internal static (V3 ToPeriapsis, V3 Normal, double Pe, double E) Shape(V3 r, V3 v, double mu)
    {
        V3 h = V3.Cross(r, v), ev = V3.Cross(v, h) * (1.0 / mu) - r.Unit();
        double e = ev.Length;
        return (e > 1e-6 ? ev.Unit() : r.Unit(), h.Unit(), V3.Dot(h, h) / mu / (1.0 + e), e);
    }

    /// <summary>Points on a coast from a state outward, to a distance or to the apoapsis when that is lower.</summary>
    internal static V3[] Outward(V3 r, V3 v, double mu, double to, int steps)
    {
        (V3 toPe, V3 normal, double pe, double e) = Shape(r, v, mu);
        V3 along = V3.Cross(normal, toPe);
        double p = pe * (1.0 + e), first = Math.Atan2(V3.Dot(r, along), V3.Dot(r, toPe));
        V3 At(double nu) => (toPe * Math.Cos(nu) + along * Math.Sin(nu)) * (p / (1.0 + e * Math.Cos(nu)));
        double Reach(double radius) => e < 1e-9 ? Math.PI : e < 1.0 && radius >= p / (1.0 - e) ? Math.PI : Acos((p / radius - 1.0) / e);
        double end = Reach(to);
        if (!(end > first))
            return new[] { r, r };
        // Even steps of the angle near the body, and of the distance far out.
        double low = Math.Min(to, 4.0 * Math.Max(pe, r.Length)), turn = Math.Clamp(Reach(low), first, end), top = p / (1.0 + e * Math.Cos(end));
        var points = new List<V3>();
        for (int i = 0; i <= steps; i++)
            points.Add(At(first + (turn - first) * i / steps));
        if (turn < end)
            for (int i = 1; i <= steps; i++)
                points.Add(At(i == steps ? end : Math.Min(end, Reach(low * Math.Pow(top / low, i / (double)steps)))));
        return points.ToArray();
    }
}
