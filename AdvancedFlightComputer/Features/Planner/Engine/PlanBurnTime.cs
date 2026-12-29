using System;
using System.Collections.Generic;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>The engines of a craft at full throttle for a while: thrust in N, flow in kg/s.</summary>
internal readonly record struct Thrusting(double Thrust, double Flow, double Seconds);

/// <summary>
/// What the length of a departure burn costs. The plan has every burn in an instant at the periapsis. A real one starts before it and ends after it at one attitude, higher up and off the flight direction.
/// </summary>
internal static class PlanBurnTime
{
    /// <summary>The seconds of the departure burn, all passes together, and the delta-v it takes above the plan, m/s. Null for a start at a site, and when the engines run dry first.</summary>
    /// <param name="mass">The mass of the craft at the start, kg.</param>
    public static (double Seconds, double Dv)? Departure(PlanSystem system, PlanSolution s, IReadOnlyList<Thrusting> engines, double mass)
    {
        PlanEvent e = s.Plan.Events[0];
        PlanBody b = system[e.Body];
        if (!s.Ok || e.FromSite || b.Craft || engines.Count == 0 || !(engines[0].Thrust > 0.0) || !(engines[0].Flow > 0.0) || !(mass > 0.0))
            return null;
        double pe = b.Radius + e.Pe, speed = PlanCosts.SpeedAtPe(b, e.Pe, Math.Max(e.Pe, e.Ap));
        // A turn into another plane is no part of the energy.
        double plain = s.Legs[0].Leaving is { } far ? PlanCosts.BurnFromOrbit(b, far.Length, e.Pe, e.Ap) : s.Stops[0].Dv, seconds = 0.0, more = 0.0;
        int passes = Math.Max(1, e.Passes);
        for (int i = 0; i < passes; i++)
        {
            double from = speed + plain / 1000.0 * i / passes;
            if (Best(b.Mu, pe, from, plain / 1000.0 / passes, engines, mass, seconds) is not { } burn)
                return null;
            seconds += burn.Seconds;
            more += Math.Max(0.0, burn.Dv - plain / passes);
        }
        return (seconds, more);
    }

    // The best attitude for a burn around the periapsis, given from the direction of flight there.
    private static (double Seconds, double Dv)? Best(double mu, double pe, double speed, double dv, IReadOnlyList<Thrusting> engines, double mass, double burned)
    {
        if (Length(engines, mass, burned, dv) is not { } time)
            return null;
        // As far before the periapsis as the coast is after it.
        (V3 r, V3 v) = Coast(new V3(pe, 0.0, 0.0), new V3(0.0, speed, 0.0), 0.5 * time / DayS, mu);
        (r, v) = (new V3(r.X, -r.Y, 0.0), new V3(-v.X, v.Y, 0.0));
        double energy = 0.5 * (speed + dv) * (speed + dv) - mu / pe;
        (double Seconds, double Dv)? At(double angle) => Fly(mu, r, v, new V3(-Math.Sin(angle * Deg), Math.Cos(angle * Deg), 0.0), energy, time, engines, mass, burned);
        double best = double.PositiveInfinity, at = 0.0;
        for (double angle = -50.0; angle <= 50.0; angle += 10.0)
        {
            if (At(angle) is { } x && x.Dv < best)
                (best, at) = (x.Dv, angle);
        }
        return double.IsFinite(best) ? At(PlanNext.Golden(a => At(a)?.Dv ?? 1e9, at - 10.0, at + 10.0, 16).X) : null;
    }

    // The thrust and the flow after so many seconds, or null when the engines are out.
    private static (double Thrust, double Flow)? Now(IReadOnlyList<Thrusting> engines, double seconds)
    {
        foreach (Thrusting x in engines)
        {
            if (seconds < x.Seconds)
                return x.Thrust > 0.0 && x.Flow > 0.0 ? (x.Thrust, x.Flow) : null;
            seconds -= x.Seconds;
        }
        return null;
    }

    // The seconds that a burn of so many km/s takes, in a craft that has burned for a while.
    private static double? Length(IReadOnlyList<Thrusting> engines, double mass, double burned, double dv)
    {
        double time = 0.0, before = 0.0;
        foreach (Thrusting x in engines)
        {
            double used = Math.Min(x.Seconds, Math.Max(0.0, burned - before)), left = x.Seconds - used;
            before += x.Seconds;
            mass -= used * x.Flow;
            if (!(left > 0.0))
                continue;
            if (!(x.Thrust > 0.0) || !(x.Flow > 0.0) || !(mass > 0.0))
                return null;
            double need = mass / x.Flow * (1.0 - Math.Exp(-1000.0 * dv * x.Flow / x.Thrust));
            if (need <= left)
                return time + need;
            time += left;
            dv -= x.Thrust / x.Flow * Math.Log(mass / (mass - x.Flow * left)) / 1000.0;
            mass -= x.Flow * left;
        }
        return null;
    }

    // One attitude until the orbit has its energy. Half a step of the coast lies on both sides of each push.
    private static (double Seconds, double Dv)? Fly(double mu, V3 r, V3 v, V3 attitude, double energy, double time, IReadOnlyList<Thrusting> engines, double mass, double burned)
    {
        const int Steps = 200;
        double dt = time / Steps, dv = 0.0, before = 0.5 * V3.Dot(v, v) - mu / r.Length;
        double left = mass;
        for (double t = 0.0; t < burned && Now(engines, t) is { } x; t += dt)
            left -= x.Flow * Math.Min(dt, burned - t);
        for (int i = 0; i < 3 * Steps; i++)
        {
            if (Now(engines, burned + (i + 0.5) * dt) is not { } x || left - x.Flow * dt <= 0.0)
                return null;
            double push = 1e-3 * x.Thrust / x.Flow * Math.Log(left / (left - x.Flow * dt));
            r += v * (0.5 * dt);
            v += attitude * push - r * (mu * dt / Math.Pow(r.Length, 3.0));
            r += v * (0.5 * dt);
            left -= x.Flow * dt;
            double now = 0.5 * V3.Dot(v, v) - mu / r.Length;
            if (now >= energy)
            {
                double share = (energy - before) / (now - before);
                return ((i + share) * dt, 1000.0 * (dv + share * push));
            }
            dv += push;
            before = now;
        }
        return null;
    }
}
