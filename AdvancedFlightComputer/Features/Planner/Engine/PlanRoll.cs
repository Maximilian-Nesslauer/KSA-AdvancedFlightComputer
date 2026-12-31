using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>
/// A plan flown on from where the craft is, up to the first event where it stops: <see cref="PlanNext"/> gives each burn, and each is flown at once and exactly. So a plan that the craft is off pays for its
/// corrections, for the later burns that grow with them, and for the real size of the spheres of influence.
/// </summary>
/// <param name="Dv">All burns up to there, m/s, or infinity when it does not get there.</param>
/// <param name="T">When it is there, days.</param>
/// <param name="Stop">The index of that event.</param>
/// <param name="Why">What ended it, when it does not get there.</param>
public sealed record PlanRoll(double Dv, int Burns, double T, int Stop, IReadOnlyDictionary<int, PlanRoll.Pass> Passes, string Why)
{
    /// <summary>How the craft came past a body, or to it: the time, the periapsis as a radius, the speed far from it, the normal, and the burn there, m/s.</summary>
    public readonly record struct Pass(double T, double Pe, double Speed, V3 Normal, double Burn);

    public bool Arrives => double.IsFinite(Dv);

    public static PlanRoll Of(PlanSystem system, PlanFlight flight, CraftState now, CraftLimits limits, CancellationToken stop = default)
    {
        const int MostSteps = 60;
        const double MostDays = 4000.0;
        int first = flight.Leg, last = Enumerable.Range(first + 1, flight.Stops.Count - first - 1).First(i => i == flight.Stops.Count - 1 || flight.Stops[i].Then != Outcome.PassOn || flight.Stops[i].ByAir);
        // Which apoapsis suits the way on best is found anew at the capture. The plan has a price for the one it picked.
        if (flight.Stops[last].FreeAp)
            flight = flight with { Stops = flight.Stops.Select((s, i) => i == last ? s with { FreeAp = false } : s).ToArray() };
        var passes = new Dictionary<int, Pass>();
        double dv = 0.0;
        int burns = 0;
        CraftState s = now;
        PlanRoll End(string why) => new(why.Length == 0 ? dv : double.PositiveInfinity, burns, s.T, last, passes, why);
        for (int step = 0; step < MostSteps; step++)
        {
            stop.ThrowIfCancellationRequested();
            flight = flight.At(system, s);
            int to = flight.Leg + 1;
            if (to > last)
                return End("");
            FlownStop at = flight.Stops[to];
            if (s.Centre == at.Body && s.Centre.Length > 0 && s.Centre != flight.Legs[flight.Leg].Centre && system[s.Centre] is var b && V3.Dot(s.R, s.V) < 0.0)
            {
                (double pe, double e, V3 normal) = PlanNext.Shape(s.R, s.V, b.Mu);
                passes[to] = new Pass(s.T + (e > 1e-6 && PlanNext.TimeTo(s.R, s.V, b.Mu, pe * (1.0 + 1e-12), outward: true) is var days && double.IsFinite(days) ? days : 0.0), pe, Math.Sqrt(Math.Max(0.0, V3.Dot(s.V, s.V) - 2.0 * b.Mu / s.R.Length)), normal, 0.0);
            }
            NextBurn burn = PlanNext.Find(system, flight, s, limits, stop);
            bool Says(string start) => burn.Why.StartsWith(start, StringComparison.Ordinal);
            if (!burn.Ready)
            {
                if (to == last && (Says("ON COURSE FOR THE") || Says("PLAN COMPLETE") || Says("AT ") || Says("IN ORBIT") || Says("DRAG PASS")))
                    return End("");
                // The rest of these end at the edge of a sphere.
                if (!Says("ON COURSE") && !Says("NEXT TRIM") && !Says("LEAVING") && !Says("NO BURN AT") && !Says("TOO LATE FOR"))
                    return End(burn.Why.Length > 0 ? burn.Why : "NO END");
                (CraftState next, bool crossed) = On(system, s, s.T + MostDays, edge: true);
                if (!crossed)
                    return End("NO END");
                s = next;
                continue;
            }
            s = On(system, s, burn.T, edge: false).State;
            if (s.Centre != burn.Centre)
                return End("OTHER SPHERE");
            s = s with { V = s.V + burn.Change };
            dv += burn.Dv;
            burns++;
            if ((burn.Kind is NextKind.Flyby or NextKind.Capture) && passes.TryGetValue(to, out Pass pass))
                passes[to] = pass with { Burn = pass.Burn + burn.Dv };
            if (to == last && (burn.Kind is NextKind.Capture or NextKind.Match))
            {
                if (burn.Kind == NextKind.Match)
                    passes[to] = new Pass(s.T, 0.0, burn.Change.Length, V3.Zero, burn.Dv);
                return End("");
            }
            // At a stop there is nothing more to compare: the way on from its orbit is the one of the plan.
            if (to == last && s.Centre == at.Body && burn.Kind is not (NextKind.Correction or NextKind.PassTrim or NextKind.PassRaise))
                return End("");
            flight = flight.With(burn);
        }
        return End("NO END");
    }

    /// <summary>On along the conics up to a time, from sphere of influence to sphere of influence, or to the edge of the first one.</summary>
    private static (CraftState State, bool Crossed) On(PlanSystem system, CraftState s, double end, bool edge)
    {
        const int MostSteps = 200000;
        PlanBody? centre = null;
        PlanBody[] near = Array.Empty<PlanBody>();
        double mu = 0.0;
        void Enter()
        {
            string name = s.Centre;
            centre = name.Length > 0 ? system[name] : null;
            mu = centre?.Mu ?? system.Mu;
            near = system.All.Where(b => !b.Craft && (b.Parent?.Name ?? "") == name && b.Sphere > 0.0).ToArray();
        }
        Enter();
        (CraftState State, bool Crossed) Look(double t)
        {
            (V3 r, V3 v) = Coast(s.R, s.V, t - s.T, mu);
            if (centre != null && r.Length > centre.Sphere)
                return centre.Orbit.At(t) is var (rc, vc) ? (new CraftState(centre.Parent?.Name ?? "", r + rc, v + vc, t), true) : default;
            foreach (PlanBody b in near)
                if (b.Orbit.At(t) is var (rb, vb) && (r - rb).Length < b.Sphere * (1.0 - 1e-9))
                    return (new CraftState(b.Name, r - rb, v - vb, t), true);
            return (new CraftState(s.Centre, r, v, t), false);
        }
        for (int i = 0; s.T < end && i < MostSteps; i++)
        {
            // A small part of the time it takes to fall here, and never past a small sphere in one step.
            double r = s.R.Length, dt = Math.Min(end - s.T, 0.02 * Math.Sqrt(r * r * r / mu) / DayS);
            foreach (PlanBody b in near)
            {
                (V3 rb, V3 vb) = b.Orbit.At(s.T);
                dt = Math.Min(dt, Math.Max(0.4 * ((s.R - rb).Length - b.Sphere), 0.1 * b.Sphere) / Math.Max(1e-4, (s.V - vb).Length) / DayS);
            }
            (CraftState next, bool crossed) = Look(s.T + dt);
            if (crossed)
            {
                double low = s.T, high = s.T + dt;
                for (int k = 0; k < 50; k++)
                {
                    double middle = 0.5 * (low + high);
                    (low, high) = Look(middle).Crossed ? (low, middle) : (middle, high);
                }
                next = Look(high).State;
            }
            s = next;
            if (crossed && edge)
                return (s, true);
            if (crossed)
                Enter();
        }
        return (s, false);
    }
}
