using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

public static partial class PlanSolver
{
    /// <summary>
    /// Fits the ways past moons to the legs about the star. Such a way has no orbit to wait in, so the arrival moves within a turn of the moon until the moon is there. Then every date, burn and number of the way
    /// goes downhill together. Null when no way fits.
    /// </summary>
    private static (double[] Times, PlanSeed?[] Burns, double[]?[] Ways)? Join(StarPlan star, double[] times, PlanSeed?[] burns, CancellationToken stop)
    {
        const int Steps = 48, Tries = 14;
        var ways = new double[]?[star.Chain.Count];
        for (int k = 1; k < star.Chain.Count; k++)
        {
            if (star.Chain[k].Way is not { } way)
                continue;
            int at = ArrivalOf(star.Chain, k);
            double period = way.Moon.Period;
            var found = new List<(double[] Times, double[]?[] Ways, double Cost)>();
            int steps = star.Held[at] ? 1 : Steps;
            for (int i = 0; i < steps; i++)
            {
                stop.ThrowIfCancellationRequested();
                var moved = (double[])times.Clone();
                moved[at] += steps == 1 ? 0.0 : period * ((double)i / Steps - 0.5);
                // A flight on from here moves with it.
                if (Evaluate(star.System, star.Chain, moved, burns, ways) is not { } s)
                    continue;
                PlanLeg into = s.Legs[k - 1];
                PlanLeg? away = k < s.Legs.Count ? s.Legs[k] : null;
                var start = new TourState(into.Arrive, false, null, null, into.Arriving);
                TourExit? exit = ExitOf(way, away);
                foreach (double[] g0 in way.Search(start, 0.0, exit, 4).Ways)
                {
                    // The grid is coarse against the width of a good pass.
                    double[] g = way.Settle(start, g0, exit, new[] { 0.02 });
                    double[]?[] tried = With(ways, k, g);
                    found.Add((moved, tried, star.Cost(moved, burns, tried)));
                }
            }
            (double[] Times, PlanSeed?[] Burns, double[]?[] Ways, double Cost)? best = null;
            foreach (var (t, w, _) in found.OrderBy(f => f.Cost).Take(Tries))
            {
                var end = Together(star, t, burns, w, stop);
                if (end.Cost < 1e7 && (best == null || end.Cost < best.Value.Cost))
                    best = end;
            }
            if (best is not { } b)
                return null;
            (times, burns, ways) = (b.Times, b.Burns, b.Ways);
        }
        return (times, burns, ways);
    }

    private static double[]?[] With(double[]?[] ways, int k, double[] g)
    {
        var all = (double[]?[])ways.Clone();
        all[k] = g;
        return all;
    }

    private static TourExit? ExitOf(Tour way, PlanLeg? away) => way.WayOut && away?.Leaving is { } leave ? new TourExit(leave, away.Depart, away.Days) : null;

    // Where the arrival at an event is among the dates.
    private static int ArrivalOf(List<StarEvent> chain, int event_)
    {
        int q = 0;
        for (int k = 1; k <= event_; k++)
            q += k > 1 && chain[k - 1].Event.Stops ? 2 : 1;
        return q;
    }

    // Everything downhill at once.
    private static (double[] Times, PlanSeed?[] Burns, double[]?[] Ways, double Cost) Together(StarPlan star, double[] times, PlanSeed?[] burns, double[]?[] ways, CancellationToken stop)
    {
        int[] dates = Enumerable.Range(0, times.Length).Where(i => !star.Held[i]).ToArray(), kicks = Enumerable.Range(0, burns.Length).Where(i => burns[i] != null).ToArray();
        var numbers = new List<(int Block, int Index, Func<double, double> Step)>();
        for (int k = 0; k < ways.Length; k++)
        {
            if (ways[k] != null)
                numbers.AddRange(star.Chain[k].Way!.Open(ways[k]!).Select(o => (k, o.Index, o.Step)));
        }
        (double[] Times, PlanSeed?[] Burns, double[]?[] Ways) Read(double[] x)
        {
            var t = (double[])times.Clone();
            var b = (PlanSeed?[])burns.Clone();
            double[]?[] w = ways.Select(g => (double[]?)g?.Clone()).ToArray();
            int q = 0;
            foreach (int i in dates)
                t[i] = x[q++];
            foreach (int i in kicks)
            {
                b[i] = new PlanSeed(Math.Clamp(x[q], ShareFrom, ShareTo), new V3(x[q + 1], x[q + 2], x[q + 3]));
                q += 4;
            }
            foreach (var (block, index, _) in numbers)
                w[block]![index] = x[q++];
            return (t, b, w);
        }
        double[] at = dates.Select(i => times[i]).Concat(kicks.SelectMany(i => new[] { burns[i]!.Share, burns[i]!.Kick.X, burns[i]!.Kick.Y, burns[i]!.Kick.Z })).Concat(numbers.Select(n => ways[n.Block]![n.Index])).ToArray();
        double Cost(double[] x) => Read(x) is var r ? star.Cost(r.Times, r.Burns, r.Ways) : 0.0;
        // A simplex gets stuck in the narrow valley between the date and the place of the moon, so it starts anew while that still helps.
        double before = double.PositiveInfinity;
        for (int round = 0; round < 15; round++)
        {
            double size = new[] { 1.0, 0.2, 0.04 }[round % 3];
            if (round % 3 == 0)
            {
                double now = Cost(at);
                if (now > before - 2.0)
                    break;
                before = now;
            }
            stop.ThrowIfCancellationRequested();
            double[] step = dates.Select(_ => size).Concat(kicks.SelectMany(_ => new[] { 0.02 * size, 0.02 * size, 0.02 * size, 0.02 * size })).Concat(numbers.Select(n => 0.02 * size * n.Step(ways[n.Block]![n.Index]))).ToArray();
            at = Minimise(at, step, Cost, 110 * at.Length, 0.02);
        }
        var end = Read(at);
        return (end.Times, end.Burns, end.Ways, Cost(at));
    }
}
