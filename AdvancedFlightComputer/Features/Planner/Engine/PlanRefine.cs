using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.ExceptionServices;
using System.Threading;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>A burn on a leg as the refinement varies it (see <see cref="PlanBurn"/>).</summary>
public sealed record PlanSeed(double Share, V3 Kick)
{
    /// <summary>The burn of a leg flown elsewhere, from the velocity it left with. Null when that velocity needs no burn, or when nothing flies the leg.</summary>
    /// <param name="velocity">About the star, in the common frame, km/s.</param>
    public static PlanSeed? Of(PlanSystem system, string from, string to, double depart, double arrive, double burnAt, V3 velocity)
    {
        if (!system.Has(from) || !system.Has(to) || !(arrive > depart) || Lambert(system[from].Orbit.At(depart).R, system[to].Orbit.At(arrive).R, arrive - depart, system.Mu) is not { } arc)
            return null;
        V3 kick = velocity - arc.V1;
        return kick.Length < 1e-3 ? null : new PlanSeed((burnAt - depart) / (arrive - depart), kick);
    }
}

/// <summary>The legs about the star of a plan already flown on paper, for the solver to start from. The bodies are planets, small bodies and craft on orbits about the star.</summary>
public sealed record PlanNear(IReadOnlyList<PlanNear.Leg> Legs)
{
    public sealed record Leg(string From, string To, double Depart, double Arrive, PlanSeed? Burn);

    public static PlanNear Of(PlanSolution s)
        => new(s.Legs.Select((leg, i) => (Leg: leg, From: s.Plan.Events[i].Body, To: s.Plan.Events[i + 1].Body)).Where(x => x.Leg.Centre == null)
            .Select(x => new Leg(x.From, x.To, x.Leg.Depart, x.Leg.Arrive, x.Leg.Burn is { } burn ? new PlanSeed(burn.Share, burn.Kick) : null)).ToArray());
}

/// <summary>How hard to look for burns on the legs.</summary>
public sealed record PlanRefine
{
    /// <summary>Searches that run side by side, each on its own thread of low priority.</summary>
    public int Islands { get; init; } = 4;

}

public static partial class PlanSolver
{
    /// <summary>Each burn on a leg has to save this much, m/s.</summary>
    public const double LeastSaving = 5.0;
    private const double ShareFrom = 0.02, ShareTo = 0.95;
    /// <summary>A leg with a burn stays above this share of the distance of its lower end, unless the leg without one goes lower. It keeps the search from burns next to the star.</summary>
    private const double LeastRadius = 0.5;

    /// <summary>What the dates and burns of a plan about the star cost.</summary>
    private sealed record StarPlan(PlanSystem System, List<StarEvent> Chain, MissionPlan Plan, double Start, double DayDv, bool[] Held, double[] Longest)
    {
        public double Cost(double[] t, PlanSeed?[]? burns, double[]?[]? ways = null)
        {
            if (t[0] < Start && !Held[0])
                return 1e8;
            if (Evaluate(System, Chain, t, burns, ways) is not { } s)
                return 1e8;
            return s.Dv + s.Penalty + DayDv * (s.Stops[^1].T - s.Stops[0].T) + (Held[0] ? 0.0 : Math.Max(0.0, s.Stops[0].T - Start - Plan.Window) * 300.0);
        }
    }

    // Puts a burn on a leg that has none: it leaves faster by the kick, coasts, and burns onto the arc that reaches the same end.
    private static bool Kick(PlanLeg leg, PlanSeed seed, V3 fromBody, V3 toBody)
    {
        double lowest = Math.Min(leg.Sweep().Lowest, LeastRadius * Math.Min(leg.From.Length, leg.To.Length)), at = leg.Depart + seed.Share * leg.Days;
        V3 velocity = leg.Velocity + seed.Kick;
        (V3 r, V3 before) = Coast(leg.From, velocity, at - leg.Depart, leg.Mu);
        if (!double.IsFinite(r.X + r.Y + r.Z) || Lambert(r, leg.To, leg.Arrive - at, leg.Mu) is not { } arc)
            return false;
        leg.Velocity = velocity;
        leg.Leaving = velocity - fromBody;
        leg.Arriving = arc.V2 - toBody;
        leg.Burn = new PlanBurn(at, r, before, arc.V1, seed.Share, seed.Kick);
        return leg.Sweep().Lowest >= lowest * (1.0 - 1e-9);
    }

    /// <summary>Moves the dates and burns of a known plan downhill to what this plan asks for. Null when it has other legs, or when they can't be flown any more.</summary>
    private static (double[] Times, PlanSeed?[] Burns, double Cost)? Approach(StarPlan star, PlanNear? near, CancellationToken stop)
    {
        int n = star.Chain.Count - 1;
        if (near == null || near.Legs.Count != n || near.Legs.Where((leg, k) => leg.From != star.Chain[k].Body.Name || leg.To != star.Chain[k + 1].Body.Name).Any())
            return null;
        var times = new List<double>();
        for (int k = 0; k < n; k++)
        {
            PlanEvent from = star.Chain[k].Event, to = star.Chain[k + 1].Event;
            if (k == 0)
                times.Add(from.Hold ?? Math.Max(star.Start, near.Legs[0].Depart));
            else if (from.Stops)
                times.Add(Math.Max(times[^1] + from.Stay, near.Legs[k].Depart));
            times.Add(to.Hold ?? near.Legs[k].Arrive);
        }
        var island = new Island(star, times.ToArray(), n, near.Legs.Select(leg => leg.Burn).ToArray(), 0);
        (double[] x, double cost) = island.Settle(stop);
        if (!(cost < 1e7))
            return null;
        (double[] at, PlanSeed?[] burns) = island.Read(x);
        return (at, burns, cost);
    }

    /// <summary>
    /// Looks for a cheaper plan with up to one burn on each leg. Every leg is a kick away from its arc without a burn, so a plan of zeros is the one the grid found, and the result never costs more. Differential
    /// evolution runs on several islands that start at the plan known before and at the best departures of the grid, and burns that save little go out at the end.
    /// </summary>
    private static (double[] Times, PlanSeed?[] Burns) Refine(StarPlan star, List<(double[] Times, double Cost)> found, (double[] Times, PlanSeed?[] Burns, double Cost)? near, PlanRefine how, CancellationToken stop)
    {
        PlanSeed?[] seeds = near?.Burns ?? new PlanSeed?[star.Chain.Count - 1];
        (double[] Times, PlanSeed?[] Burns, double Cost) known = near is { } same && same.Cost < found[0].Cost ? same : (found[0].Times, new PlanSeed?[star.Chain.Count - 1], found[0].Cost);
        double[][] pool = (near is { } first ? new[] { first.Times } : Array.Empty<double[]>()).Concat(found.Select(f => f.Times)).ToArray();
        int count = Math.Max(1, how.Islands), n = star.Chain.Count - 1;
        var ends = new (double[] X, double F)[count];
        var errors = new Exception?[count];
        var threads = new Thread[count];
        // The known plan, or else the best departure, gets every other island.
        var starts = Enumerable.Range(0, count).Select(k => pool[k % 2 == 0 ? 0 : Math.Min((k + 1) / 2, pool.Length - 1)]).ToArray();
        for (int k = 0; k < count; k++)
        {
            int island = k;
            threads[k] = new Thread(() =>
            {
                try
                {
                    ends[island] = new Island(star, starts[island], n, seeds, 7 + island * 7919).Run(stop);
                }
                catch (Exception e)
                {
                    errors[island] = e;
                }
            }) { IsBackground = true, Priority = ThreadPriority.BelowNormal, Name = "AFC plan" };
            threads[k].Start();
        }
        foreach (Thread thread in threads)
            thread.Join();
        stop.ThrowIfCancellationRequested();
        if (errors.FirstOrDefault(e => e != null) is { } error)
            ExceptionDispatchInfo.Throw(error);
        int best = 0;
        for (int k = 1; k < count; k++)
        {
            if (ends[k].F < ends[best].F)
                best = k;
        }
        if (!(ends[best].F < known.Cost))
            return (known.Times, known.Burns);
        return new Island(star, starts[best], n, seeds, 0).Read(ends[best].X);
    }

    // One population. A member holds the free dates as days from the start, then the share and the kick of each leg.
    private sealed class Island
    {
        private const int LeastGenerations = 800, Patience = 600, MostGenerations = 6000;
        private const double Gain = 0.5;

        private readonly StarPlan _star;
        private readonly double[] _start;
        private readonly int[] _free;
        private readonly double[] _longest;
        private readonly int _n, _size;
        private readonly IReadOnlyList<PlanSeed?> _seeds;
        private readonly Random _random;

        public Island(StarPlan star, double[] start, int n, IReadOnlyList<PlanSeed?> seeds, int seed)
        {
            (_star, _start, _n, _seeds, _random) = (star, start, n, seeds, new Random(seed));
            _free = Enumerable.Range(0, start.Length).Where(i => !star.Held[i]).ToArray();
            _size = _free.Length + 4 * n;
            _longest = Flights(start).Select((days, k) => Math.Max(days, star.Longest[k])).ToArray();
        }

        private IEnumerable<double> Flights(double[] t)
        {
            int q = 0;
            double depart = t[q++];
            for (int k = 0; k < _n; k++)
            {
                if (k > 0 && _star.Chain[k].Event.Stops)
                    depart = t[q++];
                yield return t[q] - depart;
                depart = t[q++];
            }
        }

        private int At(int leg) => _free.Length + 4 * leg;

        public (double[] Times, PlanSeed?[] Burns) Read(double[] x)
        {
            var times = (double[])_start.Clone();
            for (int i = 0; i < _free.Length; i++)
                times[_free[i]] += x[i];
            var burns = new PlanSeed?[_n];
            for (int k = 0; k < _n; k++)
            {
                int at = At(k);
                var kick = new V3(x[at + 1], x[at + 2], x[at + 3]);
                if (kick.Length > 1e-6)
                    burns[k] = new PlanSeed(Math.Clamp(x[at], ShareFrom, ShareTo), kick);
            }
            return (times, burns);
        }

        private double Cost(double[] x)
        {
            (double[] times, PlanSeed?[] burns) = Read(x);
            int k = 0;
            foreach (double days in Flights(times))
            {
                if (days > _longest[k++] + 1e-6)
                    return 1e8;
            }
            return _star.Cost(times, burns);
        }

        private double Normal() => Math.Sqrt(-2.0 * Math.Log(1.0 - _random.NextDouble())) * Math.Cos(2.0 * Math.PI * _random.NextDouble());

        // Sizes from small to large, because nobody knows how far the good plan is.
        private double Spread(double from, double to) => from * Math.Pow(to / from, _random.NextDouble());

        private double[] Member(int index)
        {
            var x = new double[_size];
            for (int k = 0; k < _n; k++)
                x[At(k)] = 0.5;
            if (index == 0)
                return x;
            bool seeded = index % 4 == 1 && _seeds.Any(s => s != null);
            double days = Spread(0.3, 25.0), size = Spread(0.02, 1.0);
            for (int i = 0; i < _free.Length; i++)
                x[i] = (seeded ? index == 1 ? 0.0 : 0.05 : 1.0) * days * Normal();
            for (int k = 0; k < _n; k++)
            {
                int at = At(k);
                if (seeded)
                {
                    if (_seeds[k] is not { } seed)
                        continue;
                    double nudge = index == 1 ? 0.0 : 0.01;
                    x[at] = seed.Share + nudge * Normal();
                    (x[at + 1], x[at + 2], x[at + 3]) = (seed.Kick.X + nudge * Normal(), seed.Kick.Y + nudge * Normal(), seed.Kick.Z + nudge * Normal());
                    continue;
                }
                x[at] = ShareFrom + (ShareTo - ShareFrom) * _random.NextDouble();
                if (_random.Next(2) == 0)
                    continue;
                for (int i = 1; i < 4; i++)
                    x[at + i] = size * Normal();
            }
            return x;
        }

        /// <summary>The start with its known burns, moved downhill.</summary>
        public (double[] X, double F) Settle(CancellationToken stop)
        {
            var x = new double[_size];
            for (int k = 0; k < _n; k++)
            {
                PlanSeed? seed = _seeds[k];
                (x[At(k)], x[At(k) + 1], x[At(k) + 2], x[At(k) + 3]) = seed == null ? (0.5, 0.0, 0.0, 0.0) : (seed.Share, seed.Kick.X, seed.Kick.Y, seed.Kick.Z);
            }
            return Tidy(x, stop);
        }

        public (double[] X, double F) Run(CancellationToken stop)
        {
            int count = Math.Clamp(4 * _size, 24, 72), most = Math.Max(2, count / 7);
            var x = Enumerable.Range(0, count).Select(Member).ToArray();
            var f = x.Select(Cost).ToArray();
            var weight = Enumerable.Repeat(0.5, count).ToArray();
            var cross = Enumerable.Repeat(0.9, count).ToArray();
            int[] order = Enumerable.Range(0, count).ToArray();
            double mark = f.Min();
            for (int generation = 0, last = 0; generation < MostGenerations && (generation < LeastGenerations || generation - last < Patience); generation++)
            {
                stop.ThrowIfCancellationRequested();
                Array.Sort(order, (a, b) => f[a].CompareTo(f[b]));
                if (f[order[0]] < mark - Gain)
                    (mark, last) = (f[order[0]], generation);
                for (int i = 0; i < count; i++)
                {
                    double w = _random.Next(10) == 0 ? 0.1 + 0.9 * _random.NextDouble() : weight[i], c = _random.Next(10) == 0 ? _random.NextDouble() : cross[i];
                    double[] own = x[i], good = x[order[_random.Next(most)]], one = x[_random.Next(count)], other = x[_random.Next(count)];
                    var y = (double[])own.Clone();
                    int sure = _random.Next(_size);
                    for (int j = 0; j < _size; j++)
                    {
                        if (j == sure || _random.NextDouble() < c)
                            y[j] = own[j] + w * (good[j] - own[j]) + w * (one[j] - other[j]);
                    }
                    int leg = At(_random.Next(_n));
                    // Now and then a leg loses its burn, or takes over that of a good member.
                    if (_random.Next(25) == 0)
                        y[leg + 1] = y[leg + 2] = y[leg + 3] = 0.0;
                    else if (_random.Next(25) == 0)
                        Array.Copy(good, leg, y, leg, 4);
                    for (int k = 0; k < _n; k++)
                    {
                        if (y[At(k)] is < ShareFrom or > ShareTo)
                            y[At(k)] = ShareFrom + (ShareTo - ShareFrom) * _random.NextDouble();
                    }
                    double cost = Cost(y);
                    if (cost > f[i])
                        continue;
                    (x[i], f[i], weight[i], cross[i]) = (y, cost, w, c);
                }
            }
            int best = Array.IndexOf(f, f.Min());
            return Tidy(x[best], stop);
        }

        private (double[] X, double F) Polish(double[] x, CancellationToken stop)
        {
            // A leg without a burn keeps none.
            int[] moves = Enumerable.Range(0, _size).Where(i => i < _free.Length || Kicks(x, (i - _free.Length) / 4)).ToArray();
            double[] All(double[] part)
            {
                var y = (double[])x.Clone();
                for (int i = 0; i < moves.Length; i++)
                    y[moves[i]] = part[i];
                return y;
            }
            double[] at = moves.Select(i => x[i]).ToArray();
            foreach (double step in new[] { 1.0, 0.2 })
            {
                stop.ThrowIfCancellationRequested();
                at = Minimise(at, moves.Select(i => step * (i < _free.Length ? 1.0 : 0.02)).ToArray(), part => Cost(All(part)), 90 * moves.Length, 0.02);
            }
            double[] end = All(at);
            return (end, Cost(end));
        }

        private bool Kicks(double[] x, int leg) => x[At(leg) + 1] != 0.0 || x[At(leg) + 2] != 0.0 || x[At(leg) + 3] != 0.0;

        // Takes out each burn that saves too little.
        private (double[] X, double F) Tidy(double[] x, CancellationToken stop)
        {
            (double[] X, double F) now = Polish(x, stop);
            for (bool again = true; again;)
            {
                again = false;
                (double[] X, double F)? best = null;
                for (int k = 0; k < _n; k++)
                {
                    if (!Kicks(now.X, k))
                        continue;
                    var without = (double[])now.X.Clone();
                    without[At(k) + 1] = without[At(k) + 2] = without[At(k) + 3] = 0.0;
                    var one = Polish(without, stop);
                    if (best == null || one.F < best.Value.F)
                        best = one;
                }
                if (best is { } less && less.F < now.F + LeastSaving)
                    (now, again) = (less, true);
            }
            return now;
        }
    }
}
