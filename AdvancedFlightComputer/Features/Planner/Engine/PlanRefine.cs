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
    /// <param name="velocity">About the centre of both bodies, in the common frame, km/s.</param>
    public static PlanSeed? Of(PlanSystem system, string from, string to, double depart, double arrive, double burnAt, V3 velocity)
    {
        if (!system.Has(from) || !system.Has(to) || !(arrive > depart))
            return null;
        PlanBody? centre = system[to].Parent;
        if (Lambert(system[from].Orbit.At(depart).R, system[to].Orbit.At(arrive).R, arrive - depart, centre?.Mu ?? system.Mu, centre != null ? PlanTour.Pole(centre, system[from], system[to]) : null) is not { } arc)
            return null;
        V3 kick = velocity - arc.V1;
        return kick.Length < 1e-3 ? null : new PlanSeed((burnAt - depart) / (arrive - depart), kick);
    }
}

/// <summary>The legs about the star of a plan already flown on paper, for the solver to start from, and its tours about planets. The bodies of the legs are planets, small bodies and craft on orbits about the star.</summary>
public sealed record PlanNear(IReadOnlyList<PlanNear.Leg> Legs)
{
    public IReadOnlyList<TourWay> Tours { get; init; } = Array.Empty<TourWay>();

    /// <summary>The known tour of these events, or null.</summary>
    internal TourWay? Tour(IEnumerable<string> bodies) => Tours.FirstOrDefault(t => t.Bodies.SequenceEqual(bodies));

    /// <summary>Legs between bodies about one planet as a tour.</summary>
    public static TourWay TourOf(IReadOnlyList<Leg> legs)
        => new(legs.Select(leg => leg.From).Append(legs[^1].To).ToArray(), legs[0].Depart, legs.SelectMany((leg, k) => new[] { k > 0 ? Math.Max(0.0, leg.Depart - legs[k - 1].Arrive) : 0.0, leg.Arrive - leg.Depart, 0.0 }).ToArray(), legs.Select(leg => leg.Burn).ToArray());

    public sealed record Leg(string From, string To, double Depart, double Arrive, PlanSeed? Burn);

    public static PlanNear Of(PlanSolution s)
        => new(s.Legs.Select((leg, i) => (Leg: leg, From: s.Plan.Events[i].Body, To: s.Plan.Events[i + 1].Body)).Where(x => x.Leg.Centre == null)
            .Select(x => new Leg(x.From, x.To, x.Leg.Depart, x.Leg.Arrive, x.Leg.Burn is { } burn ? new PlanSeed(burn.Share, burn.Kick) : null)).ToArray()) { Tours = s.Tours };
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

        /// <summary>The dates with the free ones moved by some days.</summary>
        public double[] Move(double[] times, double[] days)
        {
            var t = (double[])times.Clone();
            for (int i = 0, q = 0; i < t.Length; i++)
            {
                if (!Held[i])
                    t[i] += days[q++];
            }
            return t;
        }

        private IEnumerable<double> Flights(double[] t, int legs)
        {
            int q = 0;
            double depart = t[q++];
            for (int k = 0; k < legs; k++)
            {
                if (k > 0 && Chain[k].Event.Stops)
                    depart = t[q++];
                yield return t[q] - depart;
                depart = t[q++];
            }
        }

        /// <summary>The search for burns from these dates. No flight gets longer than the grid allows or than it is there.</summary>
        public BurnProblem Problem(double[] times, int legs, IReadOnlyList<PlanSeed?> seeds)
        {
            double[] longest = Flights(times, legs).Select((days, k) => Math.Max(days, Longest[k])).ToArray();
            return new BurnProblem(Held.Take(times.Length).Count(held => !held), legs, (days, burns) =>
            {
                double[] t = Move(times, days);
                int k = 0;
                foreach (double flight in Flights(t, legs))
                {
                    if (flight > longest[k++] + 1e-6)
                        return 1e8;
                }
                return Cost(t, burns);
            }, seeds);
        }
    }

    /// <summary>The transfer that needs the smallest burn from a velocity, with up to so many turns on the way.</summary>
    internal static (V3 V1, V3 V2)? Nearest(V3 r, V3 to, double days, double mu, V3 velocity, V3? pole, int turns)
    {
        (V3 V1, V3 V2)? best = Lambert(r, to, days, mu, pole);
        if (turns == 0)
            return best;
        for (int n = Math.Min(turns, MostTurns(r, to, days, mu)); n > 0; n--)
        {
            for (int side = -1; side <= 1; side += 2)
            {
                if (Lambert(r, to, days, mu, pole, side * n) is { } arc && (best == null || (arc.V1 - velocity).Length < (best.Value.V1 - velocity).Length))
                    best = arc;
            }
        }
        return best;
    }

    private static bool Inside(PlanBody? b, V3 r, double t) => b != null && (r - b.Orbit.At(t).R).Length < 1.2 * b.Sphere;

    // Puts a burn on a leg that has none: it leaves faster by the kick, coasts, and burns onto the arc that reaches the same end.
    internal static bool Kick(PlanLeg leg, PlanSeed seed, V3 fromBody, V3 toBody, PlanBody? from, PlanBody to, V3? pole = null)
    {
        double lowest = Math.Min(leg.Sweep().Lowest, LeastRadius * Math.Min(leg.From.Length, leg.To.Length)), at = leg.Depart + seed.Share * leg.Days;
        V3 velocity = leg.Velocity + seed.Kick;
        (V3 r, V3 before) = Coast(leg.From, velocity, at - leg.Depart, leg.Mu);
        // A burn on the way is between the spheres of influence. Inside one the leg is not where the plan has it.
        if (!double.IsFinite(r.X + r.Y + r.Z) || Inside(from, r, at) || Inside(to, r, at))
            return false;
        if (Nearest(r, leg.To, leg.Arrive - at, leg.Mu, before, pole, Math.Abs(leg.Turns)) is not { } arc)
            return false;
        // Where both places are nearly in line the transfer of the solver need not arrive.
        if ((Coast(r, arc.V1, leg.Arrive - at, leg.Mu).R - leg.To).Length > 1e-3 * leg.To.Length)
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
        var island = new Island(star.Problem(times.ToArray(), n, near.Legs.Select(leg => leg.Burn).ToArray()), 0);
        (double[] x, double cost) = island.Settle(stop);
        if (!(cost < 1e7))
            return null;
        (double[] at, PlanSeed?[] burns) = island.Read(x);
        return (star.Move(times.ToArray(), at), burns, cost);
    }

    /// <summary>
    /// Looks for a cheaper plan with up to one burn on each leg. Every leg is a kick away from its arc without a burn, so a plan of zeros is the one the grid found, and the result never costs more. Differential
    /// evolution runs on several islands that start at the plan known before and at the best departures of the grid, and burns that save little go out at the end.
    /// </summary>
    private static (double[] Times, PlanSeed?[] Burns) Refine(StarPlan star, List<(double[] Times, double Cost)> found, (double[] Times, PlanSeed?[] Burns, double Cost)? near, PlanRefine how, CancellationToken stop)
    {
        PlanSeed?[] seeds = near?.Burns ?? new PlanSeed?[star.Chain.Count - 1];
        (double[] Times, PlanSeed?[] Burns, double Cost) known = near is { } same && same.Cost < found[0].Cost ? same : (found[0].Times, new PlanSeed?[star.Chain.Count - 1], found[0].Cost);
        // The plain plan of the same search is known and found at once.
        static bool Far(double[] a, double[] b) => a.Zip(b).Any(x => Math.Abs(x.First - x.Second) > 1.0);
        double[][] pool = (near is { } first ? found.Select(f => f.Times).Where(t => Far(first.Times, t)).Prepend(first.Times) : found.Select(f => f.Times)).ToArray();
        int count = Math.Max(1, how.Islands), n = star.Chain.Count - 1;
        // The known plan, or else the best departure, gets every other island.
        IEnumerable<double[]> Shared(double[][] from) => Enumerable.Range(0, count).Select(k => from[k % 2 == 0 ? 0 : Math.Min((k + 1) / 2, from.Length - 1)]);
        var starts = Shared(pool).Select(t => (Times: t, Seeds: seeds)).ToList();
        var none = new PlanSeed?[n];
        // A plan that a limit pushed aside is no good place to start from once the limit is gone.
        if (near != null)
            starts.AddRange(found.Select(f => f.Times).Where(t => seeds.Any(s => s != null) || starts.All(s => Far(s.Times, t))).Take(count).Select(t => (t, none)).ToArray());
        // A longest stay parts the departures into ways that no search crosses between.
        if (star.Chain.Skip(1).Any(c => c.Event.Limits[LimitOn.Stay]?.Most != null))
            starts.AddRange(found.Select(f => f.Times).Where(t => starts.All(s => s.Times != t)).Select(t => (t, none)).ToArray());
        // With one leg a search takes a tenth of a second, and where the good burn is far from any plan without one it takes luck to find it.
        if (n == 1)
            starts.AddRange(starts.ToArray());
        for (int from = 0; from < starts.Count; from += count)
        {
            var round = starts.Skip(from).Take(count).ToArray();
            (double[] x, PlanSeed?[] burns, double cost, int island) = Evolved(round.Select(s => star.Problem(s.Times, n, s.Seeds)).ToArray(), stop, from);
            if (cost < known.Cost)
                known = (star.Move(round[island].Times, x), burns, cost);
        }
        return (known.Times, known.Burns);
    }

    /// <summary>A search for burns on legs: how many numbers are free beside the burns, how many legs can have one, what a member costs, and the burns known before. A free number counts from the start and is about a day in size.</summary>
    internal sealed record BurnProblem(int Free, int Legs, Func<double[], PlanSeed?[], double> Cost, IReadOnlyList<PlanSeed?> Seeds);

    /// <summary>The best member of several searches side by side, each on its own thread.</summary>
    internal static (double[] Free, PlanSeed?[] Burns, double Cost) Evolve(BurnProblem[] problems, CancellationToken stop) => Evolved(problems, stop) is var e ? (e.Free, e.Burns, e.Cost) : default;

    /// <param name="first">Sets its random numbers apart from those of other searches.</param>
    private static (double[] Free, PlanSeed?[] Burns, double Cost, int Island) Evolved(BurnProblem[] problems, CancellationToken stop, int first = 0)
    {
        int count = problems.Length;
        var ends = new (double[] X, double F)[count];
        var errors = new Exception?[count];
        var threads = new Thread[count];
        for (int k = 0; k < count; k++)
        {
            int island = k;
            threads[k] = new Thread(() =>
            {
                try
                {
                    ends[island] = new Island(problems[island], 7 + (first + island) * 7919).Run(stop);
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
        (double[] free, PlanSeed?[] burns) = new Island(problems[best], 0).Read(ends[best].X);
        return (free, burns, ends[best].F, best);
    }

    // One population. A member holds the free dates as days from the start, then the share and the kick of each leg.
    private sealed class Island
    {
        private const int LeastGenerations = 800, Patience = 600, MostGenerations = 6000;
        private const double Gain = 0.5;

        private readonly BurnProblem _problem;
        private readonly int _free, _n, _size;
        private readonly IReadOnlyList<PlanSeed?> _seeds;
        private readonly Random _random;

        public Island(BurnProblem problem, int seed)
        {
            (_problem, _free, _n, _seeds, _random) = (problem, problem.Free, problem.Legs, problem.Seeds, new Random(seed));
            _size = _free + 4 * _n;
        }

        private int At(int leg) => _free + 4 * leg;

        public (double[] Free, PlanSeed?[] Burns) Read(double[] x)
        {
            var burns = new PlanSeed?[_n];
            for (int k = 0; k < _n; k++)
            {
                int at = At(k);
                var kick = new V3(x[at + 1], x[at + 2], x[at + 3]);
                if (kick.Length > 1e-6)
                    burns[k] = new PlanSeed(Math.Clamp(x[at], ShareFrom, ShareTo), kick);
            }
            return (x[.._free], burns);
        }

        private double Cost(double[] x) => Read(x) is var (free, burns) ? _problem.Cost(free, burns) : 1e8;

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
            // Some look further away: the best plan with burns can be months from the best one without.
            double days = Spread(0.3, index % 3 == 0 ? 200.0 : 25.0), size = Spread(0.02, 1.0);
            for (int i = 0; i < _free; i++)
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
            int[] moves = Enumerable.Range(0, _size).Where(i => i < _free || Kicks(x, (i - _free) / 4)).ToArray();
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
                at = Minimise(at, moves.Select(i => step * (i < _free ? 1.0 : 0.02)).ToArray(), part => Cost(All(part)), 90 * moves.Length, 0.02);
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
