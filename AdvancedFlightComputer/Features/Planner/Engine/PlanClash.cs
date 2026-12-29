using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>What the plan does with one limit away.</summary>
/// <param name="Value">Where the quantity goes then, or null when nothing reads it.</param>
public sealed record LimitTrial(ActiveLimit Limit, PlanSolution Solution, PlanReading? Value)
{
    /// <summary>The other limits that have to go with it.</summary>
    public IReadOnlyList<ActiveLimit> Also { get; init; } = Array.Empty<ActiveLimit>();

    /// <summary>The plan with all of them off.</summary>
    public MissionPlan Drop(MissionPlan plan) => Also.Aggregate(Limit.Drop(plan), (p, l) => l.Drop(p));
}

/// <summary>Limits that no plan was found to hold together. With any one of them away the rest holds.</summary>
/// <param name="Clash">Empty when the craft, the body or the site is in the way whatever is asked.</param>
/// <param name="Nearest">The plan with the cheapest one away, or null.</param>
/// <param name="Found">A plan inside every limit all the same, or null. A search with fewer limits can run into one.</param>
public sealed record PlanClash(IReadOnlyList<LimitTrial> Clash, PlanSolution? Nearest, PlanSolution? Found = null)
{
    public static PlanClash Find(PlanSystem system, MissionPlan plan, CancellationToken stop = default, PlanNear? near = null)
    {
        PlanSolution? found = null;
        var gate = new object();
        // Side by side, in their order.
        LimitTrial[] Trials(IReadOnlyList<ActiveLimit> limits, MissionPlan from)
        {
            var trials = new LimitTrial[limits.Count];
            Parallel.For(0, limits.Count, new ParallelOptions { MaxDegreeOfParallelism = 3, CancellationToken = stop }, i => trials[i] = Trial(system, limits[i], Solve(limits[i].Drop(from))));
            return trials;
        }
        PlanSolution Solve(MissionPlan p)
        {
            stop.ThrowIfCancellationRequested();
            PlanSolution s = PlanSolver.Solve(system, p, stop, near: near, quick: true);
            if (s.Holds && As(system, s, plan) is { Holds: true } own)
            {
                lock (gate)
                    found = found == null ? own : PlanSolver.Cheaper(found, own);
            }
            return s;
        }
        // Without each of them alone.
        IReadOnlyList<ActiveLimit> active = PlanLimits.Active(system, plan);
        List<LimitTrial> clash = Trials(active, plan).Where(t => t.Solution.Holds).ToList();
        PlanSolution? all = null;
        if (clash.Count == 0 && active.Count > 1)
        {
            // Two or more have to go. Those that change nothing go first, and the rest is a clash of its own.
            MissionPlan now = plan;
            all = Solve(active.Aggregate(plan, (p, l) => l.Drop(p)));
            var left = new List<ActiveLimit>();
            var gone = new List<ActiveLimit>();
            foreach (ActiveLimit l in all.Holds ? active : Array.Empty<ActiveLimit>())
            {
                if (Solve(l.Drop(now)).Holds)
                    left.Add(l);
                else
                {
                    now = l.Drop(now);
                    gone.Add(l);
                }
            }
            // One that went early may be in nobody's way.
            foreach (ActiveLimit l in left.Count > 0 ? gone.ToArray() : Array.Empty<ActiveLimit>())
            {
                MissionPlan without = gone.Where(g => g != l).Aggregate(plan, (p, g) => g.Drop(p));
                if (!Solve(left[0].Drop(without)).Holds)
                    continue;
                gone.Remove(l);
                now = without;
            }
            clash = Trials(left, now).Where(t => t.Solution.Holds).Select(t => t with { Also = gone }).ToList();
        }
        return new PlanClash(clash, clash.Select(t => t.Solution).OrderBy(PlanSolver.Cost).FirstOrDefault() ?? (all is { Ok: true } ? all : null), found);
    }

    /// <summary>A solution of another form of the plan as the answer to this one, with what it breaks then.</summary>
    public static PlanSolution As(PlanSystem system, PlanSolution s, MissionPlan plan)
    {
        PlanSolution own = s.For(plan);
        own.Broken = PlanCheck.Breaches(system, own);
        return own;
    }

    private static LimitTrial Trial(PlanSystem system, ActiveLimit limit, PlanSolution s) => new(limit, s, Read(system, s, limit));

    /// <summary>The plan without each of its limits, to show what they cost. The solutions keep the other limits.</summary>
    public static IEnumerable<LimitTrial> Prices(PlanSystem system, MissionPlan plan, PlanNear near, PlanRefine? refine, CancellationToken stop)
    {
        foreach (ActiveLimit limit in PlanLimits.Active(system, plan))
        {
            PlanSolution s = PlanSolver.Solve(system, limit.Drop(plan), stop, refine, near);
            yield return Trial(system, limit, s);
        }
    }

    private static PlanReading? Read(PlanSystem system, PlanSolution s, ActiveLimit limit)
        => PlanCheck.Read(system, s).FirstOrDefault(r => r.Event == limit.Event && r.Quantity.Name == limit.Quantity);
}
