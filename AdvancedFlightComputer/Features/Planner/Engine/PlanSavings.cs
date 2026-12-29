using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>A plan that goes through the air of a body where the one it is held against does not, and costs less.</summary>
/// <param name="Event">The event of the first plan that it is about: the one done by air, or the one that the pass goes before.</param>
/// <param name="By">The body with the air.</param>
/// <param name="Plan">The whole plan with the air in it.</param>
/// <param name="Saves">Delta-v, m/s.</param>
public sealed record AirSaving(int Event, string By, MissionPlan Plan, PlanSolution Solution, double Saves)
{
    /// <summary>What is not good at the air pass, as <see cref="PlanStatus"/> says it, or empty.</summary>
    public string Warning { get; init; } = "";
}

/// <summary>Finds where a pass through the air would save delta-v. It offers, and changes no plan.</summary>
public static class PlanSavings
{
    /// <summary>Less than this is not worth a line, m/s.</summary>
    public const double Least = 50.0;

    /// <summary>The plan with air at one more place, for every place that can have it and does not.</summary>
    /// <param name="first">The first event to look at. Those before it are flown.</param>
    public static IEnumerable<(int Event, string By, MissionPlan Plan)> Ways(PlanSystem system, MissionPlan plan, int first = 1)
    {
        for (int i = first; i <= plan.Last; i++)
        {
            PlanEvent e = plan.Events[i];
            EventKind kind = PlanEdit.KindOf(system, plan, i);
            if (e.Means != Means.Air && e.Then is Outcome.Orbit or Outcome.PassOn && system[e.Body].Air != null && PlanEdit.NoAir(system, plan, i).Length == 0)
            {
                // A planet that is only there for its moon has to be an orbit for it first.
                MissionPlan from = kind == EventKind.Entry ? PlanEdit.SetKind(system, plan, i, EventKind.Orbit) : plan;
                yield return (i, e.Body, PlanEdit.Fix(system, from.With(i, from.Events[i] with { Means = Means.Air })));
            }
            // On the way in, a moon with air can take the speed off before the event.
            bool orbit = PlanEdit.AssistOf(system, plan, i).Length == 0 && PlanEdit.TakesAssist(system, plan, i), moon = i > 1 && PlanEdit.KindOf(system, plan, i - 1) == EventKind.Entry && e.Then != Outcome.PassOn;
            if (!orbit && !moon)
                continue;
            foreach (PlanBody by in PlanEdit.Assists(system, orbit ? e.Body : plan.Events[i - 1].Body).Where(m => m.Air != null && m.Name != e.Body))
            {
                if (orbit)
                    yield return (i, by.Name, PlanEdit.SetAssist(system, plan, i, by.Name, out _, air: true));
                else
                    yield return (i, by.Name, PlanEdit.Fix(system, plan.With(plan.Events.Take(i).Append(PlanEdit.Make(by, GoalChoice.Flyby) with { Means = Means.Air }).Concat(plan.Events.Skip(i)))));
            }
        }
    }

    /// <summary>What air saves against a solved plan, each as it is done. Nothing for one that breaks a limit.</summary>
    /// <param name="ship">Puts the craft into the events that go through air.</param>
    /// <param name="solve">Solves a plan as the one it is held against was.</param>
    public static IEnumerable<AirSaving> Find(PlanSystem system, PlanSolution best, Func<MissionPlan, MissionPlan> ship, Func<MissionPlan, PlanSolution> solve, int first = 1, CancellationToken stop = default)
    {
        if (!best.Holds)
            yield break;
        foreach ((int index, string by, MissionPlan way) in Ways(system, best.Plan, first))
        {
            stop.ThrowIfCancellationRequested();
            MissionPlan plan = ship(way);
            PlanSolution s = solve(plan);
            double saves = best.Dv - s.Dv;
            if (!s.Holds || saves < Least)
                continue;
            (PlanVerdict Tone, string Text)[] states = plan.Events.Select((_, i) => PlanStatus.Of(system, s, i, null)).ToArray();
            if (states.Any(x => x.Tone == PlanVerdict.Bad))
                continue;
            int air = Enumerable.Range(1, plan.Last).FirstOrDefault(i => plan.Events[i].Means == Means.Air && plan.Events[i].Body == by && states[i].Tone == PlanVerdict.Warn);
            yield return new AirSaving(index, by, plan, s, saves) { Warning = air > 0 ? states[air].Text : "" };
        }
    }
}
