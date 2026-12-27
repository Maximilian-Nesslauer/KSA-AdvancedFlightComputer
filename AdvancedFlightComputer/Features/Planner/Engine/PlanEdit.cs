using System;
using System.Collections.Generic;
using System.Linq;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>The edits of a plan. Every one ends in <see cref="Fix"/>, which keeps the sequence flyable.</summary>
public static class PlanEdit
{
    /// <summary>An event with the limits that suit the body.</summary>
    public static PlanEvent Make(PlanBody body, GoalChoice goal, string craft = "") => goal switch
    {
        GoalChoice.Flyby => Make(body, Means.Gravity, Outcome.PassOn),
        GoalChoice.Aerobrake => Make(body, Means.Engine, Outcome.Orbit) with { Lowers = true, Moon = MoonPath.Set },
        GoalChoice.LandDirect when !body.LandsFromOrbit => Make(body, Means.Air, Outcome.Ground),
        GoalChoice.LandDirect or GoalChoice.CaptureToLand => Make(body, Means.Engine, Outcome.Ground),
        GoalChoice.Rendezvous => Make(body, Means.Engine, Outcome.Craft) with { Craft = craft },
        _ => Make(body, Means.Engine, Outcome.Orbit),
    };

    /// <summary>The departure of a plan, from a low orbit about the body.</summary>
    public static PlanEvent Start(PlanBody body) => Make(body, Means.Engine, Outcome.Start);

    private static PlanEvent Make(PlanBody body, Means means, Outcome then)
    {
        bool low = body.IsMoon || body.Small;
        double lowest = Math.Max(low ? body.LowAlt : 300.0, body.LowAlt);
        if (body.Craft)
            lowest = 0.0;
        // The sphere of a very small moon ends lower than the usual orbits.
        double room = !body.Craft && body.Sphere > body.Radius ? body.Sphere : double.PositiveInfinity;
        lowest = Math.Min(lowest, 0.5 * (body.Radius + room) - body.Radius);
        double park = then == Outcome.Start ? (body.Craft ? 0.0 : Math.Max(body.IsMoon || body.Small ? body.LowAlt : 200.0, Math.Ceiling(1.25 * body.EntryAlt / 10.0) * 10.0)) : double.NaN;
        return new PlanEvent
        {
            Body = body.Name,
            Means = means,
            Then = then,
            MinAlt = body.Craft ? 0.0 : body.Giant ? 20000.0 : low ? Math.Min(Math.Max(body.LowAlt, 1.2 * body.EntryAlt), 0.5 * (body.Radius + room) - body.Radius) : lowest,
            Pe = then == Outcome.Start ? park : body.Craft ? 0.0 : body.Giant ? 5000.0 : lowest,
            Ap = then == Outcome.Start ? park : body.Craft ? 0.0 : Math.Min(body.Giant ? 5e6 : low ? lowest : 33000.0, 0.95 * room - body.Radius),
            Stay = then == Outcome.Craft ? 5.0 : body.Giant ? 0.0 : body.IsMoon ? 3.0 : 30.0,
            Dip = Math.Round(body.EntryAlt * 0.85),
            FinalAp = body.Giant ? 1e6 : body.IsMoon ? 1500.0 : Math.Max(400.0, Math.Ceiling(1.5 * body.EntryAlt / 10.0) * 10.0),
            EntryVMax = body.Name.ToUpperInvariant() switch { "MARS" => 7.5, "EARTH" => 12.5, _ => 12.0 },
            LstFrom = body.IsMoon ? 8.0 : 10.0,
            LstTo = body.IsMoon ? 16.0 : 14.0,
            Moon = then == Outcome.Orbit && body is { IsMoon: false, Craft: false } ? MoonPath.Best : MoonPath.Set,
        };
    }

    /// <summary>A capture into the ellipse of the route search: from the lowest altitude to half of the sphere of influence, or into the lowest round orbit where that leaves no room.</summary>
    public static PlanEvent Loose(PlanBody body, PlanEvent e)
        => e with { Pe = body.LowAlt, Ap = Math.Max(body.LowAlt, body.Sphere / 2.0 - body.Radius) };

    /// <summary>The same place and times with another goal.</summary>
    private static PlanEvent Again(PlanSystem system, PlanEvent e, GoalChoice goal)
        => Make(system[e.Body], goal) with { Hold = e.Hold, NoLaterThan = e.NoLaterThan };

    /// <summary>Drops what the system no longer has, keeps landings at the end, and puts in the orbits about a planet that a moon before or after them needs.</summary>
    public static MissionPlan Fix(PlanSystem system, MissionPlan plan)
    {
        List<PlanEvent> events = plan.Events.Where((e, i) => i == 0 || system.Has(e.Body)).ToList();
        PlanEvent first = events[0];
        if (first.FromSite && first.LiftOff != LiftOff.Best)
            events[0] = first with { Hold = (first.LiftOff == LiftOff.Now ? plan.Earliest : first.LiftOffAt ?? plan.Earliest) + AscentToBurn, LiftOffAt = first.LiftOff == LiftOff.Time ? first.LiftOffAt ?? plan.Earliest : first.LiftOffAt };

        // A pass through the air needs somewhere to go on to.
        if (events[^1] is { Then: Outcome.PassOn, Means: Means.Air } end && events.Count > 1)
            events[^1] = end with { Means = Means.Gravity };

        // The craft is in orbit there already.
        for (int i = events.Count - 1; i > 0; i--)
        {
            if (events[i].Auto && events[i - 1].Body == events[i].Body && events[i - 1].InOrbit && i > 1)
                events.RemoveAt(i);
        }

        for (int i = 1; i < events.Count; i++)
        {
            PlanEvent e = events[i];
            PlanBody body = system[e.Body];
            PlanBody? before = system.Find(events[i - 1].Body);
            if (e.Then == Outcome.Craft)
            {
                PlanBody? next = i + 1 < events.Count ? system[events[i + 1].Body] : null;
                bool gone = system.Find(e.Craft)?.Parent != body;
                // A moon after it needs an orbit that can go on in any plane, unless the craft comes from a moon.
                if (gone || (next?.Parent == body && before?.Parent != body))
                    events[i] = Again(system, e, GoalChoice.Capture);
            }
            else if (body.Craft && body.Parent is { } parent && before?.Parent == parent && !before.Craft)
                events[i] = Make(parent, GoalChoice.Rendezvous, craft: e.Body) with { Hold = e.Hold, NoLaterThan = e.NoLaterThan };
        }

        var result = new List<PlanEvent>();
        for (int i = 0; i < events.Count; i++)
        {
            PlanEvent e = events[i];
            PlanBody body = system[e.Body];
            if (i > 0 && e.Then == Outcome.Ground && (i < events.Count - 1 || body.Giant || body.Craft))
                e = Again(system, e, GoalChoice.Capture);
            if (e.Lowers && !(body.EntryAlt > 0.0))
                e = Again(system, e, GoalChoice.Capture);
            if (result.Count > 0)
            {
                PlanEvent last = result[^1];
                PlanBody at = system[last.Body];
                if (body.Parent is { } parent)
                {
                    if (at == parent)
                    {
                        if (!last.InOrbit)
                            result[^1] = Again(system, last, GoalChoice.Capture);
                    }
                    else if (at.Parent != parent)
                    {
                        if (at.Parent is { } from)
                            result.Add(Make(from, GoalChoice.Capture) with { Auto = true });
                        result.Add(Make(parent, GoalChoice.Capture) with { Auto = true });
                    }
                }
                else if (at.Parent is { } from)
                {
                    if (body != from)
                        result.Add(Make(from, GoalChoice.Capture) with { Auto = true });
                    else if (e.Then == Outcome.PassOn)
                        e = Again(system, e, GoalChoice.Capture);
                }
                else if (at == body && last.InOrbit && e.Auto)
                    continue;
            }
            result.Add(e);
        }
        while (result.Count > 2 && result[^1].Auto)
            result.RemoveAt(result.Count - 1);
        return plan.With(result);
    }

    /// <summary>Days from lift-off to the departure burn that a time of lift-off assumes.</summary>
    private const double AscentToBurn = 0.03;

    /// <summary>A craft is a body to fly to from its own primary, and a rendezvous at the primary from elsewhere.</summary>
    public static PlanEvent ForCraft(PlanSystem system, PlanBody craft, PlanEvent? before, GoalChoice goal)
        => craft.Parent is not { } parent || (before != null && parent.Parent == null && before.Body == parent.Name)
            ? Make(craft, goal == GoalChoice.Flyby ? GoalChoice.Flyby : GoalChoice.Capture)
            : Make(parent, GoalChoice.Rendezvous, craft: craft.Name);

    /// <summary>Puts an event in at a place, or says why it can't.</summary>
    public static MissionPlan? Insert(PlanSystem system, MissionPlan plan, int at, string name, GoalChoice goal, out string answer)
    {
        PlanBody body = system[name];
        at = Math.Clamp(at, 1, plan.Events.Count);
        PlanEvent before = plan.Events[at - 1];
        if (body is { Craft: true, Parent: { } parent } && goal != GoalChoice.Flyby && before.Body == parent.Name && (at > 1 || parent.IsMoon))
        {
            if (at < 2)
            {
                answer = "NOT MODELLED: RENDEZVOUS WITHOUT LEAVING A MOON";
                return null;
            }
            if (before.Then == Outcome.Ground)
            {
                answer = "E" + at + " ENDS ON THE SURFACE";
                return null;
            }
            answer = "E" + at + " CHANGED TO RENDEZVOUS, " + name;
            return Fix(system, plan.With(at - 1, Make(parent, GoalChoice.Rendezvous, craft: name) with { Hold = before.Hold }));
        }
        List<PlanEvent> events = plan.Events.ToList();
        events.Insert(at, body.Craft ? ForCraft(system, body, before, goal) : Make(body, goal));
        int count = events.Count;
        MissionPlan now = Fix(system, plan.With(events));
        int extra = now.Events.Count - count;
        answer = name + " ADDED" + (extra > 0 ? ". " + extra + " ORBIT EVENT" + (extra > 1 ? "S" : "") + " INSERTED" : "");
        return now;
    }

    /// <summary>Adds a body where it belongs: a moon after the last event of its planet, all else at the end.</summary>
    public static MissionPlan? Append(PlanSystem system, MissionPlan plan, string name, out string answer)
    {
        PlanBody body = system[name];
        if (body.Craft && body.Parent == null)
            return Insert(system, plan, plan.Events.Count, name, GoalChoice.Capture, out answer);
        int at = plan.Events.Count;
        if (body.Parent is { } parent)
        {
            int k = -1;
            for (int i = 0; i < plan.Events.Count; i++)
            {
                PlanBody there = system[plan.Events[i].Body];
                if (there == parent || there.Parent == parent)
                    k = i;
            }
            if (k >= 0)
                at = k + 1;
            if (k > 0 && IsReturn(system, plan, k))
                at = k;
        }
        if (at > 1 && plan.Events[at - 1].Then == Outcome.Ground)
            plan = plan.With(at - 1, Again(system, plan.Events[at - 1], GoalChoice.Flyby));
        return Insert(system, plan, at, name, body is { IsMoon: true, Craft: false } ? GoalChoice.Flyby : GoalChoice.Capture, out answer);
    }

    public static MissionPlan Remove(PlanSystem system, MissionPlan plan, int index)
        => Fix(system, plan.With(plan.Events.Where((_, i) => i != index)));

    /// <summary>Swaps two events. The times asked for belong to the old order, so they go.</summary>
    public static MissionPlan Move(PlanSystem system, MissionPlan plan, int index, int by)
    {
        PlanEvent[] events = plan.Events.Select(e => e with { Hold = null }).ToArray();
        (events[index], events[index + by]) = (events[index + by], events[index]);
        return Fix(system, plan.With(events));
    }

    public static MissionPlan SetBody(PlanSystem system, MissionPlan plan, int index, string name)
    {
        PlanBody body = system[name];
        PlanEvent old = plan.Events[index];
        if (index == 0)
            return SetStart(system, plan, Start(body));
        PlanEvent now = body.Craft ? ForCraft(system, body, index > 0 ? plan.Events[index - 1] : null, ChoiceOf(old))
            : Make(body, ChoiceOf(old) is var kind && kind == GoalChoice.Rendezvous ? GoalChoice.Capture : kind);
        return Fix(system, plan.With(index, now));
    }

    /// <summary>Puts another departure in, without the orbit that only the old one needed.</summary>
    public static MissionPlan SetStart(PlanSystem system, MissionPlan plan, PlanEvent start)
        => Fix(system, plan.With(plan.Events.Skip(1).Where((e, i) => i > 0 || !e.Auto).Prepend(start)));

    public static MissionPlan SetGoal(PlanSystem system, MissionPlan plan, int index, GoalChoice goal)
    {
        PlanEvent old = plan.Events[index];
        PlanBody body = system[old.Body];
        string craft = goal == GoalChoice.Rendezvous && !body.Craft ? CraftAt(system, body).First().Name : "";
        return Fix(system, plan.With(index, Make(body, goal, craft) with { Hold = old.Hold, NoLaterThan = old.NoLaterThan }));
    }

    public static IEnumerable<PlanBody> CraftAt(PlanSystem system, PlanBody body) => system.All.Where(b => b.Craft && b.Parent == body);

    /// <summary>The kind of an event after the start.</summary>
    public static GoalChoice ChoiceOf(PlanEvent e) => e.Then switch
    {
        Outcome.PassOn => GoalChoice.Flyby,
        Outcome.Orbit when e.Lowers => GoalChoice.Aerobrake,
        Outcome.Ground => e.FromOrbit ? GoalChoice.CaptureToLand : GoalChoice.LandDirect,
        Outcome.Craft => GoalChoice.Rendezvous,
        _ => GoalChoice.Capture,
    };

    public static List<GoalChoice> Goals(PlanSystem system, PlanBody body, bool last)
    {
        // Meeting a craft is a capture of a body without gravity.
        if (body.Craft)
            return new() { GoalChoice.Capture, GoalChoice.Flyby };
        var goals = new List<GoalChoice> { GoalChoice.Flyby, GoalChoice.Capture };
        if (body.EntryAlt > 0.0)
            goals.Add(GoalChoice.Aerobrake);
        if (last && !body.Giant)
        {
            if (!body.LandsFromOrbit)
                goals.Add(GoalChoice.LandDirect);
            goals.Add(GoalChoice.CaptureToLand);
        }
        if (CraftAt(system, body).Any())
            goals.Add(GoalChoice.Rendezvous);
        return goals;
    }

    public static List<GoalChoice> GoalsAt(PlanSystem system, MissionPlan plan, int index)
    {
        List<GoalChoice> goals = Goals(system, system[plan.Events[index].Body], index == plan.Last);
        if (IsReturn(system, plan, index))
            goals.Remove(GoalChoice.Flyby);
        else if (IsRoot(system, plan, index))
            goals.RemoveAll(g => g is not GoalChoice.Capture and not GoalChoice.Aerobrake);
        return goals;
    }

    /// <summary>The craft comes back from a moon to the body it orbits.</summary>
    public static bool IsReturn(PlanSystem system, MissionPlan plan, int index)
        => index > 0 && system[plan.Events[index - 1].Body].IsMoon && !system[plan.Events[index].Body].IsMoon;

    private static string Centre(PlanSystem system, MissionPlan plan, int index) => system[plan.Events[index].Body].Parent?.Name ?? plan.Events[index].Body;

    /// <summary>The craft arrives from elsewhere and goes on to a moon of this body.</summary>
    public static bool WayIn(PlanSystem system, MissionPlan plan, int index)
        => index > 0 && index < plan.Last && plan.Events[index] is { Then: Outcome.Orbit, Lowers: false } && IsRoot(system, plan, index) && !system[plan.Events[index + 1].Body].Craft
            && Centre(system, plan, index - 1) != plan.Events[index].Body;

    /// <summary>The craft comes from a moon of this body and leaves for elsewhere.</summary>
    public static bool WayOut(PlanSystem system, MissionPlan plan, int index)
        => index > 0 && index < plan.Last && plan.Events[index] is { Then: Outcome.Orbit, Lowers: false } && IsReturn(system, plan, index) && system[plan.Events[index - 1].Body].Parent?.Name == plan.Events[index].Body
            && Centre(system, plan, index + 1) != plan.Events[index].Body;

    /// <summary>The craft only needs this planet to reach a moon or to leave one, so the way there is a choice.</summary>
    public static bool PicksMoonPath(PlanSystem system, MissionPlan plan, int index) => WayIn(system, plan, index) || WayOut(system, plan, index);

    /// <summary>The craft can go on without an orbit about the planet.</summary>
    public static bool DirectToMoon(PlanSystem system, MissionPlan plan, int index)
        => PicksMoonPath(system, plan, index) && plan.Events[WayIn(system, plan, index) ? index + 1 : index - 1].Then is Outcome.Orbit or Outcome.Ground or Outcome.PassOn or Outcome.Start;

    /// <summary>The craft goes on to a moon of this body.</summary>
    public static bool IsRoot(PlanSystem system, MissionPlan plan, int index)
        => index < plan.Last && system[plan.Events[index + 1].Body].Parent?.Name == plan.Events[index].Body;
}
