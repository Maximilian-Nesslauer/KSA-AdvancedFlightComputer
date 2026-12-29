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
        GoalChoice.Aerobrake => Make(body, Means.Engine, Outcome.Orbit) with { Lowers = true },
        GoalChoice.LandDirect when !body.LandsFromOrbit => Make(body, Means.Air, Outcome.Ground),
        GoalChoice.LandDirect or GoalChoice.CaptureToLand => Make(body, Means.Engine, Outcome.Ground),
        GoalChoice.Rendezvous => Make(body, Means.Engine, Outcome.Craft) with { Craft = craft },
        _ => Make(body, Means.Engine, Outcome.Orbit),
    };

    /// <summary>The departure of a plan, from a low orbit about the body.</summary>
    public static PlanEvent Start(PlanBody body) => Make(body, Means.Engine, Outcome.Start);

    private static PlanEvent Make(PlanBody body, Means means, Outcome then)
    {
        // A body without air or much gravity is worth a low orbit, planet or moon.
        bool low = body.IsMoon || body.Small || (!body.Giant && !(body.EntryAlt > 0.0));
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
        => Keep(system, e, Make(system[e.Body], goal));

    /// <summary>The limits typed at an event, on another form of it, as far as that form has them.</summary>
    private static PlanEvent Keep(PlanSystem system, PlanEvent old, PlanEvent now, bool speed = true)
    {
        LimitSet usual = Make(system[old.Body], ChoiceOf(old), old.Craft).Limits, kept = now.Limits;
        void Take(LimitOn on, bool has)
        {
            if (has && old.Limits[on] is { } bound && bound != usual[on])
                kept = kept.With(on, bound);
        }
        bool craft = system[now.Body].Craft, plane = !craft && now.Then is Outcome.PassOn or Outcome.Orbit;
        Take(LimitOn.Time, true);
        Take(LimitOn.Burn, true);
        Take(LimitOn.Speed, speed && !craft);
        Take(LimitOn.Stay, now.InOrbit);
        Take(LimitOn.Inc, plane);
        Take(LimitOn.Lan, plane);
        return now with { Limits = kept };
    }

    /// <summary>The limits that an event had and does not have any more, as a note for the page, or empty.</summary>
    public static string Dropped(PlanSystem system, MissionPlan was, int index, MissionPlan now, int at)
    {
        if (index < 1 || index > was.Last || at < 1 || at > now.Last)
            return "";
        LimitSet old = was.Events[index].Limits, own = now.Events[at].Limits;
        LimitSet usual = Make(system[was.Events[index].Body], ChoiceOf(was.Events[index]), was.Events[index].Craft).Limits;
        string[] gone = PlanLimits.Rows(system, was, index).Where(r => old[r.On] is { } bound && bound != usual[r.On] && own[r.On] != bound).Select(r => r.Name).ToArray();
        return gone.Length == 0 ? "" : (gone.Length == 1 ? "LIMIT DROPPED: " : "LIMITS DROPPED: ") + string.Join(", ", gone);
    }

    /// <summary>Drops what the system no longer has, keeps landings at the end, and puts in the orbits about a planet that a moon before or after them needs.</summary>
    public static MissionPlan Fix(PlanSystem system, MissionPlan plan)
    {
        // An event that goes or changes can give its neighbours another role.
        MissionPlan now = FixOnce(system, plan);
        for (int i = 0; i < 3 && FixOnce(system, now) is var next && !next.Events.SequenceEqual(now.Events); i++)
            now = next;
        return now;
    }

    /// <summary>The parking orbit of a departure with the lowest inclination that a launch from its site reaches, where one is known and none is asked for.</summary>
    public static PlanEvent FromLatitude(PlanEvent e, V3 away) => e.Parked == null && e.Limits[LimitOn.Inc] == null && e.Lat != 0.0 ? e with { Inc = PlanLaunch.Inclinations(e.Lat, away).Least } : e;

    private static MissionPlan FixOnce(PlanSystem system, MissionPlan plan)
    {
        List<PlanEvent> events = plan.Events.Where((e, i) => i == 0 || system.Has(e.Body)).ToList();
        PlanEvent first = events[0];
        if (first.FromSite && first.LiftOff != LiftOff.Best)
            events[0] = first with { Hold = (first.LiftOff == LiftOff.Now ? plan.Earliest : first.LiftOffAt ?? plan.Earliest) + AscentToBurn, LiftOffAt = first.LiftOff == LiftOff.Time ? first.LiftOffAt ?? plan.Earliest : first.LiftOffAt };

        // A pass through the air needs somewhere to go on to.
        if (events[^1] is { Then: Outcome.PassOn, Means: Means.Air } end && events.Count > 1)
            events[^1] = end with { Means = Means.Gravity };

        // An orbit put in for a moon goes with the moon, and where the craft is in orbit there already.
        for (int i = events.Count - 1; i > 0; i--)
        {
            bool Of(int k) => k < events.Count && Place(system, events[k].Body).Parent?.Name == events[i].Body;
            if (events[i].Auto && ((!Of(i - 1) && !Of(i + 1)) || (events[i - 1].Body == events[i].Body && events[i - 1].InOrbit && i > 1)))
                events.RemoveAt(i);
            // A flyby that became a stop for the sake of a moon is one again without it.
            else if (events[i].WasFlyby && !Of(i - 1) && !Of(i + 1))
                events[i] = Again(system, events[i], GoalChoice.Flyby);
        }

        for (int i = 1; i < events.Count; i++)
        {
            PlanEvent e = events[i];
            PlanBody body = system[e.Body];
            PlanBody? before = system.Find(events[i - 1].Body);
            PlanBody? next = i + 1 < events.Count ? system[events[i + 1].Body] : null;
            if (e.Then == Outcome.Craft)
            {
                bool gone = system.Find(e.Craft)?.Parent != body;
                // A moon after it needs an orbit that can go on in any plane, unless the craft comes from a moon.
                if (gone || (next?.Parent == body && before?.Parent != body))
                {
                    events[i] = Again(system, e, GoalChoice.Capture);
                    // With another craft next, this one stays as an event of its own after the orbit.
                    if (!gone && next is { Craft: true } && next.Name != e.Craft)
                        events.Insert(i + 1, Make(system[e.Craft], GoalChoice.Capture));
                }
            }
            // From anywhere but its own primary or another craft there, the way to a craft is an arrival at its primary.
            // With a moon of that primary next, the arrival is an orbit about it, and the craft stays an event of its own.
            else if (body.Craft && body.Parent is { } parent && before != parent && next?.Parent != parent && !(before is { Craft: true } && before.Parent == parent))
                events[i] = Make(parent, GoalChoice.Rendezvous, craft: e.Body) with { Hold = e.Hold, NoLaterThan = e.NoLaterThan };
        }

        var result = new List<PlanEvent>();
        for (int i = 0; i < events.Count; i++)
        {
            PlanEvent e = events[i];
            PlanBody body = system[e.Body];
            if (i > 0 && e.Then == Outcome.Ground && (i < events.Count - 1 || body.Giant || body.Craft))
                e = Again(system, e, GoalChoice.Capture);
            if (e.Dips && !(body.EntryAlt > 0.0))
                e = Again(system, e, GoalChoice.Capture);
            // The solver picks the best orbit to go on to the moon from, and passes that lower it only cost time.
            if (e is { Lowers: true, Moon: not MoonPath.Set } && i > 0 && WayIn(system, plan.With(events), i))
                e = e with { Lowers = false };
            if (e is { Then: Outcome.PassOn, Means: Means.Air } && !(body.EntryAlt > 0.0))
                e = e with { Means = Means.Gravity };
            if (result.Count > 0)
            {
                PlanEvent last = result[^1];
                PlanBody at = Place(system, last.Body);
                // The craft is there already.
                if (last.Body == e.Body && last.Then is Outcome.Start or Outcome.Orbit && e is { Then: Outcome.Orbit, Dips: false })
                    continue;
                if (body.Parent is { } parent)
                {
                    if (at == parent)
                    {
                        if (!last.InOrbit)
                            result[^1] = Again(system, last, GoalChoice.Capture) with { WasFlyby = last.Then == Outcome.PassOn };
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
                    // The air has a price only for an arrival from outside the sphere of influence.
                    else if (e is { Then: Outcome.Orbit, Means: Means.Air })
                        e = e with { Means = Means.Engine };
                }
                else if (at == body && last.InOrbit && e.Auto)
                    continue;
            }
            result.Add(e);
        }
        while (result.Count > 1 && result[^1].Auto)
            result.RemoveAt(result.Count - 1);
        // The orbit of the craft holds as long as nobody types another one.
        if (result[0].Parked is { } parked && (result[0].FromSite || result[0].Pe != parked.Pe || result[0].Ap != parked.Ap || !(Math.Abs(InclinationOf(system[result[0].Body], parked.Normal) - (result[0].Inc ?? double.NaN)) < 0.02)))
            result[0] = result[0] with { Parked = null };
        return plan.With(result);
    }

    /// <summary>The inclination of an orbit about a body, deg.</summary>
    public static double InclinationOf(PlanBody b, V3 normal) => PlanMath.Acos(b.ToBody(normal).Z) / PlanMath.Deg;

    /// <summary>The body an event is at. A craft at a moon stands for its moon.</summary>
    public static PlanBody Place(PlanSystem system, string name) => system[name] is { Craft: true, Parent: { IsMoon: true } moon } ? moon : system[name];

    /// <summary>Days from lift-off to the departure burn that a time of lift-off assumes.</summary>
    private const double AscentToBurn = 0.03;

    /// <summary>A craft is a body to fly to from its own primary, and a rendezvous at the primary from elsewhere.</summary>
    public static PlanEvent ForCraft(PlanSystem system, PlanBody craft, PlanEvent? before, GoalChoice goal)
        => craft.Parent is not { } parent || (before != null && ((before.Body == parent.Name && (parent.Parent == null || before.Then == Outcome.Start)) || (system.Find(before.Body) is { Craft: true } other && other.Parent == parent)))
            ? Make(craft, goal == GoalChoice.Flyby ? GoalChoice.Flyby : GoalChoice.Capture)
            : Make(parent, GoalChoice.Rendezvous, craft: craft.Name);

    /// <summary>Puts an event in at a place, or says why it can't.</summary>
    public static MissionPlan? Insert(PlanSystem system, MissionPlan plan, int at, string name, GoalChoice goal, out string answer)
    {
        PlanBody body = system[name];
        at = Math.Clamp(at, 1, plan.Events.Count);
        PlanEvent before = plan.Events[at - 1];
        if (body is { Craft: true, Parent: { } parent } && goal != GoalChoice.Flyby && before.Body == parent.Name && before.Then != Outcome.Craft && at > 1)
        {
            if (before.Then == Outcome.Ground)
            {
                answer = "E" + at + " ENDS ON THE SURFACE";
                return null;
            }
            answer = "E" + at + " CHANGED TO RENDEZVOUS, " + name;
            return Fix(system, plan.With(at - 1, Keep(system, before, Make(parent, GoalChoice.Rendezvous, craft: name))));
        }
        List<PlanEvent> events = plan.Events.ToList();
        events.Insert(at, body.Craft ? ForCraft(system, body, before, goal) : Make(body, goal));
        int count = events.Count;
        MissionPlan now = Fix(system, plan.With(events));
        string[] put = now.Events.Where(e => e.Auto && !plan.Events.Any(x => x.Auto && x.Body == e.Body)).Select(e => e.Body.ToUpperInvariant()).Distinct().ToArray();
        if (now.Events.SequenceEqual(plan.Events))
        {
            answer = "E" + at + " IS IN ORBIT AT " + name.ToUpperInvariant() + " ALREADY";
            return null;
        }
        answer = name.ToUpperInvariant() + " ADDED";
        if (at < plan.Events.Count && !plan.Events[at].Auto)
            answer += " BEFORE " + (plan.Events[at].Then == Outcome.Craft ? plan.Events[at].Craft : plan.Events[at].Body).ToUpperInvariant();
        answer += now.Events.Count > count && put.Length > 0 ? ", WITH THE SOI OF " + string.Join(" AND ", put) : "";
        if (before.Then == Outcome.Ground)
            answer += ". E" + at + " " + before.Body.ToUpperInvariant() + " LANDING CHANGED TO ORBIT";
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
                if (there == parent || there.Parent == parent || (there.Parent != null && there.Parent.Parent == parent))
                    k = i;
            }
            if (k >= 0)
                at = k + 1;
            // An orbit asked for at the end stays before a moon that comes later.
            if (k > 0 && IsReturn(system, plan, k) && !(k == plan.Last && plan.Events[k] is { Then: Outcome.Orbit, Auto: false }))
                at = k;
        }
        bool There(int i) => plan.Events[i] is { InOrbit: true, Auto: false } e && (e.Craft.Length > 0 ? e.Craft == name : e.Body == name);
        // The craft has left there since, so this is another visit.
        if (There(at - 1) && at < plan.Events.Count)
            at = plan.Events.Count;
        if (plan.Events[at - 1] is { Then: Outcome.Ground } ground && ground.Body == name)
        {
            answer = "E" + at + " LANDS AT " + name.ToUpperInvariant() + " ALREADY";
            return null;
        }
        if (There(at - 1))
        {
            answer = at == 1 ? "THE PLAN STARTS AT " + name.ToUpperInvariant() : "E" + at + " IS IN ORBIT AT " + name.ToUpperInvariant() + " ALREADY";
            return null;
        }
        return Insert(system, plan, at, name, GoalChoice.Capture, out answer);
    }

    #region Kinds of event

    /// <summary>What an event is on the page. SOI ENTRY and SOI EXIT are planets that the craft only crosses on the way to a moon or from one.</summary>
    public static EventKind KindOf(PlanSystem system, MissionPlan plan, int index)
    {
        PlanEvent e = plan.Events[index];
        if (e.Auto)
            return IsReturn(system, plan, index) ? EventKind.Exit : EventKind.Entry;
        if (e.Moon is MoonPath.Best or MoonPath.Direct && !e.Dips && WayIn(system, plan, index))
            return EventKind.Entry;
        if (e.Moon == MoonPath.Direct && WayOut(system, plan, index))
            return EventKind.Exit;
        return e.Then switch { Outcome.PassOn => EventKind.Flyby, Outcome.Ground => EventKind.Land, Outcome.Craft => EventKind.Rendezvous, _ => system[e.Body].Craft ? EventKind.Rendezvous : EventKind.Orbit };
    }

    private static EventKind Kind(PlanBody body, GoalChoice goal) => goal switch
    {
        GoalChoice.Flyby => EventKind.Flyby,
        GoalChoice.LandDirect or GoalChoice.CaptureToLand => EventKind.Land,
        GoalChoice.Rendezvous => EventKind.Rendezvous,
        _ => body.Craft ? EventKind.Rendezvous : EventKind.Orbit,
    };

    /// <summary>The kinds a new event can have.</summary>
    public static List<EventKind> Kinds(PlanSystem system, PlanBody body, bool last) => Goals(system, body, last).Select(g => Kind(body, g)).Distinct().ToList();

    public static List<EventKind> KindsAt(PlanSystem system, MissionPlan plan, int index)
    {
        List<EventKind> kinds = GoalsAt(system, plan, index).Select(g => Kind(system[plan.Events[index].Body], g)).Distinct().ToList();
        EventKind now = KindOf(system, plan, index);
        if (now is EventKind.Entry or EventKind.Exit)
            kinds.Insert(0, now);
        else if (PicksMoonPath(system, plan, index))
            kinds.Insert(0, WayIn(system, plan, index) ? EventKind.Entry : EventKind.Exit);
        return kinds;
    }

    /// <summary>The usual form of a kind of event at a body.</summary>
    public static GoalChoice Usual(PlanBody body, EventKind kind) => kind switch
    {
        EventKind.Flyby => GoalChoice.Flyby,
        EventKind.Land => body.LandsFromOrbit ? GoalChoice.CaptureToLand : GoalChoice.LandDirect,
        EventKind.Rendezvous when !body.Craft => GoalChoice.Rendezvous,
        _ => GoalChoice.Capture,
    };

    public static MissionPlan SetKind(PlanSystem system, MissionPlan plan, int index, EventKind kind)
    {
        PlanEvent e = plan.Events[index];
        if (kind is EventKind.Entry or EventKind.Exit)
            return Fix(system, plan.With(index, Make(system[e.Body], GoalChoice.Capture) with { Hold = e.Hold, NoLaterThan = e.NoLaterThan, Pe = e.Pe, Moon = MoonPath.Best, Auto = true }));
        // The craft stops in an orbit asked for, also when it goes on to a moon.
        if (kind == EventKind.Orbit && e.Then == Outcome.Orbit)
        {
            // An orbit typed in stays. The solver picks only one that nobody asked for.
            bool typed = !e.Auto && e.Ap != Make(system[e.Body], GoalChoice.Capture).Ap;
            return Fix(system, plan.With(index, e with { Auto = false, WasFlyby = false, Moon = WayIn(system, plan, index) && !typed ? MoonPath.Orbit : MoonPath.Set }));
        }
        return SetGoal(system, plan, index, Usual(system[e.Body], kind));
    }

    /// <summary>Why the craft can't use the air here, or empty.</summary>
    public static string NoAir(PlanSystem system, MissionPlan plan, int index)
    {
        PlanEvent e = plan.Events[index];
        PlanBody body = system[e.Body];
        return !(body.EntryAlt > 0.0) ? "NO AIR AT " + body.Name.ToUpperInvariant() + "."
            : e.Then == Outcome.PassOn && index == plan.Last ? "NEEDS AN EVENT AFTER THIS FLYBY."
            : IsReturn(system, plan, index) ? "ONLY FOR AN ARRIVAL FROM OUTSIDE THE SOI. THIS ONE COMES FROM " + plan.Events[index - 1].Body.ToUpperInvariant() + "." : "";
    }

    #endregion

    /// <summary>The event whose drag passes went with an edit because the craft goes on to a moon from there, or null.</summary>
    public static int? DragDropped(PlanSystem system, MissionPlan before, MissionPlan after)
    {
        for (int i = 1; i < after.Last; i++)
        {
            PlanEvent e = after.Events[i];
            if (!e.Lowers && e.Moon != MoonPath.Set && WayIn(system, after, i) && before.Events.Any(x => x.Lowers && x.Body == e.Body))
                return i;
        }
        return null;
    }

    #region Moons of a planet with an orbit

    /// <summary>The moon whose pass slows the craft before this orbit about its planet, or empty.</summary>
    public static string AssistOf(PlanSystem system, MissionPlan plan, int index)
        => index > 2 && plan.Events[index] is { Then: Outcome.Orbit, Auto: false } e && plan.Events[index - 1] is { Then: Outcome.PassOn } pass && system[pass.Body].Parent?.Name == e.Body
            && plan.Events[index - 2].Body == e.Body && KindOf(system, plan, index - 2) == EventKind.Entry ? pass.Body : "";

    /// <summary>The craft comes to this orbit from outside the sphere of influence, so a moon can slow it on the way in.</summary>
    public static bool TakesAssist(PlanSystem system, MissionPlan plan, int index)
        => index > 0 && plan.Events[index] is { Then: Outcome.Orbit, Auto: false } e && system[e.Body] is { IsMoon: false, Craft: false } && Assists(system, e.Body).Any()
            && (AssistOf(system, plan, index).Length > 0 || (Centre(system, plan, index - 1) != e.Body && KindOf(system, plan, index) == EventKind.Orbit));

    public static IEnumerable<PlanBody> Assists(PlanSystem system, string planet) => system.All.Where(b => !b.Craft && b.Parent?.Name == planet);

    /// <summary>Puts a pass of a moon before an orbit about its planet, or takes it out when the moon is empty. The pass goes through the air where the moon has some.</summary>
    /// <param name="air">Through the air, or null for wherever there is some.</param>
    public static MissionPlan SetAssist(PlanSystem system, MissionPlan plan, int index, string moon, out int now, bool? air = null)
    {
        List<PlanEvent> events = plan.Events.ToList();
        now = index;
        if (AssistOf(system, plan, index).Length > 0)
        {
            events.RemoveRange(index - 2, 2);
            now -= 2;
        }
        if (moon.Length > 0)
        {
            PlanBody body = system[moon];
            PlanEvent pass = Make(body, GoalChoice.Flyby);
            events.Insert(now, body.EntryAlt > 0.0 && air != false ? pass with { Means = Means.Air } : pass);
            events.Insert(now, Make(body.Parent!, GoalChoice.Capture) with { Auto = true });
            now += 2;
            // The date held was for an arrival without the moon.
            events[now] = events[now] with { Hold = null };
        }
        return Fix(system, plan.With(events));
    }

    /// <summary>The orbit about its planet that a moon can go before or after, or -1 when there is no choice.</summary>
    public static int OrbitOfMoon(PlanSystem system, MissionPlan plan, string name)
    {
        if (!system.Has(name) || system[name] is not { Craft: false, Parent: { IsMoon: false } planet })
            return -1;
        for (int i = plan.Last; i > 0; i--)
        {
            PlanEvent e = plan.Events[i];
            if (e.Body == planet.Name && e is { Then: Outcome.Orbit, Auto: false } && (Centre(system, plan, i - 1) != e.Body || AssistOf(system, plan, i).Length > 0) && (i == plan.Last || system[plan.Events[i + 1].Body].Parent != planet))
                return i;
        }
        return -1;
    }

    /// <summary>Adds a moon before the orbit about its planet, after it, or in its place.</summary>
    public static MissionPlan? PutMoon(PlanSystem system, MissionPlan plan, int orbit, string moon, MoonPlace place, out string answer)
    {
        string planet = plan.Events[orbit].Body;
        if (place == MoonPlace.Before)
        {
            MissionPlan assisted = SetAssist(system, plan, orbit, moon, out int now);
            answer = moon.ToUpperInvariant() + " SLOWS THE CRAFT BEFORE E" + (now + 1) + " " + planet.ToUpperInvariant() + (plan.Events[orbit].Hold != null ? ". DATE THERE RELEASED" : "");
            return assisted;
        }
        if (Insert(system, plan, orbit + 1, moon, GoalChoice.Capture, out answer) is not { } next)
            return null;
        return SetKind(system, next, orbit, place == MoonPlace.After ? EventKind.Orbit : EventKind.Entry);
    }

    #endregion

    public static MissionPlan Remove(PlanSystem system, MissionPlan plan, int index)
        => Fix(system, plan.With(plan.Events.Where((_, i) => i != index)));

    /// <summary>The planet has to stay, because the moon next to it needs it.</summary>
    /// <returns>That moon, or empty when the event can go.</returns>
    public static string NeededFor(PlanSystem system, MissionPlan plan, int index)
        => !plan.Events[index].Auto || Remove(system, plan, index).Events.Count < plan.Events.Count ? "" : plan.Events[WayOut(system, plan, index) || index == plan.Last ? index - 1 : index + 1].Body;

    /// <summary>The place that an event swaps with to go earlier or later, past the planets the planner put in itself, or -1.</summary>
    public static int MoveTo(MissionPlan plan, int index, int by)
    {
        int to = index + by;
        while (to > 0 && to <= plan.Last && plan.Events[to].Auto)
            to += by;
        return to > 0 && to <= plan.Last && index > 0 && !plan.Events[index].Auto ? to : -1;
    }

    /// <summary>Swaps two events. The times asked for belong to the old order, so they go.</summary>
    /// <param name="now">Where the event is after it.</param>
    public static MissionPlan Move(PlanSystem system, MissionPlan plan, int index, int by, out int now)
    {
        now = index;
        int to = MoveTo(plan, index, by);
        if (to < 0)
            return plan;
        PlanEvent[] events = plan.Events.Select((e, i) => i == 0 ? e : e with { Limits = e.Limits.With(LimitOn.Time, null) }).ToArray();
        (events[index], events[to]) = (events[to], events[index]);
        MissionPlan moved = Fix(system, plan.With(events));
        now = Near(moved, plan.Events[index], to);
        return moved;
    }

    // The event with this body or craft nearest to a place, and the later of two.
    private static int Near(MissionPlan plan, PlanEvent e, int at)
    {
        string name = e.Then == Outcome.Craft ? e.Craft : e.Body;
        return Enumerable.Range(1, plan.Last).Where(i => !plan.Events[i].Auto && (plan.Events[i].Body == name || plan.Events[i].Craft == name)).OrderBy(i => Math.Abs(i - at)).ThenByDescending(i => i).DefaultIfEmpty(Math.Clamp(at, 0, plan.Last)).First();
    }

    public static MissionPlan SetBody(PlanSystem system, MissionPlan plan, int index, string name) => SetBody(system, plan, index, name, out _);

    /// <param name="at">Where the event is after it.</param>
    public static MissionPlan SetBody(PlanSystem system, MissionPlan plan, int index, string name, out int at)
    {
        at = index;
        PlanBody body = system[name];
        PlanEvent old = plan.Events[index];
        if (index == 0)
            return SetStart(system, plan, Start(body));
        PlanEvent now = body.Craft ? ForCraft(system, body, index > 0 ? plan.Events[index - 1] : null, ChoiceOf(old))
            : Make(body, ChoiceOf(old) is var kind && kind == GoalChoice.Rendezvous ? GoalChoice.Capture : kind);
        // A moon that slows the craft does it through the air where it can, as when it was picked.
        if (index < plan.Last && AssistOf(system, plan, index + 1).Length > 0 && now.Then == Outcome.PassOn && body.EntryAlt > 0.0)
            now = now with { Means = Means.Air };
        MissionPlan next = Fix(system, plan.With(index, now));
        at = Near(next, now, index);
        return next;
    }

    /// <summary>Puts another departure in, without the orbit that only the old one needed.</summary>
    public static MissionPlan SetStart(PlanSystem system, MissionPlan plan, PlanEvent start)
        => Fix(system, plan.With(plan.Events.Skip(1).Where((e, i) => i > 0 || !e.Auto).Prepend(start)));

    public static MissionPlan SetGoal(PlanSystem system, MissionPlan plan, int index, GoalChoice goal)
    {
        PlanEvent old = plan.Events[index];
        PlanBody body = system[old.Body];
        string craft = goal == GoalChoice.Rendezvous && !body.Craft ? CraftAt(system, body).First().Name : "";
        return Fix(system, plan.With(index, Keep(system, old, Make(body, goal, craft), !IsReturn(system, plan, index))));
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
        => index > 0 && Place(system, plan.Events[index - 1].Body).IsMoon && !Place(system, plan.Events[index].Body).IsMoon;

    private static string Centre(PlanSystem system, MissionPlan plan, int index) => Place(system, plan.Events[index].Body).Parent?.Name ?? plan.Events[index].Body;

    /// <summary>The craft arrives from elsewhere and goes on to a moon of this body.</summary>
    public static bool WayIn(PlanSystem system, MissionPlan plan, int index)
        => index > 0 && index < plan.Last && plan.Events[index].Then == Outcome.Orbit && IsRoot(system, plan, index) && !system[plan.Events[index + 1].Body].Craft
            && Centre(system, plan, index - 1) != plan.Events[index].Body;

    /// <summary>The craft comes from a moon of this body and leaves for elsewhere.</summary>
    public static bool WayOut(PlanSystem system, MissionPlan plan, int index)
        => index > 0 && index < plan.Last && plan.Events[index] is { Then: Outcome.Orbit, Dips: false } && IsReturn(system, plan, index) && Place(system, plan.Events[index - 1].Body).Parent?.Name == plan.Events[index].Body
            && Centre(system, plan, index + 1) != plan.Events[index].Body;

    /// <summary>The craft only needs this planet to reach a moon or to leave one, so the way there is a choice.</summary>
    public static bool PicksMoonPath(PlanSystem system, MissionPlan plan, int index) => WayIn(system, plan, index) || WayOut(system, plan, index);

    /// <summary>The solver picks the apoapsis and the plane of the capture to suit the moon after it.</summary>
    public static bool PicksOrbit(PlanSystem system, MissionPlan plan, int index) => plan.Events[index].Moon != MoonPath.Set && WayIn(system, plan, index);

    /// <summary>The craft can go on without an orbit about the planet. A pass through its air ends in one.</summary>
    public static bool DirectToMoon(PlanSystem system, MissionPlan plan, int index)
        => !plan.Events[index].Dips && PicksMoonPath(system, plan, index) && plan.Events[WayIn(system, plan, index) ? index + 1 : index - 1].Then is Outcome.Orbit or Outcome.Ground or Outcome.PassOn or Outcome.Start;

    /// <summary>The craft goes on to a moon of this body.</summary>
    public static bool IsRoot(PlanSystem system, MissionPlan plan, int index)
        => index < plan.Last && system[plan.Events[index + 1].Body].Parent?.Name == plan.Events[index].Body;
}
