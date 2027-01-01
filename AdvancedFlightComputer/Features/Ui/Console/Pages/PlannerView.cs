using System;
using System.Collections.Generic;
using System.Linq;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Guidance;
using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Features.Planner;
using AdvancedFlightComputer.Features.Routes;
using AdvancedFlightComputer.Features.Transfer;
using AdvancedFlightComputer.Features.Ui.Canvas;
using AdvancedFlightComputer.Features.Ui.Logic;
using AdvancedFlightComputer.Features.Ui.Pictures;
using AdvancedFlightComputer.Planner.Engine;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;
using DepartureAim = AdvancedFlightComputer.Routes.Engine.DepartureAim;
using Route = AdvancedFlightComputer.Routes.Engine.Route;
using LandingMode = AdvancedFlightComputer.Planner.Engine.LandingMode;
using Vector = AdvancedFlightComputer.Routes.Engine.Vector;

namespace AdvancedFlightComputer.Features.Ui.Console.Pages;

/// <summary>
/// The MISSION view of TRANSFER: a strip with the plan, its events and the legs between them, and the page of the one picked. The plan page lists the events, adds new ones by hand or from the flyby route search
/// (<see cref="RoutesView"/>), and holds the search window. Every edit solves again in the background. The burns come one at a time from <see cref="PlannerBurns"/>.
/// </summary>
internal static class PlannerView
{
    private const double DayS = PlannerFrame.DayS;

    /// <summary>Whether TRANSFER shows this view in place of the porkchop.</summary>
    public static bool Active;

    /// <summary>The plan page shows the route search in place of the insert form.</summary>
    private static bool _search;
    private static string _addBody = "";
    private static EventKind _addKind = EventKind.Orbit;
    // A moon clicked while the plan has an orbit about its planet: it waits for its place.
    private static string _place = "";
    private static int _addAfter = -1;
    private static string _centre = "";
    private static bool _porkchop;
    /// <summary>The limits seldom used are open.</summary>
    private static bool _more;
    private static PlanSolution? _readOf;
    private static IReadOnlyList<PlanReading> _read = Array.Empty<PlanReading>();

    // The route in the plan, and the plan it made. An edit makes another plan, and the route no longer touches that one.
    private static Route? _route;
    private static MissionPlan? _routePlan;

    // The scene of the picture, kept until what it shows changes.
    private static PlanScene? _scene;
    private static (int Version, string View, CraftBurn? Burn) _sceneOf;

    private static PlanSystem System => PlannerSession.System!;
    private static MissionPlan Plan => PlannerSession.Plan!;

    public static void DrawViewRow()
    {
        int picked = ConsoleUi.ChoiceRow("PLAN", "AfcTransferView", PlannerText.Views, Active ? 1 : 0, default, PlannerText.ViewCards);
        if (picked < 0 || picked == 1 == Active)
            return;
        Active = picked == 1;
        ConsoleUi.ShapeChanged = true;
    }

    public static CommitSpec Draw(in PageContext ctx, Vehicle? source)
    {
        PlannerSession.SetSource(source);
        RouteSession.Poll();
        // The refinement found a cheaper form of the route in the plan.
        if (RouteInPlan && RouteSession.SelectedRoute is { } better && !ReferenceEquals(better, _route))
            ShowRoute();
        PlannerSession.Poll();
        PlannerBurns.Poll(source);
        PlannerEntry.Poll();
        ctx.ToInputs();
        if (PlannerSession.Plan == null || PlannerSession.System == null)
        {
            ctx.ToPicture();
            Picture.EmptyState(PlannerSession.Failure);
            return new CommitSpec(PlanVerbs.Calculate, FlownBy.Nobody, Tooltip: PlannerText.SolveTip, Act: PlannerSession.Again, Plans: true);
        }

        if (!PlannerMap.Active)
        {
            if (ConsoleUi.ButtonRow("FULL SCREEN", PlannerText.OpenMap, "AfcPlannerOpenMap", PlannerText.OpenMapCard(MapShortcut.Hint)))
                PlannerMap.Open();
            DrawStrip();
        }
        DrawWhichPlan(source);
        int e = PlannerSession.EventOfPage, leg = PlannerSession.LegOfPage;
        if (_place.Length > 0)
        {
            DrawPlace();
            e = PlannerSession.EventOfPage;
            leg = PlannerSession.LegOfPage;
        }
        if (e < 0 && leg < 0)
        {
            StartRow("DEPART FROM", "AfcPlannerStart0");
            int way = ConsoleUi.ChoiceRow("MODE", "AfcPlannerSequence", PlannerText.Sequences, _search ? 1 : 0, default, PlannerText.SequenceCards);
            if (way >= 0 && way == 1 != _search)
            {
                _search = way == 1;
                ConsoleUi.ShapeChanged = true;
            }
            if (_search)
            {
                CommitSpec search = RoutesView.Draw(in ctx, source, Plan.Events[0], Bodies());
                if (RouteInPlan)
                {
                    DrawPicture(in ctx, -1, -1);
                    if (PlannerSession.Note.Length > 0)
                        ConsoleUi.MutedWrapped(PlannerSession.Note);
                    DrawPlanResults(Shown, source);
                }
                DrawNextBurn(source);
                return search;
            }
            DrawPlanInputs();
        }
        else if (e >= 0)
            DrawEventInputs(e);
        else
            DrawLegInputs(leg);

        ctx.ToPicture();
        // An input above may have changed the plan.
        e = PlannerSession.EventOfPage;
        leg = PlannerSession.LegOfPage;
        DrawPicture(in ctx, e, leg);
        if (PlannerSession.Note.Length > 0)
            ConsoleUi.MutedWrapped(PlannerSession.Note);
        if (PlannerSession.Failure.Length > 0)
            ConsoleUi.WarningWrapped(PlannerSession.Failure);
        PlanSolution? s = Shown;
        if (e < 0 && leg < 0)
        {
            DrawPlanResults(s, source);
            DrawNextBurn(source);
        }
        else if (s is { Ok: false })
        {
            if (Plan.Last > 0)
            {
                ConsoleUi.WarningWrapped(s.Failure);
                DrawClash(s);
            }
        }
        else if (s != null && e >= 0)
            DrawEventResults(s, e);
        else if (s != null)
            DrawLegResults(s, leg);
        return BuildCommit(source, s, e);
    }

    /// <summary>What the plan on the page is to the craft, with the way to the one it flies and the way to fly this one.</summary>
    private static void DrawWhichPlan(Vehicle? source)
    {
        PlanShown shown = PlannerBurns.Shown(source);
        bool held = PlannerBurns.Holds(source);
        if (Plan.Last == 0 && !held)
            return;
        bool complete = shown == PlanShown.Flown && PlannerBurns.Next is { } next && next.Why.EndsWith("PLAN COMPLETE", StringComparison.Ordinal);
        Row("PLAN SHOWN", PlannerText.Shown(shown.ToString(), shown == PlanShown.OtherCraft ? Plan.Flight! : source?.Id ?? "", complete), shown == PlanShown.Flown ? PlanVerdict.Good : held ? PlanVerdict.Warn : PlanVerdict.None);
        if (shown == PlanShown.Flown && PlannerAgain.Solving(source))
            ConsoleUi.MutedWrapped(PlannerText.RestSolving);
        else if (shown == PlanShown.Flown && PlannerBurns.Held(source?.Id)?.Changed is { } change)
            Row(PlannerText.RestChanged, PlannerText.Rest(change.Dv, change.Days));
        if (shown == PlanShown.OtherCraft && source != null)
            ConsoleUi.MutedWrapped(PlannerText.CopyPlan);
        if (!held || shown == PlanShown.Flown)
            return;
        bool known = PlannerBurns.Held(source!.Id)!.Plan != null;
        using (new ImGuiDisabledScope(!known))
        {
            if (ConsoleUi.ButtonRow("FLOWN PLAN", known ? PlannerText.ShowFlown : PlannerText.NoEvents, "AfcPlannerShowFlown", PlannerText.ShowFlownTip))
            {
                PlannerSession.ShowFlown();
                ConsoleUi.ShapeChanged = true;
                return;
            }
        }
        if (Plan.Last == 0 || shown == PlanShown.OtherCraft)
            return;
        bool changes = shown == PlanShown.Changed;
        string no = PlannerBurns.TakeRefusal(source);
        if (changes && no.Length == 0 && PlannerSession.FirstBurn is { Ready: true } burn)
            Row("FIRST BURN", PlannerText.BurnName(burn.Kind.ToString(), burn.Target) + " " + Fmt.Dv(burn.Dv));
        using (new ImGuiDisabledScope(no.Length > 0))
        {
            if (ConsoleUi.ButtonRow(changes ? "CHANGES" : "THIS PLAN", changes ? PlannerText.TakeChanges : PlannerText.TakeShown, "AfcPlannerTakeShown", changes ? PlannerText.TakeChangesTip : PlannerText.TakeShownTip))
                PlannerBurns.TakeShown(source);
        }
        if (no.Length > 0)
            ConsoleUi.MutedWrapped(no);
    }

    private static bool RouteInPlan => _routePlan != null && PlannerSession.Plan is { } plan && (ReferenceEquals(_routePlan, plan) || _routePlan.Key() == plan.Key());

    private static void StartRow(string label, string id)
    {
        (List<string> names, List<string> labels) = Bodies(start: true);
        int picked = ConsoleUi.ComboRow(label.AsSpan(), id.AsSpan(), names.IndexOf(Plan.Events[0].Body), labels);
        if (picked < 0 || names[picked] == Plan.Events[0].Body)
            return;
        PlannerSession.SetStart(names[picked]);
        ConsoleUi.ShapeChanged = true;
    }

    /// <summary>The solution, while it belongs to the events on the page. During a solve the last one stays up if only numbers changed.</summary>
    public static PlanSolution? Shown
        => PlannerSession.Solution is { } s && s.Plan.Events.Count == Plan.Events.Count && Enumerable.Range(0, Plan.Events.Count).All(i => s.Plan.Events[i].Body == Plan.Events[i].Body && PlanEdit.ChoiceOf(s.Plan.Events[i]) == PlanEdit.ChoiceOf(Plan.Events[i])
            && s.Plan.Events[i].Craft == Plan.Events[i].Craft) ? s : null;

    private static void DrawStrip()
    {
        Stage[] stages = Stages();
        Pick(StageMenu.Draw("AfcPlannerStrip", stages, PlannerSession.Page), stages.Length - 1);
    }

    /// <summary>The plan, its events with the legs between them, and the button that adds an event.</summary>
    public static Stage[] Stages()
    {
        int pages = 2 * Plan.Last + 2;
        var stages = new Stage[pages + 1];
        PlanSolution? s = Shown is { Ok: true } ok ? ok : null;
        for (int k = 0; k < pages; k++)
        {
            if (k == 0)
            {
                stages[k] = new Stage("PLAN", Plan.Events.Count + (Plan.Events.Count == 1 ? " EVENT" : " EVENTS"), s != null ? Fmt.DvWhole(s.Dv) : Plan.Last > 0 && PlannerSession.Running ? "SOLVING" : "", PlannerSession.Refining ? PlannerText.Refining : "", Room: PlannerText.PlanRoom);
                continue;
            }
            if (k % 2 == 0)
            {
                stages[k] = new Stage(PlannerText.Page(k, ""), s != null ? Time(s, k / 2 - 1) : "--",
                    s?.Legs[k / 2 - 1].BurnDv is > 0.0 and var burns ? "BURN " + Fmt.DvWhole(burns) : "", Minor: true, Tint: Palette.Leg(k / 2 - 1), Room: PlannerText.LegRoom);
                continue;
            }
            PlanEvent e = Plan.Events[k / 2];
            (PlanVerdict tone, string word) = s != null ? PlanStatus.Of(System, s, k / 2, PlannerSession.Launch, PlannerSession.Breaches) : (PlanVerdict.None, "--");
            if (tone == PlanVerdict.Good && PlannerEntry.Assumed(e))
                (tone, word) = (PlanVerdict.Warn, PlannerText.AssumedWord);
            double dv = s?.Stops[k / 2].Dv ?? 0.0;
            stages[k] = new Stage(PlannerText.Page(k, NameOf(e)), KindOf(Plan, k / 2) + (s != null ? "  " + When(s.Stops[k / 2].T) : ""), word + (dv >= 1.0 ? "  " + Fmt.DvWhole(dv) : ""), e.Hold != null ? "HOLD" : e.Limits.All.Any(x => PlanLimits.Rows(System, Plan, k / 2).Any(r => r.On == x.Key && r.StateOf(x.Value) != LimitState.Free)) ? "LIMIT" : "",
                Good: tone == PlanVerdict.Good, Warn: tone == PlanVerdict.Warn, Danger: tone == PlanVerdict.Bad, Room: PlannerText.EventRoom(KindOf(Plan, k / 2)));
        }
        stages[pages] = new Stage(PlannerText.AddEvent);
        return stages;
    }

    /// <summary>Takes a click on the stage menu, whose last button adds an event.</summary>
    public static void Pick(int picked, int add)
    {
        if (picked == add)
        {
            _addAfter = -1;
            _search = false;
            Open(0);
        }
        else if (picked >= 0 && picked != PlannerSession.Page)
            Open(picked);
    }

    public static void Open(int page)
    {
        PlannerSession.Open(page);
        // A note is about the edit just made.
        PlannerSession.Note = "";
        ConsoleUi.ShapeChanged = true;
    }

    public static string NameOf(PlanEvent e) => e.Then == Outcome.Craft ? e.Craft : e.Body;

    /// <summary>How long the craft is on a leg.</summary>
    public static string Time(PlanSolution s, int leg) => Fmt.Time((s.Span(leg).To - s.Span(leg).From) * DayS);

    public static string KindOf(MissionPlan plan, int i)
        => i == 0 ? "DEPART" : PlannerText.Kind(PlannerText.Kinds[(int)PlanEdit.KindOf(System, plan, i)], plan.Events[i].Means == Means.Air, plan.Events[i].FromOrbit);

    #region Rows

    private static void Row(string key, string value) => ConsoleUi.Readout(key.AsSpan(), value.AsSpan());

    private static void Row(string key, string value, PlanVerdict tone)
        => ConsoleUi.Readout(key.AsSpan(), value.AsSpan(), tone switch { PlanVerdict.Bad => ConsoleStyle.Danger, PlanVerdict.Warn => ConsoleUi.WarnInk, _ => ConsoleStyle.TextPrimary });

    private static double FromNow(double t) => (t - PlannerFrame.Now) * DayS;

    public static string When(double t) => RouteText.When(FromNow(t));

    private static bool Number(string label, ImString id, ref double value, double step, double least, double most, string unit, string tip = "")
    {
        double now = value;
        if (!ConsoleUi.InputDoubleRow(label.AsSpan(), id, ref now, step, step * 10.0, "%.6g"u8, tip.AsSpan(), unit) || !double.IsFinite(now))
            return false;
        now = Math.Clamp(now, least, most);
        if (now == value)
            return false;
        value = now;
        return true;
    }

    // A number of an event. The label doubles as the name of the field for UNDO.
    private static void Field(int index, string label, ImString id, double value, Func<PlanEvent, double, PlanEvent> set, double step, double least, double most, string unit, string tip = "")
    {
        if (Number(label, id, ref value, step, least, most, unit, tip))
            PlannerSession.SetEvent(index, set(Plan.Events[index], value), label);
    }

    // A number the solver picks while its switch is off.
    private static void Optional(int index, string label, string id, ImString fieldId, double? value, double start, Func<PlanEvent, double?, PlanEvent> set, double step, double least, double most, string unit, string tip)
    {
        bool on = value != null;
        if (ConsoleUi.CheckboxRow(("SET " + label).AsSpan(), id.AsSpan(), ref on, tip.AsSpan()))
        {
            PlannerSession.SetEvent(index, set(Plan.Events[index], on ? start : null));
            ConsoleUi.ShapeChanged = true;
            return;
        }
        if (value is { } now && Number(label, fieldId, ref now, step, least, most, unit, tip))
            PlannerSession.SetEvent(index, set(Plan.Events[index], now), label);
    }

    #endregion

    #region Plan page

    // Planets with their moons, then the small bodies, then craft. A plan starts at a craft only on an orbit about the star.
    private static (List<string> Names, List<string> Labels) Bodies(bool start = false)
    {
        var names = new List<string>();
        var labels = new List<string>();
        void Add(PlanBody body, string label)
        {
            names.Add(body.Name);
            labels.Add(label);
        }
        foreach (PlanBody planet in System.All.Where(b => b is { IsMoon: false, Craft: false, Small: false }))
        {
            Add(planet, planet.Name);
            foreach (PlanBody moon in System.All.Where(b => b.Parent == planet && (!b.Craft || (b.Rock && !start))))
                Add(moon, planet.Name + " / " + moon.Name);
        }
        foreach (PlanBody small in System.All.Where(b => b is { IsMoon: false, Craft: false, Small: true }))
        {
            Add(small, small.Name);
            foreach (PlanBody moon in System.All.Where(b => b.Parent == small && (!b.Craft || (b.Rock && !start))))
                Add(moon, small.Name + " / " + moon.Name);
        }
        foreach (PlanBody craft in System.All.Where(b => b.Craft && !b.Rock && (start ? b.Parent == null : b.Name != Plan.Events[0].Body)))
            Add(craft, "CRAFT / " + craft.Name + (craft.Parent != null ? " (" + craft.Parent.Name + ")" : ""));
        return (names, labels);
    }

    // The largest moon of the body the plan starts at, or the next body about the same centre.
    private static string FirstBody(List<string> names)
    {
        PlanBody start = System[Plan.Events[0].Body];
        IEnumerable<PlanBody> known = names.Select(n => System[n]).Where(b => !b.Craft && !b.Small && b != start);
        return (known.Where(b => b.Parent == start).OrderByDescending(b => b.Mu).FirstOrDefault()
            ?? known.Where(b => b.Parent == start.Parent).OrderBy(b => Math.Abs(Math.Log(b.Orbit.SemiMajor / start.Orbit.SemiMajor))).FirstOrDefault())?.Name ?? names[0];
    }

    private static void DrawPlanInputs()
    {
        ConsoleUi.SectionHead("INSERT EVENT");
        (List<string> names, List<string> labels) = Bodies();
        if (names.Count == 0)
            return;
        if (!names.Contains(_addBody))
            _addBody = FirstBody(names);
        int body = ConsoleUi.ComboRow("BODY".AsSpan(), "AfcPlannerAddBody".AsSpan(), names.IndexOf(_addBody), labels);
        if (body >= 0)
            _addBody = names[body];
        PlanBody add = System[_addBody];
        int after = _addAfter < 0 || _addAfter > Plan.Last ? Plan.Last : _addAfter;
        List<EventKind> kinds = PlanEdit.Kinds(System, add, after == Plan.Last);
        if (!kinds.Contains(_addKind))
            _addKind = kinds.Contains(EventKind.Orbit) ? EventKind.Orbit : kinds[^1];
        int kind = ConsoleUi.ComboRow("EVENT".AsSpan(), "AfcPlannerAddGoal".AsSpan(), kinds.IndexOf(_addKind), kinds.Select(g => PlannerText.Kinds[(int)g]).ToArray());
        if (kind >= 0)
            _addKind = kinds[kind];
        if (Plan.Last > 0)
        {
            int place = ConsoleUi.ComboRow("AFTER".AsSpan(), "AfcPlannerAddAfter".AsSpan(), after, Plan.Events.Select((e, i) => "E" + (i + 1) + " " + NameOf(e)).ToArray());
            if (place >= 0)
                _addAfter = place;
        }
        if (ConsoleUi.ButtonRow("NEW EVENT", "INSERT", "AfcPlannerInsert"))
        {
            // An orbit asked for stays one when a moon comes after it.
            bool stops = after > 0 && add.Parent != null && add.Parent.Name == Plan.Events[after].Body && PlanEdit.KindOf(System, Plan, after) == EventKind.Orbit;
            MissionPlan? next = PlanEdit.Insert(System, Plan, after + 1, _addBody, PlanEdit.Usual(add, _addKind), out string answer);
            if (stops && next != null && PlanEdit.KindOf(System, next, after) == EventKind.Entry)
                next = PlanEdit.SetKind(System, next, after, EventKind.Orbit);
            PlannerSession.Set(next, answer);
            _addAfter = -1;
            ConsoleUi.ShapeChanged = true;
        }

        ConsoleUi.SectionHead("SEARCH");
        double earliest = PlannerSession.EarliestS, window = Plan.Window;
        if (ConsoleUi.TimeRow("EARLIEST DEPARTURE", "AfcPlannerFrom", ref earliest, RouteText.WindowTip))
            PlannerSession.SetEarliest(earliest);
        if (Number("WINDOW", "##AfcPlannerWindow"u8, ref window, 10.0, 1.0, 20000.0, "days", "Departure dates searched. A plan that starts to a moon searches at most 40 days, or three turns of the slowest moon."))
            PlannerSession.Set(Plan with { Window = window }, field: "WINDOW");
        int aim = ConsoleUi.ChoiceRow("MINIMISE", "AfcPlannerAim", PlannerText.Aims, (int)Plan.Aim, default, PlannerText.AimCards);
        if (aim >= 0)
            PlannerSession.Set(Plan with { Aim = (PlanAim)aim });
        if (Plan.Events.Any(e => e.Hold != null) && ConsoleUi.ButtonRow("DATES HELD", "RELEASE DATES", "AfcPlannerRelease", "Frees every held date, so the solver picks the best ones in the window."))
            PlannerSession.Set(PlanEdit.Fix(System, Plan.With(Plan.Events.Select(e => e with { Hold = null }))));
        using (new ImGuiDisabledScope(!PlannerSession.CanUndo))
        {
            if (ConsoleUi.ButtonRow("LAST EDIT", "UNDO", "AfcPlannerUndo"))
                PlannerSession.Undo();
        }
        if (Plan.Last > 0 && ConsoleUi.ButtonRow("ALL EVENTS", "CLEAR", "AfcPlannerNew", "Starts again with only the departure. UNDO brings the plan back."))
            PlannerSession.New();
    }

    private static void DrawPlanResults(PlanSolution? s, Vehicle? source)
    {
        if (Plan.Last == 0)
        {
            ConsoleUi.MutedWrapped(PlannerText.Empty);
            return;
        }
        if (s is { Ok: false })
            ConsoleUi.WarningWrapped(s.Failure);
        DrawClash(s);
        bool solved = s is { Ok: true };
        // The events and legs of the menu at the top, without the plan before them and the button after them.
        ConsoleUi.SectionHead("SEQUENCE");
        int picked = StageMenu.DrawList("AfcPlannerEvents", Stages().AsSpan()[1..^1]);
        if (picked >= 0)
            Open(picked + 1);
        if (solved)
        {
            Row("TOTAL DV", Fmt.DvWhole(s!.Dv));
            if (LegBurns(s) is { Length: > 0 } burns)
                Row(PlannerText.LegBurns, burns);
            bool flown = PlannerBurns.Shown(source) == PlanShown.Flown;
            double need = flown ? PlannerBurns.Left(source!, s) : s.Dv;
            if (flown)
                Row("DV LEFT", Fmt.DvWhole(need));
            double added = PlannerBurns.LongDeparture(source, s) is { Dv: > 1.0 } longer ? longer.Dv : 0.0;
            if (added > 0.0)
                Row(PlannerText.LongBurn, PlannerText.Signed(added, "F0", " m/s"));
            need += added;
            double onBoard = source != null && (flown || (PlannerSession.StartsAtCraft && !PlannerBurns.Holds(source) && !PlannerBurns.OtherOrbit(source))) ? BurnBudget.OnBoard(BurnBars.StagesOf(source)) : 0.0;
            if (onBoard > 0.0)
            {
                Row("ON BOARD", Fmt.DvWhole(onBoard));
                // On the ground the climb is not in the plan.
                Row(!flown && Plan.Events[0].FromSite ? "LEFT FOR ASCENT" : "MARGIN", PlannerText.Signed(onBoard - need, "F0", " m/s"), BurnBudget.IsShort(onBoard, need) ? PlanVerdict.Warn : PlanVerdict.None);
            }
            Row("TOTAL TIME", Fmt.Time((s.Stops[^1].T - s.Stops[0].T) * DayS));
            if (PlannerSession.LookingEarlier)
                Row(PlannerText.Earlier, PlannerText.Working);
            else if (!PlannerSession.Running && !flown && PlannerSession.Earlier is { } sooner
                && ConsoleUi.ButtonRow(PlannerText.Earlier, PlannerText.Sooner(s.Stops[0].T - sooner.Stops[0].T, sooner.Stops[^1].T - s.Stops[^1].T, sooner.Dv - s.Dv), "AfcPlannerEarlier", PlannerText.EarlierTip))
                PlannerSession.TakeEarlier();
            DrawSavings(PlannerSession.Savings);
            if (PlannerSession.LookingForAir)
                ConsoleUi.MutedWrapped(PlannerText.AirWorking);
        }
        if (PlannerSession.Refining)
            ConsoleUi.MutedWrapped(PlannerText.RefineNote);
    }

    // A departure to a pass of the same body goes on to somewhere else.
    private static string Via(PlanFlight? flight, NextBurn burn)
        => burn.Kind == NextKind.Departure && burn.Target == burn.Centre && flight?.Stops.Skip(flight.Leg + 1).FirstOrDefault(s => s.Body != burn.Target) is { } on ? on.Body : "";

    /// <summary>The burn the footer makes, from where the craft is now.</summary>
    private static void DrawNextBurn(Vehicle? source)
    {
        bool held = PlannerBurns.Holds(source);
        if (source == null || (!held && PlannerBurns.Next == null))
        {
            if (PlannerSession.CraftElsewhere)
                DrawFromCraft(source!);
            else if (PlannerSession.ClimbedAlready)
            {
                ConsoleUi.WarningWrapped(PlannerText.StillOnSite);
                if (ConsoleUi.ButtonRow("START", PlannerText.UseOrbit, "AfcPlannerUseOrbit", PlannerText.UseOrbitTip))
                    PlannerSession.UseCraftOrbit();
            }
            else if (Plan.Last > 0 && Plan.Events[0].FromSite && PlannerSession.StartsAtCraft && PlannerFrame.OnGround(source))
            {
                if (PlannerSession.Launch?.Best is { } lift)
                {
                    ConsoleUi.SectionHead("LAUNCH");
                    Row("LIFT-OFF", When(lift.T));
                    Row("AZIMUTH", Fmt.Deg(lift.AzimuthDeg));
                    Row("INC", Fmt.Deg(lift.IncDeg));
                    Row("LAN", Fmt.Deg(lift.LanDeg));
                }
            }
            else if (Plan.Last > 0 && Plan.Events[0].FromSite && PlannerSession.StartsAtCraft)
                ConsoleUi.MutedWrapped(PlannerText.Climbing);
            else if (PlannerBurns.OtherOrbit(source))
                ConsoleUi.WarningWrapped(PlannerText.OtherOrbit);
            else if (Plan.Last > 0)
                ConsoleUi.MutedWrapped(PlannerText.PlanOnly);
            return;
        }
        ConsoleUi.SectionHead("NEXT BURN");
        PlanFlight? flight = PlannerBurns.Flight;
        if (flight != null)
            Row("FLIES", PlannerText.Flies(held, flight.Leg + 1, flight.Legs.Count));
        if (PlannerBurns.Next is { Ready: true } burn)
        {
            Row("BURN", PlannerText.BurnName(burn.Kind.ToString(), burn.Target, Via(flight, burn)));
            Row("IN", When(burn.T));
            if (PlannerBurns.Created(source))
                Row("STATUS", PlannerText.BurnMade);
            if (burn.Kind == NextKind.Departure && flight != null && Math.Abs(burn.T - flight.Legs[flight.Leg].Depart) > 0.1)
                ConsoleUi.MutedWrapped(PlannerText.OtherPass(When(flight.Legs[flight.Leg].Depart)));
            Row("DV", Fmt.Dv(burn.Dv));
            if (PlannerText.Missed(burn.Dv, burn.PlannedDv))
                ConsoleUi.WarningWrapped(burn.Kind == NextKind.Departure ? PlannerText.MissedDeparture(burn.PlannedDv, PlannerSession.StartsAtCraft) : PlannerText.OverPlan(burn.Kind.ToString(), burn.PlannedDv, PlannerSession.CraftElsewhere));
            if (source != null && !AutoStage.StagingHelpers.HasActiveEngineWithPropellant(source))
                ConsoleUi.WarningWrapped(PlannerText.StageFirst);
            if (double.IsFinite(burn.Due))
                Row("ARRIVE", PlannerText.Arrival(When(burn.Due), flight != null ? (burn.Due - flight.Stops[Math.Min(flight.Leg + 1, flight.Stops.Count - 1)].T) * DayS : 0.0));
            if (burn.Kind == NextKind.Phasing)
                ConsoleUi.MutedWrapped(PlannerText.TrimLater);
            Row("CUTOFF ERROR", "+-" + Fmt.Dv(PlannerBurns.CutoffMs));
            if (System.Find(burn.Target) is { Craft: false } target)
            {
                if (double.IsFinite(burn.PeRadius) && burn.PeRadius > 0.0)
                    Row("PE AT " + burn.Target.ToUpperInvariant(), PlannerText.Far(burn.PeRadius - target.Radius));
                if (double.IsFinite(burn.ApRadius) && burn.Kind != NextKind.Phasing)
                    Row("AP AFTER", PlannerText.Far(burn.ApRadius - target.Radius));
            }
            if (burn.Kind == NextKind.Correction)
            {
                // The correction of a plan solved again starts another way, and does not mend this one.
                if (double.IsFinite(burn.MissBefore))
                {
                    Row("MISS NOW", PlannerText.Far(burn.MissBefore));
                    Row("MISS AFTER", "+-" + PlannerText.Far(burn.MissAfter), burn.TrimLater ? PlanVerdict.None : PlanVerdict.Good);
                }
                if (burn.TrimLater)
                    ConsoleUi.MutedWrapped(PlannerText.TrimLater);
                if (burn.Dv > PlannerText.LargeCorrection && !(burn.PlannedDv > 0.0))
                    ConsoleUi.MutedWrapped(PlannerText.CorrectionLarge);
            }
        }
        else if (PlannerBurns.Next is { } none)
        {
            ConsoleUi.MutedWrapped(double.IsFinite(none.Until) ? PlannerText.Wait(none.Why, When(none.Until)) : none.Why);
            if (double.IsFinite(none.MissBefore))
                Row("MISS NOW", PlannerText.Far(none.MissBefore));
            if (double.IsFinite(none.PeRadius) && System.Find(none.Target) is { Craft: false } target)
            {
                Row("PE AT " + none.Target.ToUpperInvariant(), PlannerText.Far(none.PeRadius - target.Radius));
                if (double.IsFinite(none.ApRadius))
                    Row("AP", PlannerText.Far(none.ApRadius - target.Radius));
            }
        }
        // A change that the craft cannot fly from its leg can still be a plan of its own from the orbit it is in.
        if (held && (PlannerSession.CraftElsewhere ? PlannerBurns.InTrouble || PlannerBurns.Shown(source) != PlanShown.Flown : PlannerBurns.Shown(source) == PlanShown.Changed && PlannerSession.CanStartAtCraft && Shown is { Ok: false }))
            DrawFromCraft(source!);
        if (held && ConsoleUi.ButtonRow("PLAN FLOWN", PlannerText.DropHeld, "AfcPlannerDropHeld", PlannerText.DropHeldTip))
            PlannerBurns.Drop(source);
    }

    private static void DrawFromCraft(Vehicle source)
    {
        if (!PlannerSession.StartsAtCraft)
            ConsoleUi.MutedWrapped(PlannerText.StartsElsewhere(Plan.Events[0].Body, PlannerFrame.PlaceOf(source)));
        if (!ConsoleUi.ButtonRow("CRAFT", PlannerText.FromCraft, "AfcPlannerFromCraft", PlannerText.FromCraftTip))
            return;
        PlannerSession.FromCraft();
        ConsoleUi.ShapeChanged = true;
    }

    /// <summary>The footer for the next burn, or null when the craft flies no plan and has none to start.</summary>
    private static CommitSpec? BurnCommit(Vehicle source, CommitAction again)
    {
        if (CourseCorrector.BurnPlanned(source) && PlannerBurns.Holds(source))
            return ReferenceEquals(source, Program.ControlledVehicle) && !BurnModeInput.StockAutoOnNode(source) ? PageKit.FlyNextNode(source, "BURN CREATED").WithFuelFact(PlannerBurns.Next is { Ready: true } made ? ShortFor(source, made) : "") : CommitSpec.StatusOnly("BURN PLANNED");
        if (PlannerBurns.Next is not { } burn)
            return PlannerBurns.Holds(source) ? CommitSpec.StatusOnly("WORKING OUT BURN", true) with { Secondary = again } : null;
        if (burn.AirPassOut.Length > 0.0)
            return new CommitSpec(PlannerText.AeroPassVerb, FlownBy.Nobody, "", "V INF OUT " + PlannerText.SpeedKm(burn.AirPassOut.Length), Tooltip: PlannerText.AeroPassTip, Secondary: again, Act: () =>
            {
                PlannerBurns.SetAeroPass(source, burn);
                PlannerMap.Close();
                AfcConsole.Navigate(ConsolePages.CueTarget(ConsolePage.Land, ConsolePages.EnumKey(LandWay.Entry)));
            });
        if (burn.AirPassAp > 0.0 && System.Find(burn.Target) is { } body)
            return new CommitSpec(PlannerText.AeroPassVerb, FlownBy.Nobody, "", "EXIT AP " + Fmt.Km(burn.AirPassAp - body.Radius), Tooltip: PlannerText.AeroPassTip, Secondary: again, Act: () =>
            {
                PlannerBurns.SetAeroPass(source, burn);
                PlannerMap.Close();
                AfcConsole.Navigate(ConsolePages.CueTarget(ConsolePage.Land, ConsolePages.EnumKey(LandWay.Entry)));
            });
        if (!burn.Ready && burn.Site is { } site)
        {
            bool entry = PlannerBurns.Flight is { } f && f.Stops[^1].Entry;
            return new CommitSpec(PlannerText.SiteVerb, FlownBy.Nobody, "", string.Create(Fmt.Inv, $"LAT {site.Lat:0.##}, LON {site.Lon:0.##}"), Tooltip: PlannerText.SiteTip, Secondary: again, Act: () =>
            {
                GuidanceWindow.SetLandingSite(source, site.Lat, site.Lon);
                PlannerMap.Close();
                AfcConsole.Navigate(ConsolePages.CueTarget(ConsolePage.Land, ConsolePages.EnumKey(entry ? LandWay.Entry : LandWay.FromOrbit)));
            });
        }
        if (!burn.Ready)
            return CommitSpec.StatusOnly(double.IsFinite(burn.Until) ? PlannerText.Wait(burn.Why, When(burn.Until)) : burn.Why) with { Secondary = again };
        return new CommitSpec(PlannerText.BurnVerb(burn.Kind.ToString()), FlownBy.StockAuto, PlannerBurns.Refusal(source), Fmt.Dv(burn.Dv) + " " + When(burn.T), Tooltip: PlannerText.BurnTip,
            Act: () => PlannerBurns.Create(source), Owner: Owner.AfcPlansStockFlies, Secondary: again, Plans: true).WithFuelFact(ShortFor(source, burn));
    }

    public static string LegBurns(PlanSolution s) => PlannerText.Burns(s.Legs.Sum(leg => (leg.Trim != null ? 1 : 0) + (leg.Burn != null ? 1 : 0)), s.Legs.Sum(leg => leg.BurnDv));

    #endregion

    #region Leg page

    private static void DrawLegInputs(int leg)
    {
        ConsoleUi.SectionHead("LEG " + (leg + 1), NameOf(Plan.Events[leg]) + " TO " + NameOf(Plan.Events[leg + 1]));
        TurnsRow(leg);
        if (!ConsoleUi.ButtonRow("EVENT ON THIS LEG", "INSERT", "AfcPlannerOnLeg", "Opens the insert form of the plan with this place set."))
            return;
        _addAfter = leg;
        _search = false;
        Open(0);
    }

    // Turns only make sense from one body to another about the same centre.
    private static void TurnsRow(int leg)
    {
        PlanBody from = PlanEdit.Place(System, Plan.Events[leg].Body), to = PlanEdit.Place(System, Plan.Events[leg + 1].Body);
        if (from.Parent != to.Parent || from == to)
            return;
        PlanEvent e = Plan.Events[leg + 1];
        Optional(leg + 1, PlannerText.Turns, "AfcPlannerTurnsOn", "##AfcPlannerTurns"u8, e.MostTurns, 1.0, (x, v) => x with { MostTurns = v is { } n ? (int)Math.Round(n) : null }, 1.0, 0.0, 20.0, "", PlannerText.TurnsTip);
    }

    private static void DrawLegResults(PlanSolution s, int index)
    {
        PlanLeg leg = s.Legs[index];
        (double angle, double lowest) = leg.Sweep();
        string Height(double r) => leg.Centre is { } centre ? Fmt.Km(r - centre.Radius) + " ALT" : PlannerText.Far(r);
        ConsoleUi.SectionHead("LEG " + (index + 1), NameOf(Plan.Events[index]) + " TO " + NameOf(Plan.Events[index + 1]));
        Row("CENTRE", leg.Centre?.Name ?? System.Star);
        if (leg.Lead.Count > 0)
            Row("FROM", When(leg.Begins));
        // The leg after a pass straight to the star begins at the edge of the sphere, long after it is nearest to the planet.
        if (s.Stops[index].Direct)
            Row("SOI BOUNDARY", When(s.Span(index).From));
        else
            Row(leg.Lead.Count > 0 ? "TRANSFER BURN" : "DEPART", When(leg.Depart));
        Row(s.Stops[index + 1].Direct ? "SOI BOUNDARY" : "ARRIVE", When(s.Span(index).To));
        Row("FLIGHT TIME", Time(s, index));
        if (leg.Lead.Count > 0)
            Row("AFTER TRANSFER BURN", Fmt.Time(leg.Days * DayS));
        if (leg.Turns != 0)
            Row("FULL TURNS", Math.Abs(leg.Turns).ToString(Fmt.Inv));
        if (leg.Leaving is { } leaving)
            Row("V INF OUT", PlannerText.SpeedKm(leaving.Length));
        if (leg.Arriving is { } arriving)
            Row("V INF IN", PlannerText.SpeedKm(arriving.Length));
        Row("TRANSFER ANGLE", Fmt.Deg(angle));
        Row("PERIAPSIS", Height(lowest));
        if (leg.Centre != null)
            Row("APOAPSIS", leg.Apoapsis() is var ap && ap < 1e9 ? Height(ap) : "ESCAPE");
        if (leg.Trim is { } trim)
            DrawLegBurn(leg, trim, NameOf(Plan.Events[index + 1]), "CORRECTION");
        if (leg.Burn is { } burn)
            DrawLegBurn(leg, burn, NameOf(Plan.Events[index + 1]));
        if (leg.Arriving is not { } v)
            return;
        // What a correction costs when it is made this long before the arrival, along a straight line.
        double[] togo = new[] { 100.0, 30.0, 10.0, 3.0, 1.0, 0.3 }.Where(d => d < leg.Days).ToArray();
        ConsoleUi.SectionHead("CORRECTIONS");
        ConsoleUi.ChoiceTable("AfcPlannerCorrections", PlannerText.SensitivityHeads,
            togo.Select(d => new[] { Fmt.Time(d * DayS), (1e6 / d / DayS).ToString("F2", Fmt.Inv) + " m/s", Fmt.Dv(v.Length * 3.6e6 / d / DayS) }).ToArray(), -1, headTip: "The burn that moves the aim point by 1000 km, or the arrival by one hour.");
    }

    #endregion

    private static void DrawLegBurn(PlanLeg leg, PlanBurn burn, string next, string head = "BURN")
    {
        static Vector Pack(V3 v) => new(v.X, v.Y, v.Z);
        (double prograde, double normal, double radial) = DepartureAim.Parts(Pack(burn.Change * 1000.0), Pack(burn.Position), Pack(burn.Before));
        ConsoleUi.SectionHead(head, When(burn.T));
        Row("DV", Fmt.DvWhole(burn.Dv));
        Row("PROGRADE", RouteText.Signed(prograde));
        Row("NORMAL", RouteText.Signed(normal));
        Row("RADIAL OUT", RouteText.Signed(radial));
        Row("AFTER DEPARTURE", Fmt.Time((burn.T - leg.Depart) * DayS));
        Row("DISTANCE FROM " + (leg.Centre?.Name ?? System.Star).ToUpperInvariant(), PlannerText.Far(burn.Position.Length));
        Row("NEXT", next + " " + RouteText.After((leg.Arrive - burn.T) * DayS));
    }

    #region Event inputs

    private static void DrawEventInputs(int i)
    {
        PlanEvent e = Plan.Events[i];
        PlanBody b = System[e.Body];
        PlanSolution? s = Shown;
        double solved = s is { Ok: true } ? s.Stops[i].T : Math.Max(PlannerFrame.Now, Plan.Earliest);
        ConsoleUi.SectionHead("E" + (i + 1) + " " + NameOf(e).ToUpperInvariant(), KindOf(Plan, i));
        if (i == 0)
        {
            StartRow("BODY", "AfcPlannerStartBody");
            if (ReferenceEquals(e, Plan.Events[0]))
                DrawDeparture(e, b, solved);
            return;
        }

        (List<string> names, List<string> labels) = Bodies();
        int body = ConsoleUi.ComboRow("BODY".AsSpan(), "AfcPlannerBody".AsSpan(), names.IndexOf(NameOf(e)), labels);
        if (body >= 0 && names[body] != NameOf(e))
        {
            // A planet put in before its moon moves the event on.
            MissionPlan other = PlanEdit.SetBody(System, Plan, i, names[body], out int at);
            EditAndOpen(other, at, PlanEdit.Dropped(System, Plan, i, other, at));
            return;
        }
        List<EventKind> kinds = PlanEdit.KindsAt(System, Plan, i);
        EventKind kind = PlanEdit.KindOf(System, Plan, i);
        int picked = ConsoleUi.ComboRow("EVENT".AsSpan(), "AfcPlannerGoal".AsSpan(), kinds.IndexOf(kind), kinds.Select(g => PlannerText.Kinds[(int)g]).ToArray());
        if (picked >= 0 && kinds[picked] != kind)
        {
            MissionPlan other = PlanEdit.SetKind(System, Plan, i, kinds[picked]);
            Edit(other, PlanEdit.Dropped(System, Plan, i, other, i));
            return;
        }
        bool last = i == Plan.Last;
        // Sets the event and says that the page has other rows now.
        void Change(PlanEvent now)
        {
            PlannerSession.SetEvent(i, now);
            ConsoleUi.ShapeChanged = true;
        }
        switch (e.Then)
        {
            case Outcome.Orbit when kind is EventKind.Entry or EventKind.Exit:
                // A passage has no orbit to set, except the lowest point of the one the solver may put in.
                MoonPath[] ways = { MoonPath.Best, MoonPath.Direct, MoonPath.Orbit };
                bool direct = PlanEdit.DirectToMoon(System, Plan, i);
                string held = direct ? "" : "NO DIRECT WAY TO " + Plan.Events[Math.Min(i + 1, Plan.Last)].Body.ToUpperInvariant() + ".";
                int via = ConsoleUi.ChoiceRow("VIA", "AfcPlannerMoonPath", PlannerText.Vias, Math.Max(0, Array.IndexOf(ways, e.Moon)), new[] { "", held, "" }, PlannerText.ViaCards);
                if (via >= 0 && ways[via] != e.Moon)
                {
                    Change(e with { Moon = ways[via], Auto = true });
                    return;
                }
                if (e.Moon != MoonPath.Direct)
                    Field(i, "PE ALT", "##AfcPlannerPe"u8, e.Pe, (x, v) => x with { Pe = v }, 50.0, 0.0, 1e8, "km");
                break;
            case Outcome.Orbit when b.Craft:
                break;
            case Outcome.Orbit:
                if (AssistRow(i))
                    return;
                if (AirRow(i, e, PlannerText.OrbitsBy, PlannerText.OrbitCards, Means.Engine))
                    return;
                bool wayIn = PlanEdit.WayIn(System, Plan, i);
                if (b.EntryAlt > 0.0)
                {
                    // Lower than the moon, an orbit is of no use for the way on, so passes take an apoapsis of their own.
                    string useless = wayIn && e.Moon != MoonPath.Set ? PlannerText.NoDrag(Plan.Events[i + 1].Body.ToUpperInvariant()) : "";
                    int drag = ConsoleUi.ChoiceRow("DRAG PASSES", "AfcPlannerDrag", PlannerText.OffOn, e.Lowers ? 1 : 0, new[] { "", useless }, PlannerText.DragCards);
                    if (drag >= 0 && drag == 1 != e.Lowers)
                    {
                        Change(e with { Lowers = drag == 1 });
                        return;
                    }
                }
                if (wayIn)
                {
                    int free = ConsoleUi.ChoiceRow("AP", "AfcPlannerFreeAp", PlannerText.Aps, e.Moon == MoonPath.Set ? 1 : 0, default, PlannerText.ApCards);
                    if (free >= 0 && free == 1 != (e.Moon == MoonPath.Set))
                    {
                        Change(e with { Moon = free == 1 ? MoonPath.Set : MoonPath.Orbit });
                        return;
                    }
                }
                if (!e.Lowers)
                    Field(i, "PE ALT", "##AfcPlannerPe"u8, e.Pe, (x, v) => x with { Pe = v }, 50.0, 0.0, 1e8, "km");
                if (!wayIn || e.Moon == MoonPath.Set)
                    Field(i, "AP ALT", "##AfcPlannerAp"u8, e.Ap, (x, v) => x with { Ap = v }, 100.0, 0.0, 1e9, "km", e.Dips ? "The apoapsis after the arrival, before any drag passes." : "");
                if (e.Lowers)
                {
                    Field(i, "PASS PE", "##AfcPlannerDip"u8, e.Dip, (x, v) => x with { Dip = v }, 1.0, 0.0, 1e6, "km");
                    Field(i, "FINAL AP", "##AfcPlannerFinal"u8, e.FinalAp, (x, v) => x with { FinalAp = v }, 10.0, 0.0, 1e9, "km");
                    Field(i, "PASSES", "##AfcPlannerBrakes"u8, e.BrakePasses, (x, v) => x with { BrakePasses = (int)v }, 1.0, 1.0, 5000.0, "");
                }
                if (e.Means == Means.Air)
                    DrawEntryInputs(i, e, b);
                break;
            case Outcome.PassOn when !b.Craft:
                if (AirRow(i, e, PlannerText.FlybysBy, PlannerText.PassCards, Means.Gravity))
                    return;
                if (e.Means == Means.Air)
                    DrawEntryInputs(i, e, b);
                break;
            case Outcome.Craft:
                Field(i, "NO LATER THAN", "##AfcPlannerRdvMax"u8, e.RdvMax, (x, v) => x with { RdvMax = v }, 6.0, 1.0, 5000.0, "h", "Hours from capture to rendezvous.");
                break;
            case Outcome.Ground:
                DrawLandingInputs(i, e, b);
                break;
        }
        DrawLimits(i, solved);

        ConsoleUi.Gap();
        // The solver puts this planet back as long as the moon is there.
        if (PlanEdit.NeededFor(System, Plan, i) is { Length: > 0 } moon)
        {
            ConsoleUi.MutedWrapped(PlannerText.Needed(moon));
            return;
        }
        MissionPlan before = Plan;
        foreach ((int by, string name) in new[] { (-1, "EARLIER"), (1, "LATER") })
        {
            using (new ImGuiDisabledScope(PlanEdit.MoveTo(before, i, by) < 0))
            {
                if (ConsoleUi.ButtonRow(by < 0 ? "ORDER" : " ", name, "AfcPlannerMove" + name) && ReferenceEquals(before, Plan))
                {
                    MissionPlan moved = PlanEdit.Move(System, Plan, i, by, out int to);
                    string[] others = before.Events.Select((e, k) => (e, k)).Where(x => x.k > 0 && x.k != i && x.e.Limits[LimitOn.Time] != null).Select(x => "E" + (x.k + 1) + " " + NameOf(x.e).ToUpperInvariant()).ToArray();
                    EditAndOpen(moved, to, PlannerText.ArriveDropped(PlanEdit.Dropped(System, before, i, moved, to), others));
                }
            }
        }
        if (!ReferenceEquals(before, Plan))
            return;
        if (ConsoleUi.ButtonRow("E" + (i + 1), "DELETE", "AfcPlannerDelete", "UNDO on PLAN brings it back.") && i <= Plan.Last)
        {
            MissionPlan left = PlanEdit.Remove(System, before, i);
            List<string> gone = before.Events.Where((e, k) => k > 0 && k != i && !e.Auto).Select(e => NameOf(e).ToUpperInvariant()).ToList();
            foreach (PlanEvent stays in left.Events.Skip(1))
                gone.Remove(NameOf(stays).ToUpperInvariant());
            Open(0);
            PlannerSession.Set(left, PlannerText.AlsoDeleted(NameOf(before.Events[i]).ToUpperInvariant(), gone));
        }
    }

    /// <summary>By which means the craft does it. What it can't use here stays on the row, grey, with the reason.</summary>
    private static bool AirRow(int i, PlanEvent e, string[] ways, string[] cards, Means other)
    {
        int by = ConsoleUi.ChoiceRow("BY", "AfcPlannerBy", ways, e.Means == Means.Air ? 1 : 0, new[] { "", PlanEdit.NoAir(System, Plan, i) }, cards);
        if (by < 0 || by == 1 == (e.Means == Means.Air))
            return false;
        PlannerSession.SetEvent(i, e with { Means = by == 1 ? Means.Air : other });
        ConsoleUi.ShapeChanged = true;
        return true;
    }

    /// <summary>The moon that slows the craft before the orbit.</summary>
    private static bool AssistRow(int i)
    {
        if (!PlanEdit.TakesAssist(System, Plan, i))
            return false;
        string now = PlanEdit.AssistOf(System, Plan, i);
        List<string> moons = PlanEdit.Assists(System, Plan.Events[i].Body).Select(m => m.Name).Prepend("").ToList();
        int picked = ConsoleUi.ComboRow("ASSIST".AsSpan(), "AfcPlannerAssist".AsSpan(), moons.IndexOf(now), moons.Select(m => m.Length > 0 ? m : PlannerText.None).ToArray());
        if (picked < 0 || moons[picked] == now)
            return false;
        SetAssist(i, moons[picked], null);
        return true;
    }

    private static void SetAssist(int i, string moon, bool? air)
    {
        MissionPlan next = PlanEdit.SetAssist(System, Plan, i, moon, out int now, air);
        EditAndOpen(next, now, moon.Length > 0 && Plan.Events[i].Hold != null ? "DATE AT " + Plan.Events[i].Body.ToUpperInvariant() + " RELEASED" : "");
    }

    /// <summary>Where a moon goes that was picked while the plan has an orbit about its planet.</summary>
    private static void DrawPlace()
    {
        int orbit = PlanEdit.OrbitOfMoon(System, Plan, _place);
        if (orbit < 0)
        {
            _place = "";
            return;
        }
        ConsoleUi.SectionHead("ADD " + _place.ToUpperInvariant(), "E" + (orbit + 1) + " " + Plan.Events[orbit].Body.ToUpperInvariant() + " ORBIT");
        for (int k = 0; k < PlannerText.PlaceVerbs.Length; k++)
        {
            if (!ConsoleUi.ButtonRow(k == 0 ? "PLACE" : " ", PlannerText.PlaceVerbs[k], "AfcPlannerPlace" + k, PlannerText.PlaceTips[k]))
                continue;
            MissionPlan? next = PlanEdit.PutMoon(System, Plan, orbit, _place, (MoonPlace)k, out string answer);
            _place = "";
            PlannerSession.Set(next, answer);
            ConsoleUi.ShapeChanged = true;
            return;
        }
        if (ConsoleUi.ButtonRow(" ", "CANCEL", "AfcPlannerPlaceNone"))
        {
            _place = "";
            ConsoleUi.ShapeChanged = true;
        }
    }

    /// <summary>A row for each quantity the event can limit: free, set, or bound. Those seldom used stay behind MORE while they are free.</summary>
    private static void DrawLimits(int i, double solved)
    {
        IReadOnlyList<LimitRow> rows = PlanLimits.Rows(System, Plan, i);
        if (rows.Count == 0)
            return;
        ConsoleUi.SectionHead("LIMITS");
        bool hidden = false;
        foreach (LimitRow row in rows)
        {
            LimitSet limits = Plan.Events[i].Limits;
            LimitState state = row.StateOf(limits[row.On]);
            if (state == LimitState.Free && row.On is LimitOn.Lan or LimitOn.TourPe or LimitOn.Speed or LimitOn.Burn)
            {
                hidden = true;
                if (!_more)
                    continue;
            }
            int picked = ConsoleUi.ChoiceRow(row.Name, "AfcPlannerLimit" + row.On, row.States.Select(PlannerText.Limit).ToArray(), row.States.ToList().IndexOf(state), labelTip: PlannerText.LimitTip(row.On.ToString()));
            if (picked >= 0 && row.States[picked] != state)
            {
                Bound? start = row.Start(row.States[picked], limits[row.On], Found(i, row, solved));
                SetLimit(i, row, start, "");
                ConsoleUi.ShapeChanged = true;
                return;
            }
            if (state == LimitState.Free || limits[row.On] is not { } bound)
                continue;
            if (state is LimitState.Set or LimitState.Min or LimitState.Range && bound.Least is { } least && LimitField(i, row, state == LimitState.Set ? "SET" : row.On == LimitOn.Lan ? "FROM" : "MIN", "Least", ref least))
                SetLimit(i, row, state == LimitState.Set ? Bound.At(least) : row.Typed(bound, least, null), "Least");
            else if (state is LimitState.Max or LimitState.Range && bound.Most is { } most && LimitField(i, row, row.On == LimitOn.Lan ? "TO" : "MAX", "Most", ref most))
                SetLimit(i, row, row.Typed(bound, null, most), "Most");
        }
        if (hidden && ConsoleUi.ButtonRow("MORE LIMITS", _more ? "HIDE" : "SHOW", "AfcPlannerMore", PlannerText.MoreTip))
        {
            _more = !_more;
            ConsoleUi.ShapeChanged = true;
        }
    }

    private static void SetLimit(int i, LimitRow row, Bound? bound, string field)
        => PlannerSession.SetEvent(i, Plan.Events[i] with { Limits = Plan.Events[i].Limits.With(row.On, bound) }, field.Length > 0 ? row.Name + field : "");

    private static bool LimitField(int i, LimitRow row, string end, string id, ref double value)
    {
        id = "AfcPlannerLimit" + row.On + id;
        if (row.Unit != "date")
        {
            // Half a number typed would push the other end of a range away.
            double now = value;
            if (!ConsoleUi.InputDoubleDoneRow("  " + end, "##" + id, id + i, ref now, row.Step, row.Step * 10.0, "%.6g"u8, default, row.Unit) || !double.IsFinite(now))
                return false;
            now = Math.Clamp(now, Math.Max(row.Lowest, row.Free?.Least ?? row.Lowest), row.Highest);
            if (now == value)
                return false;
            value = now;
            return true;
        }
        double seconds = FromNow(value);
        if (!ConsoleUi.TimeRow("  " + end + " FROM NOW", id, ref seconds, ""))
            return false;
        value = PlannerFrame.Now + seconds / DayS;
        return true;
    }

    // What the solution has for a quantity, or a plain start without one.
    private static double Found(int i, LimitRow row, double solved)
    {
        if (row.Unit == "date")
            return solved;
        if (Readings().FirstOrDefault(r => r.Event == i && r.Quantity.Name == row.Name) is { } found && double.IsFinite(found.Value))
            return found.Value;
        PlanEvent e = Plan.Events[i];
        return row.On switch
        {
            LimitOn.Pe => e.MinAlt,
            LimitOn.TourPe => Math.Round(e.Pe),
            LimitOn.Inc => i == 0 ? 30.0 : 90.0,
            LimitOn.Stay => Math.Max(1.0, e.Stay),
            LimitOn.Speed => 5.0,
            LimitOn.Burn => 1000.0,
            _ => 0.0,
        };
    }

    // Every quantity of the solution shown. It flies each leg again, so it waits for another solution.
    private static IReadOnlyList<PlanReading> Readings()
    {
        PlanSolution? s = Shown is { Ok: true } ok ? ok : null;
        if (!ReferenceEquals(_readOf, s))
            (_readOf, _read) = (s, s != null ? PlanCheck.Read(System, s) : Array.Empty<PlanReading>());
        return _read;
    }

    private static string Value(double value, string unit) => unit switch
    {
        "date" => When(value),
        "km" => PlannerText.Far(value),
        "km/s" => PlannerText.SpeedKm(value),
        "m/s" => Fmt.DvWhole(value),
        "deg" => Fmt.Deg(value),
        "d" => Fmt.Time(value * DayS),
        _ => value.ToString("0.##", Fmt.Inv) + " " + unit,
    };

    /// <summary>The value of each quantity that can have a limit, why it has it, and what the limit costs.</summary>
    private static void DrawReasons(PlanSolution s, int i)
    {
        var rows = new List<string[]>();
        // Blank for a quantity without a limit, dots while its price is worked out, and two dashes when the plan without the limit was not found.
        string Cost(string name)
        {
            LimitTrial? price = PlannerSession.Prices.FirstOrDefault(t => t.Limit.Event == i && t.Limit.Quantity == name);
            if (price != null)
                return price.Solution.Holds ? PlannerText.Price(s.Dv - price.Solution.Dv) : "--";
            return PlannerSession.Pricing && PlanLimits.Active(System, Plan).Any(l => l.Event == i && l.Quantity == name) ? PlannerText.Working : "";
        }
        foreach (LimitRow row in PlanLimits.Rows(System, Plan, i))
        {
            if (Readings().FirstOrDefault(r => r.Event == i && r.Quantity.Name == row.Name) is not { } reading || !double.IsFinite(reading.Value))
                continue;
            rows.Add(new[] { row.Name, Value(row.On == LimitOn.Lan ? (reading.Value % 360.0 + 360.0) % 360.0 : reading.Value, row.Unit), row.Why(s.Plan.Events[i].Limits[row.On], reading), Cost(row.Name) });
        }
        // The limits of a landing have fields of their own above.
        foreach (string name in new[] { "ENTRY SPEED", "SOLAR TIME", "SUN ELEVATION" })
        {
            if (Readings().FirstOrDefault(r => r.Event == i && r.Quantity.Name == name) is not { } reading || !double.IsFinite(reading.Value) || PlanLimits.Active(System, Plan).All(l => l.Event != i || l.Quantity != name))
                continue;
            double near = 1e-3 * Math.Max(1.0, Math.Abs(reading.Value));
            string state = reading.Least is { } least && reading.Value < least + near ? "AT MIN" : reading.Most is { } most && reading.Value > most - near ? "AT MAX" : "INSIDE";
            rows.Add(new[] { name, name == "SOLAR TIME" ? PlannerText.Hour((reading.Value % 24.0 + 24.0) % 24.0) : Value(reading.Value, reading.Quantity.Unit), state, Cost(name) });
        }
        if (rows.Count == 0)
            return;
        ConsoleUi.SectionHead("QUANTITIES");
        ConsoleUi.ChoiceTable("AfcPlannerReasons", PlannerText.ReasonHeads, rows.ToArray(), -1, headTip: PlannerText.ReasonTip);
    }

    private static bool MoonInTheWay(PlanSolution s) => s.Broken.Count > 0 && s.Broken.All(r => r.Moon.Length > 0);

    /// <summary>The limits that no plan holds together. A click frees one.</summary>
    private static void DrawClash(PlanSolution? s)
    {
        if (s is not { Holds: false } || PlannerSession.Running)
            return;
        bool air = s.Broken.Count > 0 && s.Broken.All(r => r.Quantity.Name == "ENTRY WINDOW");
        if (PlannerSession.Clash is not { } clash)
        {
            if (PlannerSession.Clashing)
                ConsoleUi.MutedWrapped(air ? PlannerText.NoEntryClashing : PlannerText.Clashing);
            return;
        }
        if (s.Ok)
            ConsoleUi.WarningWrapped(air ? PlannerText.NoEntry : MoonInTheWay(s) ? PlannerText.NearestMoonInTheWay : PlannerText.Nearest);
        if (Plan.Events[0].Hold == null && Plan.Events.Any(e => e.Limits[LimitOn.Time]?.Least is { } least && least > Plan.Earliest + Plan.Window))
            ConsoleUi.MutedWrapped(PlannerText.RaiseWindow);
        if (clash.Clash.Count == 0)
            return;
        ConsoleUi.SectionHead("LIMITS CLASH", "CLICK: FREE");
        string Names(LimitTrial t) => string.Join(" + ", t.Also.Prepend(t.Limit).Select(l => "E" + (l.Event + 1) + " " + l.Quantity));
        if (clash.Clash.Any(t => t.Also.Count > 0))
            ConsoleUi.MutedWrapped(PlannerText.MoreThanOne);
        int picked = ConsoleUi.ChoiceTable("AfcPlannerClash", PlannerText.ClashHeads, clash.Clash.Select(t => new[]
        {
            Names(t), t.Value is { } v && double.IsFinite(v.Value) ? Value(v.Value, v.Quantity.Unit) : "--", Fmt.DvWhole(t.Solution.Dv),
        }).ToArray(), -1, headTip: PlannerText.ClashTip);
        if (picked < 0)
            return;
        LimitTrial free = clash.Clash[picked];
        PlannerSession.Set(PlanEdit.Fix(System, free.Drop(Plan)), Names(free) + " FREED");
        ConsoleUi.ShapeChanged = true;
    }

    private static void Edit(MissionPlan plan, string note = "")
    {
        PlannerSession.Set(plan, note);
        ConsoleUi.ShapeChanged = true;
    }

    private static void EditAndOpen(MissionPlan plan, int index, string note = "")
    {
        Edit(plan, note);
        PlannerSession.OpenEvent(Math.Clamp(index, 0, Plan.Last));
    }

    private static void DrawDeparture(PlanEvent e, PlanBody b, double solved)
    {
        DrawLimits(0, solved);
        if (b.Craft)
            return;
        bool ground = PlannerSession.StartsAtCraft && PlannerFrame.OnGround(PlannerSession.Source);
        if (!e.FromSite && PlannerSession.StartsAtCraft && !ground)
        {
            int plane = ConsoleUi.ChoiceRow("ORBIT", "AfcPlannerPlane", PlannerText.Planes, e.Parked != null ? 0 : 1, default, PlannerText.PlaneCards);
            if (plane >= 0 && plane == 0 != (e.Parked != null))
            {
                PlannerSession.SetCraftPlane(plane == 0);
                ConsoleUi.ShapeChanged = true;
                return;
            }
        }
        if (e.Parked is { } parked)
        {
            Row("ALT", Fmt.Orbit(parked.Pe, parked.Ap));
            Row("INC", Fmt.Deg(PlanEdit.InclinationOf(b, parked.Normal)));
        }
        else
            Field(0, "PARK ALT", "##AfcPlannerPark"u8, e.Pe, (x, v) => x with { Pe = v, Ap = v }, 10.0, 0.0, 1e8, "km", "The round orbit the plan leaves from.");
        int start = ConsoleUi.ChoiceRow("START", "AfcPlannerStart", PlannerText.Starts, e.FromSite ? 1 : 0);
        if (start >= 0 && start == 1 != e.FromSite)
        {
            PlannerSession.SetEvent(0, start == 1 ? OnSite(e, b, ground) : e with { FromSite = false, LiftOff = LiftOff.Best, Hold = null });
            ConsoleUi.ShapeChanged = true;
            return;
        }
        if (!e.FromSite && e.Parked != null)
            return;
        if (!e.FromSite)
        {
            if (ground)
                ConsoleUi.MutedWrapped(PlannerText.LaunchFirst);
            Optional(0, "INC", "AfcPlannerIncOn", "##AfcPlannerInc"u8, e.Inc, 30.0, (x, v) => x with { Inc = v }, 1.0, 0.0, 180.0, "deg", "The inclination of the parking orbit. Off: the lowest one that holds the departure direction.");
            return;
        }
        DrawSite(0, e, b);
        int lift = ConsoleUi.ChoiceRow("LIFT-OFF", "AfcPlannerLiftOff", PlannerText.LiftOffs, (int)e.LiftOff, default, PlannerText.LiftOffCards);
        if (lift >= 0 && lift != (int)e.LiftOff)
        {
            var way = (LiftOff)lift;
            // NOW leaves now, whatever the window is.
            Edit(PlanEdit.Fix(System, (way == LiftOff.Now ? Plan with { Earliest = PlannerFrame.Now, Window = Math.Max(1.0, Plan.Earliest + Plan.Window - PlannerFrame.Now) } : Plan)
                .With(0, e with { LiftOff = way, Hold = null, LiftOffAt = way == LiftOff.Time ? PlannerSession.Launch?.Best?.T ?? solved : null })));
            ConsoleUi.ShapeChanged = true;
            return;
        }
        if (e.LiftOff == LiftOff.Time)
        {
            double seconds = FromNow(e.LiftOffAt ?? solved);
            if (ConsoleUi.TimeRow("LIFT-OFF IN", "AfcPlannerLiftOffAt", ref seconds, RouteText.WindowTip))
                PlannerSession.SetEvent(0, e with { LiftOffAt = PlannerFrame.Now + seconds / DayS });
        }
        if (e.LiftOff == LiftOff.Best && !(Plan.Last > 0 && PlanEdit.Place(System, Plan.Events[1].Body).Craft))
            Optional(0, "INC", "AfcPlannerIncOn", "##AfcPlannerInc"u8, e.Inc, Math.Ceiling(Math.Abs(e.Lat)), (x, v) => x with { Inc = v }, 1.0, 0.0, 180.0, "deg", PlannerText.IncTip);
        Field(0, "MIN AZIMUTH", "##AfcPlannerAzMin"u8, e.AzMin, (x, v) => x with { AzMin = v }, 1.0, 0.0, 360.0, "deg");
        Field(0, "MAX AZIMUTH", "##AfcPlannerAzMax"u8, e.AzMax, (x, v) => x with { AzMax = v }, 1.0, 0.0, 360.0, "deg");
    }

    // Where the craft stands, else the first site known there.
    private static PlanEvent OnSite(PlanEvent e, PlanBody b, bool ground)
    {
        e = e with { FromSite = true, LiftOff = LiftOff.Best, Hold = null, Parked = null, Ap = e.Pe, Inc = null };
        if (ground)
            return AtCraft(e);
        return e.Site.Length == 0 && e.Lat == 0.0 && e.Lon == 0.0 && LandingSiteRegistry.On(Universe.CurrentSystem?.Get(b.Name) as IParentBody) is { Count: > 0 } sites
            ? e with { Site = sites[0].Name, Lat = sites[0].LatDeg, Lon = sites[0].LonDeg } : e;
    }

    private static PlanEvent AtCraft(PlanEvent e) => PlannerFrame.Start(System, PlannerSession.Source) is { FromSite: true } at ? e with { Site = at.Site, Lat = at.Lat, Lon = at.Lon } : e;

    private static void DrawSite(int i, PlanEvent e, PlanBody b)
    {
        IReadOnlyList<LandingSite> sites = LandingSiteRegistry.On(Universe.CurrentSystem?.Get(b.Name) as IParentBody);
        bool craft = i == 0 && PlannerSession.StartsAtCraft && PlannerFrame.OnGround(PlannerSession.Source);
        if (sites.Count > 0 || craft)
        {
            var names = new List<string>();
            if (craft)
                names.Add(PlanEvent.CraftSite);
            names.Add(PlannerText.Custom);
            int custom = names.Count - 1;
            names.AddRange(sites.Select(x => x.Name));
            int now = names.IndexOf(e.Site) is >= 0 and var known ? known : custom;
            int picked = ConsoleUi.ComboRow("SITE".AsSpan(), "AfcPlannerSite".AsSpan(), now, names);
            if (picked == now)
                picked = -1;
            if (craft && picked == 0)
                PlannerSession.SetEvent(i, AtCraft(e));
            else if (picked == custom)
                PlannerSession.SetEvent(i, e with { Site = "" });
            else if (picked > custom)
                PlannerSession.SetEvent(i, e with { Site = names[picked], Lat = sites[picked - custom - 1].LatDeg, Lon = sites[picked - custom - 1].LonDeg });
        }
        Field(i, "LATITUDE", "##AfcPlannerLat"u8, e.Lat, (x, v) => x with { Lat = v, Site = "" }, 0.1, -90.0, 90.0, "deg N");
        Field(i, "LONGITUDE", "##AfcPlannerLon"u8, e.Lon, (x, v) => x with { Lon = v, Site = "" }, 0.1, -180.0, 360.0, "deg E");
    }

    /// <summary>What the craft bears in the air, or the entry angles as typed.</summary>
    private static void DrawEntryInputs(int i, PlanEvent e, PlanBody b)
    {
        ConsoleUi.SectionHead("ENTRY");
        if (e.Then == Outcome.Ground)
        {
            int own = ConsoleUi.ChoiceRow("ANGLE", "AfcPlannerAngles", PlannerText.EntryAngles, e.SetAngles ? 1 : 0, default, PlannerText.EntryAngleCards);
            if (own >= 0 && own == 1 != e.SetAngles)
            {
                PlannerSession.SetEvent(i, e with { SetAngles = own == 1 });
                ConsoleUi.ShapeChanged = true;
                return;
            }
        }
        if (e.Ship is not { } ship || (e.SetAngles && e.Then == Outcome.Ground))
        {
            if (!e.FromOrbit)
                Field(i, "FPA", "##AfcPlannerFpa"u8, e.Fpa, (x, v) => x with { Fpa = v }, 0.5, 0.5, 80.0, "deg", "Flight path angle at the top of the air.");
            Field(i, "MAX FPA", "##AfcPlannerFpaMax"u8, e.FpaMax, (x, v) => x with { FpaMax = v }, 0.5, 0.5, 80.0, "deg");
            return;
        }
        if (PlannerEntry.Assumed(e))
            ConsoleUi.WarningWrapped(PlannerText.AssumedNote);
        double ld = ship.LiftToDrag, mass = ship.Ballistic, load = ship.MaxG, heat = ship.MaxHeat;
        if (Number("L/D", "##AfcPlannerShipLd"u8, ref ld, 0.05, 0.0, 5.0, "", "Lift over drag in the entry attitude, at high speed.")
            | Number("MASS / DRAG AREA", "##AfcPlannerShipB"u8, ref mass, 10.0, 1.0, 100000.0, "kg/m2")
            | Number("MAX LOAD", "##AfcPlannerShipG"u8, ref load, 0.5, 0.5, 100.0, "g")
            | Number("MAX HEATING", "##AfcPlannerShipHeat"u8, ref heat, 50.0, 0.0, 100000.0, "kW/m2", PlannerText.MaxHeatTip))
            PlannerEntry.Use(ship with { Ballistic = mass, LiftToDrag = ld, MaxG = load, MaxHeat = heat });
        if (PlannerSession.Source is { } craft && ConsoleUi.ButtonRow("CRAFT", PlannerEntry.Running ? PlannerText.Measuring : PlannerText.Measure, "AfcPlannerMeasure", PlannerText.MeasureTip) && !PlannerEntry.Running)
            PlannerEntry.Measure(craft, b.Name);
        if (PlannerEntry.Status.Length > 0 && !(PlannerEntry.Assumed(e) && PlannerEntry.Status.StartsWith("MEASURED", StringComparison.Ordinal)))
            ConsoleUi.MutedWrapped(PlannerEntry.Status);
    }

    /// <summary>The angles the craft can enter at, and the one planned.</summary>
    private static void EntryRows(PlanEvent e, PlanBody b, Landing land, double fpa)
    {
        double speed = land.EntrySpeed;
        if (b.Air == null || e.SetAngles || e.Ship is not { } ship || !(speed > 0.0))
            return;
        EntryAngles a = b.Air.For(ship).At(speed);
        if (!a.Ok)
        {
            ConsoleUi.WarningWrapped(PlannerText.NoWindow(speed, ship.MaxG));
            return;
        }
        Row("ENTRY WINDOW", PlannerText.Window(a.Shallow, a.Steep), fpa >= a.Shallow && fpa <= a.Steep ? PlanVerdict.None : PlanVerdict.Bad);
        Row("PE OF WINDOW", PlannerText.Window(b.Air.For(ship).PeOf(speed, a.Steep) - b.Radius, b.Air.For(ship).PeOf(speed, a.Shallow) - b.Radius, "km"));
    }

    private static void DrawLandingInputs(int i, PlanEvent e, PlanBody b)
    {
        int via = ConsoleUi.ChoiceRow("VIA", "AfcPlannerLandVia", PlannerText.LandVias, e.FromOrbit ? 1 : 0, new[] { PlannerText.NoDirectLanding(b.Name, b.LandsFromOrbit, b.EntryAlt > 0.0) }, PlannerText.LandViaCards);
        if (via >= 0 && via == 1 != e.FromOrbit)
        {
            // The site, the light and the entry limits stay.
            Edit(PlanEdit.Fix(System, Plan.With(i, e with { Means = via == 1 ? Means.Engine : Means.Air })));
            return;
        }
        ConsoleUi.SectionHead("SITE");
        DrawSite(i, e, b);
        if (!e.FromOrbit)
        {
            Field(i, "MAX ENTRY SPEED", "##AfcPlannerEntryV"u8, e.EntryVMax, (x, v) => x with { EntryVMax = v }, 0.1, 0.1, 200.0, "km/s");
        }
        else
        {
            ConsoleUi.SectionHead("PASS OVER THE SITE", "AFTER CAPTURE");
            Field(i, "NO EARLIER THAN", "##AfcPlannerPassMin"u8, e.PassMin, (x, v) => x with { PassMin = v }, 1.0, 0.0, 5000.0, "h");
            Field(i, "NO LATER THAN", "##AfcPlannerPassMax"u8, e.PassMax, (x, v) => x with { PassMax = v }, 1.0, 0.0, 5000.0, "h");
            ConsoleUi.SectionHead("CAPTURE ORBIT");
            Field(i, "PE ALT", "##AfcPlannerPe"u8, e.Pe, (x, v) => x with { Pe = v }, 10.0, 0.0, 1e8, "km");
            Field(i, "AP ALT", "##AfcPlannerAp"u8, e.Ap, (x, v) => x with { Ap = v }, 100.0, 0.0, 1e9, "km");
        }
        if (b.EntryAlt > 0.0)
            DrawEntryInputs(i, e, b);
        ConsoleUi.SectionHead("LIGHT AT THE SITE");
        int light = ConsoleUi.ChoiceRow("LIMIT", "AfcPlannerLight", PlannerText.Lights, (int)e.Light, default, PlannerText.LightCards);
        if (light >= 0 && light != (int)e.Light)
        {
            PlannerSession.SetEvent(i, e with { Light = (LightLimit)light });
            ConsoleUi.ShapeChanged = true;
            return;
        }
        if (e.Light == LightLimit.Off)
            return;
        Field(i, "SOLAR TIME FROM", "##AfcPlannerLstFrom"u8, e.LstFrom, (x, v) => x with { LstFrom = v }, 0.5, 0.0, 24.0, "h");
        Field(i, "SOLAR TIME TO", "##AfcPlannerLstTo"u8, e.LstTo, (x, v) => x with { LstTo = v }, 0.5, 0.0, 24.0, "h");
        Field(i, "MIN SUN ELEVATION", "##AfcPlannerSunEl"u8, e.SunElMin, (x, v) => x with { SunElMin = v }, 1.0, -90.0, 90.0, "deg");
        if (e.Light == LightLimit.Prefer)
            Field(i, "MOST DV", "##AfcPlannerLightDv"u8, e.LightDv, (x, v) => x with { LightDv = v }, 10.0, 0.0, 10000.0, "m/s", "The DV that light at the site is worth.");
    }

    #endregion

    #region Event results

    private static void DrawEventResults(PlanSolution s, int i)
    {
        PlanEvent e = Plan.Events[i];
        PlanBody b = System[e.Body];
        PlanStop at = s.Stops[i];
        bool last = i == Plan.Last;
        (PlanVerdict tone, string status) = PlanStatus.Of(System, s, i, PlannerSession.Launch, PlannerSession.Breaches);
        ConsoleUi.SectionHead("SOLUTION", When(at.T));
        if (tone is PlanVerdict.Bad or PlanVerdict.Warn)
            Row("STATUS", status, tone);
        // Other rows of the event warn of these themselves. The one for the inclination needs an arrival from the star, and an orbit the solver did not pick.
        bool ownInc = at.Orbit == null && PlanStatus.LeastInclination(System, s, i) != null;
        foreach (PlanReading r in PlannerSession.Breaches.Where(r => r.Event == i && r.Quantity.Name is not ("TIME AFTER BRAKING" or "ENTRY WINDOW") && !(ownInc && r.Quantity.Name == "INC") && double.IsFinite(r.Value)))
            ConsoleUi.WarningWrapped(r.Moon.Length > 0 ? PlannerText.OtherMoon(r.Moon, s.Stops[i].T - r.At) : r.Quantity.Unit == "date" ? PlannerText.OffDate(r.Quantity.Name, r.Value - r.Limit) : PlannerText.OffLimit(r.Quantity.Name, r.Value, r.Limit, r.Quantity.Unit));
        if (PlannerSession.Breaches.Any(r => r.Event == i))
            DrawClash(s);
        Row(i == 0 ? "DEPARTURE DV" : "DV", Fmt.DvWhole(at.Dv));
        if (PlannerSession.Before is { } before && before.Stops.Count == s.Stops.Count)
        {
            double days = at.T - before.Stops[i].T, dv = at.Dv - before.Stops[i].Dv;
            if (Math.Abs(days) >= 1.0 || Math.Abs(dv) >= 1.0)
                Row("LAST EDIT", PlannerText.Signed(days, "F0", " d, ") + PlannerText.Signed(dv, "F0", " m/s"));
        }
        PlanLeg? into = i > 0 ? s.Legs[i - 1] : null, away = last ? null : s.Legs[i];

        if (i == 0)
            DrawDepartureResults(s, e, b, at, away!);
        else if (at.Land is { } land)
            DrawLandingResults(i, e, b, land, tone);
        else if (e.Then == Outcome.Craft && at.Meet is { } meet)
            DrawMeeting(i, e, b, at, meet, last);
        else if (e.Then == Outcome.PassOn)
        {
            if (into?.Arriving is { } vIn)
                Row("V INF IN", PlannerText.SpeedKm(vIn.Length));
            if (away?.Leaving is { } vOut)
                Row("V INF OUT", PlannerText.SpeedKm(vOut.Length));
            if (!last && !b.Craft)
            {
                Row("PE ALT", Fmt.Km(at.PeRadius - b.Radius));
                Row("TURN", Fmt.Deg(at.TurnDeg));
                if (at.WindowKm is { } window)
                {
                    Row("PE WINDOW", Fmt.Km(window));
                    if (!(window > 0.0))
                        ConsoleUi.WarningWrapped(PlannerText.NoAirWay(into?.Arriving?.Length ?? 0.0, away?.Leaving?.Length ?? 0.0, e.Ship?.MaxG ?? 0.0));
                    else if (at.ShortDv > 1.0)
                        Row("BURN AFTER PASS", Fmt.DvWhole(at.ShortDv));
                }
                else if (at.ShortDv > 1.0)
                    ConsoleUi.WarningWrapped(PlannerText.TurnShort(at.ShortDv));
            }
        }
        else
            DrawCapture(s, i, e, b, at, into!);
        if (PlanHeat.Of(System, s, i) is { } heat)
        {
            bool high = PlanHeat.High(System, s, i);
            Row("PEAK HEATING", PlannerText.Heat(heat), high ? PlanVerdict.Warn : PlanVerdict.None);
            if (high)
                ConsoleUi.WarningWrapped(PlannerText.HeatHigh(heat, s.Plan.Events[i].Ship!.Value.MaxHeat));
        }
        // The ASSIST table has the moons already.
        DrawSavings(PlannerSession.Savings.Where(x => x.Event == i && (x.By == e.Body || !PlanEdit.TakesAssist(System, Plan, i))).ToArray());

        if (i > 0 && at.DepartAt is { } leaves)
        {
            ConsoleUi.SectionHead("DEPARTURE", When(leaves));
            Row("DV", Fmt.DvWhole(at.DepartDv ?? 0.0));
            Row(at.BrakeDays is > 0.0 ? "STAY WITH BRAKING" : "STAY", Fmt.Time((leaves - at.T) * DayS));
            if (at.Revs is { } revs)
            {
                Row("PHASING", revs + " REV");
                if (revs > 0)
                {
                    Row("PHASING ORBIT", Fmt.Orbit(at.PhasePe, at.PhaseAp));
                    Row("AP TRIM DV", Fmt.DvWhole(at.PhaseDv));
                    Row("PLANE, PE RAISE DV", Fmt.DvWhole(at.PlaneDv));
                }
                Row("TRANSFER DV", Fmt.DvWhole(at.TransferDv));
            }
            if (at.BrakeDays > leaves - at.T)
                ConsoleUi.WarningWrapped(PlannerText.StayShort("BRAKING", at.BrakeDays.Value));
        }
        DrawReasons(s, i);
        if (i == 0 && !_porkchop && !PlannerSession.StartsAtCraft)
            ConsoleUi.MutedWrapped(PlannerText.PlanOnly);
    }

    private static void DrawDepartureResults(PlanSolution s, PlanEvent e, PlanBody b, PlanStop at, PlanLeg away)
    {
        if (PlannerBurns.LongDeparture(PlannerSession.Source, s) is { } burn)
        {
            Row("BURN TIME", Fmt.Time(burn.Seconds));
            if (burn.Dv > 1.0)
                Row(PlannerText.LongBurn, PlannerText.Signed(burn.Dv, "F0", " m/s"));
        }
        if (away.Leaving is { } leaving)
        {
            Row("V INF", PlannerText.SpeedKm(leaving.Length));
            Row("C3", (leaving.Length * leaving.Length).ToString("F2", Fmt.Inv) + " km2/s2");
            if (PlanStatus.LeastInclination(System, s, 0) is { } least)
            {
                Row("DECLINATION", Fmt.Deg(PlanMath.Asin(b.ToBody(leaving).Unit().Z) / PlanMath.Deg));
                if (!e.FromSite && e.Inc is { } inc && least > Math.Min(inc, 180.0 - inc) + 0.05)
                    ConsoleUi.WarningWrapped(PlannerText.LowInc(least));
            }
            if (e.Parked is { } own)
            {
                double tilt = Math.Abs(PlanMath.Asin(V3.Dot(leaving.Unit(), own.Normal))) / PlanMath.Deg;
                Row("OFF ORBIT PLANE", Fmt.Deg(tilt), tilt > RouteText.PlaneOffLimitDeg ? PlanVerdict.Warn : PlanVerdict.None);
                Row("PLANE DV", Fmt.DvWhole(Math.Max(0.0, at.Dv - PlanCosts.BurnFromOrbit(b, leaving.Length, own.Pe, own.Ap))));
            }
            // The delta-v takes a burn in the plane of the orbit, so an orbit out of that plane costs more.
            else if (!e.FromSite && !b.Craft && PlannerSession.StartsAtCraft && !PlannerFrame.OnGround(PlannerSession.Source) && PlannerSession.Source?.Orbit is { } orbit)
            {
                V3 to = b.ToBody(leaving);
                var r = orbit.StateVectors.PositionCci;
                var v = orbit.StateVectors.VelocityCci;
                double off = DepartureAim.OffPlaneDeg(Vector.Cross(new Vector(r.X, r.Y, r.Z), new Vector(v.X, v.Y, v.Z)), new Vector(to.X, to.Y, to.Z));
                bool wide = off > RouteText.PlaneOffLimitDeg;
                Row("OFF ORBIT PLANE", Fmt.Deg(off), wide ? PlanVerdict.Warn : PlanVerdict.None);
                if (wide)
                    ConsoleUi.AdviceWrapped(RouteText.PlaneOff);
            }
        }
        else
        {
            Row("TRANSFER AP", away.Apoapsis() is var ap && ap < 1e8 ? Fmt.Km(ap - b.Radius) : "ESCAPE");
            Row("FLIGHT TIME", Fmt.Time(away.Days * DayS));
        }
        if (!e.FromSite || PlannerSession.Launch is not { } launch)
            return;
        ConsoleUi.SectionHead("LAUNCH", launch.Best is { } first ? When(first.T) : "");
        if (launch.Best is not { } best)
            ConsoleUi.WarningWrapped(PlannerText.NoLiftOff);
        else
        {
            Row("AZIMUTH", Fmt.Deg(best.AzimuthDeg), best.InLimits ? PlanVerdict.None : PlanVerdict.Bad);
            Row("INC", Fmt.Deg(best.IncDeg));
            if (launch.Aim is { } to)
            {
                (double least, double most) = PlanLaunch.Inclinations(e.Lat, to);
                Row("INC RANGE", PlannerText.IncRange(least, most));
            }
            Row("LAN", Fmt.Deg(best.LanDeg));
            Row("ROTATION LOSS", Fmt.DvWhole(best.RotationLoss));
            if (launch.ToCraftPlane)
            {
                Row("OFF TARGET PLANE", Fmt.Deg(best.OffPlaneDeg), best.OffPlaneDeg > 0.5 ? PlanVerdict.Warn : PlanVerdict.None);
                Row("PLANE CHANGE DV", Fmt.DvWhole(best.OffPlaneDv));
                if (best.OffPlaneDeg > 0.5)
                    ConsoleUi.WarningWrapped(PlannerText.OutOfPlane);
            }
            else
                Row("BURN AFTER LIFT-OFF", Fmt.Time((best.BurnAt - best.T) * DayS));
        }
        string[][] rows = launch.Options.Select(o => new[] { When(o.T), o.AzimuthDeg.ToString("F0", Fmt.Inv), o.IncDeg.ToString("F1", Fmt.Inv), Fmt.DvWhole(o.RotationLoss + o.OffPlaneDv) }).ToArray();
        int active = launch.Best == null ? -1 : launch.Options.ToList().FindIndex(o => Math.Abs(o.T - launch.Best.T) < 2.0 / 1440.0);
        int picked = ConsoleUi.ChoiceTable("AfcPlannerLiftOffs", PlannerText.LiftOffHeads, rows, active, dim: launch.Options.Select(o => !o.InLimits).ToArray(), radio: true);
        if (picked >= 0 && picked != active && launch.Options[picked].InLimits)
            PlannerSession.SetEvent(0, Plan.Events[0] with { LiftOff = LiftOff.Time, LiftOffAt = launch.Options[picked].T });
    }

    private static void DrawCapture(PlanSolution s, int i, PlanEvent e, PlanBody b, PlanStop at, PlanLeg into)
    {
        if (into.Arriving is { } v)
            Row(b.Craft ? "RELATIVE SPEED" : "V INF", PlannerText.SpeedKm(v.Length));
        if (at.Direct)
        {
            Row("PATH", "DIRECT TO " + Plan.Events[i + 1].Body.ToUpperInvariant());
            return;
        }
        DrawAssists(s, i);
        if (at.CaptureDv is { } capture)
        {
            if (into.Arriving is { } fast && Aerocapture.Of(b, at.Flown(e), fast.Length) is { } air)
            {
                Row("ENTRY SPEED", PlannerText.SpeedKm(air.Speed));
                if (!air.Ok)
                    ConsoleUi.WarningWrapped(PlannerText.NoWindow(air.Speed, e.Ship?.MaxG ?? 0.0));
                Row("PE OF PASS", Fmt.Km(air.Pe));
                Row("PE OF WINDOW", PlannerText.Window(air.PeLow, air.PeHigh, "km"));
            }
            Row("CAPTURE DV", Fmt.DvWhole(capture));
            Row("PE RAISE DV", Fmt.DvWhole(at.RaiseDv ?? 0.0));
            Row("BRAKING TIME", Fmt.Time((at.BrakeDays ?? 0.0) * DayS));
        }
        else if (at.ArriveDv is { } arrive)
            Row(b.Craft ? "RENDEZVOUS DV" : "CAPTURE DV", Fmt.DvWhole(arrive));
        if (b.Craft)
            return;
        if (into.Centre == null && at.Orbit is { } picked)
        {
            if (!e.Lowers)
                Row("CAPTURE ORBIT", Fmt.Orbit(picked.Pe, picked.Ap));
            if (b.Sphere > 0.0 && Math.Max(e.Lowers ? e.Ap : picked.Ap, 0.0) + b.Radius > b.Sphere)
                ConsoleUi.WarningWrapped("AP OUTSIDE THE SPHERE OF INFLUENCE (" + Fmt.Km(b.Sphere - b.Radius).ToUpperInvariant() + " ALT).");
            Row("INC", Fmt.Deg(PlanMath.Acos(b.ToBody(picked.Normal).Z) / PlanMath.Deg));
            return;
        }
        if (b.Sphere > 0.0 && e.Ap + b.Radius > b.Sphere)
            ConsoleUi.WarningWrapped("AP OUTSIDE THE SPHERE OF INFLUENCE (" + Fmt.Km(b.Sphere - b.Radius).ToUpperInvariant() + " ALT).");
        if (PlanStatus.LeastInclination(System, s, i) is not { } least)
            return;
        double inc = e.Inc is { } want ? Math.Max(least, Math.Min(180.0 - least, want)) : least;
        bool off = e.Inc is { } asked && Math.Abs(asked - inc) > 0.05;
        Row("INC", Fmt.Deg(inc), off ? PlanVerdict.Warn : PlanVerdict.None);
        if (off)
            ConsoleUi.WarningWrapped(PlannerText.LowInc(least));
    }

    /// <summary>What a pass through air would save, for the plan or for one event of it.</summary>
    private static void DrawSavings(IReadOnlyList<AirSaving> savings)
    {
        if (savings.Count == 0)
            return;
        ConsoleUi.SectionHead(PlannerText.AirSaves, "WHOLE PLAN");
        int picked = ConsoleUi.ChoiceTable("AfcPlannerSavings", PlannerText.AirHeads, savings.Select(x => new[]
        {
            PlannerText.AirAt(PlannerText.Page(2 * x.Event + 1, x.By), x.By, x.By == Plan.Events[x.Event].Body ? "" : "E" + (x.Event + 1)), Fmt.DvWhole(x.Solution.Dv), PlannerText.Price(x.Saves),
            PlannerText.AirStatus(x.Warning, x.Plan.Events.Any(PlannerEntry.Assumed)),
        }).ToArray(), -1, headTip: PlannerText.AirTip);
        if (picked < 0)
            return;
        AirSaving use = savings[picked];
        PlanEvent now = Plan.Events[use.Event];
        bool released = now.Hold != null && !use.Plan.Events.Any(x => x.Body == now.Body && x.Hold == now.Hold);
        int at = use.Plan.Events.ToList().FindLastIndex(x => x.Means == Means.Air && x.Body == use.By);
        bool onEvent = PlannerSession.EventOfPage >= 0;
        PlannerSession.SetSolved(use.Solution, released ? "DATE AT " + now.Body.ToUpperInvariant() + " RELEASED" : "");
        ConsoleUi.ShapeChanged = true;
        if (onEvent)
            PlannerSession.OpenEvent(Math.Clamp(at, 0, Plan.Last));
    }

    // What the whole plan costs with each moon on the way in.
    private static void DrawAssists(PlanSolution s, int i)
    {
        PlannerTrade[] ways = PlannerSession.Trades.Where(t => t.Plan != null && t.Event == i).ToArray();
        if (ways.Length < 2)
            return;
        string now = PlanEdit.AssistOf(System, Plan, i);
        bool byAir = now.Length > 0 && Plan.Events[i - 1].Means == Means.Air;
        double none = ways[0].Solution is { Holds: true } plain ? plain.Dv : double.NaN;
        ConsoleUi.SectionHead("ASSIST", "WHOLE PLAN");
        int picked = ConsoleUi.ChoiceTable("AfcPlannerAssists", PlannerText.AssistHeads, ways.Select(t => new[]
        {
            t.Name, t.Solution == null ? "..." : t.Solution.Holds ? Fmt.DvWhole(t.Solution.Dv) : "NO GO", t.Solution is { Holds: true } x && double.IsFinite(none) && t.Moon.Length > 0 ? PlannerText.Price(none - x.Dv) : "",
        }).ToArray(), Array.FindIndex(ways, t => t.Moon == now && t.Air == byAir), headTip: PlannerText.AssistTableTip, dim: ways.Select(t => t.Solution is not { Holds: true }).ToArray(), radio: true);
        if (picked >= 0 && ways[picked].Solution is { Holds: true } && (ways[picked].Moon != now || ways[picked].Air != byAir))
            SetAssist(i, ways[picked].Moon, ways[picked].Air);
    }

    private static void DrawMeeting(int i, PlanEvent e, PlanBody b, PlanStop at, Meeting m, bool last)
    {
        Row("RENDEZVOUS", When(at.T + m.T));
        if (!m.FromMoon)
            Row("V INF", PlannerText.SpeedKm(m.Arrival.Length));
        Row("OFF TARGET PLANE", Fmt.Deg(m.OffPlaneDeg));
        Row("PLANE CHANGE", Fmt.Deg(m.TurnDeg));
        if (!m.AtNode)
            Row("TRANSFER AP", Fmt.Km(m.ApRadius - b.Radius));
        Row("CAPTURE DV", Fmt.DvWhole(m.CaptureDv));
        Row(m.AtNode ? "PLANE DV AT NODE" : "PLANE DV AT AP", Fmt.DvWhole(m.PlaneDv));
        Row(m.AtNode ? "PHASING DV" : "CIRCULAR DV", Fmt.DvWhole(m.CircleDv));
        if (!last && at.DepartAt < at.T + m.T)
            ConsoleUi.WarningWrapped(PlannerText.StayShort("RENDEZVOUS", m.T));
        if (m.Options.Count < 2)
            return;
        ConsoleUi.SectionHead("OPTIONS");
        int picked = ConsoleUi.ChoiceTable("AfcPlannerMeetings", PlannerText.RdvHeads,
            m.Options.Select(o => new[] { Fmt.Time(o.T * DayS), Fmt.Km(o.ApRadius - b.Radius), Fmt.DvWhole(o.Dv) }).ToArray(), m.Picked, radio: true);
        if (picked >= 0 && picked != m.Picked)
            PlannerSession.SetEvent(i, e with { RdvWanted = m.Options[picked].T * 24.0 });
    }

    private static void DrawLandingResults(int i, PlanEvent e, PlanBody b, Landing land, PlanVerdict tone)
    {
        if (land.NoPass)
            ConsoleUi.WarningWrapped(PlannerText.NoPass(e.PassMin, e.PassMax));
        else if (!land.Ok)
            ConsoleUi.WarningWrapped(land.Mode == LandingMode.Return ? PlannerText.Missed(land.MissDeg * PlanMath.Deg * b.Radius) : PlannerText.OutOfReach(land.FpaNeeded, land.Angles.To));
        else if (land.TooFast && land.EntrySpeed > e.EntryVMax)
            ConsoleUi.WarningWrapped(PlannerText.TooFast(land.EntrySpeed, e.EntryVMax));
        else if (!land.Lit)
            ConsoleUi.WarningWrapped(PlannerText.Dark(land.Site!.Lst, land.Site.SunEl));

        if (!land.FromMoon)
            Row("V INF", PlannerText.SpeedKm(land.Arrival.Length));
        if (land.Site is { } site)
        {
            Row("SOLAR TIME", PlannerText.Hour(site.Lst), land.Lit ? PlanVerdict.None : tone);
            Row("SUN ELEVATION", PlannerText.Signed(site.SunEl, "F1", " deg"));
        }
        if (land.Orbit is { } o)
        {
            PassOption p = o.Pass;
            Row("CAPTURE", When(o.CaptureAt));
            Row("DEORBIT BURN", When(o.DeorbitAt));
            Row("SITE PASS", When(o.PassAt) + ", REV " + p.Rev);
            Row("ORBIT PERIOD", Fmt.Time(o.Period * DayS));
            Row("INC", Fmt.Deg(p.IncDeg));
            Row("FPA", Fmt.Deg(-p.Fpa));
            Row("CAPTURE DV", Fmt.DvWhole(land.CaptureDv));
            Row("DEORBIT DV", Fmt.DvWhole(p.DeorbitDv));
            if (p.BrakeDv > 0.0)
                Row("BRAKING DV", Fmt.DvWhole(p.BrakeDv));
            if (Math.Abs(p.Shift) > 0.0007)
                Row("ARRIVAL MOVED", PlannerText.Signed(p.Shift * 24.0, "F1", " h, ") + Fmt.Dv(p.ShiftDv));
            ConsoleUi.SectionHead("PASSES");
            int picked = ConsoleUi.ChoiceTable("AfcPlannerPasses", PlannerText.PassHeads, o.Options.Select(x => new[]
            {
                Fmt.Time(x.After * DayS), x.IncDeg.ToString("F1", Fmt.Inv), PlannerText.Hour(x.Lst), PlannerText.Signed(x.SunEl, "F0", ""), Fmt.DvWhole(land.CaptureDv + x.Dv),
            }).ToArray(), 0, headTip: "A pick narrows the pass window to that pass.", dim: o.Options.Select(x => x.Violation > 1e-6).ToArray(), radio: true);
            if (picked > 0)
                PlannerSession.SetEvent(i, e with { PassMin = Math.Max(0.0, Math.Round(o.Options[picked].After * 24.0 - 0.5, 1)), PassMax = Math.Round(o.Options[picked].After * 24.0 + 0.5, 1) });
            if (o.Later.Count > 0)
            {
                ConsoleUi.SectionHead("NEXT PASSES", "SAME ORBIT");
                ConsoleUi.ChoiceTable("AfcPlannerLater", PlannerText.LaterHeads,
                    o.Later.Select(x => new[] { Fmt.Time(x.After * DayS), Fmt.Km(x.OffKm), PlannerText.Hour(x.Lst), PlannerText.Signed(x.SunEl, "F0", "") }).ToArray(), -1);
            }
        }
        else if (land.Ok)
        {
            Row("ENTRY SPEED", PlannerText.SpeedKm(land.EntrySpeed), land.TooFast ? PlanVerdict.Bad : PlanVerdict.None);
            Row("ENTRY FPA", Fmt.Deg(-(land.Site?.Fpa ?? 0.0)));
            EntryRows(e, b, land, land.Site?.Fpa ?? 0.0);
            Row("APPROACH INC", Fmt.Deg(land.IncDeg));
            if (Math.Abs(land.Shift) > 0.0007)
                Row("ARRIVAL MOVED", PlannerText.Signed(land.Shift * 24.0, "F1", " h, ") + Fmt.Dv(land.ShiftDv));
        }

        List<PlannerTrade> trades = PlannerSession.Trades.Where(t => t.Plan == null).ToList();
        if (trades.Count == 0)
            return;
        // Light that is only preferred has no row of its own, so the plan as it is stands first.
        if (e.Light == LightLimit.Prefer)
            trades.Insert(0, new PlannerTrade((e.FromOrbit ? "VIA ORBIT" : "DIRECT") + ", LIGHT PREF", e.FromOrbit, LightLimit.Prefer, Shown));
        ConsoleUi.SectionHead("OTHER WAYS", "WHOLE PLAN");
        static bool Works(PlannerTrade t) => t.Solution is { Holds: true } s && s.Stops[^1].Land is { Ok: true, TooFast: false } l && (l.Lit || t.Light != LightLimit.Require);
        string[][] rows = trades.Select(t => new[] { t.Name, t.Solution == null ? "..." : Works(t) ? Fmt.DvWhole(t.Solution.Dv) : "NO GO", Works(t) ? PlannerText.Hour(t.Solution!.Stops[^1].Land!.Site!.Lst) : "" }).ToArray();
        int now = trades.FindIndex(t => t.FromOrbit == e.FromOrbit && t.Light == e.Light);
        int trade = ConsoleUi.ChoiceTable("AfcPlannerTrades", PlannerText.TradeHeads, rows, now, dim: trades.Select(t => !Works(t)).ToArray(), radio: true);
        if (trade >= 0 && trade != now && Works(trades[trade]))
        {
            PlannerSession.SetEvent(i, e with { Means = trades[trade].FromOrbit ? Means.Engine : Means.Air, Light = trades[trade].Light });
            ConsoleUi.ShapeChanged = true;
        }
    }

    #endregion

    #region Picture

    private static void DrawPicture(in PageContext ctx, int e, int leg)
    {
        PlanSolution? s = Shown is { Ok: true } ok ? ok : null;
        if (PlannerMap.Active)
        {
            // The map stands in place of the picture, and only the porkchop still needs one.
            if (e == 0 && s?.Chart is { Rows: > 1, Columns: > 1 } map)
            {
                ConsoleUi.SectionHead("PORKCHOP");
                DrawPorkchop(in ctx, map, s);
            }
            else if (e < 0 && leg < 0)
            {
                CentreRow(s);
                ConsoleUi.MutedWrapped(PlannerText.MapClick);
            }
            else if (e >= 0 && s != null && Plan.Events[e].Then == Outcome.Ground)
                ConsoleUi.MutedWrapped(PlannerText.GroundClick);
            return;
        }
        if (e >= 0 && s == null)
        {
            Picture.EmptyState(PlannerSession.Running && Plan.Last > 0 ? "SOLVING" : Plan.Last == 0 ? PlannerText.Empty : "NO SOLUTION");
            return;
        }
        if (e == 0 && s!.Chart is { Rows: > 1, Columns: > 1 } chart)
        {
            int view = ConsoleUi.ChoiceRow("PICTURE", "AfcPlannerPicture", new[] { "ORBIT", "PORKCHOP" }, _porkchop ? 1 : 0);
            if (view >= 0)
                _porkchop = view == 1;
            if (_porkchop)
            {
                DrawPorkchop(in ctx, chart, s);
                return;
            }
        }

        if (e < 0 && leg < 0)
            CentreRow(s);
        PlanBody? centre = e < 0 ? CentreOf(s, leg) : null;
        string view2 = e >= 0 ? "E" + e + Plan.Events[e].Body : "MAP" + (centre?.Name ?? "");
        string key = view2 + "/" + leg;
        Vehicle? source = PlannerSession.Source is { IsDisposed: false } own ? own : null;
        CraftBurn? burn = PlannerBurns.Drawn(source);
        if (_scene == null || _sceneOf != (PlannerSession.Version, key, burn))
        {
            _scene = e >= 0 ? PlanScene.Event(System, s!, e, PlannerSession.Launch, burn) : PlanScene.Map(System, Plan, s, centre, leg, PlannerSession.Launch, burn);
            _sceneOf = (PlannerSession.Version, key, burn);
        }
        bool landing = e >= 0 && Plan.Events[e].Then == Outcome.Ground;
        PlannerClick click = PlannerPicture.Draw(_scene, view2, ctx.PictureHeight, Head(s, e, leg, centre), landing ? PlannerText.SiteHint : e >= 0 ? PlannerText.GlobeHint : PlannerText.MapHint, CraftOn(source, e, centre));
        if (click.Event >= 0)
            Open(2 * click.Event + 1);
        else if (click.Leg >= 0)
            Open(2 * click.Leg + 2);
        else if (click.Body.Length > 0)
            AddBody(click.Body);
        else if (landing && click.Ground is { } ground)
        {
            (double lat, double lon) = PlanPass.Ground(ground, _scene.Spin);
            MoveSite(e, lat, lon);
        }
    }

    // The craft where it is now, in the frame of the picture. A picture of an event shows it only in orbit at that body.
    private static PictureCraft? CraftOn(Vehicle? source, int e, PlanBody? centre)
    {
        if (source == null || PlannerBurns.State(source) is not { } now)
            return null;
        string name = source.Id.ToUpperInvariant();
        if (e >= 0)
        {
            PlanBody b = System[Plan.Events[e].Body];
            return !b.Craft && now.Centre == b.Name ? new PictureCraft(b.ToBody(now.R), b.ToBody(now.V), null, name, name) : null;
        }
        return CraftSpot.Of(System, centre, now) is not { } spot ? null : new PictureCraft(spot.At, now.V, spot.Near != null ? spot.NearAt : null, name, PlannerText.CraftAt(name, spot.Near?.Name.ToUpperInvariant() ?? ""));
    }

    private static void DrawPorkchop(in PageContext ctx, PlanChart chart, PlanSolution s)
    {
        if (PlannerPicture.Porkchop(chart, ctx.PictureHeight, PlannerFrame.Now, s.Stops[0].T, s.Stops[1].T) is { } dates)
        {
            PlanEvent[] events = Plan.Events.ToArray();
            events[0] = events[0] with { Hold = dates.Depart, LiftOff = LiftOff.Best };
            events[1] = events[1] with { Hold = dates.Arrive };
            PlannerSession.Set(PlanEdit.Fix(System, Plan.With(events)), "DEPARTURE AND ARRIVAL E2 HELD");
        }
        if (Enumerable.Range(1, Plan.Last).Any(i => PlanEdit.AssistOf(System, Plan, i).Length > 0 || (Plan.Events[i].Means == Means.Air && System[Plan.Events[i].Body].IsMoon)))
            ConsoleUi.MutedWrapped(PlannerText.PorkchopEstimate);
        ConsoleUi.MutedWrapped(PlannerText.PorkchopHint);
    }

    // About the star, or about a planet the plan has legs at.
    private static List<string> Centres()
    {
        var centres = new List<string> { System.Star };
        // A planet of the plan with moons is one too, so its moons can be clicked before the plan has one.
        centres.AddRange(Plan.Events.Select(x => System[x.Body]).SelectMany(b => new[] { b.Parent, System.All.Any(m => m.Parent == b && !m.Craft) ? b : null }).Where(b => b != null).Select(b => b!.Name).Distinct());
        return centres.Distinct().ToList();
    }

    /// <summary>The body a map of the plan or of a leg is drawn about, or null for the star.</summary>
    public static PlanBody? CentreOf(PlanSolution? s, int leg)
    {
        if (leg >= 0 && s != null)
            return s.Legs[leg].Centre;
        if (Centres().Contains(_centre))
            return _centre == System.Star ? null : System[_centre];
        // Until one is picked, a plan that never leaves its planet is drawn there.
        if (s is { Legs.Count: > 0 })
            return s.Legs.All(l => l.Centre != null) ? s.Legs[0].Centre : null;
        PlanBody[] planets = Plan.Events.Select(e => System[e.Body]).Select(b => b.Parent ?? b).Distinct().ToArray();
        return Plan.Last > 0 && planets.Length == 1 && !planets[0].Craft ? planets[0] : null;
    }

    private static void CentreRow(PlanSolution? s)
    {
        List<string> centres = Centres();
        if (centres.Count < 2)
            return;
        string now = CentreOf(s, -1)?.Name ?? System.Star;
        int picked = ConsoleUi.ChoiceRow("CENTRE", "AfcPlannerCentre", centres.Select(c => c.ToUpperInvariant()).ToArray(), centres.IndexOf(now));
        if (picked >= 0)
            _centre = centres[picked];
    }

    /// <summary>Adds an event at a body clicked in a map.</summary>
    public static void AddBody(string body)
    {
        if (!System.Has(body))
            return;
        // A moon can slow the craft before the orbit, or be the next place to go.
        if (PlanEdit.OrbitOfMoon(System, Plan, body) >= 0)
        {
            _place = body;
            _search = false;
            Open(0);
            return;
        }
        _place = "";
        // The note and the plan show on SEQUENCE.
        _search = false;
        MissionPlan? next = PlanEdit.Append(System, Plan, body, out string answer);
        PlannerSession.Set(next, answer);
        ConsoleUi.ShapeChanged = true;
    }

    /// <summary>Moves the site of an event to a place clicked on the ground.</summary>
    public static void MoveSite(int index, double lat, double lon)
        => PlannerSession.SetEvent(index, Plan.Events[index] with { Lat = Math.Round(lat, 2), Lon = Math.Round(lon, 2), Site = "" });

    private static string Head(PlanSolution? s, int e, int leg, PlanBody? centre)
    {
        string state = PlannerSession.Running && Plan.Last > 0 ? "SOLVING  " : PlannerSession.Refining ? PlannerText.Refining + "  " : "";
        if (s == null)
            return state + (centre?.Name ?? System.Star).ToUpperInvariant();
        if (leg >= 0)
            return state + "LEG " + (leg + 1) + "  " + Time(s, leg);
        return state + (e >= 0 ? NameOf(Plan.Events[e]).ToUpperInvariant() + "  " + When(s.Stops[e].T) + "  " + Fmt.DvWhole(s.Stops[e].Dv) : (centre?.Name ?? System.Star).ToUpperInvariant() + "  " + Fmt.DvWhole(s.Dv));
    }

    #endregion

    // A launch from this far off the site planned goes into another plane than planned.
    private const double MostOffSiteDeg = 0.1;

    private static double OffSiteDeg(Vehicle source, PlanEvent e)
        => PlannerFrame.Start(System, source) is { FromSite: true } at ? PlanMath.Acos(V3.Dot(PlanCosts.Direction(at.Lon, at.Lat), PlanCosts.Direction(e.Lon, e.Lat))) / PlanMath.Deg : 0.0;

    // What is missing on board for the burn on the page, or empty.
    private static string ShortFor(Vehicle source, NextBurn burn)
        => BurnBudget.OnBoard(BurnBars.StagesOf(source)) is > 0.0 and var has && has < burn.Dv ? PlannerText.ShortBy(burn.Dv - has) : "";

    private static CommitSpec BuildCommit(Vehicle? source, PlanSolution? s, int e)
    {
        var again = new CommitAction(PlannerText.SolveVerb, "", PlannerText.SolveTip, PlannerSession.Again, Danger: false, Ungated: true);
        if (source != null && PlannerBurns.Holds(source) && BurnCommit(source, again) is { } flown)
            return flown;
        if (Plan.Last > 0 && PlannerSession.Running)
            return CommitSpec.StatusOnly("SOLVING");
        if (s is not { Ok: true })
            return CommitSpec.StatusOnly(Plan.Last == 0 ? "NO DESTINATION" : s?.Failure ?? "") with { Secondary = again };
        if (s.Holds && source != null && PlannerSession.StartsAtCraft && Plan.Events[0].FromSite && PlannerSession.Launch is { } launch)
        {
            PlanLeg leg = s.Legs[0];
            PlanEvent first = Plan.Events[0];
            string no = PlannerSession.Refining ? PlannerText.Refining : !PlannerFrame.OnGround(source) ? PlannerText.NotOnGround : OffSiteDeg(source, first) > MostOffSiteDeg ? PlannerText.OtherSite
                : launch.Best is not { InLimits: true } ? PlannerText.NoLiftOff : launch.Best.T < PlannerFrame.Now ? PlannerText.LiftOffPassed
                : PlanStatus.LateLaunch(s, launch) ? PlannerText.LaunchLate : launch.ToCraftPlane && launch.Best.OffPlaneDeg > PlanStatus.PlaneLimitDeg ? PlannerText.LaunchOffPlane : GuidanceWindow.RouteLaunchRefusal(source);
            RouteLaunchAim? aim = null;
            if (launch.Best is { } best)
                aim = new RouteLaunchAim(first.Body, Math.Max(leg.Depart, best.T + 1.0 / 24.0) * DayS, "plan to " + NameOf(Plan.Events.Skip(1).LastOrDefault(x => x.Body != first.Body) ?? Plan.Events[^1]),
                    new LiftOffPick(best.IncDeg, best.LanDeg, best.T * DayS, first.Pe, launch.ToCraftPlane ? Plan.Events[1].Body : ""));
            return new CommitSpec(RouteText.LaunchVerb, FlownBy.Nobody, no, launch.Best is { } at ? PlannerText.LaunchFact(When(at.T), at.IncDeg, at.LanDeg) : "", Tooltip: RouteText.LaunchTip, Secondary: again, Act: () =>
            {
                if (aim == null)
                    return;
                GuidanceWindow.SetRouteLaunch(source, aim);
                PlannerMap.Close();
                AfcConsole.Navigate(ConsolePages.CueTarget(ConsolePage.Launch));
            });
        }
        // The nearest plan is there to look at.
        if (!s.Holds)
            return CommitSpec.StatusOnly(MoonInTheWay(s) ? PlannerText.MoonInTheWay : PlannerText.NoBurns) with { Secondary = again };
        if (source != null && BurnCommit(source, again) is { } next)
            return next;
        return CommitSpec.StatusOnly(RouteText.Answer(s.Dv, FromNow(s.Stops[0].T))) with { Secondary = again };
    }

    /// <summary>Puts the picked route of the search in the plan, with its dates held.</summary>
    public static void ShowRoute()
    {
        // A burn under this is no burn, m/s.
        const double LeastBurn = 0.5;
        if (PlannerSession.Plan == null || RouteSession.Frame is not { } frame || RouteSession.SelectedRoute is not { } route)
            return;
        double At(double t) => (frame.EpochS + t) / DayS;
        bool replace = RouteInPlan;
        // A moon is left for its planet first, so the route sets only the dates after that.
        MissionPlan plan = Plan.With(new[] { Plan.Events[0] with { Hold = frame.AtStart ? At(route.Depart) : null, LiftOff = LiftOff.Best } });
        var stops = route.Legs.Select(leg => (Body: frame.Name(leg.To), Time: (double?)At(leg.Arrive))).ToList();
        if (stops[^1].Body != RouteSession.SolvedDestination)
            stops.Add((RouteSession.SolvedDestination, null));
        for (int i = 0; i < stops.Count; i++)
        {
            GoalChoice goal = i >= route.Legs.Count - 1 && (RouteSession.SolvedArrival != RouteArrival.Flyby || i < stops.Count - 1) ? GoalChoice.Capture : GoalChoice.Flyby;
            if (!System.Has(stops[i].Body) || PlanEdit.Insert(System, plan, plan.Events.Count, stops[i].Body, goal, out _) is not { } next)
            {
                PlannerSession.Note = "NOT IN THE PLANNER: " + stops[i].Body;
                return;
            }
            plan = stops[i].Time is { } time ? next.With(next.Events.Count - 1, next.Events[^1] with { Hold = time }) : next;
        }
        // The orbits that the search priced, so the plan costs what the list says.
        int end = stops[^1].Time == null && !System[stops[^1].Body].Craft ? plan.Last - 1 : plan.Last;
        if (plan.Events[end] is { Then: Outcome.Orbit, Lowers: false } capture && System[capture.Body] is { Craft: false } planet && RouteSession.CaptureAt(planet) is var (pe, ap))
            plan = plan.With(end, capture with { Pe = pe, Ap = ap });
        // The arrival at the planet of a moon moves by up to half a turn of the moon to meet it, so it is not held.
        if (end < plan.Last)
            plan = plan.With(end, plan.Events[end] with { Hold = null, Moon = MoonPath.Best, Auto = true }).With(plan.Last, RoutesView.MoonEvent(System[plan.Events[^1].Body], RouteSession.SolvedArrival));
        if (!frame.AtStart && plan.Events[1].Auto)
            plan = plan.With(1, plan.Events[1] with { Stay = 1.0 });
        bool star = frame.Centre == System.Star;
        var legs = route.Legs.Select(leg =>
        {
            // The first leg starts at the craft, which the plan names by the body it orbits.
            string from = ReferenceEquals(leg, route.Legs[0]) && frame.AtStart ? plan.Events[0].Body : frame.Name(leg.From), to = frame.Name(leg.To);
            Vector v = frame.Common(leg.DepartVelocity) * 1e-3;
            return new PlanNear.Leg(from, to, At(leg.Depart), At(leg.Arrive),
                leg.Burn.Length < LeastBurn ? null : PlanSeed.Of(System, from, to, At(leg.Depart), At(leg.Arrive), At(leg.BurnTime), new V3(v.X, v.Y, v.Z)));
        }).ToArray();
        PlannerSession.SetHeld(plan, At(route.Depart), PlannerText.RouteNote, star ? new PlanNear(legs) : new PlanNear(Array.Empty<PlanNear.Leg>()) { Tours = new[] { PlanNear.TourOf(legs) } }, replace);
        _route = route;
        _routePlan = PlannerSession.Plan;
        _addAfter = -1;
        ConsoleUi.ShapeChanged = true;
    }

    public static void Reset()
    {
        Active = _search = _porkchop = false;
        _route = null;
        _routePlan = null;
        _addBody = _centre = "";
        _addKind = EventKind.Orbit;
        _place = "";
        _addAfter = -1;
        _scene = null;
        PlannerPicture.Reset();
        RoutesView.Reset();
    }
}
