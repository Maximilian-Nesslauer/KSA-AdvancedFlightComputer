using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Planner.Engine;
using KSA;

namespace AdvancedFlightComputer.Features.Planner;

/// <summary>Another way to land, with what it costs. The solution is null while it is still worked out.</summary>
internal sealed record PlannerTrade(string Name, bool FromOrbit, LightLimit Light, PlanSolution? Solution)
{
    /// <summary>The whole plan with a moon before the orbit of an event, or null for another way to land.</summary>
    public MissionPlan? Plan { get; init; }
    public int Event { get; init; }
    public string Moon { get; init; } = "";
    public bool Air { get; init; }
}

/// <summary>
/// The mission plan of TRANSFER. Every edit solves the plan again on one worker, and the page takes the result while it draws. It only reads the game: <see cref="PlannerBurns"/> makes the burns.
/// </summary>
internal static class PlannerSession
{
    private const int MostUndo = 50;

    private sealed record Answer(PlanSolution Solution, LaunchPlan? Launch, Exception? Error = null)
    {
        /// <summary>The next burn of the craft after it takes this change of its plan, or null.</summary>
        public NextBurn? First { get; init; }
        /// <summary>The flight of an older save with its events found again, or null. There is nothing to search then.</summary>
        public PlanFlight? Restored { get; init; }
    }

    /// <summary>Why the plan breaks its limits.</summary>
    /// <param name="Instead">A plan to show in place of the solution, or null.</param>
    private sealed record Clashed(PlanClash Clash, Answer? Instead);

    private sealed class Job
    {
        public required string Key;
        public required CancellationTokenSource Stop;
        public required Task<Answer> Main;
        /// <summary>The same plan with burns on the legs. It never faults, because the plain solution stands without it.</summary>
        public required Task<Answer> Refined;
        public bool TookRefined, TookClash, TookEarlier, TookTrades;
        /// <summary>The plan that leaves sooner for a little more, or null.</summary>
        public required Task<PlanSolution?> Earlier;
        /// <summary>The limits in the way of a plan that breaks one, or null.</summary>
        public required Task<Clashed?> Clash;
        public required Task<PlannerTrade[]> Trades;
        /// <summary>What air would save, and the ones found so far.</summary>
        public required Task Savings;
        public required System.Collections.Concurrent.ConcurrentQueue<AirSaving> Saved;
        /// <summary>What each limit costs. The last of the job.</summary>
        public required Task Prices;
        /// <summary>The ones done so far.</summary>
        public required System.Collections.Concurrent.ConcurrentQueue<LimitTrial> Priced;
    }

    /// <summary>A number field edits on every key, so the solver waits this long, and edits closer than the other count as one for UNDO, ms.</summary>
    private const long SettleMs = 350, SameEditMs = 1500;
    /// <summary>How often the change of a plan in flight is held against where the craft is, ms.</summary>
    private const long RestMs = 1000;

    private static readonly List<MissionPlan> _undo = new();
    private static string _lastField = "";
    private static long _lastEditMs;
    private static MissionPlan? _keyOf;
    private static string _key = "";
    private static Job? _job;
    private static string _solvedKey = "";
    private static bool _reread, _follows;
    private static (MissionPlan Plan, PlanNear Near)? _near;
    private static MissionPlan? _restore;
    private static IReadOnlyList<AirSaving> _savings = Array.Empty<AirSaving>();
    // The last search was for the rest of a plan in flight, and when it was last held against where the craft is.
    private static bool _restAsked;
    private static long _restMs;
    // The window from before a route was put in, with the bodies of that route.
    private static (double Earliest, double Window, string Bodies)? _ownWindow;

    /// <summary>The craft to plan for, or null.</summary>
    public static Vehicle? Source { get; private set; }
    /// <summary>The plan starts where the craft is.</summary>
    public static bool StartsAtCraft => Plan != null && Plan.Events[0].Body == PlannerFrame.PlaceOf(Source);
    public static PlanSystem? System { get; private set; }
    public static MissionPlan? Plan { get; private set; }
    /// <summary>The last solution. It may belong to an earlier state of the plan while <see cref="Running"/>.</summary>
    public static PlanSolution? Solution { get; private set; }
    /// <summary>The one before it, when it had the same events.</summary>
    public static PlanSolution? Before { get; private set; }
    public static LaunchPlan? Launch { get; private set; }
    /// <summary>Set while <see cref="Solution"/> is a change of a plan in flight.</summary>
    public static PlanRest? Rest { get; private set; }
    /// <summary>The next burn of the craft if it takes that change, or null.</summary>
    public static NextBurn? FirstBurn { get; private set; }
    /// <summary>The limits <see cref="Solution"/> does not hold.</summary>
    public static IReadOnlyList<PlanReading> Breaches => Solution?.Broken ?? Array.Empty<PlanReading>();
    /// <summary>The limits that no plan was found to hold together, once they are known, or null.</summary>
    public static PlanClash? Clash { get; private set; }
    /// <summary>The plan without each of its limits. Empty while they are worked out, and for a plan that breaks one.</summary>
    public static IReadOnlyList<LimitTrial> Prices { get; private set; } = Array.Empty<LimitTrial>();
    /// <summary>The plan breaks a limit, and a worker looks for the ones in the way.</summary>
    public static bool Clashing => !Running && Solution is { Holds: false } && Clash == null && _job is { TookClash: false } job && job.Key == Key;
    /// <summary>A worker still finds what the limits cost.</summary>
    public static bool Pricing => !Running && Solution is { Holds: true } && _job is { Prices.IsCompleted: false } job && job.Key == Key;
    /// <summary>A worker still looks for the plan that leaves sooner.</summary>
    public static bool LookingEarlier => Rest == null && !Clashing && !Refining && !Running && PlanSolver.MayWait(Solution) && _job is { Earlier.IsCompleted: false } job && job.Key == Key;
    /// <summary>A worker still finds what air would save.</summary>
    public static bool LookingForAir => !Refining && !Running && Solution is { Holds: true } && _job is { Savings.IsCompleted: false } job && job.Key == Key
        && PlanSavings.Ways(System!, Solution.Plan, Rest?.First ?? 1).Any();
    /// <summary>A plan that leaves sooner than <see cref="Solution"/> for a little more, or null.</summary>
    public static PlanSolution? Earlier { get; private set; }
    /// <summary>Where a pass through air would make the plan shown cheaper, the most first. They come in after the solution, and none stands for a plan that has changed since.</summary>
    public static IReadOnlyList<AirSaving> Savings => Running || _reread ? Array.Empty<AirSaving>() : _savings;
    public static IReadOnlyList<PlannerTrade> Trades { get; private set; } = Array.Empty<PlannerTrade>();
    public static string Failure { get; private set; } = "";
    /// <summary>What the last edit did beyond what was asked.</summary>
    public static string Note = "";
    /// <summary>The start of the departure window, s from now. The plan keeps the date, so this counts down.</summary>
    public static double EarliestS => Plan == null ? 0.0 : Math.Max(0.0, (Plan.Earliest - PlannerFrame.Now) * PlannerFrame.DayS);
    /// <summary>The page in the strip: 0 the plan, then event 1, leg 1, event 2 and so on.</summary>
    public static int Page { get; private set; }
    /// <summary>Grows with every change of what a picture shows.</summary>
    public static int Version { get; private set; }

    public static bool Running => Plan != null && _solvedKey != Key;

    // Plans never change in place, so the key holds as long as the plan is the same object.
    private static string Key
    {
        get
        {
            if (!ReferenceEquals(_keyOf, Plan))
                (_keyOf, _key) = (Plan, Plan?.Key() ?? "");
            return _key;
        }
    }

    /// <summary>The solution is there, and a worker still looks for a cheaper one with burns on the legs.</summary>
    public static bool Refining => !Running && Solution is { Ok: true } && _job is { TookRefined: false } job && job.Key == Key;

    public static bool CanUndo => _undo.Count > 0;
    public static bool Solved => !Running && Solution is { Ok: true };

    /// <summary>Another craft starts a new plan only while there is none to lose.</summary>
    public static void SetSource(Vehicle? source)
    {
        if (ReferenceEquals(source, Source) && (Plan != null || Failure.Length > 0))
            return;
        Source = source;
        bool flies = PlannerBurns.Held(source?.Id)?.Plan != null;
        if (Plan is { Last: > 0 })
        {
            // A plan as another craft flies it is not lost, so the one of this craft can take its place.
            if (flies && PlannerBurns.Shown(source) == PlanShown.OtherCraft)
                ShowFlown(remember: false);
            return;
        }
        MissionPlan? kept = _restore;
        Drop();
        New();
        if (Plan == null)
            _restore = kept;
        if (Plan == null)
            return;
        if (kept == null)
        {
            if (flies)
                ShowFlown(remember: false);
            return;
        }
        if (PlannerBurns.Held(kept.Flight) is { } flight)
            System = flight.Seen(System!);
        // Without the body it starts at, the plan waits in the save.
        if (!System!.Has(kept.Events[0].Body))
        {
            _restore = kept;
            return;
        }
        // The one a craft flies stays what it is. An older save does not say so, but the stops do.
        bool own = PlannerBurns.Held(kept.Flight) != null || (PlannerBurns.Held(source?.Id) is { Plan: null } old && PlanRest.IsPlanOf(System!, old, kept));
        Plan = own ? Whole(kept) : PlanEdit.Fix(System!, Fresh(kept));
        Note = Lost(kept);
        Version++;
    }

    // The time to get ready for a burn in orbit, and for a lift-off, days.
    private const double BurnLead = 20.0 / 1440.0, LiftOffLead = 5.0 / 1440.0;

    private static MissionPlan Fresh(MissionPlan plan) => Fresh(plan, out _);

    /// <summary>The same plan with nothing of its start in the past. The end of the window stays.</summary>
    private static MissionPlan Fresh(MissionPlan plan, out string passed)
    {
        passed = "";
        double now = PlannerFrame.Now;
        PlanEvent e = plan.Events[0];
        // The burns of a departure are not split yet.
        if (e.Passes != 1)
            plan = plan.With(0, e = e with { Passes = 1 });
        if (e.FromSite && e.LiftOff == LiftOff.Time && e.LiftOffAt < now)
        {
            plan = plan.With(0, e = e with { LiftOff = LiftOff.Best, LiftOffAt = null, Hold = null });
            passed = Ui.Logic.PlannerText.LiftOffPassed;
        }
        else if (!(e.FromSite && e.LiftOff != LiftOff.Best) && e.Hold < now)
        {
            plan = plan.With(0, e = e with { Hold = null });
            passed = Ui.Logic.PlannerText.DepartPassed;
        }
        // A departure from the ground needs the lift-off before it.
        double lead = !e.FromSite ? BurnLead : e.LiftOff == LiftOff.Now ? LiftOffLead : e.LiftOff == LiftOff.Best && System?.Find(e.Body) is { } body ? LiftOffLead + PlanLaunch.Span(body, e) : 0.0;
        // Half of it is let go by, so that not every edit moves the window.
        if (plan.Earliest >= now + 0.5 * lead)
            return plan;
        double from = now + lead;
        return plan with { Earliest = from, Window = Math.Max(1.0, plan.Earliest + plan.Window - from) };
    }

    private static string _launches = "";
    private static long _clockMs, _passedMs;
    private static double? _anchor;
    private static (double Pe, double Ap, long SinceMs) _reached;

    // The orbit of the craft clear of the air, or null.
    private static PlanEvent? Reached => PlannerFrame.Start(System!, Source) is { Parked: not null } start && start.Pe >= System!.Find(start.Body)?.EntryAlt ? start : null;

    /// <summary>Keeps the start of a plan that nobody flies yet with the craft and with the clock.</summary>
    private static void KeepStart()
    {
        const long EveryMs = 1000, AgainMs = 20000;
        const double MovedDeg = 0.01;
        long wall = Environment.TickCount64;
        if (Plan!.Flight != null || wall - _clockMs < EveryMs)
            return;
        _clockMs = wall;
        PlanEvent e = Plan.Events[0];
        bool here = StartsAtCraft, ground = here && PlannerFrame.OnGround(Source);
        if (here && e.FromSite)
        {
            if (Guidance.GuidanceWindow.Launching(Source!))
            {
                _launches = Source!.Id;
                return;
            }
            if (ground)
            {
                _launches = Source!.Id;
                _reached = default;
                if (e.Site == PlanEvent.CraftSite && PlannerFrame.Start(System!, Source) is { FromSite: true } at && (Math.Abs(at.Lat - e.Lat) > MovedDeg || Math.Abs(PlanMath.Wrap(at.Lon - e.Lon, 360.0)) > MovedDeg))
                {
                    Put(Plan.With(0, e with { Lat = at.Lat, Lon = at.Lon }));
                    return;
                }
            }
            else if (_launches == Source!.Id)
            {
                // It climbed from the ground for this plan. A craft flown by hand can still be burning, so the orbit has to stay the same for a while.
                const double SameKm = 0.05;
                const long SteadyMs = 10000;
                if (Reached is not { } orbit)
                    _reached = default;
                else if (Math.Abs(orbit.Pe - _reached.Pe) > SameKm || Math.Abs(orbit.Ap - _reached.Ap) > SameKm)
                    _reached = (orbit.Pe, orbit.Ap, wall);
                else if (wall - _reached.SinceMs > SteadyMs)
                    UseCraftOrbit();
                return;
            }
        }
        if (Running || Plan.Last == 0 || Solution is not { Ok: true } s || (e.FromSite ? !(Launch?.Best?.T < PlannerFrame.Now) : !(s.Stops[0].T < PlannerFrame.Now)) || wall - _passedMs < AgainMs)
            return;
        _passedMs = wall;
        MissionPlan next = Fresh(Plan, out string passed);
        if (!ReferenceEquals(next, Plan))
            Put(PlanEdit.Fix(System!, next));
        Note = passed.Length > 0 ? passed : e.FromSite ? Ui.Logic.PlannerText.LiftOffPassed : Ui.Logic.PlannerText.DepartPassed;
        _reread = _follows = true;
    }

    /// <summary>The craft is in orbit where the plan still starts on the ground.</summary>
    public static bool ClimbedAlready => Plan is { Flight: null, Last: > 0 } plan && plan.Events[0].FromSite && StartsAtCraft && Reached != null && !Guidance.GuidanceWindow.Launching(Source!);

    /// <summary>Starts a plan from the ground in the orbit of the craft instead. Its limits and dates stay.</summary>
    public static void UseCraftOrbit()
    {
        if (Plan == null || Reached is not { } start)
            return;
        _launches = "";
        _reached = default;
        Remember();
        Put(PlanEdit.Fix(System!, Fresh(Plan.With(0, OffGround(Plan.Events[0], start)), out string passed)));
        Note = Ui.Logic.PlannerText.InOrbit + (passed.Length > 0 ? " " + passed : "");
        _reread = _follows = true;
    }

    private static PlanEvent OffGround(PlanEvent e, PlanEvent start)
        => WithOrbitOf(e with { FromSite = false, LiftOff = LiftOff.Best, LiftOffAt = null, Hold = e.LiftOff == LiftOff.Best ? e.Hold : null, Site = "", Lat = 0.0, Lon = 0.0 }, start);

    // A plan of a flight, changed only where something is gone.
    private static MissionPlan Whole(MissionPlan plan) => Lost(plan).Length > 0 ? PlanEdit.Fix(System!, plan) : plan;

    /// <summary>Brings the plan that the craft flies back to the page, with its solution.</summary>
    public static void ShowFlown(bool remember = true)
    {
        if (PlannerBurns.Held(Source?.Id) is not { Plan: { } flown } || !Read())
            return;
        if (remember && Plan != null)
            Remember();
        System = PlannerBurns.Held(Source!.Id)!.Seen(System!);
        _lastField = "";
        _ownWindow = null;
        Note = Lost(flown);
        Put(Whole(flown with { Flight = Source.Id }));
        _reread = true;
    }

    /// <summary>The craft flies the plan on the page from now on, with the solution that it shows.</summary>
    internal static void Mark(MissionPlan plan)
    {
        Plan = plan;
        _solvedKey = Key;
        Rest = null;
        FirstBurn = null;
        _restAsked = false;
        Version++;
    }

    /// <summary>A craft no longer flies the plans marked with it. They stay as plans of their own.</summary>
    internal static void Unmark(string craft)
    {
        MissionPlan Free(MissionPlan plan) => plan.Flight == craft ? plan with { Flight = null } : plan;
        for (int i = 0; i < _undo.Count; i++)
            _undo[i] = Free(_undo[i]);
        _restore = _restore == null ? null : Free(_restore);
        Plan = Plan == null ? null : Free(Plan);
    }

    /// <summary>Solves the plan once more, for something that is not in it.</summary>
    internal static void SolveAgain(string note = "")
    {
        Note = note;
        _reread = _follows = true;
    }

    /// <summary>A craft got another name.</summary>
    internal static void Rename(string from, string to)
    {
        for (int i = 0; i < _undo.Count; i++)
            _undo[i] = PlanFlight.Renamed(_undo[i], from, to);
        _restore = _restore == null ? null : PlanFlight.Renamed(_restore, from, to);
        if (Plan == null)
            return;
        Plan = PlanFlight.Renamed(Plan, from, to);
        if (Read())
            _reread = true;
    }

    // The events of a plan whose body or craft is no longer there.
    private static string Lost(MissionPlan plan)
    {
        string[] gone = plan.Events.Skip(1).SelectMany(e => new[] { e.Body, e.Then == Outcome.Craft ? e.Craft : "" }).Where(n => n.Length > 0 && !System!.Has(n)).Distinct().ToArray();
        return gone.Length > 0 ? "NOT THERE ANY MORE: " + string.Join(", ", gone).ToUpperInvariant() : "";
    }

    // Puts a plan on the page. The page open may be past its end.
    private static void Put(MissionPlan plan)
    {
        Plan = plan;
        _follows = false;
        if (Page > 2 * plan.Last + 1)
            Page = 0;
        Version++;
    }

    /// <summary>The plan on the page, for the save.</summary>
    public static MissionPlan? ToKeep => Plan is { Last: > 0 } ? Plan : _restore;

    /// <summary>Takes the plan of a save. The page puts it in place once it reads the bodies.</summary>
    public static void Restore(MissionPlan plan) => _restore = plan;

    /// <summary>A plan with only the departure.</summary>
    public static void New()
    {
        if (!Read())
            return;
        if (Plan != null)
            Remember();
        Plan = new MissionPlan { Events = new[] { PlannerFrame.Start(System!, Source) }, Earliest = PlannerFrame.Now };
        Note = "";
        Open(0);
    }

    private static bool Read()
    {
        try
        {
            System = PlannerFrame.Read(Source, 4000.0);
            if (PlannerBurns.Held(Plan?.Flight) is { } flight)
                System = flight.Seen(System);
            Failure = "";
            return true;
        }
        catch (Exception ex)
        {
            Failure = ex is InvalidOperationException ? ex.Message : "BODIES NOT READ. SEE LOG.";
            LogHelper.WarnOnce("planner:" + ex.GetType().Name + ex.Message, $"[AFC] The mission planner can't read the system: {ex}");
            return false;
        }
    }

    #region Edits

    /// <summary>Puts an edited plan in place. The solver starts at a poll soon after.</summary>
    /// <param name="field">The number field that made the edit, or empty.</param>
    /// <param name="replace">UNDO skips the plan it takes the place of.</param>
    public static void Set(MissionPlan? plan, string note = "", string field = "", bool replace = false)
    {
        Note = note;
        if (plan == null || Plan == null || plan.Key() == Key)
            return;
        plan = PlannerEntry.Fill(System!, plan);
        if (!(plan.Flight is { } flies && flies == Source?.Id && PlannerBurns.Departed(flies)) && Fresh(plan, out string passed) is var fresh && !ReferenceEquals(fresh, plan))
        {
            PlanNear? from = _near is { } known && ReferenceEquals(known.Plan, plan) ? known.Near : null;
            plan = PlanEdit.Fix(System!, fresh);
            if (from != null)
                _near = (plan, from);
            if (passed.Length > 0)
                Note = Note.Length > 0 ? Note + " " + passed : passed;
        }
        if (plan.Flight is { } craft)
        {
            // An edit of a plan that another craft flies, or that nobody flies any more, makes a plan of its own.
            if (craft != Source?.Id || PlannerBurns.Held(craft) is not { Plan: not null } flight)
                plan = Fresh(plan with { Flight = null });
            else if (PlannerBurns.Departed(craft) && PlannerBurns.State(Source) is { } state)
            {
                (plan, int flown) = PlanRest.Keep(System!, flight, plan, state);
                if (flown >= 0)
                    Note = Ui.Logic.PlannerText.EventFlown(flown + 1);
                if (plan.Key() == Key)
                    return;
            }
        }
        if (Note.Length == 0 && PlanEdit.DragDropped(System!, Plan, plan) is { } off)
            Note = Ui.Logic.PlannerText.DragOff(plan.Events[off].Body.ToUpperInvariant(), plan.Events[off + 1].Body.ToUpperInvariant());
        if (field is "WINDOW" or "EARLIEST")
            _ownWindow = null;
        else if (_ownWindow is { } own && Bodies(plan) != own.Bodies)
        {
            // The narrow window around a route is for its own bodies.
            double from = Math.Max(PlannerFrame.Now, own.Earliest), end = Math.Max(own.Earliest + own.Window, plan.Events[0].Hold is { } held ? held + 1.0 : 0.0);
            if (plan.Events[0].Hold is { } first)
                from = Math.Min(from, Math.Max(PlannerFrame.Now, first - 1.0));
            plan = plan with { Earliest = from, Window = Math.Max(1.0, end - from) };
            _ownWindow = null;
        }
        long now = Environment.TickCount64;
        if (!replace && (field.Length == 0 || field != _lastField || now - _lastEditMs > SameEditMs))
            Remember();
        _lastField = field;
        _lastEditMs = now;
        Put(plan);
    }

    public static void SetEvent(int index, PlanEvent now, string field = "") => Set(PlanEdit.Fix(System!, Plan!.With(index, now)), field: field.Length > 0 ? field + index : "");

    public static void Undo()
    {
        _lastField = "";
        while (_undo.Count > 0)
        {
            MissionPlan last = _undo[^1];
            _undo.RemoveAt(_undo.Count - 1);
            if (PlannerBurns.Held(last.Flight) is { } flight)
                System = flight.Seen(System!);
            if (!System!.Has(last.Events[0].Body))
                continue;
            Note = Lost(last);
            Put(PlannerBurns.Held(last.Flight) != null ? Whole(last) : PlanEdit.Fix(System!, last));
            return;
        }
        Note = "NOTHING TO UNDO";
    }

    private static void Remember()
    {
        _undo.Add(Plan!);
        if (_undo.Count > MostUndo)
            _undo.RemoveAt(0);
    }

    public static void SetEarliest(double seconds)
    {
        Set(Plan! with { Earliest = PlannerFrame.Now + Math.Max(0.0, seconds) / PlannerFrame.DayS }, field: "EARLIEST");
    }

    /// <summary>Puts a plan with held dates in place, with a window around its departure for when they are released.</summary>
    /// <param name="near">The dates and burns to start from.</param>
    public static void SetHeld(MissionPlan plan, double departDays, string note, PlanNear near, bool replace)
    {
        const double HalfDays = 60.0;
        double now = PlannerFrame.Now, from = Math.Max(now, departDays - HalfDays);
        (double Earliest, double Window) own = _ownWindow is { } kept ? (kept.Earliest, kept.Window) : (Plan!.Earliest, Plan.Window);
        _ownWindow = null;
        plan = plan with { Earliest = from, Window = departDays + HalfDays - from, Flight = null };
        _near = (plan, near);
        Set(plan, note, replace: replace);
        _ownWindow = (own.Earliest, own.Window, Bodies(plan));
    }

    /// <summary>Ends the window where the plan that leaves sooner has it, so the solver gives that plan.</summary>
    public static void TakeEarlier()
    {
        if (Earlier is { } sooner && !Running)
            Set(Plan! with { Window = sooner.Plan.Window }, Ui.Logic.PlannerText.WindowCut, "WINDOW");
    }

    /// <summary>Puts a plan in place that has its solution already. The solver starts from it.</summary>
    public static void SetSolved(PlanSolution s, string note)
    {
        _near = (s.Plan, Rest != null ? Rest.Near(s)! : PlanNear.Of(s));
        Set(s.Plan, note);
    }

    private static string Bodies(MissionPlan plan) => string.Join("|", plan.Events.Select(e => e.Body + "/" + e.Craft));

    /// <summary>Reads the bodies and the craft again, moves the window on to now, and solves.</summary>
    public static void Again()
    {
        if (!Read())
            return;
        PlanShown shown = PlannerBurns.Shown(Source);
        bool departed = Plan?.Flight is { } own && PlannerBurns.Departed(own);
        // A plan under way has no window to move. What is left of a changed one is solved from where the craft is now.
        if (departed && (shown is PlanShown.Flown or PlanShown.Changed))
        {
            SolveAgain(shown == PlanShown.Changed ? "" : Ui.Logic.PlannerText.FlownKept);
            return;
        }
        // The plan of another craft stays with that one, and this craft gets its own.
        if (shown == PlanShown.OtherCraft && Plan!.Last > 0)
        {
            Remember();
            Plan = Fresh(Plan with { Flight = null });
        }
        // On its way, the craft has no orbit to start another plan from, and the one it flies goes on.
        if (Plan is { Last: > 0 } && PlannerBurns.OnTheWay(Source, System!) is { Length: > 0 } to)
        {
            Note = "ON THE WAY TO " + to.ToUpperInvariant() + ". PLAN KEPT.";
            return;
        }
        if (Plan == null || !System!.Has(Plan.Events[0].Body))
        {
            New();
            return;
        }
        PlanEvent start = PlannerFrame.Start(System!, Source);
        // The craft has left the ground since.
        if (StartsAtCraft && Plan.Events[0].FromSite && !start.FromSite)
        {
            Remember();
            Plan = Plan.With(0, start.Parked != null ? OffGround(Plan.Events[0], start) : start);
        }
        // It is on the ground, and not where the plan has it.
        else if (StartsAtCraft && start.FromSite && Plan.Events[0] is { FromSite: true, Site: PlanEvent.CraftSite } site)
            Plan = Plan.With(0, site with { Lat = start.Lat, Lon = start.Lon });
        // Its orbit may be another one by now.
        else if (InCraftPlane && StartsAtCraft)
            Plan = Plan.With(0, WithOrbitOf(Plan.Events[0], start));
        MissionPlan fresh = Fresh(Plan, out string passed);
        Note = Lost(Plan) is { Length: > 0 } lost ? lost : passed;
        Put(PlanEdit.Fix(System!, fresh));
        _reread = _follows = true;
    }

    /// <summary>The craft is in orbit at another body than the plan starts at, or about the star, with events of the plan still ahead of it.</summary>
    public static bool CraftElsewhere => Plan is { Last: > 0 } && System is { } system && !StartsAtCraft && PlannerFrame.PlaceOf(Source) is { Length: > 0 } place && (system.Has(place) || Source!.Parent is not IOrbiter)
        && Source!.Orbit.Eccentricity < 1.0 && Plan.Events[Plan.Last].Body != place;

    /// <summary>The craft is in an orbit that a plan can start from.</summary>
    public static bool CanStartAtCraft => PlannerFrame.PlaceOf(Source).Length > 0 && Source!.Orbit is { Eccentricity: < 1.0 } && PlannerBurns.State(Source) != null;

    /// <summary>Starts the plan where the craft is now, without the events it has behind it.</summary>
    public static void FromCraft()
    {
        if (!Read() || Plan == null)
            return;
        string place = PlannerFrame.PlaceOf(Source);
        // The last event at this body or one of its moons, or those the flight has done.
        int done = Math.Min(PlannerBurns.Behind(Source), Plan.Last - 1);
        for (int i = 1; i < Plan.Last; i++)
        {
            if (Plan.Events[i].Body == place && Plan.Events[i].Then != Outcome.Ground)
            {
                done = Math.Max(done, i);
                break;
            }
        }
        MissionPlan rest = Plan.With(Plan.Events.Skip(done + 1).Prepend(PlannerFrame.Start(System!, Source)).ToArray()) with { Flight = null };
        Set(PlanEdit.Fix(System!, rest with { Earliest = PlannerFrame.Now }), "PLAN STARTS AT " + place.ToUpperInvariant());
    }

    /// <summary>The plan leaves from the orbit the craft is in, and not from one in the plane that suits it.</summary>
    public static bool InCraftPlane => Plan?.Events[0].Parked != null;

    private static PlanEvent WithOrbitOf(PlanEvent e, PlanEvent start) => e with { Pe = start.Pe, Ap = start.Ap, Inc = start.Inc, Parked = start.Parked };

    /// <summary>Leaves from the orbit of the craft, or from a parking orbit in any plane.</summary>
    public static void SetCraftPlane(bool on)
    {
        PlanEvent e = Plan!.Events[0];
        if (!on)
            SetEvent(0, e with { Parked = null, Ap = e.Pe, Inc = null, Lat = 0.0, Lon = 0.0, Site = "" });
        else if (PlannerFrame.Start(System!, Source) is { Parked: not null } start)
            SetEvent(0, WithOrbitOf(e, start));
        else
            Note = "CRAFT IS NOT IN ORBIT";
    }

    public static void Open(int page)
    {
        Page = Plan == null ? 0 : Math.Clamp(page, 0, 2 * Plan.Last + 1);
        Version++;
    }

    /// <summary>Starts the plan at another body: from the orbit of the craft where it is, else from a low orbit.</summary>
    public static void SetStart(string body)
        => Set(Fresh(PlanEdit.SetStart(System!, Plan!, body == PlannerFrame.PlaceOf(Source) ? PlannerFrame.Start(System!, Source) : PlanEdit.Start(System![body])) with { Flight = null }));

    public static int EventOfPage => Page > 0 && Page % 2 == 1 ? Page / 2 : -1;
    public static int LegOfPage => Page > 0 && Page % 2 == 0 ? Page / 2 - 1 : -1;

    public static void OpenEvent(int index) => Open(2 * index + 1);

    #endregion

    #region Solver

    /// <summary>Takes a finished result, and starts the solver when the plan has changed. Called by the page each frame it draws.</summary>
    public static void Poll()
    {
        if (Plan == null || System == null)
            return;
        KeepStart();
        string key = Key;
        if (_solvedKey == key && Environment.TickCount64 - _restMs > RestMs)
        {
            _restMs = Environment.TickCount64;
            if (MovedOn())
                _reread = _follows = true;
        }
        if (_job is { } job)
        {
            if (job.Key != key || _reread)
                job.Stop.Cancel();
            else if (job.Main.IsCompletedSuccessfully && _solvedKey != key)
                Take(job, key);
            if (job.Key == key && !_reread && !job.TookRefined && _solvedKey == key && job.Refined.IsCompletedSuccessfully)
                TakeRefined(job);
            // One worker at a time: the next starts when the old one has stopped.
            if (job.Key == key && !_reread && job.TookRefined)
                TakeRest(job);
            if (!job.Main.IsCompleted || !job.Prices.IsCompleted)
                return;
            if (job.Key == key && !_reread)
            {
                if (job.Main.IsFaulted)
                    Fail(job.Main.Exception!, key);
                else if (job.Prices.IsCanceled && job.Main.IsCompletedSuccessfully && !job.Clash.IsFaulted && !job.Earlier.IsFaulted && !job.Trades.IsFaulted && !job.Savings.IsFaulted)
                    _solvedKey = "";
            }
            job.Stop.Dispose();
            _job = null;
        }
        if (_reread)
        {
            _reread = false;
            _solvedKey = "";
        }
        if (_solvedKey != key && Environment.TickCount64 - _lastEditMs > SettleMs)
            Begin(key);
    }

    // The craft has left, or got on to the next leg or past a date, since the change of its plan was solved.
    private static bool MovedOn()
    {
        if (Plan?.Flight is not { } craft || PlannerBurns.Held(craft) is not { Plan: not null } held || PlannerBurns.Shown(Source) != PlanShown.Changed || !PlannerBurns.Departed(craft) || PlannerBurns.State(Source!) is not { } now)
            return false;
        if (!_restAsked)
            return true;
        if (Rest is not { } rest)
            return PlanRest.Of(System!, held, Plan, now, out _) != null;
        return Solution is { Ok: true } s && !rest.Fits(System!, held, s, now);
    }

    private static void Begin(string key)
    {
        PlanSystem system = System!;
        MissionPlan plan = Plan!;
        PlanShown shown = PlannerBurns.Shown(Source);
        PlanSolution? again = _follows && Solution is { Ok: true } drawn ? drawn : null;
        _follows = false;
        Rest = null;
        _restAsked = false;
        PlanFlight? flight = PlannerBurns.Held(plan.Flight);
        bool departed = plan.Flight is { } own && PlannerBurns.Departed(own);
        if (shown is PlanShown.Flown or PlanShown.OtherCraft && flight?.Plan is { } flown)
        {
            // Solved again, it could come out as another mission.
            PlanSolution? kept = flight.Solved?.In(system, flown);
            if (kept != null || departed)
            {
                Known(kept ?? PlanSolution.Fail(plan, Ui.Logic.PlannerText.FlownUnread), key);
                return;
            }
        }
        CraftState now = default;
        CraftLimits limits = default;
        if (shown == PlanShown.Changed && departed && flight != null)
        {
            _restAsked = true;
            string why = "CRAFT IS NOT ON A COAST.";
            if (PlannerBurns.State(Source!) is { } state)
            {
                Rest = PlanRest.Of(system, flight, plan, state, out why);
                (now, limits) = (state, PlannerBurns.Limits(Source!));
            }
            if (Rest == null)
            {
                Known(PlanSolution.Fail(plan, why), key);
                return;
            }
        }
        PlanRest? rest = Rest;
        PlanFlight? old = shown == PlanShown.Other && PlannerBurns.Held(Source?.Id) is { Plan: null } bare && PlanRest.IsPlanOf(system, bare, plan) ? bare : null;
        var stop = new CancellationTokenSource();
        CancellationToken token = stop.Token;
        PlannerTrade[] trades = Variants(system, plan, rest?.First + 1 ?? 1);
        Trades = trades;
        var refine = new PlanRefine { Islands = Math.Clamp(Environment.ProcessorCount / 2, 1, 4) };
        // The same events and limits give the same plan, whatever was on the page before. Only a clicked route, a plan solved in the background, and the same plan read again some time later, start from what is known.
        // A change of a plan in flight starts from the plan flown.
        PlanNear? NearOf(PlanSolution s) => rest != null ? rest.Near(s) : PlanNear.Of(s);
        PlanNear? near = _near is { } known && ReferenceEquals(known.Plan, plan) ? known.Near : (again ?? (rest != null ? flight!.Solved!.In(system, flight.Plan!) : null)) is { } from ? NearOf(from) : null;
        // Of a plan in flight only what is left is solved.
        PlanSolution Run(MissionPlan p, PlanRefine? how, PlanNear? from)
            => rest == null ? PlanSolver.Solve(system, p, token, how, from) : PlanRest.Of(system, flight!, p, now, out string no) is { } left ? left.Solve(from, how, token) : PlanSolution.Fail(p, no);
        Task<Answer>? main = null, refined = null;
        Answer Solve(PlanRefine? how, PlanNear? from)
        {
            if (how == null && old != null && PlanRest.Restored(system, old, plan, token) is { } known)
                return Ready(known.Solved!.In(system, known.Plan!)!) with { Launch = null, Restored = known };
            PlanSolution s = rest != null ? rest.Solve(from, how, token) : PlanSolver.Solve(system, plan, token, how, from);
            return Ready(s) with { First = rest != null && s.Holds ? PlanNext.Find(rest.Bodies, rest.Take(s).At(system, now), now, limits, token) : null };
        }
        Answer Ready(PlanSolution s)
        {
            // Flown here once, so that the page does not have to.
            for (int i = 1; i <= s.Plan.Last; i++)
                PlanHeat.Of(system, s, i);
            return new Answer(s, Lift(s));
        }
        PlanEvent from0 = plan.Events[0];
        double soonest = from0.LiftOff == LiftOff.Now ? plan.Earliest : PlannerFrame.Now + LiftOffLead;
        double? anchor = from0.LiftOff == LiftOff.Time && _anchor is { } first0 && first0 > PlannerFrame.Now && from0.LiftOffAt - first0 is >= 0.0 and < 1.0 ? first0 : null;
        LaunchPlan? Lift(PlanSolution s) => s.Ok && from0.FromSite && rest == null ? PlanLaunch.Find(system, from0, plan.Events[1], s.Legs[0], soonest, anchor) : null;
        PlanSolution Best() => main!.Result.Solution is var plain && refined!.Result.Solution is var other && Better(other, plain) ? other : plain;
        main = Task.Run(() => Solve(null, near), token);
        refined = main.ContinueWith(first =>
        {
            try
            {
                return first.Result.Restored != null ? first.Result : Solve(refine, near ?? (first.Result.Solution is { Ok: true } plain ? NearOf(plain) : null));
            }
            catch (Exception ex) when (ex is not OperationCanceledException)
            {
                return first.Result with { Error = ex };
            }
        }, token, TaskContinuationOptions.OnlyOnRanToCompletion, TaskScheduler.Default);
        // What stands in the way comes first, then the other ways to land, and what the limits cost last.
        Task<Clashed?> clash = refined.ContinueWith(_ =>
        {
            PlanSolution best = Best();
            if (best.Holds)
                return null;
            PlanNear? from = best.Ok ? NearOf(best) : near;
            PlanClash found = rest != null ? rest.Join(PlanClash.Find(rest.System, rest.Plan, token, from)) : PlanClash.Find(system, plan, token, from);
            PlanSolution? instead = found.Found;
            if (instead == null && !best.Ok && found.Nearest is { } nearest)
                instead = rest != null ? nearest : PlanClash.As(system, nearest, plan);
            return new Clashed(found, instead != null ? Ready(instead) : null);
        }, token, TaskContinuationOptions.OnlyOnRanToCompletion, TaskScheduler.Default);
        Task<PlanSolution?> earlier = clash.ContinueWith(_ => rest != null || main.Result.Restored != null ? null : PlanSolver.Earlier(system, Best(), token, refine), token, TaskContinuationOptions.OnlyOnRanToCompletion, TaskScheduler.Default);
        // With the same search for burns as the plan on the page, so the two can be compared.
        PlanSolution Searched(MissionPlan other)
        {
            PlanSolution first = Run(other, null, null);
            return first.Ok && Run(other, refine, NearOf(first)) is var better && Better(better, first) ? better : first;
        }
        PlanSolution Other(PlannerTrade t)
        {
            if (t.Plan is { } other)
            {
                // The plan on the page has its solution already.
                if (other.Key() == key)
                    return Best();
                return Searched(other);
            }
            PlanEvent landing = plan.Events[plan.Last] with { Means = t.FromOrbit ? Means.Engine : Means.Air, Light = t.Light };
            return Run(plan.With(plan.Last, landing), refine, near);
        }
        // Each row of the table shows as soon as it is done.
        Task<PlannerTrade[]> others = earlier.ContinueWith(_ =>
        {
            for (int i = 0; i < trades.Length && main.Result.Restored == null; i++)
                trades[i] = trades[i] with { Solution = Other(trades[i]) };
            return trades;
        }, token, TaskContinuationOptions.OnlyOnRanToCompletion, TaskScheduler.Default);
        EntryCraft craft = PlannerEntry.For(plan);
        var saved = new System.Collections.Concurrent.ConcurrentQueue<AirSaving>();
        Task savings = others.ContinueWith(_ =>
        {
            if (main.Result.Restored != null)
                return;
            // The ASSIST table may have the plan solved already.
            foreach (AirSaving s in PlanSavings.Find(system, Best(), p => PlannerEntry.Fill(system, p, craft), p => trades.FirstOrDefault(t => t.Plan?.Key() == p.Key())?.Solution ?? Searched(p), rest?.First ?? 1, token))
                saved.Enqueue(s);
        }, token, TaskContinuationOptions.OnlyOnRanToCompletion, TaskScheduler.Default);
        var priced = new System.Collections.Concurrent.ConcurrentQueue<LimitTrial>();
        Task prices = savings.ContinueWith(_ =>
        {
            if (Best() is not { Holds: true } best || main.Result.Restored != null)
                return;
            foreach (LimitTrial trial in PlanClash.Prices(rest?.System ?? system, rest?.Plan ?? plan, NearOf(best)!, refine, token))
                if ((rest != null ? rest.Join(trial) : trial) is { } whole)
                    priced.Enqueue(whole);
        }, token, TaskContinuationOptions.OnlyOnRanToCompletion, TaskScheduler.Default);
        _job = new Job { Key = key, Stop = stop, Main = main, Refined = refined, Clash = clash, Earlier = earlier, Trades = others, Savings = savings, Saved = saved, Prices = prices, Priced = priced };
    }

    private static string Shape(MissionPlan plan) => string.Join('|', plan.Events.Select(e => e.Body));

    // A moon before the next stop of a craft on its way would be another next stop.
    private static PlannerTrade[] Variants(PlanSystem system, MissionPlan plan, int from)
    {
        PlanEvent last = plan.Events[plan.Last];
        if (Enumerable.Range(from, Math.Max(0, plan.Last + 1 - from)).Where(i => PlanEdit.TakesAssist(system, plan, i)).ToArray() is { Length: > 0 } orbits)
        {
            int at = orbits[^1];
            PlannerTrade With(string name, string moon, bool air)
                => new(name, false, LightLimit.Off, null) { Plan = PlannerEntry.Fill(system, PlanEdit.SetAssist(system, plan, at, moon, out _, air)), Event = at, Moon = moon, Air = air };
            var ways = new List<PlannerTrade> { With("NONE", "", false) };
            foreach (PlanBody moon in PlanEdit.Assists(system, plan.Events[at].Body).OrderByDescending(m => m.Mu).Take(4))
            {
                ways.Add(With(moon.Name.ToUpperInvariant() + ", GRAVITY", moon.Name, false));
                if (moon.Air != null)
                    ways.Add(With(moon.Name.ToUpperInvariant() + ", AIR", moon.Name, true));
            }
            return ways.ToArray();
        }
        if (last.Then != Outcome.Ground)
            return Array.Empty<PlannerTrade>();
        var trades = new List<PlannerTrade>();
        if (!system[last.Body].LandsFromOrbit)
        {
            trades.Add(new("DIRECT, LIGHT OFF", false, LightLimit.Off, null));
            trades.Add(new("DIRECT, LIGHT REQ", false, LightLimit.Require, null));
        }
        trades.Add(new("VIA ORBIT, LIGHT OFF", true, LightLimit.Off, null));
        trades.Add(new("VIA ORBIT, LIGHT REQ", true, LightLimit.Require, null));
        return trades.ToArray();
    }

    // Shows an answer that needs no search.
    private static void Known(PlanSolution s, string key)
    {
        Before = null;
        Clash = null;
        Earlier = null;
        Prices = Array.Empty<LimitTrial>();
        _savings = Array.Empty<AirSaving>();
        Trades = Array.Empty<PlannerTrade>();
        Show(new Answer(s, null));
        Failure = "";
        _solvedKey = key;
    }

    private static void Take(Job job, string key)
    {
        Answer answer = job.Main.Result;
        Before = Solution is { Ok: true } old && answer.Solution.Ok && Shape(old.Plan) == Shape(answer.Solution.Plan) ? old : null;
        Clash = null;
        Earlier = null;
        Prices = Array.Empty<LimitTrial>();
        _savings = Array.Empty<AirSaving>();
        Show(answer);
        Failure = "";
        _solvedKey = key;
        if (answer.Restored is { } flight)
            PlannerBurns.Adopt(flight.Craft, flight);
    }

    private static void Show(Answer answer)
    {
        Solution = answer.Solution;
        Launch = answer.Launch;
        if (answer.Launch is { Options.Count: > 0 } lift && answer.Solution.Plan.Events[0].LiftOff == LiftOff.Best)
            _anchor = lift.Options[0].T;
        FirstBurn = answer.First;
        Ui.Canvas.Palette.LegsGrey = answer.Solution is { Ok: true, Holds: false };
        Version++;
    }

    // The moons of a planet come after the search about the star, so the whole can cost more all the same.
    private static bool Better(PlanSolution refined, PlanSolution plain)
        => refined.Ok && plain.Ok && (refined.Holds != plain.Holds ? refined.Holds : PlanSolver.Cost(refined) < PlanSolver.Cost(plain) - 0.5);

    /// <summary>What comes after the two solutions, each as it is done.</summary>
    private static void TakeRest(Job job)
    {
        if (!job.TookClash && job.Clash.IsCompletedSuccessfully)
        {
            job.TookClash = true;
            Clash = job.Clash.Result?.Clash;
            if (job.Clash.Result?.Instead is { } instead)
                Show(instead);
            Version++;
        }
        if (!job.TookEarlier && job.Earlier.IsCompletedSuccessfully)
        {
            job.TookEarlier = true;
            Earlier = job.Earlier.Result;
        }
        if (!job.TookTrades && job.Trades.IsCompletedSuccessfully)
        {
            job.TookTrades = true;
            Trades = job.Trades.Result;
        }
        if (job.Saved.Count != _savings.Count)
            _savings = job.Saved.OrderByDescending(s => s.Saves).ToArray();
        if (job.Priced.Count != Prices.Count)
            Prices = job.Priced.ToArray();
        foreach ((string what, Task task) in new (string, Task)[] { ("clash of the limits", job.Clash), ("earlier departure", job.Earlier), ("landing trades", job.Trades), ("savings by air", job.Savings), ("prices of the limits", job.Prices) })
            if (task.IsFaulted)
                LogHelper.WarnOnce("planner:" + what, $"[AFC] The {what} of the mission planner failed: {task.Exception}");
    }

    private static void TakeRefined(Job job)
    {
        job.TookRefined = true;
        Answer answer = job.Refined.Result;
        if (answer.Error != null)
            LogHelper.WarnOnce("planner:refine", $"[AFC] The refinement of the mission planner failed: {answer.Error}");
        if (Solution is { } plain && Better(answer.Solution, plain))
            Show(answer);
    }

    private static void Fail(Exception ex, string key)
    {
        Before = null;
        Clash = null;
        Earlier = null;
        Prices = Array.Empty<LimitTrial>();
        _savings = Array.Empty<AirSaving>();
        Show(new Answer(PlanSolution.Fail(Plan!, "SOLVER FAILED. SEE LOG."), null));
        _solvedKey = key;
        LogHelper.WarnOnce("planner:solve", $"[AFC] The mission planner failed: {ex}");
    }

    #endregion

    private static void Drop()
    {
        // The worker holds no game object, so it may run out on its own.
        _job?.Stop.Cancel();
        _job = null;
        _undo.Clear();
        _solvedKey = _lastField = "";
        _reread = false;
        _near = null;
        System = null;
        Plan = null;
        Solution = Before = null;
        Launch = null;
        Rest = null;
        FirstBurn = null;
        _restAsked = false;
        Clash = null;
        Earlier = null;
        Prices = Array.Empty<LimitTrial>();
        _savings = Array.Empty<AirSaving>();
        _restore = null;
        Ui.Canvas.Palette.LegsGrey = false;
        Trades = Array.Empty<PlannerTrade>();
        Failure = Note = "";
        Page = 0;
        Version++;
    }

    public static void OnVehicleDisposed(Vehicle vehicle)
    {
        // The plan needs no craft, so it stays.
        if (ReferenceEquals(vehicle, Source))
            Source = null;
    }

    public static void Reset()
    {
        PlannerBurns.Reset();
        PlannerEntry.Reset();
        Drop();
        Source = null;
    }
}
