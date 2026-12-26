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
internal sealed record PlannerTrade(string Name, bool FromOrbit, LightLimit Light, PlanSolution? Solution);

/// <summary>
/// The mission plan of TRANSFER. Every edit solves the plan again on one worker, and the page takes the result while it draws. It only reads the game: it adds no burn.
/// </summary>
internal static class PlannerSession
{
    private const int MostUndo = 50;

    private sealed record Answer(PlanSolution Solution, LaunchPlan? Launch);

    private sealed class Job
    {
        public required string Key;
        public required CancellationTokenSource Stop;
        public required Task<Answer> Main;
        public required Task<PlannerTrade[]> Trades;
    }

    /// <summary>A number field edits on every key, so the solver waits this long, and edits closer than the other count as one for UNDO, ms.</summary>
    private const long SettleMs = 350, SameEditMs = 1500;

    private static readonly List<MissionPlan> _undo = new();
    private static string _lastField = "";
    private static long _lastEditMs;
    private static MissionPlan? _keyOf;
    private static string _key = "";
    private static Job? _job;
    private static string _solvedKey = "";
    private static bool _reread;

    public static Vehicle? Source { get; private set; }
    public static PlanSystem? System { get; private set; }
    public static MissionPlan? Plan { get; private set; }
    /// <summary>The last solution. It may belong to an earlier state of the plan while <see cref="Running"/>.</summary>
    public static PlanSolution? Solution { get; private set; }
    /// <summary>The one before it, when it had the same events.</summary>
    public static PlanSolution? Before { get; private set; }
    public static LaunchPlan? Launch { get; private set; }
    public static IReadOnlyList<PlannerTrade> Trades { get; private set; } = Array.Empty<PlannerTrade>();
    public static string Failure { get; private set; } = "";
    /// <summary>What the last edit did beyond what was asked.</summary>
    public static string Note = "";
    /// <summary>The start of the departure window, s from now, as typed. The plan keeps the date it stood for.</summary>
    public static double EarliestS { get; private set; }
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

    public static bool CanUndo => _undo.Count > 0;
    public static bool Solved => !Running && Solution is { Ok: true };

    public static void SetSource(Vehicle source)
    {
        if (ReferenceEquals(source, Source) && (Plan != null || Failure.Length > 0))
            return;
        Drop();
        Source = source;
        New();
    }

    /// <summary>A plan with only the departure.</summary>
    public static void New()
    {
        if (Source == null || !Read())
            return;
        if (Plan != null)
            Remember();
        EarliestS = 0.0;
        Plan = new MissionPlan { Events = new[] { PlannerFrame.Start(System!, Source) }, Earliest = PlannerFrame.Now };
        Note = "";
        Open(0);
    }

    private static bool Read()
    {
        try
        {
            System = PlannerFrame.Read(Source!, 4000.0);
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
    public static void Set(MissionPlan? plan, string note = "", string field = "")
    {
        Note = note;
        if (plan == null || Plan == null || plan.Key() == Key)
            return;
        long now = Environment.TickCount64;
        if (field.Length == 0 || field != _lastField || now - _lastEditMs > SameEditMs)
            Remember();
        _lastField = field;
        _lastEditMs = now;
        Plan = plan;
        if (Page > 2 * plan.Last + 1)
            Page = 0;
        Version++;
    }

    public static void SetEvent(int index, PlanEvent now, string field = "") => Set(PlanEdit.Fix(System!, Plan!.With(index, now)), field: field.Length > 0 ? field + index : "");

    public static void Undo()
    {
        if (_undo.Count == 0)
            return;
        Plan = PlanEdit.Fix(System!, _undo[^1]);
        _lastField = "";
        _undo.RemoveAt(_undo.Count - 1);
        Note = "";
        if (Page > 2 * Plan.Last + 1)
            Page = 0;
        Version++;
    }

    private static void Remember()
    {
        _undo.Add(Plan!);
        if (_undo.Count > MostUndo)
            _undo.RemoveAt(0);
    }

    public static void SetEarliest(double seconds)
    {
        EarliestS = Math.Max(0.0, seconds);
        Set(Plan! with { Earliest = PlannerFrame.Now + EarliestS / PlannerFrame.DayS });
    }

    /// <summary>Puts a plan with held dates in place, with a window around its departure for when they are released.</summary>
    public static void SetHeld(MissionPlan plan, double departDays, string note)
    {
        const double HalfDays = 60.0;
        double now = PlannerFrame.Now, from = Math.Max(now, departDays - HalfDays);
        EarliestS = (from - now) * PlannerFrame.DayS;
        Set(plan with { Earliest = from, Window = departDays + HalfDays - from }, note);
    }

    /// <summary>Reads the bodies and the craft again, moves the window on to now, and solves.</summary>
    public static void Again()
    {
        if (Source == null || !Read())
            return;
        PlanEvent start = PlannerFrame.Start(System!, Source);
        if (Plan == null || Plan.Events[0].Body != start.Body)
        {
            New();
            return;
        }
        // The craft has left the ground since.
        if (Plan.Events[0].FromSite && !start.FromSite)
            Plan = Plan.With(0, start);
        Plan = PlanEdit.Fix(System!, Plan with { Earliest = PlannerFrame.Now + EarliestS / PlannerFrame.DayS });
        _reread = true;
        Version++;
    }

    public static void Open(int page)
    {
        Page = Plan == null ? 0 : Math.Clamp(page, 0, 2 * Plan.Last + 1);
        Version++;
    }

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
        string key = Key;
        if (_job is { } job)
        {
            if (job.Key != key || _reread)
                job.Stop.Cancel();
            else if (job.Main.IsCompletedSuccessfully && _solvedKey != key)
                Take(job, key);
            // One worker at a time: the next starts when the old one has stopped.
            if (!job.Main.IsCompleted || !job.Trades.IsCompleted)
                return;
            if (job.Key == key && !_reread)
            {
                if (job.Main.IsFaulted)
                    Fail(job.Main.Exception!, key);
                else if (job.Trades.IsCanceled && job.Main.IsCompletedSuccessfully)
                    _solvedKey = "";
                else if (job.Trades.IsCompletedSuccessfully)
                    Trades = job.Trades.Result;
                else if (job.Trades.IsFaulted)
                    LogHelper.WarnOnce("planner:trades", $"[AFC] The landing trades of the mission planner failed: {job.Trades.Exception}");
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

    private static void Begin(string key)
    {
        PlanSystem system = System!;
        MissionPlan plan = Plan!;
        var stop = new CancellationTokenSource();
        CancellationToken token = stop.Token;
        PlannerTrade[] trades = Variants(system, plan);
        Trades = trades;
        Task<Answer> main = Task.Run(() =>
        {
            PlanSolution s = PlanSolver.Solve(system, plan, token);
            LaunchPlan? launch = s.Ok && plan.Events[0].FromSite ? PlanLaunch.Find(system, plan.Events[0], plan.Events[1], s.Legs[0], plan.Earliest) : null;
            return new Answer(s, launch);
        }, token);
        Task<PlannerTrade[]> others = main.ContinueWith(_ => trades.Select(t =>
        {
            PlanEvent last = plan.Events[plan.Last] with { FromOrbit = t.FromOrbit, Light = t.Light };
            return t with { Solution = PlanSolver.Solve(system, plan.With(plan.Last, last), token) };
        }).ToArray(), token, TaskContinuationOptions.OnlyOnRanToCompletion, TaskScheduler.Default);
        _job = new Job { Key = key, Stop = stop, Main = main, Trades = others };
    }

    private static PlannerTrade[] Variants(PlanSystem system, MissionPlan plan)
    {
        PlanEvent last = plan.Events[plan.Last];
        if (last.Goal != PlanGoal.Land)
            return Array.Empty<PlannerTrade>();
        var trades = new List<PlannerTrade>();
        if (!system[last.Body].LandsFromOrbit)
        {
            trades.Add(new("DIRECT, LIGHT OFF", false, LightLimit.Off, null));
            trades.Add(new("DIRECT, LIGHT REQ", false, LightLimit.Require, null));
        }
        trades.Add(new("CAPTURE, LIGHT OFF", true, LightLimit.Off, null));
        trades.Add(new("CAPTURE, LIGHT REQ", true, LightLimit.Require, null));
        return trades.ToArray();
    }

    private static void Take(Job job, string key)
    {
        Answer answer = job.Main.Result;
        static string Shape(MissionPlan plan) => string.Join('|', plan.Events.Select(e => e.Body));
        Before = Solution is { Ok: true } old && answer.Solution.Ok && Shape(old.Plan) == Shape(answer.Solution.Plan) ? old : null;
        Solution = answer.Solution;
        Launch = answer.Launch;
        Failure = "";
        _solvedKey = key;
        Version++;
    }

    private static void Fail(Exception ex, string key)
    {
        Solution = PlanSolution.Fail(Plan!, "SOLVER FAILED. SEE LOG.");
        Before = null;
        Launch = null;
        _solvedKey = key;
        Version++;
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
        System = null;
        Plan = null;
        Solution = Before = null;
        Launch = null;
        Trades = Array.Empty<PlannerTrade>();
        Failure = Note = "";
        EarliestS = 0.0;
        Page = 0;
        Version++;
    }

    public static void OnVehicleDisposed(Vehicle vehicle)
    {
        if (!ReferenceEquals(vehicle, Source))
            return;
        Drop();
        Source = null;
    }

    public static void Reset()
    {
        Drop();
        Source = null;
    }
}
