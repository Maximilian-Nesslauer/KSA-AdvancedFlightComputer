using System;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Transfer;
using AdvancedFlightComputer.Features.Ui.Logic;
using AdvancedFlightComputer.Planner.Engine;
using Brutal.Logging;
using KSA;

namespace AdvancedFlightComputer.Features.Planner;

/// <summary>
/// Solves the rest of a flown plan again after each burn, once the craft is about the star, and puts it in the place of the held one when it is clearly cheaper (see <see cref="PlanAgain"/>). It goes on with
/// the page closed, for the craft in control. It makes no burn. The game is read on the main thread, and one worker does the search.
/// </summary>
internal static class PlannerAgain
{
    // How long after a search that came too late the next one starts, ms, how long a search takes at least, s, how much longer than the last one it may take, and the most of the flight it may cover under warp, days.
    private const long AfterMs = 5000;
    private const double SearchS = 5.0, SearchShare = 1.5, MostWarpDays = 10.0;

    private sealed record Job(Vehicle Craft, PlanFlight Flight, CraftState From, long StartedMs, CancellationTokenSource Stop, Task<PlanAgain> Run);
    private sealed record Check(Vehicle Craft, CancellationTokenSource Stop, Task<NextBurn> Run);

    private static Job? _job;
    private static Check? _check;
    private static long _notBeforeMs;
    // How long the last search took, s. With moons at the end of the plan it is much longer than without.
    private static double _tookS;
    // The craft whose player pressed RE-SOLVE.
    private static string _asked = "";

    /// <summary>A worker solves the rest of the plan of this craft.</summary>
    public static bool Solving(Vehicle? craft) => _job is { } job && ReferenceEquals(job.Craft, craft);

    /// <summary>RE-SOLVE on the plan that a craft flies. Returns what the page says to it.</summary>
    public static string Ask(Vehicle craft)
    {
        if (PlannerBurns.Held(craft.Id) is not { Solved: not null } held)
            return PlannerText.FlownKept;
        if (CourseCorrector.BurnPlanned(craft))
            return PlannerText.DeleteBurn;
        if (PlannerBurns.State(craft) is not { Centre: "" } now || PlannerSession.System is not { } system)
            return PlannerText.RestWaits;
        if (!PlanAgain.Can(system, held, now))
            return PlannerText.RestClose;
        if (!held.Due)
            PlannerBurns.Swap(held, held with { Due = true });
        _asked = craft.Id;
        _notBeforeMs = 0;
        return "";
    }

    /// <summary>Starts, takes and drops the searches. Called some times each second from the frame of the game, so it is only a look when nothing is due.</summary>
    internal static void Look()
    {
        LookAtCheck();
        Vehicle? craft = Program.ControlledVehicle;
        PlanFlight? held = PlannerBurns.Held(craft?.Id);
        if (_job is { } job)
        {
            // A burn, an edit or another craft comes first.
            if (!ReferenceEquals(job.Craft, craft) || !ReferenceEquals(job.Flight, held) || !Free(craft!))
                job.Stop.Cancel();
            if (!job.Run.IsCompleted)
                return;
            _job = null;
            if (job.Run.IsCompletedSuccessfully)
                _tookS = (Environment.TickCount64 - job.StartedMs) / 1000.0;
            Take(job, craft, held);
            job.Stop.Dispose();
            return;
        }
        if (craft is not { IsDisposed: false } || held is not { Due: true } || Environment.TickCount64 < _notBeforeMs || !Free(craft) || PlannerBurns.State(craft) is not { Centre: "" } now)
            return;
        _notBeforeMs = Environment.TickCount64 + AfterMs;
        CraftLimits limits = PlannerBurns.Limits(craft);
        // Under warp the first burn has to be ahead still when the search is done. Faster than this the search waits.
        double passes = Universe.GetSimulationSpeed() * Math.Max(SearchS, SearchShare * _tookS) / PlannerFrame.DayS;
        if (passes > MostWarpDays)
            return;
        limits = limits with { LeadDays = limits.LeadDays + passes };
        PlanSystem system;
        try
        {
            system = PlannerFrame.Read(craft, 4000.0);
        }
        catch (InvalidOperationException)
        {
            return;
        }
        if (!PlanAgain.Can(system, held, now))
        {
            // Close to the next event it stays as it is, and stays due for the coast after that one. A flyby can have no burn that would ask again.
            if (held.Legs.Skip(held.At(system, now).Leg + 1).All(l => l.Centre.Length > 0))
                Done(held);
            return;
        }
        var refine = new PlanRefine { Islands = Math.Clamp(Environment.ProcessorCount / 2, 1, 4) };
        var stop = new CancellationTokenSource();
        CancellationToken token = stop.Token;
        _job = new Job(craft, held, now, Environment.TickCount64, stop, Task.Run(() => PlanAgain.Find(system, held, now, limits, refine, token), token));
    }

    // The flight plan is empty, and the page has no edit that this craft could take.
    private static bool Free(Vehicle craft) => !CourseCorrector.BurnPlanned(craft) && PlannerBurns.Shown(craft) != PlanShown.Changed;

    private static void Done(PlanFlight held)
    {
        PlannerBurns.Swap(held, held with { Due = false });
        _asked = "";
    }

    private static void Take(Job job, Vehicle? craft, PlanFlight? held)
    {
        if (!ReferenceEquals(job.Craft, craft) || !ReferenceEquals(job.Flight, held) || job.Run.IsCanceled || !Free(craft!))
            return;
        if (job.Run.IsFaulted)
        {
            LogHelper.WarnOnce("planner:again", $"[AFC] The rest of the mission plan could not be solved again: {job.Run.Exception}");
            Done(held!);
            return;
        }
        bool shows = PlannerBurns.Shown(craft) == PlanShown.Flown, asked = _asked == craft!.Id;
        PlanAgain found = job.Run.Result;
        if (found.Flight is not { } next)
        {
            DefaultCategory.Log.Info($"[AFC] Mission plan of {craft.Id}: solved again and kept, {found.Why}. {found.Held:F0} m/s left, {found.New:F0} m/s the other way.");
            Done(held!);
            if (asked && shows)
                PlannerSession.Note = PlannerText.RestKept;
            return;
        }
        // The answer is for the coast of that time, and its first burn has to be ahead.
        FlownLeg on = next.Legs[next.Leg];
        double mu = craft.Parent.Mu / 1e9;
        if (PlannerBurns.State(craft) is not { Centre: "" } now || PlannerBurns.Turned(mu, job.From, now) || !((on.FixAt ?? on.BurnAt ?? on.Arrive) > now.T + 0.5 * PlannerBurns.Limits(craft).LeadDays))
            return;
        PlannerBurns.Swap(held!, next);
        _asked = "";
        DefaultCategory.Log.Info($"[AFC] Mission plan of {craft.Id}: the rest solved again, {found.New:F0} m/s left in place of {found.Held:F0}, end {next.Changed!.Days:+0.0;-0.0} d.");
        PlannerBurns.Clear();
        if (shows)
            PlannerSession.SolveAgain();
    }

    #region Rest of a departure

    /// <summary>After a departure burn, while the craft is still at the body it leaves: the rest of a burn that ended early is cheap only there and then, so the player hears of it without the page.</summary>
    internal static void CheckDeparture(Vehicle craft, PlanFlight flight, CraftState now)
    {
        _check?.Stop.Cancel();
        _check = null;
        PlanSystem system;
        try
        {
            system = flight.Seen(PlannerFrame.Read(craft, 4000.0));
        }
        catch (InvalidOperationException)
        {
            return;
        }
        CraftLimits limits = PlannerBurns.Limits(craft);
        var stop = new CancellationTokenSource();
        CancellationToken token = stop.Token;
        _check = new Check(craft, stop, Task.Run(() => PlanNext.Find(system, flight.At(system, now), now, limits, token), token));
    }

    private static void LookAtCheck()
    {
        if (_check is not { Run.IsCompleted: true } check)
            return;
        _check = null;
        if (check.Run.IsCompletedSuccessfully && !check.Craft.IsDisposed && check.Run.Result is { Ready: true, Kind: NextKind.Departure } rest && PlannerBurns.State(check.Craft)?.Centre == rest.Centre)
            AfcAlerts.Warning(check.Craft.Id + ": " + PlannerText.DepartureOff(rest.Dv), check.Craft);
        else if (check.Run.IsFaulted)
            LogHelper.WarnOnce("planner:check", $"[AFC] The rest of the departure could not be worked out: {check.Run.Exception}");
        check.Stop.Dispose();
    }

    #endregion

    /// <summary>Drops what runs. The flight remembers that it is due.</summary>
    internal static void Stop()
    {
        // The workers hold no game object, so they may run out on their own.
        _job?.Stop.Cancel();
        _check?.Stop.Cancel();
        _job = null;
        _check = null;
        _notBeforeMs = 0;
        _tookS = 0.0;
        _asked = "";
    }
}
