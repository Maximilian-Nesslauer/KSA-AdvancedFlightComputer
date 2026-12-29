using System;
using System.Linq;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Guidance;
using AdvancedFlightComputer.Planner.Engine;
using KSA;

namespace AdvancedFlightComputer.Features.Planner;

/// <summary>The craft in the air, for the entry windows of the planner: as measured by the belly-first sweep of entry guidance, or as typed. One craft flies a plan, so all its events share it.</summary>
internal static class PlannerEntry
{
    // A blunt craft with some lift, until the real one is measured or typed.
    private static readonly EntryCraft Usual = new(300.0, 0.3, 4.0);

    private static EntryCraft? _known;
    private static KsaAeroSweep.Job? _job;
    private static Vehicle? _craft;

    /// <summary>The numbers of the craft are made up, because nobody measured or typed them.</summary>
    public static bool Assumed(PlanEvent e) => e.MeetsAir && !e.SetAngles && e.Ship == Usual && _known != Usual;

    public static string Status { get; private set; } = "";
    public static bool Running => _job != null;

    /// <summary>Gives the craft to the events that go through air and have none.</summary>
    public static MissionPlan Fill(PlanSystem system, MissionPlan plan)
    {
        bool Lacks(PlanEvent e) => e.Ship == null && e.MeetsAir && system.Find(e.Body) is { Air: not null };
        if (!plan.Events.Any(Lacks))
            return plan;
        EntryCraft craft = plan.Events.Select(e => e.Ship).FirstOrDefault(x => x != null) ?? _known ?? Usual;
        return plan.With(plan.Events.Select(e => Lacks(e) ? e with { Ship = craft } : e).ToArray());
    }

    /// <summary>Puts a craft in all events of the plan.</summary>
    public static void Use(EntryCraft craft)
    {
        _known = craft;
        if (PlannerSession.Plan is { } plan && PlannerSession.System is { } system)
            PlannerSession.Set(plan.With(plan.Events.Select(e => e.MeetsAir && system.Find(e.Body) is { Air: not null } ? e with { Ship = craft } : e).ToArray()), field: "ship");
    }

    /// <summary>Starts the sweep of the craft in the air of a body.</summary>
    public static void Measure(Vehicle craft, string body)
    {
        if (_job != null || Universe.CurrentSystem?.All.AsSpan().ToArray().FirstOrDefault(a => a.Id == body) is not IParentBody parent)
            return;
        if (!GuidanceWindow.StartEntryMeasure(craft, parent, out _job, out string error))
        {
            _job = null;
            Status = "SWEEP FAILED: " + error.ToUpperInvariant();
            return;
        }
        _craft = craft;
        Status = "";
    }

    public static void Poll()
    {
        if (_job is not { } job)
            return;
        if (_craft is not { IsDisposed: false } craft)
        {
            _job = null;
            return;
        }
        if (!job.TryTake(out KsaAeroSweep.Result aero, out string error))
            return;
        _job = null;
        if (!GuidanceWindow.EntryMeasured(craft, aero, out double ballistic, out double liftToDrag, out double maxG, out string why))
        {
            Status = "NO ENTRY MODEL: " + (why.Length > 0 ? why : error.ToUpperInvariant());
            return;
        }
        Status = "MEASURED: " + craft.Id.ToUpperInvariant();
        // Rounded, so that a little propellant used does not plan everything again.
        Use(new EntryCraft(Math.Max(1.0, Math.Round(ballistic)), Math.Round(liftToDrag, 3), Math.Round(maxG, 2)));
    }

    public static void Reset()
    {
        _known = null;
        _job = null;
        _craft = null;
        Status = "";
    }
}
