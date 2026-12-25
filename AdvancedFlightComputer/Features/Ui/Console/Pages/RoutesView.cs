using System;
using System.Collections.Generic;
using System.Linq;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Routes;
using AdvancedFlightComputer.Features.Ui.Canvas;
using AdvancedFlightComputer.Features.Ui.Logic;
using AdvancedFlightComputer.Routes.Engine;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;
// The game may have a type of the same name.
using Route = AdvancedFlightComputer.Routes.Engine.Route;

namespace AdvancedFlightComputer.Features.Ui.Console.Pages;

/// <summary>The FLYBYS view of TRANSFER: a background search for routes past other bodies, listed with their dates and costs. It adds no burn, because a route that a burn starts has to be aimed through the spheres of influence first.</summary>
internal static class RoutesView
{
    private static readonly List<TransferObject> _destinations = new();
    private static readonly List<string> _bodies = new();

    /// <summary>Whether TRANSFER shows this view in place of the porkchop.</summary>
    public static bool Active;

    public static void DrawViewRow()
    {
        int picked = ConsoleUi.ChoiceRow("PLAN", "AfcTransferView", RouteText.Views, Active ? 1 : 0, default, RouteText.ViewCards);
        if (picked < 0 || picked == 1 == Active)
            return;
        Active = picked == 1;
        ConsoleUi.ShapeChanged = true;
    }

    public static CommitSpec Draw(in PageContext ctx, Vehicle source)
    {
        RouteSession.SetSource(source);
        RouteSession.Poll();

        ctx.ToInputs();
        using (new ImGuiDisabledScope(RouteSession.Running))
        {
            DrawDestination(source);
            DrawInputs();
        }
        ctx.ToPicture();
        DrawResults();
        return BuildCommit();
    }

    private static void DrawDestination(Vehicle source)
    {
        RouteFrame.Destinations(source, _destinations);
        if (_destinations.Count == 0)
        {
            ConsoleUi.Readout("DESTINATION".AsSpan(), "NONE AVAILABLE".AsSpan());
            return;
        }
        TransferObject selected = default!;
        bool found = false;
        foreach (TransferObject option in _destinations)
        {
            if (!ReferenceEquals(option.Body, RouteSession.Destination))
                continue;
            selected = option;
            found = true;
        }
        if (!found)
        {
            selected = TransferPage.DefaultDestination(source, _destinations);
            if (selected.Body is IOrbiter first)
                RouteSession.SetDestination(first);
        }
        string before = selected.GetKey();
        if (ConsoleUi.ComboRow("DESTINATION".AsSpan(), "AfcRouteDestination".AsSpan(), ref selected, _destinations)
            && selected.GetKey() != before && selected.Body is IOrbiter picked)
            RouteSession.SetDestination(picked);
    }

    private static void DrawInputs()
    {
        int arrival = ConsoleUi.ChoiceRow("ARRIVAL", "AfcRouteArrival", RouteText.Arrivals, (int)RouteSession.Arrival, default, RouteText.ArrivalCards);
        if (arrival >= 0)
            RouteSession.Arrival = (RouteArrival)arrival;

        int order = ConsoleUi.ChoiceRow("ORDER", "AfcRouteOrder", RouteText.Orders, RouteSession.FixedSequence ? 1 : 0, default, RouteText.OrderCards);
        if (order >= 0 && order == 1 != RouteSession.FixedSequence)
        {
            RouteSession.FixedSequence = order == 1;
            ConsoleUi.ShapeChanged = true;
        }
        if (RouteSession.FixedSequence)
            DrawSequence();
        else
        {
            var counts = new string[RouteSession.MostFlybys + 1];
            for (int i = 0; i < counts.Length; i++)
                counts[i] = i.ToString(Fmt.Inv);
            int most = ConsoleUi.ChoiceRow("MAX FLYBYS", "AfcRouteFlybys", counts, RouteSession.MaxFlybys);
            if (most >= 0)
                RouteSession.MaxFlybys = most;
        }

        double earliest = RouteSession.EarliestS, latest = RouteSession.LatestS, leg = RouteSession.MaxLegS;
        if (ConsoleUi.TimeRow("EARLIEST DEPARTURE", "AfcRouteFrom", ref earliest, RouteText.WindowTip))
            RouteSession.EarliestS = Math.Max(0.0, earliest);
        if (ConsoleUi.TimeRow("LATEST DEPARTURE", "AfcRouteTo", ref latest, RouteText.WindowTip))
            RouteSession.LatestS = Math.Max(0.0, latest);
        if (ConsoleUi.TimeRow("MAX LEG TIME", "AfcRouteLeg", ref leg, RouteText.LegTip))
            RouteSession.MaxLegS = Math.Max(60.0, leg);
        double cost = RouteSession.TimeCostPerDay;
        if (ConsoleUi.InputDoubleRow("TIME COST".AsSpan(), "##AfcRouteTimeCost"u8, ref cost, 1.0, 10.0, "%.1f"u8, RouteText.TimeCostTip.AsSpan(), unit: "m/s per day"))
            RouteSession.TimeCostPerDay = double.IsFinite(cost) ? Math.Clamp(cost, 0.0, 10000.0) : 0.0;
    }

    // One row per flyby picked, and one more to add the next. NONE ends the list there.
    private static void DrawSequence()
    {
        if (RouteSession.Destination is not { } destination || Transfer.TransferSession.Source is not { } source)
            return;
        RouteFrame.FlybyBodies(source, destination, _bodies);
        List<string> sequence = RouteSession.Sequence;
        var options = new List<string>(_bodies.Count + 1) { RouteText.NoMore };
        options.AddRange(_bodies);
        for (int i = 0; i <= Math.Min(sequence.Count, RouteSession.MostFlybys - 1); i++)
        {
            int active = i < sequence.Count ? options.IndexOf(sequence[i]) : 0;
            int picked = ConsoleUi.ComboRow(("FLYBY " + (i + 1).ToString(Fmt.Inv)).AsSpan(), ("AfcRouteBody" + i.ToString(Fmt.Inv)).AsSpan(), active, options);
            if (picked < 0)
                continue;
            if (picked == 0)
                sequence.RemoveRange(i, sequence.Count - i);
            else if (i < sequence.Count)
                sequence[i] = options[picked];
            else
                sequence.Add(options[picked]);
            ConsoleUi.ShapeChanged = true;
            break;
        }
    }

    private static void DrawResults()
    {
        if (RouteSession.Running)
            DrawProgress();
        if (RouteSession.Failure.Length > 0)
            ConsoleUi.WarningWrapped(RouteSession.Failure);
        if (RouteSession.Frame is not { } frame || !RouteSession.Solved)
        {
            if (!RouteSession.Running)
                Picture.EmptyState(RouteText.Empty);
            return;
        }
        if (RouteSession.Routes.Count == 0)
        {
            Picture.EmptyState(RouteText.None);
            return;
        }

        IReadOnlyList<Route> routes = RouteSession.Routes;
        var rows = new string[routes.Count][];
        for (int i = 0; i < rows.Length; i++)
            rows[i] = RouteText.Row(FlybyNames(frame, routes[i]), RouteSession.FromNow(routes[i].Depart), routes[i].FlightTime, routes[i].TotalDv, RouteSession.IsRefined(routes[i]));
        int picked = ConsoleUi.ChoiceTable("AfcRoutes", RouteText.Heads, rows, RouteSession.Selected, headTip: RouteText.DvTip, radio: true);
        if (picked >= 0)
            RouteSession.Select(picked);
        if (RouteSession.SelectedRoute is { } route)
            DrawRoute(frame, route);
        ConsoleUi.MutedWrapped(RouteText.PlanOnly);
    }

    private static string[] FlybyNames(RouteFrame frame, Route route) => route.Legs.Skip(1).Select(leg => frame.Name(leg.From)).ToArray();

    private static void DrawRoute(RouteFrame frame, Route route)
    {
        ConsoleUi.Gap();
        for (int i = 0; i < route.Legs.Count; i++)
        {
            RouteLeg leg = route.Legs[i];
            string text = i == 0
                ? RouteText.Burn(RouteSession.FromNow(leg.Depart), route.DepartureDv)
                : RouteText.Flyby(RouteSession.FromNow(leg.Depart), leg.Flyby.Radius - frame.System.Bodies[leg.From].Radius, leg.Flyby.Dv);
            ConsoleUi.Readout(frame.Name(leg.From).AsSpan(), text.AsSpan());
            if (leg.Burn.Length >= 0.5)
                ConsoleUi.Readout("BURN".AsSpan(), RouteText.Burn(RouteSession.FromNow(leg.BurnTime), leg.Burn.Length).AsSpan());
        }
        ConsoleUi.Readout(frame.Name(frame.To).AsSpan(),
            RouteText.Arrive(RouteSession.FromNow(route.Arrive), route.ArrivalDv, route.VinfArrive, route.ArrivalDv > 0.0).AsSpan());
        ConsoleUi.Readout("DEPARTURE SPEED".AsSpan(), Fmt.DvWhole(route.VinfLaunch).AsSpan());
        ConsoleUi.Readout("TOTAL DV".AsSpan(), Fmt.DvWhole(route.TotalDv).AsSpan());
    }

    private static void DrawProgress()
    {
        RouteProgress progress = RouteSession.Progress;
        string[] now = RouteSession.Frame is { } frame ? progress.Route.Where(k => k < frame.System.Bodies.Count).Select(frame.Name).ToArray() : Array.Empty<string>();
        using (PictureScope pic = Picture.Open(Picture.EmptyHeight))
        {
            PictureFrame f = pic.Frame;
            float s = f.Scale;
            float share = (float)Math.Clamp(progress.Share, 0.0, 1.0);
            float mid = f.Center.Y + 10f * s;
            f.Dl.AddRectFilled(new float2(f.Min.X + 10f * s, mid - 6f * s), new float2(f.Max.X - 10f * s, mid + 6f * s), Palette.Grid.A(0.5f), 3f * s);
            f.Dl.AddRectFilled(new float2(f.Min.X + 10f * s, mid - 6f * s), new float2(f.Min.X + 10f * s + (f.Width - 20f * s) * share, mid + 6f * s), Palette.Dim.A(0.85f), 3f * s);
            f.Dl.AddText(new float2(f.Min.X + 10f * s, mid - 28f * s), Palette.Text.Solid, RouteText.Running(RouteSession.Refining, share, now, progress.BestScore));
        }
    }

    private static CommitSpec BuildCommit()
    {
        if (RouteSession.Running)
            return new CommitSpec(PageText.CancelVerb, FlownBy.Nobody, Tooltip: RouteText.CancelTip, Act: RouteSession.Cancel, Quiet: true, Plans: true);

        string refusal = RouteSession.SolveRefusal();
        if (RouteSession.SelectedRoute is not { } route || RouteSession.Stale)
            return new CommitSpec(PlanVerbs.Calculate, FlownBy.Nobody, refusal, RouteSession.Stale ? RouteText.Changed : "", Tooltip: RouteText.SolveTip, Act: RouteSession.Solve, Plans: true);

        // The secondary solves again from now, so it only reads and needs no control of the craft.
        var again = new CommitAction("RE-SOLVE", refusal, RouteText.SolveTip, RouteSession.Solve, Danger: false, Ungated: true);
        string answer = RouteText.Answer(route.TotalDv, RouteSession.FromNow(route.Depart));
        return RouteSession.IsRefined(route)
            ? CommitSpec.StatusOnly(answer) with { Secondary = again }
            : new CommitSpec(RouteText.RefineVerb, FlownBy.Nobody, Status: answer, Tooltip: RouteText.RefineTip, Act: RouteSession.Refine, Secondary: again, Plans: true);
    }

    public static void Reset()
    {
        Active = false;
        _destinations.Clear();
        _bodies.Clear();
    }
}
