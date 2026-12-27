using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Planner;
using AdvancedFlightComputer.Features.Routes;
using AdvancedFlightComputer.Features.Ui.Canvas;
using AdvancedFlightComputer.Features.Ui.Logic;
using AdvancedFlightComputer.Planner.Engine;
using AdvancedFlightComputer.Routes.Engine;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;
// The game may have a type of the same name.
using Route = AdvancedFlightComputer.Routes.Engine.Route;

namespace AdvancedFlightComputer.Features.Ui.Console.Pages;

/// <summary>
/// The route search of the mission planner (<see cref="PlannerView"/>): a background search for routes past other bodies, listed with their dates and costs. A click on one puts it in the plan, which shows it on the
/// map and in the stages. It adds no burn, because a route that a burn starts has to be aimed through the spheres of influence first.
/// </summary>
internal static class RoutesView
{
    private static readonly List<string> _bodies = new();

    /// <param name="places">The names and labels of what the route can go to.</param>
    public static CommitSpec Draw(in PageContext ctx, Vehicle? craft, PlanEvent start, (List<string> Names, List<string> Labels) places)
    {
        RouteSession.SetStart(craft, start.Body, start.Pe);
        ctx.ToInputs();
        using (new ImGuiDisabledScope(RouteSession.Searching))
        {
            DrawDestination(craft, start.Body, places.Names, places.Labels);
            DrawInputs();
        }
        ctx.ToPicture();
        DrawResults();
        return BuildCommit();
    }

    private static void DrawDestination(Vehicle? craft, string start, List<string> names, List<string> labels)
    {
        if (!names.Contains(RouteSession.Destination) || RouteSession.Destination == start)
            RouteSession.SetDestination(Default(craft, start, names));
        int picked = ConsoleUi.ComboRow("DESTINATION".AsSpan(), "AfcRouteDestination".AsSpan(), names.IndexOf(RouteSession.Destination), labels);
        if (picked >= 0 && names[picked] != start)
            RouteSession.SetDestination(names[picked]);
    }

    // The mission of the craft, then its target, then the first body with a route to it.
    private static string Default(Vehicle? craft, string start, List<string> names)
    {
        string[] wanted = craft == null ? Array.Empty<string>() : new[] { VehicleMissionTransfer.FindDestinationId(craft) ?? "", (craft.Target as Astronomical)?.Id ?? "" };
        return wanted.Concat(names).FirstOrDefault(name => name != start && names.Contains(name) && RouteFrame.Find(craft, start, name) != null) ?? "";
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
        if (RouteSession.Ends is not { } ends)
            return;
        RouteFrame.FlybyBodies(in ends, _bodies);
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
        if (RouteSession.Searching)
            DrawProgress();
        if (RouteSession.Failure.Length > 0)
            ConsoleUi.WarningWrapped(RouteSession.Failure);
        if (RouteSession.Frame is not { } frame || !RouteSession.Solved)
        {
            if (!RouteSession.Searching)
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
            rows[i] = RouteText.Row(FlybyNames(frame, routes[i]), RouteSession.FromNow(routes[i].Depart), routes[i].FlightTime, RouteSession.Dv(routes[i]),
                ReferenceEquals(routes[i], RouteSession.Refined) ? RouteState.Refining : RouteSession.IsRefined(routes[i]) ? RouteState.Refined : RouteState.Found);
        int picked = ConsoleUi.ChoiceTable("AfcRoutes", RouteText.Heads, rows, RouteSession.Selected, headTip: RouteText.DvTip, radio: true);
        if (picked >= 0)
        {
            RouteSession.Select(picked);
            PlannerView.ShowRoute();
        }
        if (RouteSession.Refining)
        {
            RouteProgress progress = RouteSession.Progress;
            ConsoleUi.MutedWrapped(RouteText.RefiningNow(RouteSession.RefinedCount + 1, routes.Count, progress.Share, Best(progress)));
        }
    }

    // The search counts as far as the planet, so its best is not one of the list when that goes on to a moon.
    private static double Best(in RouteProgress progress) => RouteSession.Onward ? double.PositiveInfinity : progress.BestScore;

    private static void Solve() => RouteSession.Solve(Onward);

    // The way on to a moon of another planet, by the estimate the planner searches dates with.
    private static Func<Route, double>? Onward(RouteFrame frame)
    {
        if (PlannerSession.System is not { } system || system.Find(RouteSession.Destination) is not { Craft: false, Parent: { } planet } moon || planet.Name != frame.Target.Name)
            return null;
        PlanEvent at = RouteSession.CaptureAt(planet) is var (pe, _) ? PlanEdit.Make(planet, GoalChoice.Capture) with { Pe = pe } : PlanEdit.Make(planet, GoalChoice.Capture);
        PlanEvent next = MoonEvent(moon, RouteSession.Arrival);
        // The tables take a moment, and the search takes longer, so a worker makes them meanwhile.
        bool[] kinds = next is { Then: Outcome.Orbit, Lowers: false } ? new[] { false, true } : new[] { false };
        Task<MoonCost[]> ways = Task.Run(() => kinds.Select(direct => new MoonCost(system, at, next, direct)).ToArray());
        return route =>
        {
            AdvancedFlightComputer.Routes.Engine.Vector v = frame.Common(route.Legs[^1].VinfIn) * 1e-3;
            return ways.Result.Min(way => way.Of(new V3(v.X, v.Y, v.Z)));
        };
    }

    /// <summary>The event at the moon a route goes on to.</summary>
    public static PlanEvent MoonEvent(PlanBody moon, RouteArrival arrival)
    {
        PlanEvent e = PlanEdit.Make(moon, arrival == RouteArrival.Flyby ? GoalChoice.Flyby : GoalChoice.Capture);
        return arrival == RouteArrival.Ellipse ? PlanEdit.Loose(moon, e) : e;
    }

    private static string[] FlybyNames(RouteFrame frame, Route route) => route.Legs.Skip(1).Select(leg => frame.Name(leg.From)).ToArray();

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
            f.Dl.AddText(new float2(f.Min.X + 10f * s, mid - 28f * s), Palette.Text.Solid, RouteText.Searching(share, now, Best(progress)));
        }
    }

    private static CommitSpec BuildCommit()
    {
        if (RouteSession.Searching)
            return new CommitSpec(PageText.CancelVerb, FlownBy.Nobody, Tooltip: RouteText.CancelTip, Act: RouteSession.Cancel, Quiet: true, Plans: true);

        string refusal = RouteSession.SolveRefusal();
        if (!RouteSession.Solved || RouteSession.Stale || RouteSession.Routes.Count == 0)
            return new CommitSpec(PlanVerbs.Calculate, FlownBy.Nobody, refusal, RouteSession.Stale ? RouteText.Changed : "", Tooltip: RouteText.SolveTip, Act: Solve, Plans: true);

        // The secondary searches again from now, so it only reads and needs no control of the craft.
        var again = new CommitAction("RE-SOLVE", refusal, RouteText.SolveTip, Solve, Danger: false, Ungated: true);
        string answer = RouteSession.SelectedRoute is { } route ? RouteText.Answer(RouteSession.Dv(route), RouteSession.FromNow(route.Depart)) : RouteText.Pick;
        if (RouteSession.Refining)
            return new CommitSpec(PageText.CancelVerb, FlownBy.Nobody, Status: answer, Tooltip: RouteText.StopTip, Act: RouteSession.Cancel, Secondary: again, Quiet: true, Plans: true);
        return RouteSession.RefinedCount == RouteSession.Routes.Count
            ? CommitSpec.StatusOnly(answer) with { Secondary = again }
            : new CommitSpec(RouteText.RefineVerb, FlownBy.Nobody, Status: answer, Tooltip: RouteText.RefineTip, Act: RouteSession.Refine, Secondary: again, Plans: true);
    }

    public static void Reset()
    {
        _bodies.Clear();
    }
}
