using System;
using System.Collections.Generic;
using System.Linq;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Guidance;
using AdvancedFlightComputer.Features.Routes;
using AdvancedFlightComputer.Features.Ui.Canvas;
using AdvancedFlightComputer.Features.Ui.Logic;
using AdvancedFlightComputer.Planner.Engine;
using AdvancedFlightComputer.Routes.Engine;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;
// The game may have types of the same names.
using Route = AdvancedFlightComputer.Routes.Engine.Route;
using Vector = AdvancedFlightComputer.Routes.Engine.Vector;

namespace AdvancedFlightComputer.Features.Ui.Console.Pages;

/// <summary>The route search of the mission planner (<see cref="PlannerView"/>): a background search for routes past other bodies, listed with their dates and costs, and a page for each event of the one picked. It adds no burn, because a route that a burn starts has to be aimed through the spheres of influence first.</summary>
internal static class RoutesView
{
    private static readonly List<TransferObject> _destinations = new();
    private static readonly List<string> _bodies = new();

    public static CommitSpec Draw(in PageContext ctx, Vehicle source)
    {
        RouteSession.SetSource(source);
        RouteSession.Poll();

        ctx.ToInputs();
        using (new ImGuiDisabledScope(RouteSession.Searching))
        {
            DrawDestination(source);
            DrawInputs();
        }
        ctx.ToPicture();
        DrawResults(source);
        return BuildCommit(source);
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

    private static void DrawResults(Vehicle source)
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
            rows[i] = RouteText.Row(FlybyNames(frame, routes[i]), RouteSession.FromNow(routes[i].Depart), routes[i].FlightTime, routes[i].TotalDv,
                ReferenceEquals(routes[i], RouteSession.Refined) ? RouteState.Refining : RouteSession.IsRefined(routes[i]) ? RouteState.Refined : RouteState.Found);
        int picked = ConsoleUi.ChoiceTable("AfcRoutes", RouteText.Heads, rows, RouteSession.Selected, headTip: RouteText.DvTip, radio: true);
        if (picked >= 0)
            RouteSession.Select(picked);
        if (RouteSession.Refining)
        {
            RouteProgress progress = RouteSession.Progress;
            ConsoleUi.MutedWrapped(RouteText.RefiningNow(RouteSession.RefinedCount + 1, routes.Count, progress.Share, progress.BestScore));
        }
        if (RouteSession.SelectedRoute is { } route)
        {
            if (ConsoleUi.ButtonRow("ROUTE IN PLAN", PlannerText.UseVerb, "AfcRouteUse", PlannerText.UseTip))
                PlannerView.UseRoute(frame.EpochS + route.Depart, route.Legs.Select(leg => (frame.Name(leg.To), frame.EpochS + leg.Arrive)).ToArray(), RouteSession.Capture != null, route.Legs.Select(leg => BurnOf(frame, leg)).ToArray());
            DrawRoute(frame, route, source);
        }
        ConsoleUi.MutedWrapped(RouteText.PlanOnly);
    }

    private static (double, V3)? BurnOf(RouteFrame frame, RouteLeg leg)
    {
        if (leg.Burn.Length < RouteEvents.LeastBurn)
            return null;
        Vector v = frame.Common(leg.DepartVelocity) * 1e-3;
        return (frame.EpochS + leg.BurnTime, new V3(v.X, v.Y, v.Z));
    }

    private static string[] FlybyNames(RouteFrame frame, Route route) => route.Legs.Skip(1).Select(leg => frame.Name(leg.From)).ToArray();

    // The strip of events, and the page of the one picked.
    private static void DrawRoute(RouteFrame frame, Route route, Vehicle source)
    {
        IReadOnlyList<RouteEvent> events = RouteSession.Events;
        if (events.Count == 0)
            return;
        ConsoleUi.Gap();
        var steps = new Stage[events.Count];
        for (int i = 0; i < steps.Length; i++)
        {
            double wait = RouteSession.FromNow(events[i].Time);
            steps[i] = new Stage(RouteText.Step((RouteStep)events[i].Kind, frame.Name(events[i].Body)), Status: RouteText.When(wait), Warn: wait < 0.0);
        }
        int picked = StageMenu.Draw("AfcRouteEvents", steps, RouteSession.SelectedEvent);
        if (picked >= 0 && picked != RouteSession.SelectedEvent)
        {
            RouteSession.SelectEvent(picked);
            ConsoleUi.ShapeChanged = true;
        }
        if (RouteSession.CurrentEvent is not { } now)
            return;
        RouteLeg leg = route.Legs[now.Leg];
        ConsoleUi.SectionHead(RouteText.Head((RouteStep)now.Kind, frame.Name(now.Body)), RouteText.When(RouteSession.FromNow(now.Time)));
        switch (now.Kind)
        {
            case RouteEventKind.Launch:
                DrawLaunch(frame, route, source);
                break;
            case RouteEventKind.Depart:
                DrawDepart(frame, route, leg, source);
                break;
            case RouteEventKind.Burn:
                Row("DV", Fmt.Dv(leg.Burn.Length));
                DrawParts(leg.Burn, leg.BurnPosition, leg.VelocityBefore);
                Row("NEXT", frame.Name(leg.To) + " " + RouteText.After(leg.Arrive - leg.BurnTime));
                break;
            case RouteEventKind.Flyby:
                DrawFlyby(frame, route, now.Leg);
                break;
            case RouteEventKind.Arrive:
                DrawArrive(frame, route);
                break;
        }
        ConsoleUi.SectionHead("ROUTE");
        Row("FLIGHT TIME", Fmt.Time(route.FlightTime));
        Row("TOTAL DV", Fmt.DvWhole(route.TotalDv));
    }

    private static void DrawLaunch(RouteFrame frame, Route route, Vehicle source)
    {
        RouteLaunchAim aim = LaunchAim(frame, route);
        Row("DECLINATION", Fmt.Deg(DepartureAim.DeclinationDeg(frame.Asymptote(route))));
        if (GuidanceWindow.RouteLaunchPlane(source, aim) is not { } found)
        {
            ConsoleUi.WarningWrapped(RouteText.NoLaunchPlane);
            return;
        }
        Row("INC", Fmt.Deg(found.Plane.IncDeg));
        Row("LAN", Fmt.Deg(found.Plane.LanDeg));
        Row("LAUNCH WINDOW", RouteText.When(found.WaitSec));
        if (found.WaitSec > RouteSession.FromNow(route.Depart))
            ConsoleUi.WarningWrapped(RouteText.WindowTooLate);
        ConsoleUi.MutedWrapped(RouteText.LaunchNotCounted);
    }

    private static void DrawDepart(RouteFrame frame, Route route, RouteLeg leg, Vehicle source)
    {
        Row("DV", Fmt.Dv(route.DepartureDv));
        if (frame.FromCraft)
        {
            DrawParts(leg.VinfOut, leg.FromPosition, leg.FromVelocity);
        }
        else
        {
            Vector asymptote = frame.Asymptote(route);
            Row("V INF", Fmt.Dv(route.VinfLaunch));
            Row("DECLINATION", Fmt.Deg(DepartureAim.DeclinationDeg(asymptote)));
            // The delta-v takes a burn in the plane of the orbit, so an orbit out of that plane costs more.
            if (!frame.FromGround && source.Orbit is { } orbit && orbit.Parent?.Id == frame.Name(frame.From))
            {
                var r = orbit.StateVectors.PositionCci;
                var v = orbit.StateVectors.VelocityCci;
                double off = DepartureAim.OffPlaneDeg(Vector.Cross(new Vector(r.X, r.Y, r.Z), new Vector(v.X, v.Y, v.Z)), asymptote);
                bool wide = off > RouteText.PlaneOffLimitDeg;
                ConsoleUi.Readout("OFF ORBIT PLANE".AsSpan(), Fmt.Deg(off).AsSpan(), wide ? ConsoleUi.WarnInk : ConsoleStyle.TextPrimary);
                if (wide)
                    ConsoleUi.AdviceWrapped(RouteText.PlaneOff);
            }
        }
        Row("NEXT", frame.Name(leg.To) + " " + RouteText.After(leg.Arrive - leg.Depart));
    }

    private static void DrawFlyby(RouteFrame frame, Route route, int index)
    {
        RouteLeg leg = route.Legs[index];
        RouteBody body = frame.System.Bodies[leg.From];
        double arriving = route.Legs[index - 1].VinfIn.Length;
        Row("PE ALT", Fmt.Distance(leg.Flyby.Radius - body.Radius));
        Row("V INF", Fmt.Dv(arriving));
        Row("SPEED AT PE", Fmt.Dv(Math.Sqrt(arriving * arriving + 2.0 * body.Mu / leg.Flyby.Radius)));
        Row("TURN", Fmt.Deg(leg.Flyby.Turn * 180.0 / Math.PI));
        Row("DV", leg.Flyby.Dv >= RouteEvents.LeastBurn ? Fmt.Dv(leg.Flyby.Dv) : "NONE");
        Row("NEXT", frame.Name(leg.To) + " " + RouteText.After(leg.Arrive - leg.Depart));
    }

    private static void DrawArrive(RouteFrame frame, Route route)
    {
        RouteBody body = frame.Target;
        Row("V INF", Fmt.Dv(route.VinfArrive));
        if (RouteSession.Capture is not { } capture)
        {
            Row("DV", "NONE");
            return;
        }
        Row("DV", Fmt.Dv(route.ArrivalDv));
        // A body without gravity is met, not orbited.
        if (!(body.Mu > 0.0))
        {
            DrawParts(route.Legs[^1].VinfIn * -1.0, route.Legs[^1].ToPosition, route.Legs[^1].ArriveVelocity);
            return;
        }
        double pe = capture.PeriapsisRadius > 0.0 ? capture.PeriapsisRadius : body.SafeRadius;
        double ap = pe * (1.0 + capture.Eccentricity) / (1.0 - capture.Eccentricity);
        Row("ORBIT", Fmt.Orbit((pe - body.Radius) / 1000.0, (ap - body.Radius) / 1000.0));
    }

    private static void DrawParts(Vector burn, Vector position, Vector velocity)
    {
        (double prograde, double normal, double radial) = DepartureAim.Parts(burn, position, velocity);
        Row("PROGRADE", RouteText.Signed(prograde));
        Row("NORMAL", RouteText.Signed(normal));
        Row("RADIAL OUT", RouteText.Signed(radial));
    }

    private static void Row(string key, string value) => ConsoleUi.Readout(key.AsSpan(), value.AsSpan());

    private static RouteLaunchAim LaunchAim(RouteFrame frame, Route route)
    {
        Vector asymptote = frame.Asymptote(route);
        return new RouteLaunchAim(new double3(asymptote.X, asymptote.Y, asymptote.Z), frame.Name(frame.From), frame.EpochS + route.Depart, "route to " + frame.Name(frame.To));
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
            f.Dl.AddText(new float2(f.Min.X + 10f * s, mid - 28f * s), Palette.Text.Solid, RouteText.Searching(share, now, progress.BestScore));
        }
    }

    private static CommitSpec BuildCommit(Vehicle source)
    {
        if (RouteSession.Searching)
            return new CommitSpec(PageText.CancelVerb, FlownBy.Nobody, Tooltip: RouteText.CancelTip, Act: RouteSession.Cancel, Quiet: true, Plans: true);

        string refusal = RouteSession.SolveRefusal();
        if (RouteSession.SelectedRoute is not { } route || RouteSession.Stale)
            return new CommitSpec(PlanVerbs.Calculate, FlownBy.Nobody, refusal, RouteSession.Stale ? RouteText.Changed : "", Tooltip: RouteText.SolveTip, Act: RouteSession.Solve, Plans: true);

        // The secondary solves again from now, so it only reads and needs no control of the craft.
        var again = new CommitAction("RE-SOLVE", refusal, RouteText.SolveTip, RouteSession.Solve, Danger: false, Ungated: true);
        bool refined = RouteSession.IsRefined(route);
        if ((refined || !RouteSession.Refining) && RouteSession.CurrentEvent is { Kind: RouteEventKind.Launch } && RouteSession.Frame is { } frame)
        {
            RouteLaunchAim aim = LaunchAim(frame, route);
            string no = GuidanceWindow.RouteLaunchRefusal(source);
            if (no.Length == 0)
                no = GuidanceWindow.RouteLaunchPlane(source, aim) is not { } found ? RouteText.NoLaunchPlane
                    : found.WaitSec > RouteSession.FromNow(route.Depart) ? RouteText.WindowTooLate : "";
            return new CommitSpec(RouteText.LaunchVerb, FlownBy.Nobody, no, Tooltip: RouteText.LaunchTip, Secondary: again, Act: () =>
            {
                GuidanceWindow.SetRouteLaunch(source, aim);
                PlannerMap.Close();
                AfcConsole.Navigate(ConsolePages.CueTarget(ConsolePage.Launch));
            });
        }
        string answer = RouteText.Answer(route.TotalDv, RouteSession.FromNow(route.Depart));
        if (RouteSession.Refining)
            return new CommitSpec(PageText.CancelVerb, FlownBy.Nobody, Status: answer, Tooltip: RouteText.StopTip, Act: RouteSession.Cancel, Secondary: again, Quiet: true, Plans: true);
        return RouteSession.RefinedCount == RouteSession.Routes.Count
            ? CommitSpec.StatusOnly(answer) with { Secondary = again }
            : new CommitSpec(RouteText.RefineVerb, FlownBy.Nobody, Status: answer, Tooltip: RouteText.RefineTip, Act: RouteSession.Refine, Secondary: again, Plans: true);
    }

    public static void Reset()
    {
        _destinations.Clear();
        _bodies.Clear();
    }
}
