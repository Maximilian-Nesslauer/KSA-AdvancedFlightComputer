using System;
using System.Collections.Generic;
using System.Linq;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Ui.Logic;
using AdvancedFlightComputer.Routes.Engine;
using KSA;
// The game may have a type of the same name.
using Route = AdvancedFlightComputer.Routes.Engine.Route;

namespace AdvancedFlightComputer.Features.Routes;

/// <summary>The inputs of a route search. Two equal ones give the same routes, but for the time that passed.</summary>
internal readonly record struct RouteQuery(string Craft, string Destination, int MaxFlybys, RouteArrival Arrival, double EarliestS, double LatestS, double MaxLegS, double TimeCostPerDay, string Sequence);

/// <summary>
/// The flyby route search of the TRANSFER page. It only reads the game and shows routes: it adds no burn. The search runs on its own threads, and the page polls it while it draws. The routes it finds are
/// refined with deep-space burns one after another, the best first, and the list sorts itself again after each.
/// </summary>
internal static class RouteSession
{
    public const int MostFlybys = 4;
    public const int ShownRoutes = 8;
    private const double DayS = 86400.0;
    private const long SearchMemory = 768L << 20;

    public static IOrbiter? Destination { get; private set; }
    public static int MaxFlybys = 2;
    public static RouteArrival Arrival = RouteArrival.Ellipse;
    /// <summary>Departure window from now, s.</summary>
    public static double EarliestS, LatestS;
    public static double MaxLegS;
    /// <summary>m/s of delta-v that a day of flight is worth.</summary>
    public static double TimeCostPerDay;
    /// <summary>Ids of the bodies to fly past in this order, or empty to search.</summary>
    public static readonly List<string> Sequence = new();
    public static bool FixedSequence;

    public static int Selected { get; private set; } = -1;
    /// <summary>The event of the selected route whose page shows, as an index into <see cref="Events"/>.</summary>
    public static int SelectedEvent { get; private set; }
    public static IReadOnlyList<RouteEvent> Events => _events;
    /// <summary>The orbit the arrival burn enters, or null for a flyby.</summary>
    public static EndOrbit? Capture => _problem is { Capture: true } problem ? problem.CaptureOrbit : null;
    public static string Failure { get; private set; } = "";
    /// <summary>The route being refined, or null.</summary>
    public static Route? Refined { get; private set; }
    public static bool Refining => Refined != null;
    /// <summary>A search runs. A refinement does not count: the routes are there to use meanwhile.</summary>
    public static bool Searching => _job != null && !Refining;
    public static int RefinedCount => _refined.Count;
    public static RouteProgress Progress => _job?.Progress ?? RouteProgress.Start;
    public static IReadOnlyList<Route> Routes => _routes;
    public static bool Solved { get; private set; }
    public static RouteFrame? Frame { get; private set; }

    private static Vehicle? _source;
    private static RouteJob? _job;
    private static RouteProblem? _problem;
    private static readonly List<Route> _routes = new();
    private static List<RouteEvent> _events = new();
    private static readonly HashSet<Route> _refined = new(ReferenceEqualityComparer.Instance);
    private static RouteQuery _solvedQuery;
    /// <summary>The player picked the route, so the selection stays on it while the list sorts itself.</summary>
    private static bool _picked;

    public static void SetSource(Vehicle source)
    {
        if (ReferenceEquals(source, _source))
            return;
        Drop();
        _source = source;
        Destination = null;
    }

    public static void SetDestination(IOrbiter destination)
    {
        if (ReferenceEquals(destination, Destination))
            return;
        Drop();
        Destination = destination;
        Sequence.Clear();
        ResetRanges();
    }

    /// <summary>The ranges that suit the two orbits.</summary>
    public static void ResetRanges()
    {
        EarliestS = LatestS = MaxLegS = 0.0;
        if (_source == null || Destination == null || RouteFrame.Periods(_source, Destination) is not var (mu, from, to))
            return;
        RouteDefaults ranges = RouteDefaults.For(mu, from, to);
        LatestS = ranges.LaunchWindow;
        MaxLegS = ranges.MaxLegTime;
    }

    public static RouteQuery Query => new(_source?.Id ?? "", Destination?.Id ?? "", FixedSequence ? 0 : MaxFlybys, Arrival, EarliestS, LatestS, MaxLegS, TimeCostPerDay,
        FixedSequence ? string.Join('\n', Sequence) + "\n" : "");

    /// <summary>The routes on screen belong to other inputs than the form shows.</summary>
    public static bool Stale => Solved && Query != _solvedQuery;

    public static string SolveRefusal()
    {
        if (_source == null || _source.IsDisposed)
            return "NO CRAFT";
        if (Destination == null)
            return "NO DESTINATION";
        if (RouteFrame.Periods(_source, Destination) == null)
            return "NO ROUTE FROM THIS ORBIT";
        return LatestS > EarliestS && EarliestS >= 0.0 && MaxLegS > 0.0 ? "" : "DEPARTURE WINDOW EMPTY";
    }

    public static void Solve()
    {
        if (Searching || SolveRefusal().Length > 0)
            return;
        Drop();
        RouteFrame? frame = null;
        try
        {
            (double mu, double from, double to) = RouteFrame.Periods(_source!, Destination!)!.Value;
            frame = RouteFrame.Read(_source!, Destination!, LatestS + MaxLegS);
            _problem = new RouteProblem
            {
                From = frame.From,
                To = frame.To,
                MaxFlybys = Math.Clamp(MaxFlybys, 0, MostFlybys),
                Capture = Arrival != RouteArrival.Flyby,
                LaunchStart = EarliestS,
                LaunchEnd = LatestS,
                MaxLegTime = MaxLegS,
                Step = RouteDefaults.StepFor(mu, from, to, LatestS - EarliestS, MaxLegS),
                TimeCost = Math.Max(0.0, TimeCostPerDay) / DayS,
                ParkingOrbit = frame.Parking,
                CaptureOrbit = Arrival == RouteArrival.Ellipse && frame.Target.Mu > 0.0
                    ? RouteDefaults.LooseCapture(frame.Target.SafeRadius, frame.Target.SphereOfInfluence) : default,
                MaxMemory = SearchMemory,
            };
            _job = RouteJob.Search(frame.System, _problem, FixedSequence ? SequenceOf(frame) : null);
            Frame = frame;
            _solvedQuery = Query;
        }
        catch (Exception ex)
        {
            frame?.Dispose();
            Fail(ex);
        }
    }

    private static int[] SequenceOf(RouteFrame frame)
    {
        var order = new List<int>();
        foreach (string id in Sequence)
        {
            int k = 0;
            while (k < frame.System.Bodies.Count && frame.System.Bodies[k].Name != id)
                k++;
            if (k == frame.System.Bodies.Count)
                throw new RouteException(RouteStatus.BadArgument, "NOT A FLYBY BODY: " + id);
            order.Add(k);
        }
        order.Add(frame.To);
        return order.ToArray();
    }

    /// <summary>Searches around each route that is not refined yet for a cheaper one with deep-space burns, the first in the list first, and puts it in its place.</summary>
    public static void Refine()
    {
        if (_job != null || Frame == null || _problem == null || _routes.Find(route => !IsRefined(route)) is not { } next)
            return;
        _job = RouteJob.Refine(Frame.System, _problem, next);
        Refined = next;
        Failure = "";
    }

    public static void Cancel()
    {
        _job?.Cancel();
        _job = null;
        Refined = null;
    }

    /// <summary>Takes the result of a job that ended. Called by the page each frame it draws.</summary>
    public static void Poll()
    {
        if (_job is not { } job || job.State == RouteJobState.Running)
            return;
        Route? refined = Refined;
        _job = null;
        Refined = null;
        if (job.State == RouteJobState.Failed)
        {
            Fail(job.Error!);
            return;
        }
        if (job.State != RouteJobState.Done)
            return;
        if (refined != null)
        {
            Replace(refined, job.Routes[0]);
            Refine();
            return;
        }
        _routes.AddRange(job.Routes.Take(ShownRoutes));
        Solved = true;
        Selected = _routes.Count > 0 ? 0 : -1;
        ShowEvents();
        Refine();
    }

    private static void Replace(Route old, Route now)
    {
        Route? shown = SelectedRoute;
        int at = _routes.FindIndex(route => ReferenceEquals(route, old));
        if (at < 0)
            return;
        _routes[at] = now;
        _refined.Add(now);
        // Stable, so equal routes keep their order.
        Route[] sorted = _routes.OrderBy(route => route.Score).ToArray();
        _routes.Clear();
        _routes.AddRange(sorted);
        Route? keep = ReferenceEquals(shown, old) ? now : shown;
        Selected = _picked && keep != null ? _routes.FindIndex(route => ReferenceEquals(route, keep)) : 0;
        if (!ReferenceEquals(SelectedRoute, shown))
            ShowEvents();
    }

    // A refinement adds and moves burns, so the page goes back to the departure with a new list.
    private static void ShowEvents()
    {
        _events = SelectedRoute is { } route && Frame is { } frame ? RouteEvents.Of(route, frame.FromGround) : new();
        SelectedEvent = Math.Max(0, _events.FindIndex(e => e.Kind == RouteEventKind.Depart));
    }

    public static void SelectEvent(int index)
    {
        if (index >= 0 && index < _events.Count)
            SelectedEvent = index;
    }

    public static RouteEvent? CurrentEvent => SelectedEvent < _events.Count ? _events[SelectedEvent] : null;

    public static Route? SelectedRoute => Selected >= 0 && Selected < _routes.Count ? _routes[Selected] : null;

    public static bool IsRefined(Route route) => _refined.Contains(route);

    public static void Select(int index)
    {
        if (index < 0 || index >= _routes.Count)
            return;
        _picked = true;
        if (index == Selected)
            return;
        Selected = index;
        ShowEvents();
    }

    /// <summary>Seconds from now to a time of a route.</summary>
    public static double FromNow(double routeTime) => Frame == null ? double.NaN : Frame.EpochS + routeTime - Universe.GetElapsedSeconds();

    private static void Fail(Exception ex)
    {
        Failure = ex switch
        {
            RouteException { Status: RouteStatus.OutOfMemory } => "TOO MANY DATES. SHORTEN THE WINDOW OR THE LEG TIME.",
            RouteException route => route.Message,
            DllNotFoundException or BadImageFormatException or EntryPointNotFoundException => "ROUTE LIBRARY MISSING",
            _ => "SEARCH FAILED. SEE LOG.",
        };
        LogHelper.WarnOnce("routes:" + ex.GetType().Name + ex.Message, $"[AFC] Route search failed: {ex}");
    }

    private static void Drop()
    {
        Cancel();
        _routes.Clear();
        _refined.Clear();
        _picked = false;
        _problem = null;
        Selected = -1;
        _events = new();
        SelectedEvent = 0;
        Solved = false;
        Failure = "";
        // A call that still runs on it ends first, inside the library.
        Frame?.Dispose();
        Frame = null;
    }

    public static void OnVehicleDisposed(Vehicle vehicle)
    {
        if (ReferenceEquals(vehicle, _source) || ReferenceEquals(vehicle, Destination))
        {
            Drop();
            Destination = null;
            if (ReferenceEquals(vehicle, _source))
                _source = null;
        }
    }

    public static void Reset()
    {
        Drop();
        _source = null;
        Destination = null;
        MaxFlybys = 2;
        Arrival = RouteArrival.Ellipse;
        EarliestS = LatestS = MaxLegS = TimeCostPerDay = 0.0;
        FixedSequence = false;
        Sequence.Clear();
    }
}
