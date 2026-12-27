using System;
using System.Collections.Generic;
using System.Linq;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Ui.Logic;
using AdvancedFlightComputer.Planner.Engine;
using AdvancedFlightComputer.Routes.Engine;
using KSA;
// The game may have a type of the same name.
using Route = AdvancedFlightComputer.Routes.Engine.Route;

namespace AdvancedFlightComputer.Features.Routes;

/// <summary>The inputs of a route search. Two equal ones give the same routes, but for the time that passed.</summary>
internal readonly record struct RouteQuery(string Start, double ParkAltKm, string Destination, int MaxFlybys, RouteArrival Arrival, double EarliestS, double LatestS, double MaxLegS, double TimeCostPerDay, string Sequence);

/// <summary>
/// The flyby route search of the mission planner. It only reads the game and shows routes: it adds no burn. The search runs on its own threads, and the page polls it while it draws. The routes it finds are
/// refined with deep-space burns one after another, the best first, and the list sorts itself again after each.
/// </summary>
internal static class RouteSession
{
    public const int MostFlybys = 4;
    public const int ShownRoutes = 8;
    private const double DayS = 86400.0;
    private const long SearchMemory = 768L << 20;

    public static string Destination { get; private set; } = "";
    /// <summary>The ends of the search, or null when no route joins the start of the plan and the destination.</summary>
    public static RouteEnds? Ends => RouteFrame.Find(_craft, _start, Destination);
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

    /// <summary>What a route costs beyond the way to the planet of a moon, m/s. It takes the place of the arrival burn at the planet. Null when the route ends at its destination.</summary>
    private static Func<Route, double>? _onward;
    /// <summary>The routes on screen count as far as a moon.</summary>
    public static bool Onward => _onward != null;

    public static int Selected { get; private set; } = -1;
    /// <summary>What the routes on screen were asked to do at the destination.</summary>
    public static RouteArrival SolvedArrival => _solvedQuery.Arrival;
    /// <summary>The orbit the routes on screen end in, with its radius in m, or null for a flyby.</summary>
    public static EndOrbit? Capture => _problem is not { Capture: true } problem || Frame == null ? null
        : problem.CaptureOrbit.PeriapsisRadius > 0.0 ? problem.CaptureOrbit : new EndOrbit(Frame.Target.SafeRadius, 0.0);
    /// <summary>The altitudes of <see cref="Capture"/> at a body, km.</summary>
    public static (double Pe, double Ap)? CaptureAt(PlanBody planet)
    {
        if (Capture is not { } orbit)
            return null;
        double pe = orbit.PeriapsisRadius / 1000.0;
        return (Math.Round(pe - planet.Radius), Math.Round(pe * (1.0 + orbit.Eccentricity) / (1.0 - orbit.Eccentricity) - planet.Radius));
    }
    /// <summary>The destination the routes on screen were searched for.</summary>
    public static string SolvedDestination => _solvedQuery.Destination;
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

    private static Vehicle? _craft;
    private static string _start = "";
    private static double _parkAltKm;
    private static RouteJob? _job;
    private static RouteProblem? _problem;
    private static readonly List<Route> _routes = new();
    private static readonly HashSet<Route> _refined = new(ReferenceEqualityComparer.Instance);
    private static RouteQuery _solvedQuery;
    /// <summary>Where the routes start: the first event of the plan, and the craft when there is one.</summary>
    public static void SetStart(Vehicle? craft, string start, double parkAltKm)
    {
        _parkAltKm = parkAltKm;
        _craft = craft;
        if (start == _start)
            return;
        Drop();
        _start = start;
        Sequence.Clear();
        ResetRanges();
    }

    public static void SetDestination(string destination)
    {
        if (destination == Destination)
            return;        Drop();
        Destination = destination;
        Sequence.Clear();
        ResetRanges();
    }

    /// <summary>The ranges that suit the two orbits.</summary>
    public static void ResetRanges()
    {
        EarliestS = LatestS = MaxLegS = 0.0;
        if (Ends is not { } ends)
            return;
        RouteDefaults ranges = RouteDefaults.For(ends.Centre.Mu, ends.From.Orbit.Period, ends.To.Orbit.Period);
        LatestS = ranges.LaunchWindow;
        MaxLegS = ranges.MaxLegTime;
    }

    public static RouteQuery Query => new(_start, _parkAltKm, Destination, FixedSequence ? 0 : MaxFlybys, Arrival, EarliestS, LatestS, MaxLegS, TimeCostPerDay,
        FixedSequence ? string.Join('\n', Sequence) + "\n" : "");

    /// <summary>The routes on screen belong to other inputs than the form shows.</summary>
    public static bool Stale => Solved && Query != _solvedQuery;

    public static string SolveRefusal()
    {
        if (Destination.Length == 0)
            return "NO DESTINATION";
        if (Ends == null)
            return RouteText.NoRoute;
        return LatestS > EarliestS && EarliestS >= 0.0 && MaxLegS > 0.0 ? "" : "DEPARTURE WINDOW EMPTY";
    }

    /// <param name="onward">Makes the cost of the way on from the planet of the destination, from the bodies as read.</param>
    public static void Solve(Func<RouteFrame, Func<Route, double>?> onward)
    {
        if (Searching || SolveRefusal().Length > 0 || Ends is not { } ends)
            return;
        Drop();
        RouteFrame? frame = null;
        try
        {
            frame = RouteFrame.Read(in ends, _parkAltKm, LatestS + MaxLegS);
            // A moon or a craft there needs an orbit about its planet first, and a loose one is the cheapest to go on from.
            bool goesOn = ends.To.Id != Destination;
            _problem = new RouteProblem
            {
                From = frame.From,
                To = frame.To,
                MaxFlybys = Math.Clamp(MaxFlybys, 0, MostFlybys),
                Capture = goesOn || Arrival != RouteArrival.Flyby,
                LaunchStart = EarliestS,
                LaunchEnd = LatestS,
                MaxLegTime = MaxLegS,
                Step = RouteDefaults.StepFor(ends.Centre.Mu, ends.From.Orbit.Period, ends.To.Orbit.Period, LatestS - EarliestS, MaxLegS),
                TimeCost = Math.Max(0.0, TimeCostPerDay) / DayS,
                ParkingOrbit = frame.Parking,
                CaptureOrbit = (goesOn || Arrival == RouteArrival.Ellipse) && frame.Target.Mu > 0.0
                    ? RouteDefaults.LooseCapture(frame.Target.SafeRadius, frame.Target.SphereOfInfluence) : default,
                MaxMemory = SearchMemory,
            };
            Frame = frame;
            _onward = onward(frame);
            _job = RouteJob.Search(frame.System, _problem, FixedSequence ? SequenceOf(frame) : null);
            _solvedQuery = Query;
        }
        catch (Exception ex)
        {
            Frame = null;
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
        _routes.AddRange(job.Routes.OrderBy(Score).Take(ShownRoutes));
        Solved = true;
        Refine();
    }

    private static void Replace(Route old, Route now)
    {
        Route? shown = SelectedRoute;
        int at = _routes.FindIndex(route => ReferenceEquals(route, old));
        if (at < 0)
            return;
        // The refinement counts as far as the planet of a moon, so the way on can cost more than it saves.
        if (Score(now) > Score(old))
            now = old;
        _routes[at] = now;
        _refined.Add(now);
        // Stable, so equal routes keep their order.
        Route[] sorted = _routes.OrderBy(Score).ToArray();
        _routes.Clear();
        _routes.AddRange(sorted);
        Route? keep = ReferenceEquals(shown, old) ? now : shown;
        Selected = keep == null ? -1 : _routes.FindIndex(route => ReferenceEquals(route, keep));
    }

    /// <summary>The delta-v of a route as far as its destination, m/s.</summary>
    public static double Dv(Route route) => route.TotalDv + Beyond(route);

    private static double Score(Route route) => route.Score + Beyond(route);

    private static double Beyond(Route route) => _onward is { } onward ? onward(route) - route.ArrivalDv : 0.0;

    public static Route? SelectedRoute => Selected >= 0 && Selected < _routes.Count ? _routes[Selected] : null;

    public static bool IsRefined(Route route) => _refined.Contains(route);

    public static void Select(int index)
    {
        if (index >= 0 && index < _routes.Count)
            Selected = index;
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
        _problem = null;
        _onward = null;
        Selected = -1;
        Solved = false;
        Failure = "";
        // A call that still runs on it ends first, inside the library.
        Frame?.Dispose();
        Frame = null;
    }

    public static void OnVehicleDisposed(Vehicle vehicle)
    {
        if (ReferenceEquals(vehicle, _craft))
            _craft = null;
        if (vehicle.Id != Destination && vehicle.Id != _start)
            return;
        Drop();
        if (vehicle.Id == Destination)
            Destination = "";
        else
            _start = "";
    }

    public static void Reset()
    {
        Drop();
        _craft = null;
        _start = Destination = "";
        MaxFlybys = 2;
        Arrival = RouteArrival.Ellipse;
        EarliestS = LatestS = MaxLegS = TimeCostPerDay = 0.0;
        FixedSequence = false;
        Sequence.Clear();
    }
}
