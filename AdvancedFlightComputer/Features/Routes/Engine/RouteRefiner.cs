using static AdvancedFlightComputer.Routes.Engine.YarnballNative;

namespace AdvancedFlightComputer.Routes.Engine;

/// <summary>One island of the refinement: a population that improves a route with one deep-space burn per leg and unpowered flybys. For one thread at a time.</summary>
public sealed unsafe class RouteRefiner : IDisposable
{
    private readonly YarnballHandle _handle;

    /// <summary>Rounds of up to 500 generations done. A new one draws the parameters of the evolution again.</summary>
    public long Rounds { get; private set; }
    public long Generations { get; private set; }
    public double BestScore { get; private set; } = double.PositiveInfinity;

    public RouteRefiner(RouteSystem system, RouteProblem problem, IReadOnlyList<int> bodies, IReadOnlyList<double> dates, ulong seed)
    {
        YbProblem native = problem.ToNative();
        (uint[] order, double[] times) = RouteSystem.Itinerary(bodies, dates);
        ulong id;
        fixed (uint* b = order)
        fixed (double* t = times)
            RouteSystem.Check(yb_refiner_create(system.Handle, in native, b, t, (nuint)order.Length, seed, out id));
        GC.KeepAlive(problem);
        _handle = new YarnballHandle(id);
    }

    public void Evolve(int generations, RouteMonitor? monitor = null)
    {
        RouteSystem.Check(yb_refiner_evolve(_handle, (uint)Math.Max(0, generations), RouteMonitor.HandleOf(monitor), out YbRefinement now));
        Rounds = (long)now.Rounds;
        Generations = (long)now.Generations;
        BestScore = now.BestScore;
    }

    public Route Best()
    {
        YbLeg* legs = stackalloc YbLeg[MaxRoute];
        RouteSystem.Check(yb_refiner_best(_handle, out YbRoute route, legs, MaxRoute));
        return RouteSystem.Read(in route, legs);
    }

    public void Dispose() => _handle.Dispose();
}
