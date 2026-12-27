namespace AdvancedFlightComputer.Routes.Engine;

public enum RouteJobState { Running, Done, Cancelled, Failed }

/// <summary>
/// A search or a refinement on background threads of low priority, so a frame never waits for it. The owner polls it once a frame.
/// It keeps its own system alive until its threads end, so it can be dropped at any time after <see cref="Cancel"/>.
/// </summary>
public sealed class RouteJob
{
    // An island runs at least LeastGenerations, and ends when it gains under GainMs over PatienceGenerations, or at MostGenerations.
    private const int LeastGenerations = 5_000;
    private const int PatienceGenerations = 3_000;
    private const int MostGenerations = 40_000;
    private const int GenerationsPerStep = 50;
    private const double GainMs = 0.5;

    private readonly CancellationTokenSource _cancel = new();
    private readonly Task<IReadOnlyList<Route>> _work;
    private volatile RouteMonitor? _monitor;
    private double[] _shares = [];
    private double _best = double.PositiveInfinity;

    private RouteJob(Func<RouteJob, IReadOnlyList<Route>> work)
        => _work = Run(() => work(this));

    /// <summary>Searches flyby sequences, or the dates of the one <paramref name="sequence"/>. The job disposes <paramref name="system"/> if <paramref name="ownsSystem"/>.</summary>
    public static RouteJob Search(RouteSystem system, RouteProblem problem, IReadOnlyList<int>? sequence = null, bool ownsSystem = false) => Search(system, () => problem, sequence, ownsSystem);

    /// <param name="problem">Runs on the thread of the job, for a table that takes a moment.</param>
    public static RouteJob Search(RouteSystem system, Func<RouteProblem> problem, IReadOnlyList<int>? sequence = null, bool ownsSystem = false) => new(job =>
    {
        try
        {
            using var monitor = new RouteMonitor(job._cancel.Token);
            job._monitor = monitor;
            return system.Search(problem(), sequence, monitor);
        }
        finally
        {
            if (ownsSystem)
                system.Dispose();
        }
    });

    /// <summary>Refines <paramref name="route"/> on several islands. The result is the one best route, or the given one if nothing beats it.</summary>
    public static RouteJob Refine(RouteSystem system, RouteProblem problem, Route route, int islands = 0, bool ownsSystem = false) => new(job =>
    {
        try
        {
            return [job.RunIslands(system, problem, route, islands > 0 ? islands : DefaultIslands)];
        }
        finally
        {
            if (ownsSystem)
                system.Dispose();
        }
    });

    /// <summary>Half of the threads, so the game keeps the others.</summary>
    public static int DefaultIslands => Math.Clamp(Environment.ProcessorCount / 2, 1, 6);

    public RouteJobState State => !_work.IsCompleted ? RouteJobState.Running
        : _work.IsCompletedSuccessfully ? RouteJobState.Done
        : _work.IsCanceled ? RouteJobState.Cancelled
        : RouteJobState.Failed;

    /// <summary>The routes once <see cref="State"/> is Done, else empty.</summary>
    public IReadOnlyList<Route> Routes => _work.IsCompletedSuccessfully ? _work.Result : [];

    public Exception? Error => _work.Exception?.InnerException;

    public RouteProgress Progress
    {
        get
        {
            if (_monitor is { } monitor)
                return monitor.Read();
            double[] shares = Volatile.Read(ref _shares);
            return RouteProgress.Start with { Share = shares.Length == 0 ? 0.0 : shares.Average(), BestScore = Volatile.Read(ref _best) };
        }
    }

    public void Cancel() => _cancel.Cancel();

    /// <summary>Waits for the end, for tests and for the unload of the mod.</summary>
    public bool Wait(TimeSpan limit)
    {
        try
        {
            return _work.Wait(limit);
        }
        catch (AggregateException)
        {
            return true;
        }
    }

    private Route RunIslands(RouteSystem system, RouteProblem problem, Route route, int count)
    {
        int[] bodies = route.Bodies();
        double[] dates = route.Dates();
        Volatile.Write(ref _shares, new double[count]);
        // An island that fails stops the others, so its error is not held up by them.
        using var stop = CancellationTokenSource.CreateLinkedTokenSource(_cancel.Token);
        var islands = new Task<Route>[count];
        for (int k = 0; k < count; k++)
        {
            int island = k;
            islands[k] = Run(() =>
            {
                try
                {
                    return RunIsland(system, problem, bodies, dates, island, stop.Token);
                }
                catch (RouteException)
                {
                    stop.Cancel();
                    throw;
                }
            });
        }
        try
        {
            Task.WaitAll(islands);
        }
        catch (AggregateException failures)
        {
            throw failures.InnerExceptions.FirstOrDefault(e => e is not OperationCanceledException) ?? new OperationCanceledException(_cancel.Token);
        }
        Route best = islands.Select(task => task.Result).MinBy(found => found.Score)!;
        return best.Score < route.Score ? best : route;
    }

    private Route RunIsland(RouteSystem system, RouteProblem problem, int[] bodies, double[] dates, int island, CancellationToken stop)
    {
        using var refiner = new RouteRefiner(system, problem, bodies, dates, (ulong)island + 1);
        using var monitor = new RouteMonitor(stop);
        double mark = double.PositiveInfinity, share = 0.0;
        long end = LeastGenerations;
        while (refiner.Generations < end)
        {
            refiner.Evolve(GenerationsPerStep, monitor);
            Improve(refiner.BestScore);
            if (refiner.BestScore < mark - GainMs)
            {
                mark = refiner.BestScore;
                end = Math.Clamp(refiner.Generations + PatienceGenerations, LeastGenerations, MostGenerations);
            }
            // The end moves away with each gain, and the bar must not go back.
            share = Math.Max(share, (double)refiner.Generations / end);
            Volatile.Write(ref _shares[island], share);
        }
        return refiner.Best();
    }

    private void Improve(double score)
    {
        double seen = Volatile.Read(ref _best);
        while (score < seen)
        {
            double before = Interlocked.CompareExchange(ref _best, score, seen);
            if (before == seen)
                return;
            seen = before;
        }
    }

    // A thread of its own, because the priority of a pool thread must not change.
    private static Task<T> Run<T>(Func<T> work)
    {
        var result = new TaskCompletionSource<T>(TaskCreationOptions.RunContinuationsAsynchronously);
        var thread = new Thread(() =>
        {
            try
            {
                result.SetResult(work());
            }
            catch (OperationCanceledException)
            {
                result.SetCanceled();
            }
            catch (Exception e)
            {
                result.SetException(e);
            }
        })
        { IsBackground = true, Priority = ThreadPriority.BelowNormal, Name = "AFC routes" };
        thread.Start();
        return result.Task;
    }
}
