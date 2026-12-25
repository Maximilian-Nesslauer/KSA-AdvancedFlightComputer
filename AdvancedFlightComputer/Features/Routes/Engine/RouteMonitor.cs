using static AdvancedFlightComputer.Routes.Engine.YarnballNative;

namespace AdvancedFlightComputer.Routes.Engine;

/// <summary>Follows and cancels one call that runs on another thread.</summary>
public sealed unsafe class RouteMonitor : IDisposable
{
    private readonly YarnballHandle _handle;
    private readonly CancellationTokenRegistration _registration;
    private readonly Lock _gate = new();
    private RouteProgress _last = RouteProgress.Start;

    public RouteMonitor(CancellationToken cancellation = default)
    {
        RouteSystem.Check(yb_monitor_create(out ulong id));
        _handle = new YarnballHandle(id);
        // Runs at once if the token is cancelled already.
        _registration = cancellation.Register(Cancel);
    }

    internal static YarnballHandle HandleOf(RouteMonitor? monitor) => monitor?._handle ?? YarnballHandle.None;

    public void Cancel()
    {
        lock (_gate)
            if (!_handle.IsClosed)
                yb_monitor_cancel(_handle);
    }

    /// <summary>The latest progress, or the last one read once this is disposed.</summary>
    public RouteProgress Read()
    {
        lock (_gate)
        {
            if (_handle.IsClosed || yb_monitor_read(_handle, out YbProgress p) != RouteStatus.Ok)
                return _last;
            var route = new int[Math.Min(p.RouteLength, MaxRoute)];
            for (int k = 0; k < route.Length; k++)
                route[k] = (int)p.Route[k];
            return _last = new RouteProgress(p.Share, p.BestScore, (long)p.Sequences, (long)p.Arcs, route);
        }
    }

    public void Dispose()
    {
        // Outside the lock: it waits for a cancel callback that may want the lock.
        _registration.Dispose();
        lock (_gate)
            _handle.Dispose();
    }
}
