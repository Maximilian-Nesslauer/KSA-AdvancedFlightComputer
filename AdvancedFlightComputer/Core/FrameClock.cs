using AdvancedFlightComputer.Features.RcsTorque;
using KSA;

namespace AdvancedFlightComputer.Core;

/// <summary>
/// THE FRAME ABOUT TO BE SIMULATED, as Vehicle.PrepareWorker is given it (SimStep: Universe.GetJobSimStep, computed before the vehicles' workers are prepared), and the
/// flight computer's grid in it (1 / GameSettings MaxFlightComputerRate, PhysicsBubble.FullPhysicsBeginFrame). Set on the main thread in the PrepareWorker prefix
/// (GuidanceFeature.OnPrepareWorker) before any worker of the frame is queued, read on the vehicle workers: one immutable record, published by one reference write.
///
/// What it is for: the span the coming frame covers is known before it runs, so the flaps' reach (rate times that span) and the RCS's pulses (to the flight computer's next
/// run, RcsPulseScheduler.NextRunInS) are sized on the real step, not on the last frame's or a fixed 0.1 s.
/// </summary>
internal static class FrameClock
{
    /// <summary>One frame: its start and end in game time, its span, s, and the flight computer's grid, s.</summary>
    internal sealed record Frame(UniverseTime Start, UniverseTime End, double SpanS, double GridS);

    private static volatile Frame? _current;

    /// <summary>The frame being simulated, or null before the first.</summary>
    internal static Frame? Current => _current;

    /// <summary>Main thread, from the PrepareWorker prefix: the frame the workers are about to simulate. Once per frame however many vehicles prepare.</summary>
    internal static void Set(in SimStep step)
    {
        Frame? was = _current;
        if (was != null && was.Start == step.PreviousTime && was.End == step.NextTime)
            return;
        float rate = GameSettings.Current?.Simulation?.MaxFlightComputerRate ?? 10f;
        double grid = rate > 0f && float.IsFinite(rate) ? 1.0 / rate : 0.1;
        _current = new Frame(step.PreviousTime, step.NextTime, step.DeltaTime, grid);
    }

    internal static void Reset() => _current = null;

    /// <summary>The coming frame's span, s, or NaN before the first.</summary>
    internal static double SpanS => _current is { } f ? f.SpanS : double.NaN;

    /// <summary>The flight computer's grid, s: 1 / MaxFlightComputerRate (0.1 s by default).</summary>
    internal static double GridS => _current is { } f ? f.GridS : 0.1;

    /// <summary>From <paramref name="time"/> to the flight computer's next run, s (RcsPulseScheduler.NextRunInS): the next grid point from the frame's start, or its end.</summary>
    internal static double NextRunInS(UniverseTime time)
    {
        Frame? f = _current;
        if (f == null)
            return 0.1;
        return RcsPulseScheduler.NextRunInS((time - f.Start).Seconds(), f.SpanS, f.GridS);
    }
}
