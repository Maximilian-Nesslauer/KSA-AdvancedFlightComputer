using System;
using System.Runtime.CompilerServices;
using System.Threading;
using KSA;

namespace AdvancedFlightComputer.Api;

/// <summary>
/// For other mods: the trajectory AFC's landing guidance is flying for a craft, read-only and versioned. The layout of the buffer is
/// <see cref="PlannedTrajectoryLayout"/>, and the user guide's page "For other mods" has the same tables.
/// <para>
/// A reader with no reference to AFC binds <see cref="Get"/> once by reflection as a <c>Func&lt;Vehicle, ReadOnlyMemory&lt;double&gt;&gt;</c>
/// (Delegate.CreateDelegate), so a call costs nothing more than a direct one. The same buffer comes back until AFC flies a new plan, and it is never written
/// again, so a reader may keep it.
/// </para>
/// <para>
/// Empty means nothing is published: no landing plan is flown, the plan ended, or AFC's step stopped confirming it for more than <see cref="StaleAfterS"/> of sim
/// time (a fault, guidance off, the craft on rails). AFC confirms or withdraws on every guidance step, on the main thread, and a reader on any thread sees
/// either the old buffer or the new one whole.
/// </para>
/// Published today: the touchdown planner's plan (6-DOF) and the G-FOLD descent's. The entry glide and burn (3-DOF) are not.
/// </summary>
public static class PlannedTrajectories
{
    /// <summary>The layout's schema version (<see cref="PlannedTrajectoryLayout.SchemaVersion"/>).</summary>
    public const int SchemaVersion = PlannedTrajectoryLayout.SchemaVersion;

    /// <summary>A plan not confirmed for this long of sim time is no longer handed out, s.</summary>
    public const double StaleAfterS = PlannedTrajectoryLayout.StaleAfterS;

    private sealed class Slot
    {
        public volatile double[]? Buffer;
        public object? Source;
        public long ConfirmedBits = BitConverter.DoubleToInt64Bits(double.NaN);
    }

    private static readonly ConditionalWeakTable<Vehicle, Slot> Slots = new();
    private static long _lastId;

    /// <summary>The plan AFC is flying for <paramref name="vehicle"/>, or empty. The buffer is never modified; AFC replaces it when it flies a new plan.</summary>
    public static ReadOnlyMemory<double> Get(Vehicle vehicle)
    {
        if (vehicle == null || !Slots.TryGetValue(vehicle, out Slot? slot) || slot.Buffer is not { } buffer)
            return default;
        double at = BitConverter.Int64BitsToDouble(Interlocked.Read(ref slot.ConfirmedBits));
        return PlannedTrajectoryLayout.Fresh(at, Universe.GetElapsedSeconds()) ? buffer : default;
    }

    /// <summary>
    /// Confirms that <paramref name="vehicle"/> flies the plan <paramref name="source"/> at <paramref name="now"/>. <paramref name="build"/> runs only when the plan
    /// object differs from the one last confirmed, and gets the new plan id; a null from it withdraws. Main thread, from the guidance step.
    /// </summary>
    internal static void Confirm(Vehicle vehicle, object source, double now, Func<long, double[]?> build)
    {
        Slot slot = Slots.GetOrCreateValue(vehicle);
        if (!ReferenceEquals(slot.Source, source))
        {
            double[]? buffer = build(Interlocked.Increment(ref _lastId));
            slot.Source = buffer != null ? source : null;
            // Published last, as one reference write.
            slot.Buffer = buffer;
        }
        Interlocked.Exchange(ref slot.ConfirmedBits, BitConverter.DoubleToInt64Bits(now));
    }

    /// <summary>Stops handing out a plan for <paramref name="vehicle"/> at once.</summary>
    internal static void Withdraw(Vehicle vehicle)
    {
        if (vehicle != null && Slots.TryGetValue(vehicle, out Slot? slot))
        {
            slot.Buffer = null;
            slot.Source = null;
        }
    }
}
