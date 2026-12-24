using KSA;

namespace AdvancedFlightComputer.Core;

/// <summary>
/// Whether the flight computer's loaded burn target belongs to a planned burn.
/// The target is a separate object from its plan entry, and <c>FlightComputer.RemoveBurn</c> unloads it and loads the next burn's fresh target in one step, so a reference to the plan entry alone cannot prove which burn is loaded.
/// <c>BurnTarget.UpdateFromBurn</c> takes its impulse instant from <c>ImpulseTime</c> of <see cref="Burn.Flown"/>, so the match is against that. It lies half the burn after the burn time for an interstellar burn, and a change still on its way to the craft is not in it.
/// </summary>
internal static class StockBurnIdentity
{
    // Wide enough for a burn time edit the worker has not copied into the target yet, narrow enough to tell adjacent burns apart.
    internal const double ToleranceSec = 0.5;

    internal static bool IsLoaded(BurnTarget? target, Burn? burn)
        => target != null && burn != null
           && Math.Abs((target.ImpulsiveInstant - burn.Flown.ImpulseTime).Seconds()) <= ToleranceSec;
}
