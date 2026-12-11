using Brutal.Numerics;
using KSA;

namespace AdvancedFlightComputer.Features.MultiPass;

// Initial and later passes use the same scheduling path.
internal static class MultiPassCommitter
{
    public static string? TryCommitNext(Vehicle vehicle, MultiPassExecution exec)
    {
        var plan = exec.Intent.RecomputePass(
            vehicle, exec.PassIndex, exec.PassCountTotal, exec.Mode);
        if (plan.Pass == null)
            return plan.FailureReason ?? "intent returned no pass";

        PassPreview preview = plan.Pass.Value;
        Burn? burn = QueueAddBurn(vehicle, preview.BurnTime, preview.DvVlf);
        if (burn == null)
            return $"no flight-plan patch at t={preview.BurnTime.Seconds():F0}s";

        // Any pass may be planned below full control, and stock marks it not uploaded when the queued addition applies (InputEvents.BurnUpdateData.Apply).
        // The first pass is a plan that the player flies. A later pass comes only after an earlier one flew, so the execution is an armed program and flies it without signal.
        if (exec.PassIndex > 0)
            Core.CommsGate.RegisterProgramBurn(burn);
        exec.AssignCurrentBurn(burn);
        return null;
    }

    // Buffer additions with other input changes. No burn can be created if the flight plan has no patch at the requested time.
    public static Burn? QueueAddBurn(
        Vehicle source, UniverseTime burnTime, double3 dvVlf, FlightPlan? chainPlan = null)
    {
        // A supplied chain plan anchors the maneuver after another pending burn. Normal pass commits use the live plan because the vehicle has already flown the previous pass and its prediction can be stale.
        PatchedConic? patch = chainPlan?.TryFindPatch(burnTime)
                              ?? source.FlightPlan.TryFindPatch(burnTime);
        if (patch == null)
        {
            return null;
        }

        OrbitPointCce point = patch.Orbit.GetPointAt(burnTime);
        Burn burn = Burn.Create(point, burnTime.Seconds(), dvVlf, patch, source);
        burn.IsGizmoActive = false;

        InputEvents.BurnUpdateBuffer.Add(new InputEvents.BurnUpdateData
        {
            Burn = burn,
            FlightComputer = source.FlightComputer,
            AddBurn = true,
        });

        return burn;
    }
}
