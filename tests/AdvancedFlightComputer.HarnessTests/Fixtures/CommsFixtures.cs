using AdvancedFlightComputer.HarnessTests.Framework;
using HeadlessHarness.Harness;
using KSA;

namespace AdvancedFlightComputer.HarnessTests.Fixtures;

// The comms rules of the game set for one test and put back after it. Require Signal goes through TestSupport.UseRules,
// the comms knobs through Universe.Rules.Comms, which UseRules does not cover.
//
// The link is switched by range only: LineOfSight off and RangeScale 1 connect a probe in low orbit to a ground station
// whatever its position (CommsRules.VehiclePower and StationPower scale by RangeScale), and a tiny positive RangeScale
// leaves it out of range. CommsNetwork.Update shows the solve of the frame before, and Vehicle.UpdateControl reads the
// signal of the frame before that, so the authority follows a few frames later; StepUntil waits for it.
internal sealed class CommsScope : IDisposable
{
    private const float NoRange = 1e-9f;

    private readonly IDisposable _rules;
    private readonly float _rangeScale;
    private readonly bool _lineOfSight;
    private readonly bool _sasHolds;
    private readonly bool _signalDelay;
    private bool _disposed;

    private CommsScope(bool requireSignal)
    {
        _rules = TestSupport.UseRules(requireSignal: requireSignal);
        CommsRules comms = Universe.Rules.Comms;
        _rangeScale = comms.RangeScale;
        _lineOfSight = comms.LineOfSight;
        _sasHolds = comms.SasHoldsWithoutSignal;
        _signalDelay = comms.SignalDelay;
        comms.SignalDelay = false;
        comms.LineOfSight = false;
        comms.RangeScale = 1f;
        comms.SasHoldsWithoutSignal = true;
    }

    internal static CommsScope RequireSignal() => new(requireSignal: true);

    internal static CommsScope SignalOff() => new(requireSignal: false);

    internal void LinkUp(float rangeScale = 1f) => Universe.Rules.Comms.RangeScale = rangeScale;

    internal void LinkDown() => Universe.Rules.Comms.RangeScale = NoRange;

    internal void SasHolds(bool holds) => Universe.Rules.Comms.SasHoldsWithoutSignal = holds;

    internal void SignalDelay(bool on) => Universe.Rules.Comms.SignalDelay = on;

    // After Universe.DeserializeSave replaced Universe.Rules: the comms knobs of the test again, with the link down.
    internal void Reapply()
    {
        CommsRules comms = Universe.Rules.Comms;
        comms.LineOfSight = false;
        comms.SasHoldsWithoutSignal = true;
        comms.RangeScale = NoRange;
    }

    // Steps until the vehicle reaches the authority, at most maxSteps frames. Returns whether it did.
    internal static bool StepUntil(SimDriver driver, Vehicle vehicle, ControlAuthority authority, double stepS = 0.02, int maxSteps = 10)
    {
        for (int i = 0; i < maxSteps && vehicle.Authority != authority; i++)
            driver.Step(stepS);
        return vehicle.Authority == authority;
    }

    public void Dispose()
    {
        if (_disposed)
            return;
        _disposed = true;
        CommsRules comms = Universe.Rules.Comms;
        comms.RangeScale = _rangeScale;
        comms.LineOfSight = _lineOfSight;
        comms.SasHoldsWithoutSignal = _sasHolds;
        comms.SignalDelay = _signalDelay;
        _rules.Dispose();
    }
}

internal static class CommsProbe
{
    // The light probe has a stock probe core (CoreCommandC_Prefab_ProbeCoreSmallA, which the stock patches give an Antenna), no seat, an engine and RCS.
    internal static Vehicle Spawn(TestContext t, IParentBody home, string id, double altitudeM = 400_000)
    {
        Orbit orbit = OrbitFixtures.CircularAt(home, altitudeM, Universe.GetElapsedTime());
        return VehicleFixtures.SpawnFromSaveData(t.System, home, LightProbeFixture.Design(LightProbeFixture.FullRcs), id, orbit);
    }
}
