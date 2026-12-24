using AdvancedFlightComputer.HarnessTests.Framework;
using HeadlessHarness.Harness;
using KSA;

namespace AdvancedFlightComputer.HarnessTests.Fixtures;

internal static class CommsProbe
{
    // The light probe has a stock probe core (CoreCommandC_Prefab_ProbeCoreSmallA, which the stock patches give an Antenna), no seat, an engine and RCS.
    internal static Vehicle Spawn(TestContext t, IParentBody home, string id, double altitudeM = 400_000)
    {
        Orbit orbit = OrbitFixtures.CircularAt(home, altitudeM, Universe.GetElapsedTime());
        return VehicleFixtures.SpawnFromSaveData(t.System, home, LightProbeFixture.Design(LightProbeFixture.FullRcs), id, orbit);
    }
}
