using AdvancedFlightComputer.Features.Ui.Logic;

internal static partial class Program
{
    // The aero sweep's time estimate (AeroSweepEta, 2026-12-07): work left at the pace measured, a prior scaled by faces before any, the window following a slow-down, and the band's words.
    private static void AeroSweepEtaRules()
    {
        static AeroSweepEta.Reading R(double t, long p, double pS, long c, double cS) => new(t, p, pS, c, cS);
        var none = AeroSweepEta.Prior.None;
        var zero = R(0, 0, 0, 0, 0);

        // Before any call: the defaults, so a stack's 3000 directions and 40000 calls read as work to be done, not the old fixed 10 s prior.
        double cold = AeroSweepEta.SecondsFor(3000, 40000, zero, zero, none);
        Check("before any call the estimate is the work at the default pace",
            Math.Abs(cold - (3000 * AeroSweepEta.DefaultPrepareS + 40000 * AeroSweepEta.DefaultCallS)) < 1e-9, cold.ToString("F2"));

        // A sweep that has timed plenty of calls plans at its own pace, whatever the prior said.
        var prior = new AeroSweepEta.Prior(0.001, 1e-5);
        var steady = R(20.0, 2000, 10.0, 20000, 8.0);
        double own = AeroSweepEta.SecondsFor(1000, 10000, steady, steady, prior);
        double expected = (1000 * (10.0 + 0.001 * AeroSweepEta.TrustPrepares) / (2000 + AeroSweepEta.TrustPrepares)
                           + 10000 * (8.0 + 1e-5 * AeroSweepEta.TrustCalls) / (20000 + AeroSweepEta.TrustCalls)) * (20.0 / 18.0);
        Check("a sweep's own pace and its wall-time stretch plan the rest", Math.Abs(own - expected) < 1e-6, $"{own:F3} vs {expected:F3}");
        Check("that is within 2 % of the rest at the run's own rate (half the work, about 10 s)", Math.Abs(own - 10.0) / 10.0 < 0.02, own.ToString("F2"));

        // A sweep slowed down by another sharing the cores: the last window's calls took twice as long, and the estimate follows.
        var windowStart = R(16.0, 1600, 8.0, 16000, 6.0);
        var slowed = R(20.0, 1800, 10.0, 18000, 10.0);
        double fast = AeroSweepEta.SecondsFor(0, 10000, slowed, slowed, none);
        double recent = AeroSweepEta.SecondsFor(0, 10000, slowed, windowStart, none);
        Check("a slow-down in the recent window lengthens the estimate", recent > fast * 1.3, $"{recent:F2} against {fast:F2}");

        // The prior from a finished sweep, scaled to another mesh's faces.
        AeroSweepEta.Prior scaled = AeroSweepEta.PriorFrom(R(30, 1000, 10.0, 10000, 5.0), 20000, 40000);
        Check("a prior scales with the mesh's faces", Math.Abs(scaled.PrepareS - 0.02) < 1e-12 && Math.Abs(scaled.CallS - 1e-3) < 1e-12);
        Check("a sweep that timed nothing gives no prior", double.IsNaN(AeroSweepEta.PriorFrom(zero, 1, 1).CallS));
        Check("no work left is no time", AeroSweepEta.SecondsFor(0, 0, steady, steady, prior) == 0.0);

        // The band: a wait for the first table, then the craft flying on what it has.
        Check("the band waits for the first table", AeroSweepEta.BandText(AeroSweepEta.Phase.Generating, 12.2) == "GENERATING AERO DATA: READY IN ~13 s (ESTIMATE)",
            AeroSweepEta.BandText(AeroSweepEta.Phase.Generating, 12.2));
        Check("the band says the coarse tables are flying while the fine ones are swept",
            AeroSweepEta.BandText(AeroSweepEta.Phase.Refining, 40).Contains("COARSE TABLES IN USE"));
        Check("the band says the surfaces are not flown yet", AeroSweepEta.BandText(AeroSweepEta.Phase.Surfaces, 90).Contains("NOT FLOWN YET"));
        Check("an unplanned sweep reads as estimating, not as a number", AeroSweepEta.BandText(AeroSweepEta.Phase.Generating, double.NaN) == "GENERATING AERO DATA: ESTIMATING");
        Check("no phase, no band", AeroSweepEta.BandText(AeroSweepEta.Phase.None, 5) == "");
        Check("the phases order least ready last", AeroSweepEta.Phase.Generating > AeroSweepEta.Phase.Loading
            && AeroSweepEta.Phase.Loading > AeroSweepEta.Phase.Refining && AeroSweepEta.Phase.Refining > AeroSweepEta.Phase.Surfaces);
    }
}
