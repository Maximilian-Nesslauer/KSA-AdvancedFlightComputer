using AdvancedFlightComputer.Features.Guidance;

// A booster handed over at separation lights only when it cannot reach the stage it left (BoosterKeepClear). The numbers are a Super Heavy hot-staged under a Starship:
// the ship pulls away at about 10.7 m/s2 (15.8 MN on 1474 t), and the booster at its 40 % floor makes about 32 MN on 600 t, 53 m/s2.
internal static partial class Program
{
    private static void BoosterKeepClearChecks()
    {
        const double ship = 10.7, booster = 53.0, margin = 30.0, rad = Math.PI / 180.0;

        // The old rule lit 30 m out, 2.4 s after the split, opening at 25.6 m/s, still pointing at the ship.
        double old = BoosterKeepClear.LeastGapLit(30.0, 25.6, booster, ship, 0.0, BoosterKeepClear.AssumedTurnDegS * rad);
        Check("the old 30 m rule, lit pointing at the ship: the booster runs into it", old < 0.0, $"{old:F0} m");
        Check("so it may not light there", !BoosterKeepClear.MayLight(30.0, 25.6, booster, ship, 0.0, margin));

        // Coasting on, still pointing at the ship: the gap grows at 10.7 m/s2.
        double gap10 = 25.6 * 10 + 0.5 * ship * 100, v10 = 25.6 + ship * 10;
        Check("10 s on, still pointing at the ship (782 m), it still may not", !BoosterKeepClear.MayLight(gap10, v10, booster, ship, 0.0, margin));
        Check("but turned 70 deg away there it may", BoosterKeepClear.MayLight(gap10, v10, booster, ship, 70.0 * rad, margin));

        // Turned a quarter turn or more, its thrust only pushes it away from the ship.
        Check("thrust square to the line, 40 m out and opening: it may", BoosterKeepClear.MayLight(40.0, 20.0, booster, ship, 90.0 * rad, margin));
        Check("thrust pointing away, 40 m out: it may", BoosterKeepClear.MayLight(40.0, 20.0, booster, ship, 180.0 * rad, margin));
        Check("thrust pointing away but already inside the margin: it may not", !BoosterKeepClear.MayLight(20.0, 20.0, booster, ship, 180.0 * rad, margin));

        // Past the release gap it always may; with nothing to go on it may not.
        Check("past 5 km it always may", BoosterKeepClear.MayLight(BoosterKeepClear.ReleaseGapM, -50.0, booster, 0.0, 0.0, margin));
        Check("an unknown opening speed never lights it near the stage", !BoosterKeepClear.MayLight(100.0, double.NaN, booster, ship, 0.0, margin));

        // A small booster: a 40 t core at 40 % of 1 MN (10 m/s2) under a stage making 12 m/s2 can never catch it.
        Check("a booster that cannot out-accelerate the stage may light at the margin, pointing at it", BoosterKeepClear.MayLight(31.0, 5.0, 10.0, 12.0, 0.0, margin));

        // Monotone in the gap: more room never forbids.
        bool monotone = true;
        bool prev = false;
        for (double g = 0; g <= 6000; g += 50)
        {
            bool may = BoosterKeepClear.MayLight(g, 30.0, booster, ship, 20.0 * rad, margin);
            if (prev && !may) monotone = false;
            prev = may;
        }
        Check("more gap never turns a yes into a no", monotone);
    }
}
