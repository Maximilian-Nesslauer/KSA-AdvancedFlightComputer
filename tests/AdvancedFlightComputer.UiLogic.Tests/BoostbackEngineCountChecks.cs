using AdvancedFlightComputer.Features.Guidance;
using Spot = AdvancedFlightComputer.Features.Guidance.BoostbackEngineCount.Spot;

// Super Heavy's 33 Raptors: an inner 3 and a middle 10 on gimbals, an outer 20 fixed, about 2.57 MN each with a 40 % floor. 553 t at hand-over, limit 0.9 x 6.25 g = 55.2 m/s2.
internal static partial class Program
{
    private static Spot[] SuperHeavyEngines()
    {
        const double t = 2.567e6, floor = 0.4 * t;
        var spots = new List<Spot>();
        void Ring(int n, double r, bool gimballed, double phase)
        {
            for (int i = 0; i < n; i++)
            {
                double a = phase + 2.0 * Math.PI * i / n;
                spots.Add(new Spot(r * Math.Cos(a), r * Math.Sin(a), t, floor, gimballed));
            }
        }
        Ring(3, 1.1, true, 0.3);
        Ring(10, 2.9, true, 0.1);
        Ring(20, 4.1, false, 0.0);
        return spots.ToArray();
    }

    private static void BoostbackEngineCountChecks()
    {
        Spot[] sh = SuperHeavyEngines();
        int[][] units = BoostbackEngineCount.Units(sh);
        Check("Super Heavy: 10 outer pairs, then 5 middle pairs, the inner 3 kept", units.Length == 15
            && units.Take(10).All(u => u.Length == 2 && u.All(i => !sh[i].Gimballed))
            && units.Skip(10).All(u => u.Length == 2 && u.All(i => sh[i].Gimballed && i >= 3)), $"{units.Length} units");
        Check("every unit is balanced on the axis", units.All(u =>
            Math.Abs(u.Sum(i => sh[i].X)) < 1e-6 && Math.Abs(u.Sum(i => sh[i].Y)) < 1e-6));

        // The pairs left stay spread: after half the outer pairs, every other outer engine is lit.
        var halfOff = units.Take(5).SelectMany(u => u).ToHashSet();
        double[] leftAngles = Enumerable.Range(13, 20).Where(i => !halfOff.Contains(i))
            .Select(i => Math.Atan2(sh[i].Y, sh[i].X)).Order().ToArray();
        double widest = leftAngles.Zip(leftAngles.Skip(1).Append(leftAngles[0] + 2 * Math.PI), (a, b) => b - a).Max();
        Check("half the outer pairs off: the ten left are evenly spread", leftAngles.Length == 10 && Math.Abs(widest - 2 * Math.PI / 10) < 1e-6, $"widest gap {widest * 180 / Math.PI:F0} deg");

        double limit = 0.9 * 6.25 * 9.80665;
        double force553 = limit * 553e3;
        int burn = BoostbackEngineCount.Dropped(sh, units, 0, force553, burn: true);
        (double thrust, double floorN) = BoostbackEngineCount.Remaining(sh, units, burn);
        double throttle = BoostbackEngineCount.BurnThrottle(thrust, force553);
        Check("553 t: down to 15 engines (13 gimballed + an outer pair), throttle just under 80 %", burn == 9 && throttle <= 0.8 && throttle > 0.7, $"{33 - 2 * burn} engines at {throttle:P0}");
        Check("553 t: their floor is well under the limit", floorN < force553, $"{floorN / 553e3:F1} m/s2");

        int flip = BoostbackEngineCount.Dropped(sh, units, 0, force553, burn: false);
        Check("553 t outside the burn: the same 15 (only fixed engines needed to go)", flip == 9);

        // Lighter, the 80 % rule takes the last outer pair and then middle pairs, but only in the burn.
        double force400 = limit * 400e3;
        int burn400 = BoostbackEngineCount.Dropped(sh, units, burn, force400, burn: true);
        int flip400 = BoostbackEngineCount.Dropped(sh, units, burn, force400, burn: false);
        Check("400 t burn: gimballed pairs go too", burn400 > 10, $"{33 - 2 * burn400} engines");
        Check("400 t lit flip: only the last outer pair", flip400 == 10, $"{33 - 2 * flip400} engines");
        Check("400 t burn: still under 80 % at the limit", BoostbackEngineCount.BurnThrottle(BoostbackEngineCount.Remaining(sh, units, burn400).ThrustN, force400) <= 0.8);

        // Very light outside the burn: the floor rule takes gimballed pairs too, since the floor would break it.
        double force150 = limit * 150e3;
        int flip150 = BoostbackEngineCount.Dropped(sh, units, 0, force150, burn: false);
        Check("150 t lit flip: the floor rule shuts gimballed pairs down", flip150 > 10
            && BoostbackEngineCount.Remaining(sh, units, flip150).FloorN <= BoostbackEngineCount.FloorMargin * force150, $"{33 - 2 * flip150} engines");

        // It never comes back up, and never goes past the inner 3.
        Check("never fewer dropped than already", BoostbackEngineCount.Dropped(sh, units, 12, force553, burn: true) == 12);
        Check("the inner 3 always stay", BoostbackEngineCount.Dropped(sh, units, 0, 1.0, burn: true) == units.Length
            && BoostbackEngineCount.Remaining(sh, units, units.Length).ThrustN == 3 * sh[0].ThrustN);

        // A booster that cannot reach the limit keeps all its engines, at full throttle.
        Check("a weak booster keeps them all", BoostbackEngineCount.Dropped(sh, units, 0, 200e6, burn: true) == 0
            && BoostbackEngineCount.BurnThrottle(BoostbackEngineCount.Remaining(sh, units, 0).ThrustN, 200e6) == 1.0);
        Check("no limit: nothing changes", BoostbackEngineCount.Dropped(sh, units, 0, double.PositiveInfinity, burn: true) == 0);

        // A Falcon-style 9: a center and a ring of 8, all gimballed. The ring goes in pairs, the center stays.
        var f9 = new List<Spot> { new(0, 0, 0.9e6, 0.36e6, true) };
        for (int i = 0; i < 8; i++)
            f9.Add(new Spot(1.5 * Math.Cos(i * Math.PI / 4), 1.5 * Math.Sin(i * Math.PI / 4), 0.9e6, 0.36e6, true));
        int[][] f9Units = BoostbackEngineCount.Units(f9);
        Check("Falcon 9: four ring pairs, the center kept", f9Units.Length == 4 && f9Units.All(u => u.Length == 2 && !u.Contains(0)));

        // No gimbal anywhere: nothing may go, the booster could not steer anyway.
        Check("no gimballed engine: nothing is shut down", BoostbackEngineCount.Units(sh.Select(s => s with { Gimballed = false }).ToArray()).Length == 0);

        // An odd ring goes whole if balanced; a lopsided ring does not go at all.
        Spot[] lopsided = [new(0, 0, 1e6, 0.4e6, true), new(2, 0, 1e6, 0.4e6, false), new(-1, 1.7, 1e6, 0.4e6, false), new(-1.5, -1.3, 1e6, 0.4e6, false)];
        Check("a lopsided fixed ring is never shut down", BoostbackEngineCount.Units(lopsided).Length == 0);

        // Engines that may not be shut down still push.
        Spot[] pinned = sh.Select((s, i) => i >= 13 ? s with { Removable = false } : s).ToArray();
        int[][] pinnedUnits = BoostbackEngineCount.Units(pinned);
        Check("pinned outer ring: only the middle pairs may go", pinnedUnits.Length == 5);
        Check("pinned engines count in the thrust", BoostbackEngineCount.Remaining(pinned, pinnedUnits, 5).ThrustN == 23 * sh[0].ThrustN);
    }
}
