namespace AdvancedFlightComputer.Features.Guidance;

/// <summary>
/// How many of a booster's engines the boostback runs (2026-12-06). A heavy booster near empty has far more thrust than its structure takes: Super Heavy's 33 Raptors at their 40 % floor
/// make about 61 m/s2 on 553 t, the very load KSA destroys it at (VehicleStructuralLimits.EffectiveMaxGLoad, 6.25 g for its 40 m bounding radius), and stock's g-load cap holds the throttle
/// down only as far as the engines' minimum. So the boostback shuts engines down, a balanced set at a time, to keep the ones still lit at about <see cref="TargetThrottle"/> of their thrust
/// at the structural limit, and as the propellant burns it shuts down more.
/// <para>
/// THE ORDER. The engines are grouped into rings about the thrust axis, gimballed and fixed apart. Fixed rings go first, outermost first, then gimballed rings outermost first; the innermost
/// gimballed ring always stays, so the booster keeps its steering. A ring with an even count goes an opposite pair at a time, in an order that leaves the rest spread round the ring; any
/// other ring goes whole, and only if it is balanced. Every step leaves the thrust on the axis.
/// </para>
/// <para>
/// THE COUNT never goes back up within a run: mass only falls. The 80 % rule drops while the engines left could still hold the limit at no more than TargetThrottle. Outside the burn
/// (the settle and the lit flip run at the engines' minimum, where the gimbals' torque is in proportion to the gimballed thrust) it drops only fixed engines. Then, burn or not, it drops
/// further while the engines left would pass the limit at their minimum, the load that destroys the booster.
/// </para>
/// </summary>
internal static class BoostbackEngineCount
{
    internal const double TargetThrottle = 0.8;
    /// <summary>The floor rule drops a unit once the engines' minimum thrust passes this share of the limit, so the shutdown has landed before the floor reaches it.</summary>
    internal const double FloorMargin = 0.95;
    /// <summary>The most a removable unit's thrust centre may sit off the axis, m: LandingEngineLayout.BalancedOffsetM.</summary>
    internal const double BalancedOffsetM = 0.05;

    /// <summary>
    /// One engine, across the thrust axis from the cluster's centre (m), its full and its least thrust (N), whether a gimbal moves it, and whether it may be shut down at all (an engine
    /// sharing a gimbal with another, or off the aft plane, may not, but still pushes).
    /// </summary>
    internal readonly record struct Spot(double X, double Y, double ThrustN, double FloorN, bool Gimballed, bool Removable = true);

    /// <summary>The removal units in order, as indices into <paramref name="spots"/>. Empty when nothing may go (no gimballed ring to keep).</summary>
    internal static int[][] Units(IReadOnlyList<Spot> spots)
    {
        var removable = new List<int>();
        for (int i = 0; i < spots.Count; i++)
            if (spots[i].Removable && spots[i].ThrustN > 0.0)
                removable.Add(i);
        if (removable.Count == 0)
            return [];

        double reach = removable.Max(i => Radius(spots[i]));
        double centerLimit = Math.Max(0.15 * reach, 0.05);
        double ringTolerance = Math.Max(0.1 * reach, 0.05);

        var rings = new List<(bool Gimballed, bool Center, double Radius, List<int> Members)>();
        foreach (int i in removable.OrderBy(i => Radius(spots[i])))
        {
            double r = Radius(spots[i]);
            bool center = r < centerLimit;
            int at = rings.FindIndex(g => g.Gimballed == spots[i].Gimballed && g.Center == center
                                          && (center || r - g.Radius <= ringTolerance));
            if (at >= 0)
                rings[at].Members.Add(i);
            else
                rings.Add((spots[i].Gimballed, center, r, [i]));
        }

        int keep = -1;
        for (int g = 0; g < rings.Count; g++)
            if (rings[g].Gimballed && (keep < 0 || rings[g].Radius < rings[keep].Radius))
                keep = g;
        if (keep < 0)
            return [];

        var units = new List<int[]>();
        IEnumerable<int> order = Enumerable.Range(0, rings.Count).Where(g => g != keep)
            .OrderBy(g => rings[g].Gimballed).ThenByDescending(g => rings[g].Radius);
        foreach (int g in order)
            units.AddRange(Split(spots, rings[g].Members));
        return units.ToArray();
    }

    /// <summary>The number of units to have shut down, never fewer than <paramref name="already"/>, for a thrust limit of <paramref name="forceLimitN"/> (the structural acceleration limit times the mass).</summary>
    internal static int Dropped(IReadOnlyList<Spot> spots, int[][] units, int already, double forceLimitN, bool burn)
    {
        int k = Math.Clamp(already, 0, units.Length);
        if (!(forceLimitN > 0.0) || !double.IsFinite(forceLimitN))
            return k;

        for (int j = k + 1; j <= units.Length; j++)
        {
            if (!burn && units[j - 1].Any(i => spots[i].Gimballed))
                break;
            if (Remaining(spots, units, j).ThrustN * TargetThrottle >= forceLimitN)
                k = j;
            else
                break;
        }
        while (k < units.Length && Remaining(spots, units, k).FloorN > FloorMargin * forceLimitN)
            k++;
        return k;
    }

    /// <summary>The full and the least thrust of the engines left with the first <paramref name="dropped"/> units shut down, N.</summary>
    internal static (double ThrustN, double FloorN) Remaining(IReadOnlyList<Spot> spots, int[][] units, int dropped)
    {
        var off = new HashSet<int>();
        for (int u = 0; u < Math.Min(dropped, units.Length); u++)
            off.UnionWith(units[u]);
        double thrust = 0.0, floor = 0.0;
        for (int i = 0; i < spots.Count; i++)
            if (!off.Contains(i))
            {
                thrust += spots[i].ThrustN;
                floor += spots[i].FloorN;
            }
        return (thrust, floor);
    }

    /// <summary>The burn's throttle on the engines left: what holds the thrust to the limit, at most full.</summary>
    internal static double BurnThrottle(double thrustN, double forceLimitN)
        => thrustN > 0.0 && forceLimitN > 0.0 && double.IsFinite(forceLimitN) ? Math.Min(1.0, forceLimitN / thrustN) : 1.0;

    private static IEnumerable<int[]> Split(IReadOnlyList<Spot> spots, List<int> members)
    {
        int[] ring = members.OrderBy(i => Math.Atan2(spots[i].Y, spots[i].X)).ToArray();
        int n = ring.Length;
        if (n >= 2 && n % 2 == 0)
        {
            var pairs = new int[n / 2][];
            bool balanced = true;
            for (int p = 0; p < n / 2; p++)
            {
                pairs[p] = [ring[p], ring[p + n / 2]];
                balanced &= Balanced(spots, pairs[p]);
            }
            if (balanced)
                return SpreadOrder(pairs.Length).Select(p => pairs[p]);
        }
        return Balanced(spots, ring) ? [ring] : [];
    }

    // Bit-reversed order: 0, 8, 4, 2, 6, 1, 9, 5, 3, 7 for ten pairs, so the pairs left stay spread round the ring.
    private static IEnumerable<int> SpreadOrder(int count)
    {
        int bits = 0;
        while ((1 << bits) < count)
            bits++;
        for (int v = 0; v < (1 << bits); v++)
        {
            int r = 0;
            for (int b = 0; b < bits; b++)
                if ((v & (1 << b)) != 0)
                    r |= 1 << (bits - 1 - b);
            if (r < count)
                yield return r;
        }
    }

    private static bool Balanced(IReadOnlyList<Spot> spots, int[] unit)
    {
        double thrust = 0.0, mx = 0.0, my = 0.0;
        foreach (int i in unit)
        {
            thrust += spots[i].ThrustN;
            mx += spots[i].ThrustN * spots[i].X;
            my += spots[i].ThrustN * spots[i].Y;
        }
        return thrust > 0.0 && Math.Sqrt(mx * mx + my * my) / thrust <= BalancedOffsetM;
    }

    private static double Radius(Spot s) => Math.Sqrt(s.X * s.X + s.Y * s.Y);
}
