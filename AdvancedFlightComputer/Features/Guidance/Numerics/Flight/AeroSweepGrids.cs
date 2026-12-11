namespace AdvancedFlightComputer.Guidance.Numerics.Flight;

/// <summary>
/// THE AERO SWEEP'S GRIDS, two of them: the FINE grids every table has been swept on since #216 (KsaAeroSweep), and a COARSE subset of them that a craft is swept on first, so guidance has a usable table in a fraction of the time and the fine one follows (2026-12-07, the user's ask: "no coarse grid pass or refinement pass").
///
/// WHY A SUBSET. The coarse pass is not thrown away: the refinement pass asks the game only for the samples the coarse pass did not take (KsaAeroSweep's sample cache keys each sample by its air direction and Mach number), so a coarse grid whose nodes are all fine nodes costs the whole sweep nothing but the extra flow preparations of the directions both passes fly. Every coarse axis has the fine axis's two ends, so whatever reads "inside the table" off the fine extents (KsaAeroSweep.TryPickTables, BodyAngleMaxDeg, BellyAlphaTableMinDeg) reads the coarse table the same way, and every axis keeps at least four nodes, a cubic's worth, and the nodes the readouts name (alpha 0, 5, 90 and 180, the balance and pointing angles).
///
/// WHAT IS COARSE. The body-axis angle grids about a third to a half of the fine nodes, kept dense where a booster glides (within 2 deg of engine first), the roll average on every 30 deg rather than 15, and the Mach rows through the transonic marks the control surfaces were already swept on (KsaAeroSweep.SurfaceMachRows) plus the slow end. The belly-first trim rows stay fine: orbital entry builds its schedule from the first table it gets and keeps it (OrbitalEntry, "the trim stays the first sweep's"), and they are 88 directions.
///
/// THE MACH ROWS OF THE REFINED PASS are chosen from what the coarse pass measured (<see cref="MachRowsError"/>): the trim rows are flown on every fine Mach row in the coarse pass, round the whole craft in four planes, so whether the coarse rows' spline reproduces the fine rows there is measured rather than assumed. Where it does to <see cref="MachRowTolerance"/>, the refined pass keeps the coarse rows - the measured force changes smoothly enough with speed (stock KSA models no compressibility; only the skin friction moves with the Reynolds number) that 27 rows add nothing a spline through 12 does not - and refines the angles only. Where it does not (an aero mod with a transonic drag rise), every fine row is swept as before.
/// </summary>
public sealed class AeroSweepGrids
{
    /// <summary>Mach rows of the roll-averaged table and the belly-first trim rows, out to orbital entry.</summary>
    public required double[] Mach { get; init; }

    /// <summary>Mach rows of the body-axis tables (engine, nose and belly first, the whole sphere and the flip band): Mach up to the body table's top.</summary>
    public required double[] BodyMach { get; init; }

    /// <summary>Alpha of the roll-averaged table, degrees from tail first, 0 to 180.</summary>
    public required double[] Alpha { get; init; }

    /// <summary>Roll azimuths the roll-averaged table averages over, degrees.</summary>
    public required double[] RollDeg { get; init; }

    /// <summary>Engine-first and nose-first body-axis alpha and beta, degrees (the same grid on both axes).</summary>
    public required double[] Tail { get; init; }
    public required double[] Nose { get; init; }

    /// <summary>Belly-first body-axis alpha and beta, degrees.</summary>
    public required double[] BellyAlpha { get; init; }
    public required double[] BellyBeta { get; init; }

    /// <summary>The belly-first trim rows' angle of attack from nose first, degrees.</summary>
    public required double[] TrimAlpha { get; init; }

    /// <summary>Whole-sphere longitude and latitude, degrees.</summary>
    public required double[] SphereLambda { get; init; }
    public required double[] SphereMu { get; init; }

    /// <summary>Flip band longitude and latitude, degrees (the whole sphere's frame).</summary>
    public required double[] BandLambda { get; init; }
    public required double[] BandMu { get; init; }

    /// <summary>FINE or COARSE, for the log.</summary>
    public string Name { get; init; } = "";

    /// <summary>Highest Mach row of the body-axis tables.</summary>
    public const double BodyMachMax = 8.0;

    /// <summary>
    /// Mach breakpoints past the default grid's last at 5, out to orbital entry. A booster coming back from a high apogee enters at Mach 7 or 8, and beyond the last breakpoint the fit extrapolates along its end slope; on a measured lift curve that slope pointed down, and by Mach 7.8 the extrapolated lift had changed sign. Coefficients level off at high Mach, so a handful of coarse breakpoints is all the hypersonic end needs.
    /// </summary>
    private static readonly double[] HypersonicMach = { 6.0, 7.0, 8.0, 10.0, 12.0, 15.0, 20.0, 25.0 };

    /// <summary>Alpha breakpoints added near zero, degrees, where a booster glides: the game's lift there is not a straight line, so a spline through 0, 2 and 5 cannot show it.</summary>
    private static readonly double[] NearZeroAlpha = { 1.0, 3.0, 4.0 };

    private static double[] Range(double from, double to, double step)
    {
        int n = (int)Math.Round((to - from) / step) + 1;
        var g = new double[n];
        for (int i = 0; i < n; i++) g[i] = from + i * step;
        return g;
    }

    private static double[] FineMach()
    {
        var all = new List<double>(AeroTable.DefaultMachBreakpoints);
        double last = all[^1];
        foreach (double m in HypersonicMach)
            if (m > last)
                all.Add(m);
        return all.ToArray();
    }

    private static double[] FineAlpha()
    {
        var all = new SortedSet<double>(AeroTable.DefaultAlphaBreakpointsDeg);
        foreach (double a in NearZeroAlpha)
            all.Add(a);
        return all.ToArray();
    }

    private static double[] UpTo(double[] grid, double top) => grid.Where(m => m <= top + 1e-9).ToArray();

    /// <summary>The fine grids: those of every sweep before the coarse pass existed.</summary>
    public static AeroSweepGrids Fine { get; } = BuildFine();

    private static AeroSweepGrids BuildFine()
    {
        double[] mach = FineMach();
        return new AeroSweepGrids
        {
            Name = "FINE",
            Mach = mach,
            BodyMach = UpTo(mach, BodyMachMax),
            Alpha = FineAlpha(),
            RollDeg = Range(0.0, 345.0, 15.0),
            // Every degree out to 5, where a booster glides and lands, then wider to 20, which covers a glide's tilt and the burn tracker's on top of it.
            Tail = new double[] { -20, -16, -12, -8, -5, -4, -3, -2, -1, 0, 1, 2, 3, 4, 5, 8, 12, 16, 20 },
            // The convex ascent's: every degree to 2 and wider to 20.
            Nose = new double[] { -20, -15, -10, -6, -4, -2, -1, 0, 1, 2, 4, 6, 10, 15, 20 },
            BellyAlpha = new double[] { -20, -10, 0, 10, 20, 25, 30, 35, 40, 45, 50, 55, 60, 70, 80 },
            BellyBeta = new double[] { -45, -32, -20, -12, -6, -3, 0, 3, 6, 12, 20, 32, 45 },
            TrimAlpha = new double[] { 0, 10, 20, 30, 40, 45, 50, 55, 60, 65, 70, 75, 80, 85, 90, 100, 110, 120, 135, 150, 165, 180 },
            SphereLambda = Range(-210.0, 210.0, 15.0),
            SphereMu = Range(-90.0, 90.0, 15.0),
            BandLambda = Range(-15.0, 100.0, 5.0),
            BandMu = Range(-45.0, 45.0, 7.5),
        };
    }

    /// <summary>The coarse Mach rows: the slow end, the transonic marks and the top. Every one a fine row.</summary>
    public static readonly double[] CoarseMach = { 0.0, 0.2, 0.4, 0.6, 0.8, 0.95, 1.05, 1.2, 1.6, 2.5, 4.0, 8.0, 15.0, 25.0 };

    /// <summary>The coarse grids (see the type summary). Every node a fine node, the same ends.</summary>
    public static AeroSweepGrids Coarse { get; } = new()
    {
        Name = "COARSE",
        Mach = CoarseMach,
        BodyMach = UpTo(CoarseMach, BodyMachMax),
        Alpha = new double[] { 0, 2, 5, 8, 16, 30, 50, 75, 90, 120, 150, 180 },
        RollDeg = Range(0.0, 330.0, 30.0),
        Tail = new double[] { -20, -12, -5, -2, -1, 0, 1, 2, 5, 12, 20 },
        Nose = new double[] { -20, -10, -4, -1, 0, 1, 4, 10, 20 },
        BellyAlpha = new double[] { -20, 0, 20, 30, 40, 50, 60, 80 },
        BellyBeta = new double[] { -45, -20, -6, 0, 6, 20, 45 },
        TrimAlpha = Fine.TrimAlpha,
        SphereLambda = Range(-210.0, 210.0, 30.0),
        SphereMu = Range(-90.0, 90.0, 30.0),
        BandLambda = new double[] { -15, -5, 5, 15, 25, 35, 45, 55, 65, 75, 85, 95, 100 },
        BandMu = Range(-45.0, 45.0, 15.0),
    };

    /// <summary>These grids with other Mach rows: the refined pass's, when the coarse rows measured enough (see the type summary).</summary>
    public AeroSweepGrids WithMach(double[] mach, string name) => new()
    {
        Name = name,
        Mach = mach,
        BodyMach = UpTo(mach, BodyMachMax),
        Alpha = Alpha, RollDeg = RollDeg, Tail = Tail, Nose = Nose, BellyAlpha = BellyAlpha, BellyBeta = BellyBeta,
        TrimAlpha = TrimAlpha, SphereLambda = SphereLambda, SphereMu = SphereMu, BandLambda = BandLambda, BandMu = BandMu,
    };

    /// <summary>Every axis of the grids, named, for the checks.</summary>
    public IEnumerable<(string Name, double[] Axis)> Axes()
    {
        yield return ("Mach", Mach);
        yield return ("BodyMach", BodyMach);
        yield return ("Alpha", Alpha);
        yield return ("RollDeg", RollDeg);
        yield return ("Tail", Tail);
        yield return ("Nose", Nose);
        yield return ("BellyAlpha", BellyAlpha);
        yield return ("BellyBeta", BellyBeta);
        yield return ("TrimAlpha", TrimAlpha);
        yield return ("SphereLambda", SphereLambda);
        yield return ("SphereMu", SphereMu);
        yield return ("BandLambda", BandLambda);
        yield return ("BandMu", BandMu);
    }

    /// <summary>
    /// The largest error of the Mach rows <paramref name="rows"/> against all of <paramref name="fineMach"/>, as a fraction of each quantity's largest magnitude: for every series (one quantity in one air direction, its values on every fine row, row-major as <c>values[series * fine + row]</c>), a spline through its values on the chosen rows only, evaluated on every fine row. <paramref name="quantityOf"/> names the quantity a series is of (drag, lift, moment), so a small one is judged against its own size, not drowned by the largest. Every row of <paramref name="rows"/> must be a fine row.
    /// </summary>
    public static double MachRowsError(double[] fineMach, double[] values, int series, Func<int, int> quantityOf, double[] rows)
    {
        int nf = fineMach.Length;
        if (values.Length != series * nf)
            throw new ArgumentException($"Expected {series * nf} values, got {values.Length}.", nameof(values));
        int[] at = rows.Select(m => Array.IndexOf(fineMach, m)).ToArray();
        if (at.Any(i => i < 0))
            throw new ArgumentException("Every chosen row must be a fine row.", nameof(rows));
        var scale = new Dictionary<int, double>();
        for (int s = 0; s < series; s++)
        {
            int q = quantityOf(s);
            double big = scale.GetValueOrDefault(q);
            for (int i = 0; i < nf; i++)
                big = Math.Max(big, Math.Abs(values[s * nf + i]));
            scale[q] = big;
        }
        double worst = 0.0;
        var y = new double[at.Length];
        for (int s = 0; s < series; s++)
        {
            double big = scale[quantityOf(s)];
            if (!(big > 0.0))
                continue;
            for (int k = 0; k < at.Length; k++)
                y[k] = values[s * nf + at[k]];
            CubicBSplineNd fit = CubicBSplineNd.Fit(rows, y);
            for (int i = 0; i < nf; i++)
            {
                double miss = Math.Abs(fit.Evaluate(fineMach[i])[0] - values[s * nf + i]) / big;
                if (double.IsFinite(miss))
                    worst = Math.Max(worst, miss);
            }
        }
        return worst;
    }

    /// <summary>The largest spline error, as a fraction of a quantity's largest magnitude, the refined pass accepts from a set of Mach rows (MachRowsError). Own choice: a quarter of a percent is far inside what the roll average and the sea-level probe already leave out, and a transonic drag rise misses it by tens of percent.</summary>
    public const double MachRowTolerance = 2.5e-3;
}
