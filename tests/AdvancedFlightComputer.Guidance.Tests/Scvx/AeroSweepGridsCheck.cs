using AdvancedFlightComputer.Guidance.Numerics.Flight;

/// <summary>
/// The aero sweep's coarse and fine grids (AeroSweepGrids, 2026-12-07): the coarse pass's nodes are fine nodes, so the fine pass re-uses every coarse sample; every coarse axis keeps the fine axis's ends, so the readers that test "inside the table" against the fine extents read the coarse table the same way; a coarse table interpolates a smooth field as a table should; and the Mach-row test (MachRowsError) passes a force that varies smoothly with Mach on the coarse rows and fails one with a transonic drag rise.
/// </summary>
internal static class AeroSweepGridsCheck
{
    public static int Run()
    {
        int fails = 0;
        void Check(bool ok, string what)
        {
            Console.WriteLine((ok ? "  ok   " : "  FAIL ") + what);
            if (!ok) fails++;
        }

        AeroSweepGrids fine = AeroSweepGrids.Fine, coarse = AeroSweepGrids.Coarse;
        var fineAxes = fine.Axes().ToDictionary(a => a.Name, a => a.Axis);
        foreach ((string name, double[] axis) in coarse.Axes())
        {
            double[] f = fineAxes[name];
            bool increasing = axis.Zip(axis.Skip(1), (a, b) => b > a).All(x => x);
            bool subset = axis.All(v => f.Contains(v));
            // The roll average is not a table axis but samples round the circle: even steps from 0 that close it, rather than the fine axis's ends.
            bool ends = name == "RollDeg"
                ? axis[0] == 0.0 && Math.Abs(axis[^1] + (axis[1] - axis[0]) - 360.0) < 1e-9 && axis.Zip(axis.Skip(1), (a, b) => b - a).All(d => Math.Abs(d - (axis[1] - axis[0])) < 1e-9)
                : axis[0] == f[0] && axis[^1] == f[^1];
            Check(increasing && subset && ends && axis.Length >= 4,
                $"coarse {name}: {axis.Length} of {f.Length} nodes, every one a fine node, same ends ({axis[0]:0.##} to {axis[^1]:0.##})");
        }
        Check(new[] { 0.0, 5.0, 90.0, 180.0 }.All(a => coarse.Alpha.Contains(a)), "the coarse alphas keep the readouts' nodes (0, 5, 90, 180 deg)");
        Check(coarse.Alpha.Count(a => a <= 90.0) >= 3, "the coarse alphas give the lift slope its three nodes to 90 deg");
        Check(new[] { 0.0, 0.6, 1.05, 2.5, 8.0 }.All(m => coarse.BodyMach.Contains(m)), "the sparse surface rows are coarse body rows");
        AeroSweepGrids kept = fine.WithMach(AeroSweepGrids.CoarseMach, "FINE ANGLES");
        Check(kept.BodyMach.SequenceEqual(coarse.BodyMach) && kept.Tail.SequenceEqual(fine.Tail), "fine angles on the coarse rows keep the fine angles and the coarse body rows");

        // MACH ROWS: one smooth series per quantity (cd, cl, cm), and the same with a drag rise through Mach 1.
        double[] mach = fine.Mach;
        int series = 3 * 6;
        double[] Field(bool rise)
        {
            var v = new double[series * mach.Length];
            for (int s = 0; s < series; s++)
            {
                double a = (s / 3 + 1) * 0.1;
                for (int i = 0; i < mach.Length; i++)
                {
                    double m = mach[i];
                    double smooth = (s % 3) switch
                    {
                        0 => 0.4 + a + 0.004 * Math.Log(1.0 + m),
                        1 => a * (1.0 - 0.002 * m),
                        _ => -0.1 * a + 0.0005 * Math.Sqrt(m),
                    };
                    double bump = rise && s % 3 == 0 ? 0.35 * Math.Exp(-Math.Pow((m - 1.08) / 0.07, 2.0)) : 0.0;
                    v[s * mach.Length + i] = smooth + bump;
                }
            }
            return v;
        }
        double smoothErr = AeroSweepGrids.MachRowsError(mach, Field(false), series, s => s % 3, AeroSweepGrids.CoarseMach);
        double riseErr = AeroSweepGrids.MachRowsError(mach, Field(true), series, s => s % 3, AeroSweepGrids.CoarseMach);
        Check(smoothErr <= AeroSweepGrids.MachRowTolerance, $"a force smooth in Mach passes on the coarse rows ({smoothErr * 100.0:0.###} % against {AeroSweepGrids.MachRowTolerance * 100.0:0.##} %)");
        Check(riseErr > AeroSweepGrids.MachRowTolerance, $"a transonic drag rise fails on the coarse rows ({riseErr * 100.0:0.##} %), so every fine row is swept");
        Check(AeroSweepGrids.MachRowsError(mach, Field(true), series, s => s % 3, mach) < 1e-12, "every fine row reproduces itself");

        // INTERPOLATION: a smooth body-axis field on the coarse and fine tail grids, read between nodes.
        double[] bm = coarse.BodyMach;
        BodyAeroTable Table(AeroSweepGrids g, double[] rows)
        {
            double[] ang = g.Tail;
            var c = new double[rows.Length * ang.Length * ang.Length * 3];
            for (int i = 0; i < rows.Length; i++)
                for (int ja = 0; ja < ang.Length; ja++)
                    for (int jb = 0; jb < ang.Length; jb++)
                    {
                        (double cx, double cy, double cz) = Body(rows[i], ang[ja], ang[jb]);
                        int n = ((i * ang.Length + ja) * ang.Length + jb) * 3;
                        c[n] = cx; c[n + 1] = cy; c[n + 2] = cz;
                    }
            return new BodyAeroTable(rows, ang, ang, c);
        }
        static (double, double, double) Body(double m, double aDeg, double bDeg)
        {
            double a = aDeg * Math.PI / 180.0, b = bDeg * Math.PI / 180.0;
            double q = 1.0 + 0.003 * m;
            return (-0.8 * q * Math.Cos(a) * Math.Cos(b), 1.6 * q * Math.Sin(b) * Math.Cos(a), 1.6 * q * Math.Sin(a));
        }
        BodyAeroTable coarseTable = Table(coarse, bm), fineTable = Table(fine, fine.BodyMach);
        var rng = new Random(11);
        double worstCoarse = 0.0, worstFine = 0.0;
        for (int k = 0; k < 400; k++)
        {
            double m = rng.NextDouble() * 8.0, a = (rng.NextDouble() * 2 - 1) * 20.0, b = (rng.NextDouble() * 2 - 1) * 20.0;
            (double ex, double ey, double ez) = Body(m, a, b);
            coarseTable.Coefficients(m, a * Math.PI / 180.0, b * Math.PI / 180.0, out double cx, out double cy, out double cz);
            fineTable.Coefficients(m, a * Math.PI / 180.0, b * Math.PI / 180.0, out double fx, out double fy, out double fz);
            worstCoarse = Math.Max(worstCoarse, Math.Max(Math.Abs(cx - ex), Math.Max(Math.Abs(cy - ey), Math.Abs(cz - ez))));
            worstFine = Math.Max(worstFine, Math.Max(Math.Abs(fx - ex), Math.Max(Math.Abs(fy - ey), Math.Abs(fz - ez))));
        }
        Check(worstCoarse < 5e-3, $"the coarse tail table reads a smooth field between its nodes to {worstCoarse:E1} (fine {worstFine:E1}) of a 1.6 coefficient");

        Console.WriteLine(fails == 0 ? "aero sweep grids: all passed" : $"aero sweep grids: {fails} failed");
        return fails == 0 ? 0 : 1;
    }
}
