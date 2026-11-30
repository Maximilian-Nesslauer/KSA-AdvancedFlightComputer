using System.Globalization;
using System.Reflection;
using AdvancedFlightComputer.Guidance.Conic;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// A landing that is not a catch must assemble EXACTLY the problem it did before the catch corridor existed: the same matrices, pattern, vectors and
/// cone dimensions, bit for bit. The catch rows and columns (Scvx6DofConfig.CatchLayout) have a count of zero without a layout, and this pins that.
/// Each case builds the solver on the loop_ref scenario with a family of options turned on, assembles one subproblem (the first iteration) and hashes
/// A (values, column pointers, row indices), P, b, c, the zero and orthant counts and the SOC dimensions. The pins were first taken on 458de92, the commit
/// before any catch change to the solver, and re-taken on the merge of main 328b43b (PR #336's touchdown rows and columns): five equal 328b43b's own assembly,
/// and path+accel does too with its TerminalAccelMax/TerminalAccelNodes (the catch branch's terminal window, not on main) taken out. A pin that moves means a ground landing's problem changed.
/// </summary>
internal static class ProblemHashCheck
{
    private const int NX = Dynamics6Dof.NX;

    // FNV-1a 64 of each case's assembled problem, taken on the merge of main 328b43b (Clarabel and SCS assemble the same data; the hash is of the data, before either runs).
    private static readonly Dictionary<string, string> Pins = new(StringComparer.Ordinal)
    {
        ["plain"] = "7bc669f260daf88d",
        ["path+accel"] = "475eb06f4e450ded",
        ["soft+rate+slew+rcs"] = "2f5bcd7c21ec0284",
        ["coast"] = "41b518726b60d85d",
        ["torque-demand"] = "27b31a85036d4973",
        ["roll-free"] = "655f17cab1018970",
        // Taken on 2026-11-29 when the propellant and plan-change prices were added (Cases).
        ["fuel-priced"] = "492a73aad05f5b9e",
        ["coast+plan-change"] = "ce2578a881013021",
    };

    internal static int Run(string? path, bool print)
    {
        path ??= "loop_ref.csv";
        if (!File.Exists(path))
        {
            Console.Error.WriteLine($"reference not found: {path}");
            return 2;
        }
        string[] lines = File.ReadAllLines(path).Where(l => l.Length > 0 && l[0] != '#').ToArray();
        double[] Row(int i) => lines[i].Split(',').Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray();
        double[] x0 = Row(0), xf = Row(1);
        int n = Row(2).Length / NX;

        Console.WriteLine("PROBLEM HASH (a landing that is not a catch assembles the problem it did before)");
        bool ok = true;
        foreach ((string name, Scvx6DofConfig cfg, int coast) in Cases(n))
        {
            string hash = HashOf(cfg, x0, xf, coast);
            string pin = Pins.TryGetValue(name, out string? p) ? p : "";
            bool pass = pin.Length > 0 && pin == hash;
            if (print || pin.Length == 0)
                Console.WriteLine($"  [\"{name}\"] = \"{hash}\",");
            else
                Console.WriteLine($"  {name,-22} {(pass ? "PASS" : "FAIL")}  {hash}{(pass ? "" : $" (pinned {pin})")}");
            ok &= pass;
        }
        Console.WriteLine(ok ? "PASS" : "FAIL");
        return ok ? 0 : 1;
    }

    internal static IEnumerable<(string Name, Scvx6DofConfig Cfg, int Coast)> Cases(int n)
    {
        yield return ("plain", new Scvx6DofConfig { Nodes = n, ProximalWeight = 0.05 }, 0);
        yield return ("path+accel", new Scvx6DofConfig
        {
            Nodes = n, ProximalWeight = 0.05, GlideSlopeDeg = 30.0, VzMax = 0.5, AccelMax = 25.0,
            TerminalAccelMax = 15.0, TerminalAccelNodes = 4, GroundFloor = -13.5,
        }, 0);
        yield return ("soft+rate+slew+rcs", new Scvx6DofConfig
        {
            Nodes = n, ProximalWeight = 0.05, TerminalMissWeight = 1e5, TerminalSpeedWeight = 1e4, TerminalMissScaleM = 250.0,
            TerminalSpeedScaleMs = 100.0, RateMaxRadS = 0.3, GimbalSlewPerS = 5.0, RcsMaxPosNm = [2e4, 2e4, 1e3], RcsMaxNegNm = [2e4, 2e4, 1e3],
            RcsWeight = 1e-3,
        }, 0);
        yield return ("coast", new Scvx6DofConfig
        {
            Nodes = n, ProximalWeight = 0.05, CoastIntervals = 8, CoastSigmaMin = 0.0, CoastSigmaMax = 30.0, CoastRateWeight = 0.01,
            TerminalMissWeight = 1e5, TerminalMissScaleM = 250.0,
        }, 8);
        yield return ("torque-demand", new Scvx6DofConfig
        {
            Nodes = n, ProximalWeight = 0.05, TorqueDemand = true, DemandTorquePerN = 0.3, DemandRollPerN = 0.01,
            RcsMaxPosNm = [2e4, 2e4, 1e3], RcsMaxNegNm = [2e4, 2e4, 1e3], GimbalSlewPerS = 5.0,
        }, 0);
        yield return ("roll-free", new Scvx6DofConfig { Nodes = n, ProximalWeight = 0.05, TerminalRollFree = true, GlideSlopeDeg = 20.0 }, 0);
        // 2026-11-29: the propellant price (Scvx6DofConfig.FuelWeight, flight's at 330 s) and the plan-change price on the ignition (IgnitionChangeWeight, its anchor
        // 4.5 s out): pinned when added, so their assembly holds; the six above, with neither, unchanged.
        yield return ("fuel-priced", new Scvx6DofConfig { Nodes = n, ProximalWeight = 0.05, FuelWeight = Scvx6DofConfig.FuelWeightFor(330.0) }, 0);
        yield return ("coast+plan-change", new Scvx6DofConfig
        {
            Nodes = n, ProximalWeight = 0.05, CoastIntervals = 8, CoastSigmaMin = 0.0, CoastSigmaMax = 30.0, CoastRateWeight = 0.01,
            TerminalMissWeight = 1e5, TerminalMissScaleM = 250.0, IgnitionChangeWeight = 400.0, IgnitionAnchorS = 4.5,
        }, 8);
    }

    /// <summary>The hash of the problem the first iteration assembles for this case.</summary>
    internal static string HashOf(Scvx6DofConfig cfg, double[] x0, double[] xf, int coast)
    {
        using Scvx6DofSolver solver = Seeded(cfg, x0, xf, coast);
        solver.Iterate();
        return Hash(SubOf(solver));
    }

    internal static Scvx6DofSolver Seeded(Scvx6DofConfig cfg, double[] x0, double[] xf, int coast)
    {
        int n = cfg.Nodes, nu = cfg.NU;
        double m0 = x0[Dynamics6Dof.IM];
        var xSeed = new double[n * NX];
        var uSeed = new double[n * nu];
        for (int k = 0; k < n; k++)
        {
            double t = (double)k / (n - 1);
            for (int i = 0; i < 3; i++)
            {
                xSeed[k * NX + i] = x0[i] + t * (xf[i] - x0[i]);
                xSeed[k * NX + 3 + i] = x0[3 + i] + t * (xf[3 + i] - x0[3 + i]);
            }
            xSeed[k * NX + Dynamics6Dof.IQ] = 1.0;
            xSeed[k * NX + Dynamics6Dof.IM] = m0 + t * (0.92 * m0 - m0);
            uSeed[k * nu + Dynamics6Dof.IT] = k < coast ? 0.0 : 1.05 * m0 * 9.81;
        }
        var solver = new Scvx6DofSolver(cfg) { SubproblemEps = Scvx6DofSolver.RealTimeEps };
        solver.Initialize(x0, xf, xSeed, uSeed, sigmaSeed: 12.0, coastSigmaSeed: coast > 0 ? 4.0 : 0.0);
        return solver;
    }

    internal static Scvx6DofSubproblemScs SubOf(Scvx6DofSolver solver)
        => (Scvx6DofSubproblemScs)typeof(Scvx6DofSolver).GetField("_sub", BindingFlags.NonPublic | BindingFlags.Instance)!.GetValue(solver)!;

    internal static string Hash(Scvx6DofSubproblemScs sub)
    {
        T Field<T>(string name) => (T)typeof(Scvx6DofSubproblemScs).GetField(name, BindingFlags.NonPublic | BindingFlags.Instance)!.GetValue(sub)!;
        ulong h = 14695981039346656037UL;
        void Mix(ulong v)
        {
            for (int i = 0; i < 8; i++)
            {
                h ^= (v >> (8 * i)) & 0xff;
                h *= 1099511628211UL;
            }
        }
        void Doubles(double[] v) { Mix((ulong)v.Length); foreach (double d in v) Mix((ulong)BitConverter.DoubleToInt64Bits(d)); }
        void Ints(int[] v) { Mix((ulong)v.Length); foreach (int i in v) Mix((ulong)(uint)i); }
        var a = Field<CcsAssembler>("_A");
        var p = Field<CcsAssembler>("_P");
        Doubles(a.Values); Ints(a.ColumnPointers); Ints(a.RowIndices);
        Doubles(p.Values); Ints(p.ColumnPointers); Ints(p.RowIndices);
        Doubles(Field<double[]>("_b"));
        Doubles(Field<double[]>("_c"));
        Mix((ulong)Field<int>("_nEq"));
        Mix((ulong)Field<int>("_lDim"));
        Ints(Field<int[]>("_socDims"));
        return h.ToString("x16", CultureInfo.InvariantCulture);
    }
}
