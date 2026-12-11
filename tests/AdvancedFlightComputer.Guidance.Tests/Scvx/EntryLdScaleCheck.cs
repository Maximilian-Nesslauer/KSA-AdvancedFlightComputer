using System.Globalization;
using System.IO.Compression;
using System.Text.Json;
using AdvancedFlightComputer.Guidance.Scvx.OrbitalEntry;

/// <summary>
/// --entry-ld-scale: the orbital entry's L/D scale (EntryTrim.StepLiftToDragScale) measures the model's error, not a passing attitude error.
///
/// Synthetic (gated, also run by --orbital-entry): a craft whose model is 3.6 % optimistic flies 2.5 deg off the asked angle for two minutes; the scale must stay at the model's error, and stand still while the angle is more than 10 deg off.
/// Replay (reported, not gated): with --log &lt;orbital-entry.csv&gt; and --sweep &lt;.aero.gz&gt;, the logged rows through the old scale (against the asked angle) and the new (against the flown one).
/// </summary>
internal static class EntryLdScaleCheck
{
    public static int Run(string[] args)
    {
        int fails = Synthetic();
        string? log = Arg(args, "--log"), sweep = Arg(args, "--sweep");
        if (log != null && sweep != null)
            Replay(log, sweep, int.TryParse(Arg(args, "--belly"), out int b) ? b : 1);
        Console.WriteLine(fails == 0 ? "PASS entry-ld-scale" : $"FAIL entry-ld-scale ({fails})");
        return fails == 0 ? 0 : 1;
    }

    static string? Arg(string[] args, string name)
    {
        int i = Array.IndexOf(args, name);
        return i >= 0 && i + 1 < args.Length ? args[i + 1] : null;
    }

    /// <summary>Belly-first rows shaped like starship_payload's at Mach 20: L/D 0.592 at 55 deg, 0.486 at 60.</summary>
    public static int Synthetic()
    {
        int f = 0;
        double[] mach = [5, 20];
        double[] alpha = [45, 50, 55, 60, 65];
        double[] ldRow = [0.80, 0.70, 0.592, 0.486, 0.38];
        int na = alpha.Length;
        var cd = new double[mach.Length * na];
        var cl = new double[mach.Length * na];
        for (int i = 0; i < mach.Length; i++)
            for (int j = 0; j < na; j++)
            {
                cd[i * na + j] = 1.2 + 0.01 * alpha[j];
                cl[i * na + j] = ldRow[j] * cd[i * na + j];
            }
        var trim = EntryTrim.Fixed(mach, alpha, cd, cl, 55.0);

        double atSchedule = EntryTrim.LiftToDragAt(mach, alpha, cd, cl, 12.0, 55.0);
        bool agree = Math.Abs(atSchedule - trim.LiftToDragAt(12.0)) < 1e-9;
        Console.WriteLine($"  L/D at the schedule's angle {atSchedule:F4}, schedule {trim.LiftToDragAt(12.0):F4}: {(agree ? "PASS" : "FAIL")}");
        if (!agree) f++;

        // Two minutes flown 2.5 deg high, the model 3.6 % optimistic, from a scale already at the model's error.
        const double gap = 0.964, dt = 0.02;
        double sNew = gap, sOld = gap;
        for (double t = 0; t < 120; t += dt)
        {
            double flown = 57.5;
            double measured = gap * EntryTrim.LiftToDragAt(mach, alpha, cd, cl, 20.0, flown);
            sNew = EntryTrim.StepLiftToDragScale(sNew, measured, EntryTrim.LiftToDragAt(mach, alpha, cd, cl, 20.0, flown), flown - 55.0, dt);
            sOld = EntryTrim.StepLiftToDragScale(sOld, measured, trim.LiftToDragAt(20.0), 0.0, dt);
        }
        bool held = Math.Abs(sNew - gap) < 0.002;
        Console.WriteLine($"  2.5 deg high for 120 s: scale {sNew:F3} against the flown angle (model error {gap:F3}), {sOld:F3} against the asked one: {(held ? "PASS" : "FAIL")}");
        if (!held) f++;

        // Far off the asked angle the scale stands still.
        double still = EntryTrim.StepLiftToDragScale(0.97, 0.3, 0.6, 15.0, 1.0);
        bool stood = still == 0.97;
        Console.WriteLine($"  15 deg off the asked angle: scale {still:F3} (was 0.970): {(stood ? "PASS" : "FAIL")}");
        if (!stood) f++;
        return f;
    }

    /// <summary>The logged rows through both scales: the old one should match the log's ldScale, the new one is what this change would have planned on.</summary>
    static void Replay(string logPath, string sweepPath, int belly)
    {
        using var gz = new GZipStream(File.OpenRead(sweepPath), CompressionMode.Decompress);
        using var doc = JsonDocument.Parse(gz);
        var rows = doc.RootElement.GetProperty("BellyRows")[belly];
        double[] Arr(string n) => rows.GetProperty(n).EnumerateArray().Select(e => e.GetDouble()).ToArray();
        double[] mach = Arr("Mach"), alpha = Arr("Alpha"), cd = Arr("Cd"), cl = Arr("Cl");
        Console.WriteLine($"  replay {Path.GetFileName(logPath)}, belly row {belly}: L/D at Mach 20 {EntryTrim.LiftToDragAt(mach, alpha, cd, cl, 20, 55):F3} at 55 deg, {EntryTrim.LiftToDragAt(mach, alpha, cd, cl, 20, 57):F3} at 57, {EntryTrim.LiftToDragAt(mach, alpha, cd, cl, 20, 58):F3} at 58");

        string[]? head = null;
        double sOld = 1, sNew = 1, tPrev = double.NaN, maxOldErr = 0;
        double minOld = double.PositiveInfinity, minNew = double.PositiveInfinity, maxNew = 0;
        double[] marks = [4990, 5008, 5038, 5113, 5150, 5216, 5300, 5434, 5500, 5600];
        int mark = 0;
        Console.WriteLine("       t      q   mach  aCmd  aFlown  ldMeas  ldModel  ldFlown  logScale  old    new");
        foreach (string line in File.ReadLines(logPath))
        {
            if (line.StartsWith('#')) continue;
            string[] c = line.Split(',');
            if (head == null) { head = c; continue; }
            double V(string n) { int i = Array.IndexOf(head, n); return i >= 0 && i < c.Length && double.TryParse(c[i], NumberStyles.Float, CultureInfo.InvariantCulture, out double x) ? x : double.NaN; }
            double t = V("t");
            if (!double.IsNaN(tPrev) && t < tPrev) { sOld = sNew = 1; tPrev = double.NaN; minOld = minNew = double.PositiveInfinity; maxNew = 0; Console.WriteLine("  (log restarts: scales reset)"); }
            double dt = double.IsNaN(tPrev) ? 0 : t - tPrev;
            tPrev = t;
            double drag = V("drag"), ld = V("ldMeas"), m = V("mach"), aCmd = V("alphaCmd"), aFl = V("alphaFlown"), dragModel = V("dragModel");
            double ldFlown = EntryTrim.LiftToDragAt(mach, alpha, cd, cl, m, aFl);
            double ldAsked = V("ldModel");
            if (drag > 0.3 && dragModel > 0.1 && V("phase") != 4)
            {
                sOld = EntryTrim.StepLiftToDragScale(sOld, ld, ldAsked, 0.0, dt);
                sNew = EntryTrim.StepLiftToDragScale(sNew, ld, ldFlown, aFl - aCmd, dt);
            }
            double logScale = V("ldScale");
            if (t >= 4900 && double.IsFinite(logScale)) maxOldErr = Math.Max(maxOldErr, Math.Abs(sOld - logScale));
            if (t >= 4994 && t <= 5434) { minOld = Math.Min(minOld, sOld); minNew = Math.Min(minNew, sNew); maxNew = Math.Max(maxNew, sNew); }
            if (mark < marks.Length && t >= marks[mark])
            {
                Console.WriteLine(string.Create(CultureInfo.InvariantCulture, $"  {t,7:F1} {V("q"),6:F0} {m,5:F1} {aCmd,5:F1} {aFl,7:F2} {ld,7:F3} {ldAsked,8:F3} {ldFlown,8:F3} {logScale,8:F3} {sOld,6:F3} {sNew,6:F3}"));
                while (mark < marks.Length && t >= marks[mark]) mark++;
            }
        }
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture, $"  t 4994-5434: old scale min {minOld:F3}, new scale {minNew:F3}-{maxNew:F3}; old replay vs logged ldScale, worst {maxOldErr:F3}"));
    }
}
