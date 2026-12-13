using System.Globalization;
using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// --catch --band-only --axis-cone b [--axis-w w]: THE GLIDE CATCH'S AXIS CONE (Scvx6DofConfig.AxisConeB, 2026-12-13; the user after flying Super Heavy catches: "it
/// should approach / burn almost entirely along the catch axis for catches"). Three retro hand-overs as Super Heavy's touchdown took them on 2026-12-12, engine first
/// along the air, solved with the approach band (as a glide catch flies) and the axis cone off, then on:
///  (a) 2528 m up, 418 m out on the open side, falling 263 m/s and 86 m/s inbound (the flight that swung an S across the tower);
///  (b) (416, 37) m, (-82, -33, -260) m/s at 2558 m, as logged;
///  (c) 2.5 km up, 100 m out on the open side, 18 m/s inbound, falling 250 m/s (a hand-over the glide's gate makes).
/// Held to: the cone's plan converges, its rows cost at zero step what the merit prices the reference at on every iteration, and it sits no further off the axis at 736 m (where the caught flight's plan
/// was 88 m off) than the plan without it. Reported: ignition, propellant, the worst excess over the cone's radius, the offset at 736 m and 300 m, the burn's
/// worst lean from vertical. The model is this check's Starship (95 t, 2.44 MN, 40 t of propellant allowed), not Super Heavy's: the geometry and the price are what is
/// under test. The corridor is the tower catch's (AfcCatchPoints.toml: the open-side funnel, no approach envelope).
/// </summary>
internal static partial class CatchCorridorCheck
{
    private static bool AxisConeCheck(Dynamics6Dof.Params dyn)
    {
        double b = Arg("--axis-cone", CatchApproachRules.GlideCatchAxisConeB);
        double w = Arg("--axis-w", CatchApproachRules.GlideCatchAxisConeWeight);
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"  6. the glide catch's axis cone: {CatchApproachRules.GlideCatchAxisConeA:F0} m + {b:F2} per metre of height, {w:G3} per 250 m a node, on three retro hand-overs (band on in both)"));
        // The tower catch's own corridor numbers (KSAStarship's AfcCatchPoints.toml, the Super Heavy catch flown 2026-12-12): no approach envelope, the open-side funnel.
        CatchCorridorSpec spec = Spec() with
        {
            FunnelR0 = 0.8, FunnelS0 = 0.25, FunnelNeckM = 10.0, FunnelOpenFlare = 5.0,
            ApproachDecelMs2 = 0.0, ApproachEndSpeedMs = 1.0,
            FunnelOpenX = Open[0], FunnelOpenY = Open[1], ApproachBand = true,
        };
        var cases = new (string Name, double[] X0, double Coast, double Burn)[]
        {
            ("(a) 2528 m, 418 m out, 86 m/s in, -263 m/s", Retro(418.0, 0.0, 2528.0, -86.0, 0.0, -263.0), 1.5, 17.0),
            ("(b) (416, 37) m, (-82, -33, -260) m/s at 2558 m", RetroSite(416.0, 37.0, 2558.0, -82.0, -33.0, -260.0), 1.5, 17.0),
            ("(c) 2.5 km, 100 m out, 18 m/s in, -250 m/s", Retro(100.0, 0.0, 2500.0, -18.0, 0.0, -250.0), 2.0, 16.0),
        };
        bool ok = true;
        foreach (var c in cases)
        {
            Console.WriteLine();
            Console.WriteLine($"  {c.Name}");
            // Propellant for a retro burn from 260 m/s (this model's 12 t is a Starship's landing load): the mass floor 40 t under the hand-over.
            double floor = c.X0[13] - 40_000.0;
            Result off = Solve(dyn, c.X0, c.Coast, c.Burn, 25, 10, spec, 0.0, massFloorKg: floor);
            Result on = Solve(dyn, c.X0, c.Coast, c.Burn, 25, 10, spec, 0.0, massFloorKg: floor, axisB: b, axisW: w);
            Print("axis cone off", off);
            Print("axis cone on", on);
            AxisReport("off", off, c.X0, b);
            AxisReport("on", on, c.X0, b);
            double offAt = OffsetAtHeight(off.X, 25, 736.0), onAt = OffsetAtHeight(on.X, 25, 736.0);
            bool merit = on.AxisMeritGap <= 1e-6 && on.MeritOk;
            bool closer = onAt <= offAt + 0.5;
            bool pass = on.Converged && merit && closer;
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"     {(pass ? "PASS" : "FAIL")}: {(on.Converged ? "converged" : "NOT converged")}, merit gap {on.AxisMeritGap:G3} ({(merit ? "consistent" : "INCONSISTENT")}), at 736 m {offAt:F1} -> {onAt:F1} m off the axis, propellant {on.X[13] - on.FinalMass - (off.X[13] - off.FinalMass):+0;-0} kg, ignition {on.IgnitionZ - off.IgnitionZ:+0;-0} m"));
            ok &= pass;
        }
        return ok;
    }

    // A retro hand-over on the open side: `out` m along it, `across` across it, `h` above the plan's end, velocity along/across/up in the same axes; engine first, along the air.
    private static double[] Retro(double outM, double acrossM, double h, double vOut, double vAcross, double vz)
        => RetroSite(outM * Open[0] + acrossM * Across[0], outM * Open[1] + acrossM * Across[1], h,
                     vOut * Open[0] + vAcross * Across[0], vOut * Open[1] + vAcross * Across[1], vz);

    private static double[] RetroSite(double x, double y, double h, double vx, double vy, double vz)
    {
        var s = new double[NX];
        s[0] = x; s[1] = y; s[2] = Zf + h;
        s[3] = vx; s[4] = vy; s[5] = vz;
        // Body z (the thrust axis) against the velocity: the rotation from site z to d = -v / |v|.
        double v = Math.Sqrt(vx * vx + vy * vy + vz * vz);
        double dx = -vx / v, dy = -vy / v, dz = -vz / v;
        double sinT = Math.Sqrt(dx * dx + dy * dy), theta = Math.Acos(Math.Clamp(dz, -1.0, 1.0));
        double kx = sinT > 1e-12 ? -dy / sinT : 0.0, ky = sinT > 1e-12 ? dx / sinT : 0.0;
        s[6] = Math.Cos(0.5 * theta);
        s[7] = Math.Sin(0.5 * theta) * kx;
        s[8] = Math.Sin(0.5 * theta) * ky;
        s[9] = 0.0;
        s[13] = 95078.2;
        return s;
    }

    private static void AxisReport(string label, Result r, double[] x0, double b)
    {
        double a = CatchApproachRules.GlideCatchAxisConeA;
        int n = 25, c = 10;
        double worst = double.NegativeInfinity, worstAt = double.NaN, lean = 0.0;
        for (int k = c + 1; k < n; k++)
        {
            double off = Math.Sqrt(r.X[k * NX] * r.X[k * NX] + r.X[k * NX + 1] * r.X[k * NX + 1]);
            double h = r.X[k * NX + 2] - Zf;
            if (off - (a + b * h) > worst) { worst = off - (a + b * h); worstAt = h; }
        }
        for (int k = c; k < n; k++)
        {
            double qx = r.X[k * NX + 7], qy = r.X[k * NX + 8];
            lean = Math.Max(lean, 2.0 * Math.Asin(Math.Clamp(Math.Sqrt(qx * qx + qy * qy), 0, 1)) * 180.0 / Math.PI);
        }
        double vh = Math.Sqrt(r.X[c * NX + 3] * r.X[c * NX + 3] + r.X[c * NX + 4] * r.X[c * NX + 4]);
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"     {label,-3}: off the axis at 736 m {OffsetAtHeight(r.X, n, 736.0),6:F1} m, at 300 m {OffsetAtHeight(r.X, n, 300.0),6:F1} m; worst over the cone {worst:+0.0;-0.0} m at {worstAt:F0} m; ignition {r.IgnitionZ - Zf:F0} m, {vh:F1} m/s sideways there; burn's worst lean {lean:F1} deg"));
    }

    /// <summary>The plan's distance off the catch's vertical where it passes <paramref name="h"/> above its end, m (linear between nodes); NaN if it never does.</summary>
    private static double OffsetAtHeight(double[] x, int n, double h)
    {
        for (int k = 0; k + 1 < n; k++)
        {
            double z0 = x[k * NX + 2] - Zf, z1 = x[(k + 1) * NX + 2] - Zf;
            if (z0 >= h && z1 <= h && z0 > z1)
            {
                double f = (z0 - h) / (z0 - z1);
                double px = x[k * NX] + f * (x[(k + 1) * NX] - x[k * NX]), py = x[k * NX + 1] + f * (x[(k + 1) * NX + 1] - x[k * NX + 1]);
                return Math.Sqrt(px * px + py * py);
            }
        }
        return double.NaN;
    }
}
