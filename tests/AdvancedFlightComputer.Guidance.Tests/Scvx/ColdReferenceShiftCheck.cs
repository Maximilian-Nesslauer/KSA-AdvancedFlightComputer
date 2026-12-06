using AdvancedFlightComputer.Guidance.Scvx.SixDof;

internal static class ColdReferenceShiftCheck
{
    internal static int Run()
    {
        const int nodes = 40;
        const double sigma = 20;
        const double thrust = 2_000_000;
        double step = sigma / (nodes - 1);
        var dynamics = new Dynamics6Dof.Params { Gz = -1.62 };
        var states = new double[nodes * Dynamics6Dof.NX];
        var controls = new double[nodes * Dynamics6Dof.NUBase];
        states[0] = 28000;
        states[1] = 150;
        states[2] = 5400;
        states[3] = 1300;
        states[5] = -175;
        states[6] = 1;
        states[Dynamics6Dof.IM] = 175000;
        double flow = thrust / (dynamics.Isp * dynamics.G0);
        for (int k = 0; k < nodes; k++)
        {
            controls[k * Dynamics6Dof.NUBase + Dynamics6Dof.IT] = thrust;
            if (k == nodes - 1) break;
            int offset = k * Dynamics6Dof.NX;
            int next = (k + 1) * Dynamics6Dof.NX;
            double mass = states[offset + Dynamics6Dof.IM];
            double nextMass = mass - flow * step;
            double nextVz = states[offset + 5]
                + 0.5 * step * (2 * dynamics.Gz + thrust / mass + thrust / nextMass);
            states[next] = states[offset] + states[offset + 3] * step;
            states[next + 1] = states[offset + 1];
            states[next + 2] = states[offset + 2] + 0.5 * step * (states[offset + 5] + nextVz);
            states[next + 3] = states[offset + 3];
            states[next + 5] = nextVz;
            states[next + 6] = 1;
            states[next + Dynamics6Dof.IM] = nextMass;
        }

        double original = WorstDefect(states, controls, dynamics, nodes, step);
        double[] unshifted = (double[])states.Clone();
        double[] observed = states[..Dynamics6Dof.NX].ToArray();
        observed[0] -= 20;
        observed[1] += 10;
        observed[2] -= 175;
        observed[3] -= 25;
        observed[5] -= 2;

        double[] firstNodeOnly = (double[])states.Clone();
        observed.CopyTo(firstNodeOnly, 0);
        double falseDefect = WorstDefect(firstNodeOnly, controls, dynamics, nodes, step);

        ColdReferenceShift.Apply(states, nodes, sigma, observed);
        double shifted = WorstDefect(states, controls, dynamics, nodes, step);
        bool anchored = states.AsSpan(0, Dynamics6Dof.NX).SequenceEqual(observed);
        double[] afterFuelUse = states[..Dynamics6Dof.NX].ToArray();
        afterFuelUse[Dynamics6Dof.IM] -= 1000;
        ColdReferenceShift.Apply(states, nodes, sigma, afterFuelUse);
        double shiftedMass = WorstDefect(states, controls, dynamics, nodes, step);
        bool passed = original < 1e-8 && falseDefect > 100 && shifted < 1e-8
            && shiftedMass > 1e-4 && shiftedMass < 1 && anchored;
        Console.WriteLine($"Cold reference shift: original defect {original:G3}, first-node defect {falseDefect:G3}, shifted defect {shifted:G3}, fuel-use defect {shiftedMass:G3}, anchored {anchored}.");

        bool keepEndPassed = CheckKeepEnd(unshifted, controls, dynamics, nodes, sigma, step, observed);
        passed &= keepEndPassed;

        bool blendPassed = CheckAttitudeAndRateBlend();
        passed &= blendPassed;
        Console.WriteLine(passed ? "PASS - cold reference shift" : "FAIL - cold reference shift");
        return passed ? 0 : 1;
    }

    /// <summary>
    /// keepEnd (a catch's reseed): the end stays where it was, node 0 is the observed state, and the shift comes out along a trajectory (2026-12-06 review, #30). The linear
    /// blend it replaced took w (dx + dv t) out of position but only w dv out of velocity: a position defect of about (dx + dv t) / N on every interval. What is left is the
    /// velocity defect a thrust change would need; the position defect is the trapezoid's error on a cubic, millimetres.
    /// </summary>
    private static bool CheckKeepEnd(double[] reference, double[] controls, Dynamics6Dof.Params dynamics, int nodes, double sigma, double step, double[] observed)
    {
        const int nx = Dynamics6Dof.NX;
        double[] kept = (double[])reference.Clone();
        ColdReferenceShift.Apply(kept, nodes, sigma, observed, 0, 0.0, keepEnd: true);

        // The linear blend, as it was, for the comparison.
        double[] linear = (double[])reference.Clone();
        var d = new double[6];
        for (int i = 0; i < 6; i++) d[i] = observed[i] - reference[i];
        for (int k = 1; k < nodes; k++)
        {
            double t = k * step, w = (double)k / (nodes - 1);
            for (int a = 0; a < 3; a++)
            {
                linear[k * nx + a] += (1.0 - w) * (d[a] + d[3 + a] * t);
                linear[k * nx + 3 + a] += (1.0 - w) * d[3 + a];
            }
            linear[k * nx + Dynamics6Dof.IM] += observed[Dynamics6Dof.IM] - reference[Dynamics6Dof.IM];
        }
        observed.AsSpan(0, nx).CopyTo(linear);

        (double keptPos, double keptVel, double keptSq) = Defects(kept, controls, dynamics, nodes, step);
        (double linPos, double linVel, double linSq) = Defects(linear, controls, dynamics, nodes, step);
        int last = (nodes - 1) * nx;
        double endMove = 0.0;
        for (int i = 0; i < 6; i++) endMove = Math.Max(endMove, Math.Abs(kept[last + i] - reference[last + i]));
        bool anchored = kept.AsSpan(0, nx).SequenceEqual(observed.AsSpan(0, nx));
        bool ok = anchored && endMove < 1e-9 && keptPos < 0.05 && linPos > 5.0 && keptSq < 0.2 * linSq;
        Console.WriteLine(FormattableString.Invariant(
            $"keepEnd: end moved {endMove:E1}, anchored {anchored}; worst defect {keptPos:F3} m / {keptVel:F2} m/s (the linear blend {linPos:F2} m / {linVel:F2} m/s), sum of squares {keptSq:F0} against {linSq:F0}: {(ok ? "ok" : "FAIL")}."));
        return ok;
    }

    /// <summary>The worst position and velocity defects over the intervals, and their sum of squares (metres and m/s alike, as the refined virtual control prices them; not the loose pricing on XScale, ColdReferenceShift: why).</summary>
    private static (double Pos, double Vel, double SumSq) Defects(double[] states, double[] controls, Dynamics6Dof.Params dynamics, int nodes, double step)
    {
        const int nx = Dynamics6Dof.NX, nu = Dynamics6Dof.NUBase;
        var first = new double[nx];
        var second = new double[nx];
        double pos = 0.0, vel = 0.0, sq = 0.0;
        for (int k = 0; k < nodes - 1; k++)
        {
            Dynamics6Dof.Eval(states.AsSpan(k * nx, nx), controls.AsSpan(k * nu, nu), dynamics, first);
            Dynamics6Dof.Eval(states.AsSpan((k + 1) * nx, nx), controls.AsSpan((k + 1) * nu, nu), dynamics, second);
            for (int i = 0; i < 6; i++)
            {
                double defect = states[(k + 1) * nx + i] - states[k * nx + i] - 0.5 * step * (first[i] + second[i]);
                if (i < 3) pos = Math.Max(pos, Math.Abs(defect));
                else vel = Math.Max(vel, Math.Abs(defect));
                sq += defect * defect;
            }
        }
        return (pos, vel, sq);
    }

    private static bool CheckAttitudeAndRateBlend()
    {
        const int nodes = 20, nx = Dynamics6Dof.NX, iq = Dynamics6Dof.IQ, iw = Dynamics6Dof.IW;
        var states = new double[nodes * nx];
        for (int k = 0; k < nodes; k++)
        {
            states[k * nx + iq] = 1.0;
            states[k * nx + Dynamics6Dof.IM] = 50_000.0;
        }

        double[] observed = states[..nx].ToArray();
        double half = 0.5 * 5.0 * Math.PI / 180.0;
        observed[iq] = Math.Cos(half);
        observed[iq + 1] = Math.Sin(half);
        observed[iw] = 0.08;
        observed[iw + 1] = -0.05;
        observed[iw + 2] = 0.03;

        ColdReferenceShift.Apply(states, nodes, 10.0, observed);

        bool anchored = states.AsSpan(0, nx).SequenceEqual(observed);
        double dot01 = Math.Abs(states[iq] * states[nx + iq] + states[iq + 1] * states[nx + iq + 1]
                              + states[iq + 2] * states[nx + iq + 2] + states[iq + 3] * states[nx + iq + 3]);
        double jumpDeg = 2.0 * Math.Acos(Math.Clamp(dot01, 0.0, 1.0)) * 180.0 / Math.PI;
        double rateJump = Math.Abs(states[nx + iw] - states[iw]);

        double maxNormErr = 0.0;
        for (int k = 0; k < nodes; k++)
        {
            int o = k * nx + iq;
            double n = Math.Sqrt(states[o] * states[o] + states[o + 1] * states[o + 1]
                               + states[o + 2] * states[o + 2] + states[o + 3] * states[o + 3]);
            maxNormErr = Math.Max(maxNormErr, Math.Abs(n - 1.0));
        }

        int last = (nodes - 1) * nx;
        bool terminalUntouched = Math.Abs(states[last + iq] - 1.0) < 1e-12
            && Math.Abs(states[last + iq + 1]) < 1e-12
            && Math.Abs(states[last + iw]) < 1e-12;

        // Pure antipodal sign flip (q -> -q) must not rotate interior nodes so branch alignment sees the flip cleanly.
        var anti = new double[nodes * nx];
        for (int k = 0; k < nodes; k++)
        {
            anti[k * nx + iq] = 1.0;
            anti[k * nx + Dynamics6Dof.IM] = 50_000.0;
        }
        double[] obsAnti = anti[..nx].ToArray();
        obsAnti[iq] = -1.0;
        ColdReferenceShift.Apply(anti, nodes, 10.0, obsAnti);
        bool antipodalSafe = anti[iq] == -1.0 && Math.Abs(anti[nx + iq] - 1.0) < 1e-12;

        bool ok = anchored && jumpDeg < 1.05 && rateJump < 0.02 && maxNormErr < 1e-12
            && terminalUntouched && antipodalSafe;
        Console.WriteLine($"Attitude/rate blend: interval-0 jump {jumpDeg:F2} deg (vs 5.00), rate jump {rateJump:F3} rad/s (vs 0.080), |q| err {maxNormErr:E1}, terminal untouched {terminalUntouched}, antipodal safe {antipodalSafe}.");
        return ok;
    }

    private static double WorstDefect(double[] states, double[] controls, Dynamics6Dof.Params dynamics,
        int nodes, double step)
    {
        const int nx = Dynamics6Dof.NX;
        const int nu = Dynamics6Dof.NUBase;
        Span<double> first = stackalloc double[nx];
        Span<double> second = stackalloc double[nx];
        double worst = 0;
        for (int k = 0; k < nodes - 1; k++)
        {
            Dynamics6Dof.Eval(states.AsSpan(k * nx, nx), controls.AsSpan(k * nu, nu), dynamics, first);
            Dynamics6Dof.Eval(states.AsSpan((k + 1) * nx, nx), controls.AsSpan((k + 1) * nu, nu), dynamics, second);
            for (int i = 0; i < nx; i++)
            {
                double defect = states[(k + 1) * nx + i] - states[k * nx + i]
                    - 0.5 * step * (first[i] + second[i]);
                worst = Math.Max(worst, Math.Abs(defect));
            }
        }
        return worst;
    }
}
