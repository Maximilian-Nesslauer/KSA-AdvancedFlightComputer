using System;
using AdvancedFlightComputer.Planner.Engine;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Tests;

/// <summary>A coast ends where the equation of Kepler has the craft, forward and back in time, on any conic.</summary>
internal static class CoastTimes
{
    public static void Run(Action<bool, string> check)
    {
        const double Mu = 3.7931e7, Pe = 2.06e6;
        foreach (double e in new[] { 0.0, 1e-9, 1e-4, 0.1, 0.7, 0.97, 1.3, 4.0 })
        {
            double a = Pe / Math.Abs(1.0 - e), rate = Math.Sqrt(Mu / (a * a * a)), period = 2.0 * Math.PI / rate / DayS, speed = Math.Sqrt(Mu * (1.0 + e) / Pe);
            (V3 R, V3 V) At(double days)
            {
                double m = rate * days * DayS;
                if (e < 1.0)
                {
                    m = Math.IEEERemainder(m, 2.0 * Math.PI);
                    double lo = -Math.PI, hi = Math.PI;
                    for (int i = 0; i < 200; i++)
                        if (0.5 * (lo + hi) is var x && x - e * Math.Sin(x) < m) lo = x; else hi = 0.5 * (lo + hi);
                    double c = Math.Cos(lo), s = Math.Sin(lo), b = Math.Sqrt(1.0 - e * e), grow = rate / (1.0 - e * c);
                    return (new V3(a * (c - e), a * b * s, 0.0), new V3(-a * s * grow, a * b * c * grow, 0.0));
                }
                double low = -40.0, high = 40.0;
                for (int i = 0; i < 200; i++)
                    if (0.5 * (low + high) is var x && e * Math.Sinh(x) - x < m) low = x; else high = 0.5 * (low + high);
                double ch = Math.Cosh(low), sh = Math.Sinh(low), k = Math.Sqrt(e * e - 1.0), up = rate / (e * ch - 1.0);
                return (new V3(a * (e - ch), a * k * sh, 0.0), new V3(-a * sh * up, a * k * ch * up, 0.0));
            }
            foreach (double from in new[] { 0.0, 0.13, 0.5, 0.81 })
                for (int i = -40; i <= 40; i++)
                {
                    double t0 = from * period, days = i * 0.0531 * period;
                    (V3 r, V3 v) = At(t0);
                    (V3 r2, V3 v2) = Coast(r, v, days, Mu);
                    (V3 want, V3 fast) = At(t0 + days);
                    check((r2 - want).Length < 1e-6 * (want.Length + Pe) && (v2 - fast).Length < 1e-6 * speed, $"COAST e {e} from {from:F2} over {i * 0.0531:F3} turns: {(r2 - want).Length:F1} km, {1000.0 * (v2 - fast).Length:F2} m/s off");
                }
        }
    }
}
