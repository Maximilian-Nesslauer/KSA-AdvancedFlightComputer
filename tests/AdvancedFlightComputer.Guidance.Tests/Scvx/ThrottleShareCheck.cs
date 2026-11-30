using System.Globalization;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// --throttle-share: THE PROPELLANT PRICE ON A LOW-THRUST CRAFT, offline (2026-11-29 review). A propellant-best plan ends its burn on full thrust
/// (Scvx6DofConfig.PlanThrustShare: the 2026-11-27 lunar lander came down its last 4.5 s at 100 % throttle), and flight's fuel weight (FlightPrices,
/// Scvx6DofConfig.PropellantPricePerMs) prices propellant about three times higher than the weight of 1 before it - so does it leave less thrust in hand at the end,
/// and more so the lower the thrust-to-weight?
///  A burn-only plan from a straight-down descent with some drift across, on the Earth and the Moon, at local thrust-to-weight 1.3 to 5, the start height a
///  margin over the full-thrust stopping height, priced as flight prices the end (per 250 m and 100 m/s; the miss 400 a metre, end speed 2000 a m/s, the height
///  miss 20 times the across, tilt and rate 2000 a unit), the plan's ceiling full thrust as flight sets it. Each case solved cold at the weight of 1 and at flight's.
///  Printed: whether it converged, the burn, the propellant, and the throttle over the last 4.5 s of the burn (mean, and the share of its nodes at 98 % or more).
///  Passes when every case either price solves, the other solves too: it is evidence for the review, not a gate.
/// </summary>
internal static class ThrottleShareCheck
{
    private const int NX = Dynamics6Dof.NX;
    private const int NU = Dynamics6Dof.NUBase;
    private const int Nodes = 40;
    private const double TailS = 4.5;

    internal static int Run()
    {
        Console.WriteLine("THE PROPELLANT PRICE ON A LOW-THRUST CRAFT: the end of the burn's throttle, priced at a fuel weight of 1 against flight's");
        Console.WriteLine($"  burn-only plans, {Nodes} nodes, the last {TailS:F1} s of each burn: mean throttle, and the share of its nodes at >= 98 %");
        bool ok = true;
        foreach ((string body, double g, double isp) in new[] { ("Earth", 9.81, 330.0), ("Moon", 1.62, 320.0) })
        {
            Console.WriteLine();
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture, $"  {body} (g {g:F2}, Isp {isp:F0} s; flight's fuel weight {FlightPrices.FuelWeight(isp):G4})"));
            foreach (double twr in new[] { 1.3, 1.6, 2.0, 3.0, 5.0 })
            {
                foreach (double margin in new[] { 1.15, 1.5 })
                {
                    var before = Solve(g, isp, twr, margin, true);
                    var flight = Solve(g, isp, twr, margin, false);
                    // A FAIL is a case one price solves and the other does not; a case neither solves is a geometry this craft cannot fly as a burn-only plan
                    // (Earth at TWR 5: a 120 m divert from under 90 m up), no evidence either way.
                    bool neither = !before.Converged && !flight.Converged;
                    ok &= neither || (before.Converged && flight.Converged);
                    string Row((bool Converged, double Sigma, double Propellant, double TailMean, double TailFull, double Peak, double Miss, double EndSpeed) r)
                        => string.Create(CultureInfo.InvariantCulture,
                            $"{(r.Converged ? "ok  " : neither ? "none" : "FAIL")} burn {r.Sigma,5:F1} s, {r.Propellant,5:F0} kg, tail mean {r.TailMean * 100,4:F0} % ({r.TailFull * 100,3:F0} % at full), peak {r.Peak * 100,4:F0} %, end {r.Miss:F1} m {r.EndSpeed:F2} m/s");
                    Console.WriteLine(string.Create(CultureInfo.InvariantCulture, $"    TWR {twr:F1}, height x{margin:F2}  weight 1: {Row(before)}"));
                    Console.WriteLine(string.Create(CultureInfo.InvariantCulture, $"    {"",20}  flight:   {Row(flight)}"));
                    if (neither)
                        Console.WriteLine("                          (neither price converges: not a plan this craft can fly from there, no evidence)");
                }
            }
        }
        Console.WriteLine();
        Console.WriteLine(ok ? "PASS - every case one price solves, the other solves too" : "FAIL - a case converged at one price and not the other");
        return ok ? 0 : 1;
    }

    private static (bool Converged, double Sigma, double Propellant, double TailMean, double TailFull, double Peak, double Miss, double EndSpeed) Solve(
        double g, double isp, double twr, double margin, bool before)
    {
        const double mass = 20_000.0, vDown = 60.0, vAcross = 8.0, offset = 120.0;
        double tmax = twr * mass * g;
        double decel = (twr - 1.0) * g;
        double h = margin * vDown * vDown / (2.0 * decel) + 20.0;
        // The seed's burn: a constant braking from vDown to rest over the height, 2 h / vDown (from the case's own geometry, not a fixed floor).
        double sigmaSeed = 2.0 * h / vDown;
        double[] x0 = SixDofRcsCheck.State(h, [offset, 0.0], [-vAcross, 0.0, -vDown], 0.0, mass);
        var xf = new double[NX];
        xf[6] = 1.0;
        xf[13] = mass;
        double length = Math.Sqrt(offset * offset + h * h);
        double velocity = Math.Max(Math.Sqrt(vDown * vDown + vAcross * vAcross), Math.Sqrt(length * g));
        double omegaScale = 60.0 * Math.PI / 180.0 / (sigmaSeed * 0.5);
        var cfg = new Scvx6DofConfig
        {
            Nodes = Nodes,
            Tmax = tmax,
            ThrottleFloor = 0.4,
            GimbalMaxDeg = 6.0,
            TerminalRollFree = true,
            TiltMaxDeg = 60.0,
            GroundFloor = -1.0,
            WW = 0.002 / (Nodes * 3.0 * omegaScale * omegaScale),
            WDu = 0.05,
            ProximalWeight = 0.05,
            GlideSlopeDeg = 10.0,
            VzMax = 0.0,
            // Flight's end prices (Ksa6DofSetup.TryBuild).
            TerminalMissWeight = 1.0e5,
            TerminalSpeedWeight = 2.0e5,
            TerminalHeightMissFactor = 20.0,
            TerminalAttitudeWeight = 2.0e3,
            TerminalRateWeight = 2.0e3,
            TerminalSideSpeedFactor = 0.25,
            TerminalMissScaleM = 250.0,
            TerminalSpeedScaleMs = 100.0,
            SigmaMin = sigmaSeed * 0.15,
            SigmaMax = sigmaSeed * 4.0,
            SigmaScale = sigmaSeed,
            VirtualControlScale = [0, 0, 0, 5, 5, 5, 0, 0, 0, 0, 0, 0, 0, 0],
            XScale = [length, length, length, velocity, velocity, velocity, 1, 1, 1, 1, 1, 1, 1, mass],
        };
        FlightPrices.Apply(cfg, isp, asFlownBefore: before);
        var dyn = new Dynamics6Dof.Params
        {
            Gx = 0.0, Gy = 0.0, Gz = -g,
            G0 = 9.80665, Isp = isp,
            LArm = 6.0, Ixx = 6.0e5, Iyy = 6.0e5, Izz = 1.0e5,
        };
        using var solver = new Scvx6DofSolver(cfg, dyn) { SubproblemEps = 3e-4 };
        ColdSeed6Dof.Build(x0, xf, sigmaSeed, Nodes, cfg, dyn, out double[] xs, out double[] us);
        solver.Initialize(x0, xf, xs, us, sigmaSeed);
        ScvxStatus status = solver.Solve(60);
        double[] x = solver.ReferenceX, u = solver.ReferenceU;
        double sigma = solver.Sigma;
        double dt = sigma / (Nodes - 1);
        int tail = Math.Max((int)Math.Ceiling(TailS / dt), 2);
        double sum = 0.0, peak = 0.0;
        int full = 0, count = 0;
        for (int k = 0; k < Nodes; k++)
        {
            double t = Math.Sqrt(u[k * NU] * u[k * NU] + u[k * NU + 1] * u[k * NU + 1] + u[k * NU + 2] * u[k * NU + 2]) / tmax;
            peak = Math.Max(peak, t);
            if (k < Nodes - tail)
                continue;
            sum += t;
            count++;
            if (t >= 0.98)
                full++;
        }
        int e = (Nodes - 1) * NX;
        double miss = Math.Sqrt(x[e] * x[e] + x[e + 1] * x[e + 1] + x[e + 2] * x[e + 2]);
        double endV = Math.Sqrt(x[e + 3] * x[e + 3] + x[e + 4] * x[e + 4] + x[e + 5] * x[e + 5]);
        return (status == ScvxStatus.Converged, sigma, mass - x[e + 13], sum / count, (double)full / count, peak, miss, endV);
    }
}
