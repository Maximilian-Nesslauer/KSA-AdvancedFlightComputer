namespace AdvancedFlightComputer.Guidance.Scvx.OrbitalEntry;

/// <summary>
/// THE BANK THE CROSSRANGE NEEDS (2026-12-10). The planner is longitudinal: it plans the range along the ground track and leaves the crossrange to the tracker's reversal band, which picks only the bank's side. Its size came from the drag loop alone, so a craft short of energy flew lift-up, the plan at its 15 deg floor and the tracker at 0, and nothing turned it: on 2026-12-10 (10:43) a starship 351 km to the side of its track met the hand-over 92 km short and 92 km across, heading 43 deg off the site.
///
/// The downrange is free (the deorbit burn's timing sets it); the crossrange is the pass's. So the crossrange sets the bank and the bank sets the range: the least bank that still turns the craft onto the site is a floor for the plan (EntryConfig.CrossrangeBankDeg), the corridor's long edge is flown at it, and the deorbit aim puts the site in the middle of that shorter corridor.
///
/// THE REACH: from a start state, flown at one bank all the way to the hand-over, always to the same side, the craft's heading off its first track and its crossrange from it, with the planner's own longitudinal dynamics (EntryDynamics.F):
///
///   psi' = ((L/D) sin(sigma) D / (V cos(gamma)) + planet's turn) / (V D_eff)     heading, per unit of de/dtau = V D_eff
///   c'   = cos(gamma) sin(psi) / (r D_eff)                                       crossrange, rad of arc
///
/// Turned one way all the way is the most a bank of that size can cover sideways: a reversal only takes some of it back. It is not monotonic in the bank - more bank turns faster but sinks sooner and flies less far - so it rises to a peak (near 40-50 deg) and falls; beyond the peak's crossrange the site cannot be had from this pass.
/// </summary>
public static class EntryCrossrange
{
    /// <summary>The banks the reach is scanned at, deg, before the bisection: one-sided turning past 60 deg sinks too fast to cover more.</summary>
    const double ScanStepDeg = 5.0, ScanMaxDeg = 60.0;

    /// <summary>The largest bank the floor may ask for, short of the plan's largest: the plan keeps this much room above it to steer the range.</summary>
    const double FloorRoomDeg = 20.0;

    /// <summary>
    /// The crossrange covered towards <paramref name="side"/> (+1 right, -1 left), rad of arc, flown from (e0, x0) to the hand-over at a constant bank to that side, with the range along the way and the heading turned off the first track (+ right). Stops at the ground floor (EntryConfig.AltitudeFloor) if it gets there first.
    ///
    /// The planet's turn is in the heading too, where the model has one (EntryModel.Omega, Latitude, Heading: Lu 2008 Eq. 6's terms, at the latitude and heading the first track's great circle has as it goes): over a 6000 km glide it moves the craft 100 km or more to one side whatever the bank (offline, --entry-crossrange: 114 km at bank 0, a pass meeting the air south of the equator), so it helps a site on one side and costs one on the other.
    /// </summary>
    public static (double TowardRad, double DownRad, double HeadingRad) Reach(EntryModel model, EntryConfig cfg, double e0, ReadOnlySpan<double> x0, double bankDeg, int side, int nodes = 40)
    {
        var dyn = new EntryDynamics(model);
        double ef = EntryPlanner.FinalEnergy(model, cfg);
        if (!(e0 < ef) || x0.Length < EntryDynamics.NX)
            return (0.0, 0.0, 0.0);
        side = side >= 0 ? 1 : -1;
        int n = Math.Max(nodes, 8);
        double[] e = EntryPlanner.Grid(e0, ef, x0[EntryDynamics.IR], cfg, model.BodyRadius, n);
        double sb = Math.Sin(bankDeg * Math.PI / 180.0), cb = Math.Cos(bankDeg * Math.PI / 180.0);
        double rGround = 1.0 + cfg.AltitudeFloor / model.BodyRadius;
        const int NY = EntryDynamics.NX + 2, IPSI = EntryDynamics.NX, IC = EntryDynamics.NX + 1;
        Span<double> y = stackalloc double[NY];
        Span<double> k1 = stackalloc double[NY], k2 = stackalloc double[NY], k3 = stackalloc double[NY], k4 = stackalloc double[NY], t = stackalloc double[NY];
        for (int j = 0; j < EntryDynamics.NX; j++) y[j] = x0[j];
        y[IPSI] = 0.0;
        y[IC] = 0.0;
        double s0 = x0[EntryDynamics.IS];
        int sub = Math.Max(cfg.SubSteps, 1);
        // The first track's great circle, in axes with x through the start, z north: where it is and how it heads after an arc.
        double om = model.Omega * model.TimeUnit;
        double phi0 = model.Latitude, psi0 = model.Heading;
        double hx = -Math.Sin(phi0) * Math.Cos(psi0), hy = Math.Sin(psi0), hz = Math.Cos(phi0) * Math.Cos(psi0);
        double ux = Math.Cos(phi0), uz = Math.Sin(phi0);

        void F(double ea, ReadOnlySpan<double> ya, Span<double> dy)
        {
            double r = ya[EntryDynamics.IR], g = ya[EntryDynamics.IG];
            double ld = dyn.LiftToDrag(ea, r);
            dyn.F(ea, ya[..EntryDynamics.NX], cb * ld, dy[..EntryDynamics.NX]);
            double v = Math.Max(EntryDynamics.Speed(ea, r), 1e-4);
            double d = Math.Max(dyn.Drag(ea, r), EntryDynamics.DragFloor);
            model.RotationTerms(r, v, g, out double vRot, out _);
            double dEff = Math.Max(d - vRot, EntryDynamics.DragFloor);
            double cgRaw = Math.Cos(g), cg = Math.Max(cgRaw, 0.1);
            double psiDot = side * ld * sb * d / (v * cg);
            if (om != 0.0)
            {
                double arc = s0 - ya[EntryDynamics.IS];
                double ca = Math.Cos(arc), sa = Math.Sin(arc);
                double px = ux * ca + hx * sa, py = hy * sa, pz = uz * ca + hz * sa;
                double tx = -ux * sa + hx * ca, ty = hy * ca, tz = -uz * sa + hz * ca;
                double phi = Math.Asin(Math.Clamp(pz, -1.0, 1.0)), lam = Math.Atan2(py, px);
                double sphi = Math.Sin(phi), cphi = Math.Cos(phi), slam = Math.Sin(lam), clam = Math.Cos(lam);
                double north = -sphi * clam * tx - sphi * slam * ty + cphi * tz;
                double east = -slam * tx + clam * ty;
                double psi = Math.Atan2(east, north) + ya[IPSI];
                psiDot += -2.0 * om * (Math.Tan(g) * Math.Cos(psi) * cphi - sphi) + om * om * r * Math.Sin(psi) * sphi * cphi / (v * cg);
            }
            dy[IPSI] = psiDot / (v * dEff);
            dy[IC] = cgRaw * Math.Sin(ya[IPSI]) / (r * dEff);
        }

        for (int k = 0; k < n - 1; k++)
        {
            double h = (e[k + 1] - e[k]) / sub;
            for (int i = 0; i < sub; i++)
            {
                double ea = e[k] + i * h;
                F(ea, y, k1);
                for (int j = 0; j < NY; j++) t[j] = y[j] + 0.5 * h * k1[j];
                F(ea + 0.5 * h, t, k2);
                for (int j = 0; j < NY; j++) t[j] = y[j] + 0.5 * h * k2[j];
                F(ea + 0.5 * h, t, k3);
                for (int j = 0; j < NY; j++) t[j] = y[j] + h * k3[j];
                F(ea + h, t, k4);
                for (int j = 0; j < NY; j++) t[j] = y[j] + h / 6.0 * (k1[j] + 2 * k2[j] + 2 * k3[j] + k4[j]);
                for (int j = 0; j < NY; j++)
                    if (!double.IsFinite(t[j]))
                        return (side * y[IC], s0 - y[EntryDynamics.IS], y[IPSI]);
                double rMax = 1.0 / Math.Max(ea + h, 1e-9) * 0.999999;
                if (t[EntryDynamics.IR] > rMax) t[EntryDynamics.IR] = rMax;
                t.CopyTo(y);
                if (y[EntryDynamics.IR] < rGround)
                    return (side * y[IC], s0 - y[EntryDynamics.IS], y[IPSI]);
            }
        }
        return (side * y[IC], s0 - y[EntryDynamics.IS], y[IPSI]);
    }

    /// <summary>
    /// The most crossrange the craft covers towards a site at <paramref name="crossM"/> (+ left) turning one way all the way from (e0, x0), m, and the bank it does it at, deg: the craft's own crossrange limit, from 0 to ScanMaxDeg (or BankMaxDeg less FloorRoomDeg) in ScanStepDeg steps, refined to 1 deg about the best.
    /// </summary>
    public static (double ReachM, double BankDeg) PeakReach(EntryModel model, EntryConfig cfg, double e0, ReadOnlySpan<double> x0, double crossM, int nodes = 30)
    {
        int side = SideFor(crossM);
        double top = Math.Min(ScanMaxDeg, Math.Max(cfg.BankMaxDeg - FloorRoomDeg, 0.0));
        double bestB = 0.0, bestC = Reach(model, cfg, e0, x0, 0.0, side, nodes).TowardRad;
        for (double b = ScanStepDeg; b <= top + 1e-9; b += ScanStepDeg)
        {
            double c = Reach(model, cfg, e0, x0, b, side, nodes).TowardRad;
            if (c > bestC) { bestC = c; bestB = b; }
            else if (c < bestC) break;   // past the peak
        }
        for (double b = Math.Max(bestB - ScanStepDeg + 1.0, 0.0); b < Math.Min(bestB + ScanStepDeg, top + 1e-9); b += 1.0)
        {
            double c = Reach(model, cfg, e0, x0, b, side, nodes).TowardRad;
            if (c > bestC) { bestC = c; bestB = b; }
        }
        return (bestC * model.BodyRadius, bestB);
    }

    /// <summary>The side the craft banks to for a site at <paramref name="crossM"/> (+ left, as the flight measures it): +1 right, -1 left.</summary>
    public static int SideFor(double crossM) => crossM > 0.0 ? -1 : 1;

    /// <summary>What <see cref="BankFor"/> found.</summary>
    public readonly record struct Need(double BankDeg, double CrossM, double ReachM, double PeakBankDeg, bool Reachable);

    /// <summary>
    /// The least bank whose one-sided reach towards the site covers <paramref name="crossM"/> (+ left) times EntryConfig.CrossrangeMargin, from (e0, x0): the floor the plan and the tracker keep. Zero for no crossrange, or where the planet's turn alone carries the craft that far. Past the craft's reach, the bank of the most reach (Reachable false), so the craft still turns as hard as it usefully can. Held to BankMaxDeg less FloorRoomDeg.
    /// </summary>
    public static Need BankFor(EntryModel model, EntryConfig cfg, double e0, ReadOnlySpan<double> x0, double crossM, int nodes = 30)
    {
        double R0 = model.BodyRadius;
        double need = Math.Abs(crossM) * Math.Max(cfg.CrossrangeMargin, 0.0) / R0;
        double cap = Math.Max(cfg.BankMaxDeg - FloorRoomDeg, 0.0);
        if (!(need > 0.0) || !double.IsFinite(need))
            return new Need(0.0, crossM, double.NaN, double.NaN, true);
        int side = SideFor(crossM);
        // Scan up the bank to the reach's peak, or to the first bank that covers the need.
        double prevB = 0.0, prevC = Reach(model, cfg, e0, x0, 0.0, side, nodes).TowardRad;
        if (prevC >= need)
            return new Need(0.0, crossM, prevC * R0, 0.0, true);
        double peakB = 0.0, peakC = prevC;
        double topDeg = Math.Min(ScanMaxDeg, cap);
        for (double b = ScanStepDeg; b <= topDeg + 1e-9; b += ScanStepDeg)
        {
            double c = Reach(model, cfg, e0, x0, b, side, nodes).TowardRad;
            if (c > peakC) { peakC = c; peakB = b; }
            if (c >= need)
            {
                // Bisect between the last bank short of it and this one.
                double lo = prevB, hi = b, cLo = prevC, cHi = c;
                for (int i = 0; i < 10 && hi - lo > 0.1; i++)
                {
                    double mid = 0.5 * (lo + hi);
                    double cm = Reach(model, cfg, e0, x0, mid, side, nodes).TowardRad;
                    if (cm >= need) { hi = mid; cHi = cm; } else { lo = mid; cLo = cm; }
                }
                // Between the two, where the reach is linear in the bank.
                double f = cHi > cLo ? Math.Clamp((need - cLo) / (cHi - cLo), 0.0, 1.0) : 1.0;
                return new Need(Math.Min(lo + f * (hi - lo), cap), crossM, Math.Max(peakC, cHi) * R0, peakB, true);
            }
            if (c < prevC)
                break;   // past the peak
            prevB = b;
            prevC = c;
        }
        return new Need(Math.Min(peakB, cap), crossM, peakC * R0, peakB, false);
    }
}
