using AdvancedFlightComputer.Guidance.Numerics;

namespace AdvancedFlightComputer.Guidance.Numerics.Flight;

/// <summary>
/// The loads a coast meets on its way into the air (#170), read off the same drag-and-lift prediction the boostback and the glide steer on (ImpactPredictor with ImpactOptions.TrackLoads): the peak dynamic pressure, the peak
/// aerodynamic acceleration (what KSA's g-load limit reads on a coasting craft) and the peak heat flux, and the state where the dynamic pressure first reaches the entry interface.
/// <para>
/// HEATING IS A PROXY. KSA models no aerodynamic heating (its heat terms are the engines' thermal cores), so the flux is Sutton-Graves for air at a 1 m nose radius, q = k sqrt(rho / Rn) v^3, W/m2, held against a setting
/// (EntryLimits.HeatFluxWm2) that is off unless set.
/// </para>
/// <para>
/// PEAKS ARE SMOOTHED: each one is the vertex of the parabola through the largest sample and its neighbours, so that a finite difference of a peak (the ascent's reserve gradient) does not jump with the step grid.
/// </para>
/// </summary>
public struct EntryLoads
{
    /// <summary>Sutton-Graves constant for air, kg^0.5 / m: q = k sqrt(rho / Rn) v^3.</summary>
    public const double SuttonGravesAir = 1.7415e-4;

    public bool Tracked;
    /// <summary>Peak dynamic pressure, Pa, and the altitude it was met at, m.</summary>
    public double PeakQPa, PeakQAltitudeM;
    /// <summary>Peak aerodynamic acceleration, m/s^2.</summary>
    public double PeakAeroAccel;
    /// <summary>Peak Sutton-Graves heat flux at a 1 m nose radius, W/m^2.</summary>
    public double PeakHeatFluxWm2;
    /// <summary>The dynamic pressure reached ImpactOptions.InterfaceQPa on this coast.</summary>
    public bool InterfaceReached;
    /// <summary>When, s from the start of the prediction, and the inertial state there.</summary>
    public double InterfaceTime;
    public double InterfaceRx, InterfaceRy, InterfaceRz, InterfaceVx, InterfaceVy, InterfaceVz;

    /// <summary>Samples a coast as it is integrated.</summary>
    public struct Tracker
    {
        private readonly double _interfaceQ;
        private Peak _q, _accel, _heat;
        private double _qAltitude;
        private bool _havePrev, _interface;
        private double _prevT, _prevQ;
        private double _p0, _p1, _p2, _p3, _p4, _p5;
        private EntryLoads _out;

        public Tracker(double interfaceQPa)
        {
            _interfaceQ = interfaceQPa;
            _q = _accel = _heat = default;
            _qAltitude = double.NaN;
            _havePrev = _interface = false;
            _prevT = _prevQ = 0.0;
            _p0 = _p1 = _p2 = _p3 = _p4 = _p5 = 0.0;
            _out = default;
        }

        public void Sample(in DragCoastSystem sys, ReadOnlySpan<Dual> x, double t)
        {
            if (sys.Atmosphere == null)
                return;
            double rx = x[0].V, ry = x[1].V, rz = x[2].V, vx = x[3].V, vy = x[4].V, vz = x[5].V;
            double r = Math.Sqrt(rx * rx + ry * ry + rz * rz);
            double ax = vx + sys.OmegaZ * ry, ay = vy - sys.OmegaZ * rx, az = vz;
            double speed = Math.Sqrt(ax * ax + ay * ay + az * az);
            double alt = r - sys.MeanRadius;
            double rho = sys.Atmosphere.Density(alt);
            if (!double.IsFinite(rho) || rho < 0.0)
                rho = 0.0;
            double q = 0.5 * rho * speed * speed;
            double heat = SuttonGravesAir * Math.Sqrt(rho) * speed * speed * speed;

            double accel = 0.0;
            if (rho > 0.0)
            {
                Span<Dual> dx = stackalloc Dual[ImpactPredictor.N];
                sys.Derivative(new Dual(t), x, dx);
                double gk = -sys.Mu / (r * r * r);
                double fx = dx[3].V - gk * rx, fy = dx[4].V - gk * ry, fz = dx[5].V - gk * rz;
                accel = Math.Sqrt(fx * fx + fy * fy + fz * fz);
            }

            if (_q.Add(t, q))
                _qAltitude = alt;
            _accel.Add(t, accel);
            _heat.Add(t, heat);

            if (!_interface && _interfaceQ > 0.0 && q >= _interfaceQ)
            {
                _interface = true;
                // The air thickens exponentially, so across a coarse step (8 s high up) the crossing is found on log q, not q.
                double f = !_havePrev || !(q > _prevQ) ? 1.0
                    : _prevQ > 0.0 ? Math.Clamp(Math.Log(_interfaceQ / _prevQ) / Math.Log(q / _prevQ), 0.0, 1.0)
                    : Math.Clamp(_interfaceQ / q, 0.0, 1.0);
                if (!_havePrev)
                    (_p0, _p1, _p2, _p3, _p4, _p5, _prevT) = (rx, ry, rz, vx, vy, vz, t);
                _out.InterfaceReached = true;
                _out.InterfaceTime = _prevT + f * (t - _prevT);
                _out.InterfaceRx = _p0 + f * (rx - _p0);
                _out.InterfaceRy = _p1 + f * (ry - _p1);
                _out.InterfaceRz = _p2 + f * (rz - _p2);
                _out.InterfaceVx = _p3 + f * (vx - _p3);
                _out.InterfaceVy = _p4 + f * (vy - _p4);
                _out.InterfaceVz = _p5 + f * (vz - _p5);
            }
            _havePrev = true;
            _prevT = t;
            _prevQ = q;
            (_p0, _p1, _p2, _p3, _p4, _p5) = (rx, ry, rz, vx, vy, vz);
        }

        public readonly EntryLoads Result()
        {
            EntryLoads o = _out;
            o.Tracked = true;
            o.PeakQPa = _q.Best;
            o.PeakQAltitudeM = _qAltitude;
            o.PeakAeroAccel = _accel.Best;
            o.PeakHeatFluxWm2 = _heat.Best;
            return o;
        }
    }

    /// <summary>A running peak: the largest sample, refined to the vertex of the parabola through it and its neighbours.</summary>
    private struct Peak
    {
        private double _t0, _y0, _t1, _y1;
        private int _n;
        public double Best;

        /// <summary>Adds a sample; true when it raised the raw peak.</summary>
        public bool Add(double t, double y)
        {
            bool raised = _n == 0 || y > Best;
            if (_n >= 2 && _y1 >= _y0 && _y1 >= y)
                Best = Math.Max(Best, Vertex(_t0, _y0, _t1, _y1, t, y));
            if (raised)
                Best = Math.Max(_n == 0 ? y : Best, y);
            (_t0, _y0, _t1, _y1) = (_t1, _y1, t, y);
            _n++;
            return raised;
        }

        public static double Vertex(double t0, double y0, double t1, double y1, double t2, double y2)
        {
            double h0 = t1 - t0, h1 = t2 - t1;
            if (!(h0 > 0.0) || !(h1 > 0.0))
                return y1;
            double d0 = (y1 - y0) / h0, d1 = (y2 - y1) / h1;
            double a = (d1 - d0) / (t2 - t0);
            if (!(a < 0.0))
                return y1;
            double b = d0 - a * (t0 + t1);
            double ts = -b / (2.0 * a);
            if (ts < t0 || ts > t2)
                return y1;
            double y = y0 + d0 * (ts - t0) + a * (ts - t0) * (ts - t1);
            return double.IsFinite(y) ? Math.Max(y, y1) : y1;
        }
    }
}

/// <summary>What an entry may reach: dynamic pressure, Pa; aerodynamic acceleration, m/s^2; heat flux, W/m^2 (EntryLoads). A limit that is not positive and finite is off.</summary>
public readonly record struct EntryLimits(double QPa, double AeroAccel, double HeatFluxWm2)
{
    public static readonly EntryLimits None = new(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);

    public bool Any => On(QPa) || On(AeroAccel) || On(HeatFluxWm2);

    /// <summary>The largest share of a limit the loads reach: over 1 is over a limit. Zero with no limit on.</summary>
    public double Ratio(in EntryLoads loads)
    {
        double r = 0.0;
        if (On(QPa)) r = Math.Max(r, loads.PeakQPa / QPa);
        if (On(AeroAccel)) r = Math.Max(r, loads.PeakAeroAccel / AeroAccel);
        if (On(HeatFluxWm2)) r = Math.Max(r, loads.PeakHeatFluxWm2 / HeatFluxWm2);
        return double.IsFinite(r) ? r : double.PositiveInfinity;
    }

    /// <summary>Which limit binds, for a readout.</summary>
    public string Binding(in EntryLoads loads)
    {
        double q = On(QPa) ? loads.PeakQPa / QPa : 0.0;
        double g = On(AeroAccel) ? loads.PeakAeroAccel / AeroAccel : 0.0;
        double h = On(HeatFluxWm2) ? loads.PeakHeatFluxWm2 / HeatFluxWm2 : 0.0;
        return g >= q && g >= h ? "G" : q >= h ? "Q" : "HEATING";
    }

    private static bool On(double limit) => limit > 0.0 && double.IsFinite(limit);
}

/// <summary>
/// The entry burn (#170): an impulse that takes the entry's peaks back under their limits without moving the impact. The impulses that keep the impact where it is form, to first order, the null direction of the impact's
/// velocity Jacobian J (ImpactPredictor.VelocityJacobian), the same one-parameter family BoostbackOracle uses to find the smallest boostback; the entry burn pushes along it, signed to slow the booster. Not the
/// cheapest way to shed the load, which is straight retrograde, but one that leaves the landing where the boostback put it.
/// </summary>
public static class EntryBurn
{
    /// <summary>How close the sized impulse comes to the limit, m/s: the root is bracketed to this.</summary>
    public const double ToleranceMs = 0.005;
    private const int MaxIterations = 40;

    /// <summary>The unit direction J maps to nothing: the cross product of the two of its rows that are furthest from parallel. J's rows are the impact's three ground coordinates, held to the surface, so they span a plane.</summary>
    public static bool NullDirection(ReadOnlySpan<double> g, out double nx, out double ny, out double nz)
    {
        nx = ny = nz = 0.0;
        double best = 0.0;
        for (int i = 0; i < 3; i++)
            for (int j = i + 1; j < 3; j++)
            {
                double cx = g[i * 3 + 1] * g[j * 3 + 2] - g[i * 3 + 2] * g[j * 3 + 1];
                double cy = g[i * 3 + 2] * g[j * 3] - g[i * 3] * g[j * 3 + 2];
                double cz = g[i * 3] * g[j * 3 + 1] - g[i * 3 + 1] * g[j * 3];
                double n = Math.Sqrt(cx * cx + cy * cy + cz * cz);
                if (n > best)
                {
                    best = n;
                    nx = cx / n; ny = cy / n; nz = cz / n;
                }
            }
        return best > 0.0;
    }

    /// <summary>
    /// The null direction signed against the airflow (vx, vy, vz), so that thrust along it slows the booster. False when there is none, or when it is so nearly square to the airflow (under 0.2 of it) that a burn along it would
    /// shed almost no speed.
    /// </summary>
    public static bool SlowingDirection(ReadOnlySpan<double> g, double vx, double vy, double vz, out double nx, out double ny, out double nz)
    {
        if (!NullDirection(g, out nx, out ny, out nz))
            return false;
        double speed = Math.Sqrt(vx * vx + vy * vy + vz * vz);
        if (!(speed > 1.0))
            return false;
        double along = (nx * vx + ny * vy + nz * vz) / speed;
        if (along > 0.0)
        {
            nx = -nx; ny = -ny; nz = -nz;
            along = -along;
        }
        return along <= -0.2;
    }

    /// <summary>
    /// The smallest impulse along the slowing null direction at <paramref name="x0"/> (inertial r, v) that brings the coast's peaks under <paramref name="limits"/>, m/s: zero when they are under already, NaN when the coast
    /// does not land, there is no slowing direction, or even <paramref name="maxDv"/> is not enough. <paramref name="before"/> and <paramref name="after"/> are the loads without the impulse and with it; <paramref name="n"/>
    /// (3) the direction.
    /// </summary>
    public static double Size(in DragCoastSystem sys, ReadOnlySpan<double> x0, ImpactOptions opt, Span<Dual> scratch, EntryLimits limits, double maxDv,
                              Span<double> n, out EntryLoads before, out EntryLoads after)
    {
        before = after = default;
        opt.TrackLoads = true;
        opt.PathStride = 0;
        Span<double> dG = stackalloc double[9];
        ImpactPrediction nominal = ImpactPredictor.VelocityJacobian(in sys, x0, in opt, scratch, dG, default, default);
        if (!nominal.Hit)
            return double.NaN;
        before = after = nominal.Loads;
        double r0 = limits.Ratio(in before);
        if (!(r0 > 1.0))
            return 0.0;
        double vx = x0[3] + sys.OmegaZ * x0[1], vy = x0[4] - sys.OmegaZ * x0[0], vz = x0[5];
        if (!SlowingDirection(dG, vx, vy, vz, out double nx, out double ny, out double nz))
            return double.NaN;
        n[0] = nx; n[1] = ny; n[2] = nz;
        double speed = Math.Sqrt(vx * vx + vy * vy + vz * vz);

        Span<Dual> xs = stackalloc Dual[ImpactPredictor.N];
        EntryLoads loads = default;
        // The first guess from the ballistic entry's scaling: the peak deceleration and dynamic pressure go as the entry speed squared.
        double hi = Math.Clamp(speed * (1.0 - 1.0 / Math.Sqrt(r0)), 1.0, maxDv);
        double lo = 0.0, fLo = r0 - 1.0;
        double fHi = Excess(in sys, x0, opt, limits, nx, ny, nz, hi, xs, scratch, ref loads);
        EntryLoads hiLoads = loads;
        while (fHi > 0.0)
        {
            if (hi >= maxDv)
                return double.NaN;
            lo = hi;
            fLo = fHi;
            hi = Math.Min(maxDv, 1.5 * hi + 1.0);
            fHi = Excess(in sys, x0, opt, limits, nx, ny, nz, hi, xs, scratch, ref loads);
            hiLoads = loads;
        }
        // Illinois regula falsi on the bracket, ending on its feasible side.
        int side = 0;
        for (int it = 0; it < MaxIterations && hi - lo > ToleranceMs; it++)
        {
            double mid = fLo - fHi > 1e-12 ? (lo * -fHi + hi * fLo) / (fLo - fHi) : 0.5 * (lo + hi);
            if (!(mid > lo && mid < hi))
                mid = 0.5 * (lo + hi);
            double fMid = Excess(in sys, x0, opt, limits, nx, ny, nz, mid, xs, scratch, ref loads);
            if (fMid > 0.0)
            {
                lo = mid; fLo = fMid;
                if (side == -1) fHi *= 0.5;
                side = -1;
            }
            else
            {
                hi = mid; fHi = fMid; hiLoads = loads;
                if (side == 1) fLo *= 0.5;
                side = 1;
            }
        }
        after = hiLoads;
        return hi;
    }

    // Over the limit by this much with an impulse of dv along (nx, ny, nz): positive is still over.
    private static double Excess(in DragCoastSystem sys, ReadOnlySpan<double> x0, in ImpactOptions opt, EntryLimits limits, double nx, double ny, double nz,
                                 double dv, Span<Dual> state, Span<Dual> work, ref EntryLoads seen)
    {
        for (int i = 0; i < 3; i++)
            state[i] = new Dual(x0[i]);
        state[3] = new Dual(x0[3] + dv * nx);
        state[4] = new Dual(x0[4] + dv * ny);
        state[5] = new Dual(x0[5] + dv * nz);
        ImpactPrediction p = ImpactPredictor.Predict(in sys, state, in opt, work, default);
        if (!p.Hit)
            return 1.0;
        seen = p.Loads;
        return limits.Ratio(in p.Loads) - 1.0;
    }
}
