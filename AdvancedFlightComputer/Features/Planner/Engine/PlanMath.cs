using System;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>A vector in km or km/s.</summary>
public readonly record struct V3(double X, double Y, double Z)
{
    public static readonly V3 Zero = new(0.0, 0.0, 0.0);
    public static readonly V3 UnitZ = new(0.0, 0.0, 1.0);

    public double Length => Math.Sqrt(X * X + Y * Y + Z * Z);

    public static V3 operator +(V3 a, V3 b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static V3 operator -(V3 a, V3 b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static V3 operator -(V3 a) => new(-a.X, -a.Y, -a.Z);
    public static V3 operator *(V3 a, double k) => new(a.X * k, a.Y * k, a.Z * k);

    public static double Dot(V3 a, V3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;

    public static V3 Cross(V3 a, V3 b) => new(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);

    /// <summary>The direction, or zero for a zero vector.</summary>
    public V3 Unit()
    {
        double length = Length;
        return length > 0.0 ? this * (1.0 / length) : this;
    }
}

/// <summary>Two-body mathematics of the planner. Lengths in km, speeds in km/s, times in days, angles in radians unless a name says Deg.</summary>
public static class PlanMath
{
    public const double Deg = Math.PI / 180.0;
    public const double DayS = 86400.0;
    public const double Au = 149597870.7;

    public static double Acos(double x) => Math.Acos(Math.Clamp(x, -1.0, 1.0));

    public static double Asin(double x) => Math.Asin(Math.Clamp(x, -1.0, 1.0));

    /// <summary>x moved by whole turns of m into -m/2 to m/2.</summary>
    public static double Wrap(double x, double m) => ((x + m / 2.0) % m + m) % m - m / 2.0;

    public static double Turn(double x, double m) => (x % m + m) % m;

    /// <summary>The longitude of a direction in its frame, deg.</summary>
    public static double Longitude(V3 p) => Math.Atan2(p.Y, p.X) / Deg;

    /// <summary>Two directions that span the plane across the unit vector v, the first one towards the pole.</summary>
    public static (V3 U, V3 W) Basis(V3 v)
    {
        V3 u = (V3.UnitZ - v * v.Z).Unit();
        return (u, V3.Cross(v, u));
    }

    /// <summary>The time of half an ellipse between two radii, days.</summary>
    public static double Hohmann(double mu, double r1, double r2) => Math.PI * Math.Sqrt(Math.Pow((r1 + r2) / 2.0, 3.0) / mu) / DayS;

    /// <summary>The most full turns that a transfer of this time can make on the way.</summary>
    public static int MostTurns(V3 p, V3 q, double tofDays, double mu)
        => (int)Math.Min(1000.0, tofDays * DayS / (2.0 * Math.PI * Math.Sqrt(Math.Pow((p.Length + q.Length + (p - q).Length) / 4.0, 3.0) / mu)));

    /// <summary>The transfer between two places in a time, prograde about a pole. Null when there is none.</summary>
    /// <param name="pole">+Z when it is null.</param>
    /// <param name="turns">Full turns on the way. There are two such transfers: the faster ellipse for a positive number and the slower one for a negative number.</param>
    public static (V3 V1, V3 V2)? Lambert(V3 p, V3 q, double tofDays, double mu, V3? pole = null, int turns = 0)
    {
        double r1 = p.Length, r2 = q.Length, h = pole is { } up ? V3.Dot(V3.Cross(p, q), up) : p.X * q.Y - p.Y * q.X;
        double angle = Acos(V3.Dot(p, q) / r1 / r2);
        if (h < 0.0)
            angle = 2.0 * Math.PI - angle;
        double a = Math.Sin(angle) * Math.Sqrt(r1 * r2 / (1.0 - Math.Cos(angle)));
        if (!(Math.Abs(a) >= 1e-6 * Math.Sqrt(r1 * r2)))
            return null;
        double target = tofDays * DayS * Math.Sqrt(mu);
        double lo = -60.0, hi = 4.0 * Math.PI * Math.PI - 1e-6, z = 0.0, y = 0.0;
        bool falls = false;
        if (turns != 0)
        {
            int n = Math.Abs(turns);
            if (n > MostTurns(p, q, tofDays, mu))
                return null;
            double Time(double u)
            {
                (double c, double s) = Stumpff(u);
                double w = r1 + r2 + a * (u * s - 1.0) / Math.Sqrt(c), x = Math.Sqrt(Math.Max(0.0, w) / c);
                return x * x * x * s + a * Math.Sqrt(Math.Max(0.0, w));
            }
            // The time has one lowest value between two full turns, and a transfer on each side of it.
            const double K = 0.6180339887498949;
            (lo, hi) = (4.0 * Math.PI * Math.PI * n * n * (1.0 + 1e-9), 4.0 * Math.PI * Math.PI * (n + 1.0) * (n + 1.0) * (1.0 - 1e-9));
            double from = lo, to = hi, m1 = to - K * (to - from), m2 = from + K * (to - from), t1 = Time(m1), t2 = Time(m2);
            for (int k = 0; k < 40 && Math.Min(t1, t2) > target * (1.0 - 1e-9) || k < 24; k++)
            {
                if (t1 < t2)
                {
                    (to, m2, t2) = (m2, m1, t1);
                    m1 = to - K * (to - from);
                    t1 = Time(m1);
                }
                else
                {
                    (from, m1, t1) = (m1, m2, t2);
                    m2 = from + K * (to - from);
                    t2 = Time(m2);
                }
            }
            if (Math.Min(t1, t2) > target)
                return null;
            double middle = t1 < t2 ? m1 : m2;
            falls = turns > 0;
            if (falls)
                hi = middle;
            else
                lo = middle;
            z = (lo + hi) / 2.0;
        }
        for (int k = 0; k < 48; k++)
        {
            (double c, double s) = Stumpff(z);
            y = r1 + r2 + a * (z * s - 1.0) / Math.Sqrt(c);
            if (y < 0.0)
                lo = z;
            else
            {
                double x = Math.Sqrt(y / c), miss = x * x * x * s + a * Math.Sqrt(y) - target;
                // Within a second also on a leg of years: a moon goes 20 km in that.
                if (Math.Abs(miss) < Math.Min(1e-7 * target, Math.Sqrt(mu)))
                    break;
                if (miss < 0.0 != falls)
                    lo = z;
                else
                    hi = z;
            }
            z = (lo + hi) / 2.0;
        }
        if (!(y > 0.0))
            return null;
        double f = 1.0 - y / r1, g = a * Math.Sqrt(y / mu), gd = 1.0 - y / r2;
        if (Math.Abs(g) < 1.0)
            return null;
        return ((q - p * f) * (1.0 / g), (q * gd - p) * (1.0 / g));
    }

    /// <summary>
    /// When a closed orbit is over a place, nearest to a time, and how far it is from there at that time, rad. The place is a direction, and the time is in days from the state.
    /// </summary>
    public static (double Days, double Off) OverPlace(V3 r, V3 v, V3 place, double days, double mu)
    {
        (r, v) = Coast(r, v, days, mu);
        V3 h = V3.Cross(r, v), toPe = V3.Cross(v, h) * (1.0 / mu) - r.Unit();
        double Angle(V3 from, V3 to) => Math.Atan2(V3.Dot(V3.Cross(from, to), h) / h.Length, V3.Dot(from, to));
        double off = Angle(r, place), e = toPe.Length, pe = V3.Dot(h, h) / mu / (1.0 + e), nu = e < 1e-9 ? 0.0 : Angle(toPe, r), period = 2.0 * Math.PI * Math.Sqrt(Math.Pow(pe / (1.0 - e), 3.0) / mu) / DayS;
        // By the equation of Kepler. Steps by the speed at the place overshoot on a long ellipse.
        double Since(double at) => TimeFromPeriapsis(e, pe, mu, Math.IEEERemainder(at, 2.0 * Math.PI));
        return (days + Math.IEEERemainder(Since(nu + off) - Since(nu), period), off);
    }

    /// <summary>The state after a coast on any conic, or before it with negative days.</summary>
    public static (V3 R, V3 V) Coast(V3 r, V3 v, double days, double mu)
    {
        if (days < 0.0)
        {
            (V3 before, V3 against) = Coast(r, -v, -days, mu);
            return (before, -against);
        }
        double root = Math.Sqrt(mu), r0 = r.Length, rv = V3.Dot(r, v) / root, alpha = 2.0 / r0 - V3.Dot(v, v) / mu, time = days * DayS;
        if (alpha > 0.0)
            time %= 2.0 * Math.PI / (alpha * Math.Sqrt(alpha) * root);
        double target = root * time;
        // The time grows with x at the rate of the radius, so one root lies between 0 and the first x that is too late.
        (double Time, double Radius, double C, double S) At(double x)
        {
            (double c, double s) = Stumpff(alpha * x * x);
            double x2 = x * x;
            return (rv * x2 * c + (1.0 - alpha * r0) * x2 * x * s + r0 * x, x2 * c + rv * x * (1.0 - alpha * x2 * s) + r0 * (1.0 - alpha * x2 * c), c, s);
        }
        // On a hyperbola the time grows without bound within a few of these steps, and further out it has no value left.
        double lo = 0.0, hi = alpha < 0.0 ? Math.Min(target / r0, 1.0 / Math.Sqrt(-alpha)) : target / r0;
        for (int k = 0; k < 200 && At(hi).Time < target; k++)
        {
            lo = hi;
            hi *= 2.0;
        }
        double at = (lo + hi) / 2.0;
        for (int k = 0; k < 80; k++)
        {
            var now = At(at);
            double miss = now.Time - target;
            if (miss > 0.0)
                hi = at;
            else
                lo = at;
            double step = miss / now.Radius, next = at - step;
            // Checked on the step itself: at the root the rounding can put it outside the bounds, and half the bounds is far away.
            bool done = Math.Abs(step) <= 1e-14 * Math.Abs(at) || (k > 60 && Math.Abs(step) <= 1e-11 * Math.Abs(at));
            if (!done && !(next > lo && next < hi))
                next = Math.Abs(step) <= 1e-12 * Math.Abs(at) ? at : (lo + hi) / 2.0;
            done |= next == at;
            at = next;
            if (done)
                break;
        }
        var end = At(at);
        double z2 = at * at, f = 1.0 - z2 * end.C / r0, g = time - z2 * at * end.S / root;
        double fd = root / (end.Radius * r0) * at * (alpha * z2 * end.S - 1.0), gd = 1.0 - z2 * end.C / end.Radius;
        return (r * f + v * g, r * fd + v * gd);
    }

    private static (double C, double S) Stumpff(double z)
    {
        if (z > 1e-4)
        {
            double root = Math.Sqrt(z);
            return ((1.0 - Math.Cos(root)) / z, (root - Math.Sin(root)) / (root * z));
        }
        if (z < -1e-4)
        {
            double root = Math.Sqrt(-z);
            return ((Math.Cosh(root) - 1.0) / -z, (Math.Sinh(root) - root) / (root * -z));
        }
        return (0.5 - z / 24.0, 1.0 / 6.0 - z / 120.0);
    }

    /// <summary>The time from periapsis to the true anomaly nu, days.</summary>
    public static double TimeFromPeriapsis(double e, double rp, double mu, double nu)
    {
        double k = Math.Tan(nu / 2.0), a = rp / Math.Abs(1.0 - e);
        if (Math.Abs(e - 1.0) < 1e-5)
            return Math.Sqrt(2.0 * rp * rp * rp / mu) * (k + k * k * k / 3.0) / DayS;
        if (e < 1.0)
        {
            double anomaly = 2.0 * Math.Atan(Math.Sqrt((1.0 - e) / (1.0 + e)) * k);
            return Math.Sqrt(a * a * a / mu) * (anomaly - e * Math.Sin(anomaly)) / DayS;
        }
        double f = 2.0 * Math.Atanh(Math.Min(1.0 - 1e-12, Math.Sqrt((e - 1.0) / (e + 1.0)) * k));
        return Math.Sqrt(a * a * a / mu) * (e * Math.Sinh(f) - f) / DayS;
    }

    /// <summary>The true anomaly at a mean anomaly in 0 to 2 pi.</summary>
    public static double TrueAnomaly(double e, double mean)
    {
        double anomaly = e > 0.7 && mean < 1.0 ? mean + 0.6 : mean;
        for (int i = 0; i < 24; i++)
        {
            double d = (anomaly - e * Math.Sin(anomaly) - mean) / (1.0 - e * Math.Cos(anomaly));
            anomaly -= Math.Clamp(d, -1.0, 1.0);
            if (Math.Abs(d) < 1e-12)
                break;
        }
        return 2.0 * Math.Atan2(Math.Sqrt(1.0 + e) * Math.Sin(anomaly / 2.0), Math.Sqrt(1.0 - e) * Math.Cos(anomaly / 2.0));
    }

    /// <summary>Downhill simplex. Stops when the spread is under <paramref name="spread"/>.</summary>
    public static double[] Minimise(double[] start, double[] step, Func<double[], double> cost, int most, double spread)
    {
        int n = start.Length;
        if (n == 0)
            return start;
        var s = new (double[] X, double F)[n + 1];
        s[0] = (start, cost(start));
        for (int i = 0; i < n; i++)
        {
            var x = (double[])start.Clone();
            x[i] += step[i];
            s[i + 1] = (x, cost(x));
        }
        var centre = new double[n];
        (double[] X, double F) Go(double a)
        {
            var x = new double[n];
            for (int k = 0; k < n; k++)
                x[k] = centre[k] + a * (s[n].X[k] - centre[k]);
            return (x, cost(x));
        }
        void Sort()
        {
            // Few points and nearly in order. Stable, so equal costs keep their place.
            for (int i = 1; i <= n; i++)
                for (int j = i; j > 0 && s[j].F < s[j - 1].F; j--)
                    (s[j], s[j - 1]) = (s[j - 1], s[j]);
        }
        for (int it = 0; it < most; it++)
        {
            Sort();
            if (s[n].F - s[0].F < spread)
                break;
            for (int k = 0; k < n; k++)
            {
                centre[k] = 0.0;
                for (int i = 0; i < n; i++)
                    centre[k] += s[i].X[k];
                centre[k] /= n;
            }
            var r = Go(-1.0);
            if (r.F < s[0].F)
            {
                var e = Go(-2.0);
                s[n] = e.F < r.F ? e : r;
            }
            else if (r.F < s[n - 1].F)
                s[n] = r;
            else
            {
                r = Go(r.F < s[n].F ? -0.5 : 0.5);
                if (r.F < s[n].F)
                    s[n] = r;
                else
                {
                    for (int i = 1; i <= n; i++)
                    {
                        var x = new double[n];
                        for (int k = 0; k < n; k++)
                            x[k] = (s[i].X[k] + s[0].X[k]) / 2.0;
                        s[i] = (x, cost(x));
                    }
                }
            }
        }
        Sort();
        return s[0].X;
    }
}
