using System;
using System.Collections.Generic;
using System.Linq;
using static AdvancedFlightComputer.Planner.Engine.PlanCosts;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>The craft at a moon, straight from the arrival at its planet. Vectors about the planet in the common frame.</summary>
internal readonly record struct Encounter(double T, V3 R, V3 V, V3 Relative, ArrivalCost Cost);

/// <summary>
/// What it costs to reach a moon from an arrival at its planet, by way of an orbit about the planet or straight. The searches about the star read it from a table over the arrival speed and the angle to the plane
/// of the moon. The table takes a round orbit and a moon that is where it has to be. <see cref="PlanTour"/> and <see cref="Meet"/> find the real transfer.
/// </summary>
internal sealed class MoonCost
{
    private const int Speeds = 72, Tilts = 24;
    private const double MostSpeed = 80.0;
    /// <summary>What a day about the planet is worth, m/s, as in <see cref="PlanTour"/>.</summary>
    private const double DayDv = 0.3, DayDvFast = 20.0;

    private readonly PlanSystem _system;
    private readonly PlanBody _planet, _moon;
    private readonly PlanEvent _at, _next;
    private readonly double _dayDv;
    private readonly double[] _table = new double[(Speeds + 1) * (Tilts + 1)];

    public bool Direct { get; }
    public PlanBody Moon => _moon;

    /// <param name="at">The arrival at the planet.</param>
    /// <param name="next">The event at the moon.</param>
    public MoonCost(PlanSystem system, PlanEvent at, PlanEvent next, bool direct, PlanAim aim = PlanAim.LeastDv)
    {
        (_system, _at, _next, Direct) = (system, at, next, direct);
        (_planet, _moon) = (system[at.Body], system[next.Body]);
        _dayDv = aim == PlanAim.LeastTime ? DayDvFast : DayDv;
        for (int i = 0; i <= Speeds; i++)
        {
            double share = (double)i / Speeds, speed = MostSpeed * share * share;
            for (int j = 0; j <= Tilts; j++)
            {
                double lean = 90.0 * Deg * j / Tilts;
                _table[i * (Tilts + 1) + j] = direct ? Straight(speed, lean) : ByOrbit(speed, lean);
            }
        }
    }

    /// <summary>The estimate for an arrival velocity against the planet, m/s.</summary>
    public double Of(V3 arrive)
    {
        double lean = Math.Abs(Asin(V3.Dot(arrive.Unit(), _moon.Orbit.Normal)));
        double x = Math.Min(Speeds * Math.Sqrt(arrive.Length / MostSpeed), Speeds - 1e-9), y = Math.Min(lean / (90.0 * Deg) * Tilts, Tilts - 1e-9);
        int i = (int)x, j = (int)y, c = i * (Tilts + 1) + j;
        (x, y) = (x - i, y - j);
        return (_table[c] * (1.0 - y) + _table[c + 1] * y) * (1.0 - x) + (_table[c + Tilts + 1] * (1.0 - y) + _table[c + Tilts + 2] * y) * x;
    }

    // Seen along the arrival: the normal next to that of the moon's orbit, and the one a quarter turn on.
    private (V3 Near, V3 Across) Planes(V3 arrive)
    {
        V3 u = arrive.Unit(), n = _moon.Orbit.Normal - u * V3.Dot(u, _moon.Orbit.Normal);
        n = n.Length < 1e-6 ? V3.Cross(u, Math.Abs(u.X) < 0.9 ? new V3(1.0, 0.0, 0.0) : new V3(0.0, 1.0, 0.0)).Unit() : n.Unit();
        return (n, V3.Cross(u, n));
    }

    /// <summary>The roll of the capture plane about the arrival, rad from the plane next to that of the moon, when the event asks for an inclination.</summary>
    public double? Roll(V3 arrive)
    {
        if (_at.Inc == null)
            return null;
        (V3 near, V3 across) = Planes(arrive);
        V3 n = _planet.FromBody(PlaneThrough(_planet.ToBody(arrive), _at.Inc));
        return Math.Atan2(V3.Dot(n, across), V3.Dot(n, near));
    }

    /// <summary>The apoapsis altitudes to choose from, km: from past the moon to half of the sphere of influence.</summary>
    public (double Least, double Most) Apoapses()
    {
        double r = _moon.Orbit.SemiMajor, sphere = _planet.Sphere > 0.0 ? _planet.Sphere : _planet.Hill < 1e11 ? _planet.Hill : 40.0 * r, least = 1.02 * r;
        return (least - _planet.Radius, Math.Max(Math.Min(sphere / 2.0, 40.0 * r), 1.1 * least) - _planet.Radius);
    }

    public (TourState State, double Dv) Captured(double ap, double roll, V3 arrive, double t)
    {
        (V3 near, V3 across) = Planes(arrive);
        V3 n = _planet.ToBody(near * Math.Cos(roll) + across * Math.Sin(roll));
        return (new TourState(t, false, OrbitOfArrival(_planet, arrive, t, n, _at.Pe, _at.Pe, ap), null), BurnFromOrbit(_planet, arrive.Length, _at.Pe, ap));
    }

    // The burn at the moon for a speed against it.
    private double AtMoon(double speed) => _next.Then switch
    {
        Outcome.PassOn => 0.0,
        Outcome.Orbit when _next.Lowers => Aerocapture.Of(_moon, _next, speed) is { } air ? air.TrimDv + air.Penalty : BurnFromOrbit(_moon, speed, _next.Dip, _next.Ap),
        _ => BurnFromOrbit(_moon, speed, _next.Pe, _next.Ap),
    };

    /// <summary>Capture, then at apoapsis a burn that turns about the long axis and raises the periapsis, then the moon on the way up from periapsis.</summary>
    /// <param name="Days">From the raised periapsis to the moon.</param>
    /// <param name="Towards">Where the moon is met, with x along the arrival over the plane of the moon and z its normal.</param>
    private readonly record struct Way(double Dv, double Days, V3 Towards);

    private Way? Over(double speed, double lean, double ap, double roll, double rq)
    {
        double mu = _planet.Mu, rm = _moon.Orbit.SemiMajor, ra = _planet.Radius + ap, rp = _planet.Radius + _at.Pe, e = (ra - rq) / (ra + rq), far = (rq * (1.0 + e) / rm - 1.0) / e;
        if (!(far > -1.0 && far < 1.0))
            return null;
        var u = new V3(Math.Cos(lean), 0.0, Math.Sin(lean));
        V3 near = new(-Math.Sin(lean), 0.0, Math.Cos(lean)), n = near * Math.Cos(roll) + V3.Cross(u, near) * Math.Sin(roll);
        double open = -1.0 / (1.0 + rp * speed * speed / mu);
        V3 p = u * -open + V3.Cross(n, -u) * Math.Sqrt(1.0 - open * open);
        // The plane through the long axis that meets the plane of the moon where the craft is as far out as the moon.
        double sin = Math.Sqrt(1.0 - far * far), flat = Math.Sqrt(Math.Max(0.0, 1.0 - p.Z * p.Z)), up = -p.Z * far / sin;
        if (flat < 1e-6 || Math.Abs(up) > flat)
            return null;
        V3 q = (V3.UnitZ - p * p.Z) * (up / (flat * flat)) + V3.Cross(V3.UnitZ, p) * (Math.Sqrt(flat * flat - up * up) / (flat * flat)), plane = V3.Cross(p, q);
        double before = Math.Sqrt(2.0 * mu * rp / (ra * (ra + rp))), after = Math.Sqrt(2.0 * mu * rq / (ra * (ra + rq))), vm = Math.Sqrt(mu / rm);
        double burn = 1000.0 * Math.Sqrt(Math.Max(0.0, before * before + after * after - 2.0 * before * after * V3.Dot(n, plane)));
        double meet = Math.Sqrt(Math.Max(0.0, mu * (2.0 / rm - 2.0 / (ra + rq)) + vm * vm - 2.0 * vm * after * ra / rm * plane.Z));
        return new Way(BurnFromOrbit(_planet, speed, _at.Pe, ap) + burn + AtMoon(meet), TimeFromPeriapsis(e, rq, mu, Acos(far)), p * far + q * sin);
    }

    private double Raised(double share) => _planet.Radius + _at.Pe + (_moon.Orbit.SemiMajor - _planet.Radius - _at.Pe) * share;

    private double ByOrbit(double speed, double lean)
    {
        const int Steps = 9, Rolls = 9;
        double best = double.PositiveInfinity, dv = 1e5;
        (double least, double most) = Apoapses();
        for (int i = 0; i <= Steps; i++)
        {
            double ap = least * Math.Pow(most / least, (double)i / Steps), wait = _dayDv * PeriodOf(_planet, _at.Pe, ap);
            for (int k = -Rolls; k <= Rolls; k++)
            {
                foreach (double share in Shares)
                {
                    if (Over(speed, lean, ap, k * 90.0 * Deg / Rolls, Raised(share)) is { } way && way.Dv + wait < best)
                        (best, dv) = (way.Dv + wait, way.Dv);
                }
            }
        }
        return dv;
    }

    private static readonly double[] Shares = { 0.0, 0.3, 0.5, 0.65, 0.8, 0.9, 0.96, 0.985, 0.997 };

    /// <summary>Transfers by way of an orbit that find the moon in its place: apoapsis altitude, roll, turns of the orbit to wait, flight days and raised periapsis altitude, as <see cref="PlanTour"/> takes them.</summary>
    public IEnumerable<double[]> Starts(V3 arrive, double t)
    {
        const int Steps = 9, Rolls = 12;
        double lean = Asin(V3.Dot(arrive.Unit(), _moon.Orbit.Normal));
        V3 z = _moon.Orbit.Normal, x = arrive.Unit() - z * Math.Sin(lean);
        x = x.Length < 1e-6 ? V3.Cross(Planes(arrive).Across, z).Unit() : x.Unit();
        V3 y = V3.Cross(z, x);
        double[] rolls = Roll(arrive) is { } asked ? new[] { asked } : Enumerable.Range(-Rolls, 2 * Rolls + 1).Select(k => k * 90.0 * Deg / Rolls).ToArray();
        (double least, double most) = Apoapses();
        for (int i = 0; i <= Steps; i++)
        {
            double ap = least * Math.Pow(most / least, (double)i / Steps), period = PeriodOf(_planet, _at.Pe, ap);
            foreach (double share in Shares)
            {
                (Way Way, double Roll)? best = null;
                foreach (double roll in rolls)
                {
                    if (Over(arrive.Length, lean, ap, roll, Raised(share)) is { } way && (best == null || way.Dv < best.Value.Way.Dv))
                        best = (way, roll);
                }
                if (best is not { } b)
                    continue;
                V3 towards = x * b.Way.Towards.X + y * b.Way.Towards.Y;
                double first = Math.Max(1.0, Math.Ceiling(_at.Stay / period));
                for (int turn = -1; turn <= 1; turn++)
                {
                    double at = t + first * period + b.Way.Days + turn * _moon.Period;
                    for (int k = 0; k < 8; k++)
                    {
                        V3 now = _moon.Orbit.At(at).R;
                        at += Math.Atan2(V3.Dot(z, V3.Cross(now, towards)), V3.Dot(now, towards)) / (2.0 * Math.PI) * _moon.Period;
                    }
                    double turns = (at - b.Way.Days - t) / period;
                    if (turns > 0.4 * first && turns * period >= _at.Stay)
                        yield return new[] { ap, b.Roll, turns, b.Way.Days, Raised(share) - _planet.Radius };
                }
            }
        }
    }

    // The cheapest place on the orbit of the moon to meet it.
    private double Straight(double speed, double lean)
    {
        double rm = _moon.Orbit.SemiMajor, vm = Math.Sqrt(_planet.Mu / rm), best = double.PositiveInfinity, at = 0.0;
        var arrive = new V3(Math.Cos(lean), 0.0, Math.Sin(lean)) * Math.Max(speed, 1e-3);
        double Cost(double a)
        {
            V3 r = new(Math.Cos(a) * rm, Math.Sin(a) * rm, 0.0), v = new(-Math.Sin(a) * vm, Math.Cos(a) * vm, 0.0);
            double least = 1e5;
            for (int side = -1; side <= 1; side += 2)
            {
                if (Through(r, arrive, side) is { } w)
                    least = Math.Min(least, AtMoon((w.V - v).Length));
            }
            return least;
        }
        double step = 2.0 * Math.PI / 72.0;
        for (int i = 0; i < 72; i++)
        {
            if (Cost(i * step) is var x && x < best)
                (best, at) = (x, i * step);
        }
        for (; step > 1e-3; step /= 3.0)
        {
            double from = at;
            for (int i = -2; i <= 2; i++)
            {
                if (Cost(from + i * step / 3.0) is var x && x < best)
                    (best, at) = (x, from + i * step / 3.0);
            }
        }
        return best;
    }

    // The hyperbola with an arrival velocity far out that passes a point on the near or the far side of the planet: the velocity there, and the days since periapsis.
    private (V3 V, double Days)? Through(V3 r, V3 arrive, int side)
    {
        double mu = _planet.Mu, d = r.Length, speed = arrive.Length;
        V3 u = arrive.Unit(), out_ = r.Unit();
        double open = 1.0 - V3.Dot(u, out_);
        if (open < 1e-9)
            return null;
        double k = side * Math.Sqrt(mu / (d * open) + speed * speed / 4.0);
        V3 v = u * (k + speed / 2.0) - out_ * (k - speed / 2.0), h = V3.Cross(r, v);
        double p = V3.Dot(h, h) / mu;
        if (p < 1e-6 * d)
            return null;
        double e = (V3.Cross(v, h) * (1.0 / mu) - out_).Length, rp = p / (1.0 + e), climb = V3.Dot(r, v);
        // On the way out it has passed the planet.
        if (climb > 0.0 && rp < _planet.Radius + _planet.EntryAlt)
            return null;
        double days = TimeFromPeriapsis(e, rp, mu, Acos((p / d - 1.0) / e));
        return (v, climb < 0.0 ? -days : days);
    }

    /// <summary>The cheaper of the two straight ways to the moon for an arrival at a time, or null when both hit the planet first.</summary>
    /// <param name="t">When the craft would pass the planet.</param>
    public Encounter? Meet(double t, V3 arrive)
    {
        Encounter? best = null;
        for (int side = -1; side <= 1; side += 2)
        {
            double at = t;
            for (int i = 0; i < 60; i++)
            {
                (V3 r, V3 v) = _moon.Orbit.At(at);
                if (Through(r, arrive, side) is not { } way)
                    break;
                double miss = t + way.Days - at;
                if (Math.Abs(miss) > 1e-8)
                {
                    at += i < 20 ? miss : 0.5 * miss;
                    continue;
                }
                V3 relative = way.V - v;
                ArrivalCost cost = Arrive(_system, _next, at, relative, _planet.Orbit.At(at).R);
                if (_next.NoLaterThan is { } limit && at > limit)
                    cost.Penalty += 300.0 * (at - limit);
                if (_next.Hold is { } hold)
                    cost.Penalty += 300.0 * Math.Abs(at - hold);
                if (best == null || cost.Dv + cost.Penalty < best.Value.Cost.Dv + best.Value.Cost.Penalty)
                    best = new Encounter(at, r, way.V, relative, cost);
                break;
            }
        }
        return best;
    }

    /// <summary>The way in to the moon, drawn from well outside its orbit.</summary>
    public PlanLeg LegOf(in Encounter z)
    {
        double days = 2.5 * z.R.Length / z.V.Length / DayS;
        (V3 r, V3 back) = Coast(z.R, -z.V, days, _planet.Mu);
        return new PlanLeg { Depart = z.T - days, Arrive = z.T, From = r, Velocity = -back, To = z.R, Arriving = z.Relative, Centre = _planet, Mu = _planet.Mu };
    }
}
