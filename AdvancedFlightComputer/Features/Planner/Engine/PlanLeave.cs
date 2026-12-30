using System;
using static AdvancedFlightComputer.Planner.Engine.PlanCosts;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>What it costs to leave a body from the orbit the craft is really in, with its plane and its long axis. <see cref="BurnFromOrbit"/> knows only the speeds, and is the least it can be.</summary>
public static class PlanLeave
{
    private const int Samples = 24;

    /// <summary>The cheapest way from an orbit to a velocity far from the body, m/s: one burn anywhere on the orbit, or a turn about the long axis at apoapsis and then one burn in the new plane.</summary>
    /// <param name="p">The way to periapsis, a unit vector, in the frame of the others.</param>
    /// <param name="n">The normal of the orbit.</param>
    /// <param name="rp">Radius of the periapsis, km.</param>
    /// <param name="ra">Radius of the apoapsis, km.</param>
    /// <param name="leave">Against the body, km/s.</param>
    public static double Burn(PlanBody b, V3 p, V3 n, double rp, double ra, V3 leave)
    {
        double single = Single(b, p, n, rp, ra, leave);
        return Turned(b, p, n, rp, ra, leave, single) is { } way ? way.TurnDv + way.LeaveDv : single;
    }

    /// <summary>The turn at apoapsis that makes leaving cheaper than <paramref name="single"/>, m/s, or null when none does.</summary>
    /// <returns>The normal after the turn, what the turn costs, and what leaving costs after it.</returns>
    internal static (V3 Normal, double TurnDv, double LeaveDv)? Turned(PlanBody b, V3 p, V3 n, double rp, double ra, V3 leave, double? single = null)
    {
        ra = Math.Max(ra, rp);
        // A round orbit has no slow end.
        if (ra < 1.05 * rp || Math.Abs(V3.Dot(n, leave.Unit())) < 1e-6)
            return null;
        V3 across = leave - p * V3.Dot(leave, p);
        if (across.Length < 1e-9 * leave.Length)
            return null;
        V3 turned = V3.Cross(p, across).Unit();
        double best = single ?? Single(b, p, n, rp, ra, leave), slow = 1000.0 * Math.Sqrt(2.0 * b.Mu * (1.0 / ra - 1.0 / (ra + rp)));
        // Near a right angle both ways round cost the same to turn to, and only one of them goes out the right way.
        (V3 Normal, double TurnDv, double LeaveDv)? way = null;
        foreach (V3 to in new[] { turned, -turned })
        {
            double turn = slow * (to - n).Length;
            if (turn < best && Single(b, p, to, rp, ra, leave) is var after && turn + after < best)
                (way, best) = ((to, turn, after), turn + after);
        }
        return way;
    }

    /// <summary>The burn that <see cref="Burn"/> prices, on an orbit held about a body: where, and what it adds. After the turn at apoapsis when that is cheaper.</summary>
    /// <param name="leave">Against the body, km/s, common frame.</param>
    public static CraftBurn? Place(PlanBody b, HeldOrbit held, V3 leave, double t, int stop)
    {
        if (b.Craft || !held.HasPlane || !(b.Mu > 0.0) || !(leave.Length > 0.0))
            return null;
        double rp = b.Radius + held.Pe, ra = b.Radius + Math.Max(held.Ap, held.Pe);
        V3 n = Turned(b, held.ToPeriapsis, held.Normal, rp, ra, leave) is { } way ? way.Normal : held.Normal;
        (double dv, V3 r, V3 v, V3 w) = Best(b, held.ToPeriapsis, n, rp, ra, leave);
        return dv < 1e6 ? new CraftBurn(b.Name, stop, t, r, v, w - v) : null;
    }

    // One burn at the best place of the orbit.
    private static double Single(PlanBody b, V3 p, V3 n, double rp, double ra, V3 leave) => Best(b, p, n, rp, ra, leave).Dv;

    private static (double Dv, V3 R, V3 V, V3 After) Best(PlanBody b, V3 p, V3 n, double rp, double ra, V3 leave)
    {
        ra = Math.Max(ra, rp);
        double mu = b.Mu, e = (ra - rp) / (ra + rp), h = Math.Sqrt(mu * rp * (1.0 + e)), speed = Math.Sqrt(Math.Max(1e-6, b.FarSq(leave.Length))), low = b.Radius + b.EntryAlt;
        V3 u = leave.Unit(), q = V3.Cross(n, p);
        (V3 R, V3 V, V3 After) here = default;
        double At(double nu)
        {
            double c = Math.Cos(nu), s = Math.Sin(nu), r = h * h / mu / (1.0 + e * c), least = 1e9;
            V3 o = p * c + q * s, v = p * (-s * mu / h) + q * ((e + c) * mu / h);
            double open = 1.0 + V3.Dot(u, o);
            if (open < 1e-9)
                return least;
            double root = Math.Sqrt(mu / (r * open) + 0.25 * speed * speed);
            for (int side = -1; side <= 1; side += 2)
            {
                // The hyperbola through this place that goes out along the way asked for.
                double k = side * root;
                V3 w = u * (k + 0.5 * speed) + o * (k - 0.5 * speed);
                if (V3.Dot(w, o) < 0.0 && (V3.Cross(o * r, w) is var x) && V3.Dot(x, x) / mu is var pp && pp / (1.0 + Math.Sqrt(1.0 + pp * speed * speed / mu)) < low)
                    continue;
                if ((w - v).Length < least)
                    (least, here) = ((w - v).Length, (o * r, v, w));
            }
            return least;
        }
        double at = 0.0, best = double.PositiveInfinity, step = 2.0 * Math.PI / Samples;
        for (int i = 0; i < Samples; i++)
        {
            double x = At(i * step);
            if (x < best)
                (best, at) = (x, i * step);
        }
        // Golden section on both sides of the best sample.
        const double Share = 0.6180339887498949;
        double from = at - step, to = at + step, a = to - Share * (to - from), c1 = from + Share * (to - from), fa = At(a), fc = At(c1);
        for (int i = 0; i < 14; i++)
        {
            if (fa < fc)
            {
                (to, c1, fc) = (c1, a, fa);
                a = to - Share * (to - from);
                fa = At(a);
            }
            else
            {
                (from, a, fa) = (a, c1, fc);
                c1 = from + Share * (to - from);
                fc = At(c1);
            }
        }
        double least1 = At(best <= Math.Min(fa, fc) ? at : fa < fc ? a : c1);
        return (1000.0 * least1, here.R, here.V, here.After);
    }

    /// <summary>The orbit after an arrival from which it is cheapest to go on, and what leaving it costs, m/s. The plane is free unless the event limits it: the one through both ways costs no turn.</summary>
    /// <param name="t">When the stay in the orbit begins.</param>
    public static (HeldOrbit Orbit, double Dv) After(PlanSystem system, PlanEvent e, V3 arrive, V3 leave, double t)
    {
        PlanBody b = system[e.Body];
        (double pe, double ap) = OrbitAfter(system, e);
        if (b.Craft || !(b.Mu > 0.0))
            return (default, BurnFromOrbit(b, leave.Length, pe, ap));
        if (e.Then == Outcome.Craft)
        {
            V3 plane = system[e.Craft].Orbit.Normal, line = V3.Cross(plane, leave).Unit();
            return (default, Burn(b, line, plane, b.Radius + pe, b.Radius + ap, leave));
        }
        double into = ArrivalPe(b, e, arrive.Length);
        V3 both = V3.Cross(arrive.Unit(), leave.Unit());
        both = both.Length < 1e-6 ? b.FromBody(PlanLimits.Lowest(b.ToBody(arrive))) : both.Unit();
        (HeldOrbit Orbit, double Dv) best = (default, double.PositiveInfinity);
        for (int side = -1; side <= 1; side += 2)
        {
            HeldOrbit orbit = OrbitOfArrival(b, arrive, t, PlanLimits.Plane(b.ToBody(arrive), e, b.ToBody(both * side)).Normal, into, pe, ap);
            double dv = Burn(b, orbit.ToPeriapsis, orbit.Normal, b.Radius + pe, b.Radius + ap, leave);
            if (dv < best.Dv)
                best = (orbit, dv);
        }
        return best;
    }
}
