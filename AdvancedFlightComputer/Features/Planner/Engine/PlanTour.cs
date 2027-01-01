using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using static AdvancedFlightComputer.Planner.Engine.PlanCosts;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>The craft between two hops of a tour: free to start at any time, in an orbit about the centre, or past a moon with an arrival velocity.</summary>
/// <param name="Hyper">On the way in from the star, with this velocity far out. <paramref name="T"/> is when it would pass the planet.</param>
internal readonly record struct TourState(double T, bool Free, HeldOrbit? Orbit, V3? Arriving, V3? Hyper = null);

/// <summary>The burns that turn the orbit about the centre to the transfer: a raise at periapsis, revolutions to wait, and a turn at apoapsis.</summary>
internal sealed record Phasing(int Revs, double Ap, double Pe, double TrimDv, double PlaneDv, double TransferDv)
{
    public void CopyTo(PlanStop at)
    {
        at.Revs = Revs;
        at.PhaseAp = Ap;
        at.PhasePe = Pe;
        at.PhaseDv = TrimDv;
        at.PlaneDv = PlaneDv;
        at.TransferDv = TransferDv;
    }
}

internal sealed class Hop
{
    public required PlanLeg Leg;
    public double LeaveDv;
    /// <summary>What the way on from the last orbit costs, for the choice between tours. Another event pays it, m/s.</summary>
    public double LeaveOnDv;
    /// <summary>The burn on the leg, m/s.</summary>
    public double WayDv;
    public FlybyCost Flyby;
    public Phasing? Phasing;
    public ArrivalCost Arrival;
    public TourState After;
    /// <summary>When the way out from a moon passes the planet, days.</summary>
    public double PassesAt = double.NaN;
}

/// <summary>A tour that starts with a capture whose apoapsis altitude, km, and plane are free.</summary>
/// <param name="Roll">The roll of the plane when it is not free.</param>
/// <param name="Starts">Paths of the first coast to start from.</param>
internal sealed record TourEntry(Func<double, double, (TourState State, double Dv)> At, double Least, double Most, double? Roll, IReadOnlyList<double[]> Starts);

/// <param name="Start">The orbit the tour starts from.</param>
internal sealed record TourResult(string Failure, List<Hop> Hops, TourState End, TourState Start = default)
{
    /// <summary>What it costs with its penalties, for the choice between tours of the same events.</summary>
    public double Cost { get; init; }
    /// <summary>The numbers of the tour and its burns on the way, to start another one from.</summary>
    public TourWay? Way { get; init; }

    public static TourResult Fail(string why) => new(why, new(), default);
}

/// <summary>A tour as numbers: for each hop a wait, the days and a third one, and a burn on the way or null. The first wait counts from <paramref name="At"/>.</summary>
public sealed record TourWay(IReadOnlyList<string> Bodies, double At, double[] Numbers, PlanSeed?[] Burns)
{
    /// <summary>The cheapest one had a moon in the way, and this is another.</summary>
    internal bool Around { get; init; }
}

/// <summary>A climb from periapsis, or a fall to it, through a position in a plane, in a given time.</summary>
internal readonly record struct Apse(V3 Velocity, V3 ToPeriapsis, double PeSpeed, V3 PeVelocity)
{
    /// <param name="direction">1 climbs from periapsis to r, -1 falls from r to periapsis.</param>
    /// <param name="over">A longer time than the fall takes goes over the apoapsis first.</param>
    public static Apse? Of(V3 r, V3 normal, double rp, double days, double mu, int direction, bool over = false)
    {
        double d = r.Length;
        if (!(d > rp))
            return null;
        double Anomaly(double e) => Acos((rp * (1.0 + e) / d - 1.0) / e);
        double Time(double e) => TimeFromPeriapsis(e, rp, mu, Anomaly(e));
        double lo = (d - rp) / (d + rp) + 1e-9, hi = 60.0;
        bool up = over && days > Time(lo);
        if ((days > Time(lo) && !up) || days < Time(hi))
            return null;
        if (up)
        {
            // Most of a turn: the whole one without the climb.
            double Round(double e) => 2.0 * Math.PI * Math.Sqrt(Math.Pow(rp / (1.0 - e), 3.0) / mu) / DayS - Time(e);
            hi = 1.0 - 1e-4;
            if (days > Round(hi))
                return null;
            for (int i = 0; i < 46; i++)
            {
                double m = (lo + hi) / 2.0;
                if (Round(m) < days)
                    lo = m;
                else
                    hi = m;
            }
        }
        for (int i = 0; i < 46 && !up; i++)
        {
            double m = (lo + hi) / 2.0;
            if (Time(m) > days)
                lo = m;
            else
                hi = m;
        }
        double nu = Anomaly(lo) * (up ? -1.0 : 1.0), h = Math.Sqrt(mu * rp * (1.0 + lo));
        V3 u = r.Unit(), w = V3.Cross(normal, u);
        V3 toPe = u * Math.Cos(-direction * nu) + w * Math.Sin(-direction * nu);
        return new Apse(u * (direction * mu / h * lo * Math.Sin(nu)) + w * (h / d), toPe, h / rp, V3.Cross(normal, toPe) * (h / rp));
    }

    /// <summary>The way from a round orbit to a position in a plane in a given time, with a burn along the orbit: a climb from periapsis to a place outside of it, and a fall from apoapsis to one inside. The apse is the one it starts at.</summary>
    public static Apse? From(V3 r, V3 normal, double orbit, double days, double mu)
    {
        double d = r.Length;
        if (d > orbit)
            return Of(r, normal, orbit, days, mu, 1);
        if (!(d < orbit))
            return null;
        double Low(double e) => orbit * (1.0 - e) / (1.0 + e);
        double Anomaly(double e) => Acos((Low(e) * (1.0 + e) / d - 1.0) / e);
        // Half a turn less the part from the place to the periapsis. The rounder the fall, the longer it takes.
        double Time(double e) => Math.PI * Math.Sqrt(Math.Pow(orbit / (1.0 + e), 3.0) / mu) / DayS - TimeFromPeriapsis(e, Low(e), mu, Anomaly(e));
        double lo = (orbit - d) / (orbit + d) + 1e-9, hi = 0.9999;
        if (days > Time(lo) || days < Time(hi))
            return null;
        for (int i = 0; i < 46; i++)
        {
            double m = (lo + hi) / 2.0;
            if (Time(m) > days)
                lo = m;
            else
                hi = m;
        }
        double nu = Anomaly(lo), h = Math.Sqrt(mu * orbit * (1.0 - lo)), turn = Math.PI - nu;
        V3 u = r.Unit(), w = V3.Cross(normal, u), start = u * Math.Cos(turn) - w * Math.Sin(turn);
        return new Apse(u * (-mu / h * lo * Math.Sin(nu)) + w * (h / d), start, h / orbit, V3.Cross(normal, start) * (h / orbit));
    }
}

/// <summary>One burn from a long orbit straight to a moon, on the way in to a periapsis. The plan and the flight look for it in the same places.</summary>
internal static class InwardStart
{
    internal const int Starts = 14, Meetings = 24;

    /// <summary>The starts ahead of a periapsis, over a span of days, and the arrivals over a turn of the moon for each.</summary>
    public static IEnumerable<(double Start, double Arrive)> Tries(double periapsis, double span, PlanBody moon)
    {
        for (int i = 0; i < Starts; i++)
            for (int j = 0; j <= Meetings; j++)
                yield return (periapsis - span * Math.Pow(0.75, i), periapsis + moon.Period * ((double)j / Meetings - 0.5));
    }

    /// <summary>The transfer, or null. One that goes in first may not come lower than <paramref name="floor"/>, km.</summary>
    public static (V3 V1, V3 V2)? Transfer(V3 r, V3 v, V3 to, double days, double mu, V3? pole, int turns, double floor)
        => PlanSolver.Nearest(r, to, days, mu, v, pole, turns) is { } arc && (V3.Dot(r, arc.V1) > 0.0 || PlanNext.Shape(r, arc.V1, mu).Pe > floor) ? arc : null;
}

/// <summary>Coasts about one planet between its moons, its craft and an orbit about itself: a beam search over waits and flight times, then a downhill polish.</summary>
internal static class PlanTour
{
    /// <summary>What the search counts for each day outside the dates of an event at a moon, m/s.</summary>
    internal const double LateDv = 1e4;

    internal static double Radius(PlanBody body, PlanBody centre) => body == centre ? 0.0 : body.Orbit.SemiMajor;

    private static V3 Normal(PlanBody body) => body.Orbit.Normal;

    /// <summary>The plane of a return about the centre: through the moon, at the inclination asked for, on the side nearest to the plane of the moon.</summary>
    private static V3 ReturnPlane(PlanBody centre, PlanEvent e, V3 r, V3 normal)
    {
        return PlanLimits.HasPlane(e) ? centre.FromBody(PlanLimits.Plane(centre.ToBody(r), e, centre.ToBody(normal)).Normal) : normal;
    }

    /// <summary>From a moon straight to entry. The flight time sets the energy, the entry angle the arc from the moon to the site, and the site turns under it.</summary>
    private static ReturnEntry? Entry(PlanBody b, PlanEvent e, V3 r, V3 normal, double depart, double days, V3 fromStar)
    {
        double mu = b.Mu, re = b.Radius + b.EntryAlt, d = r.Length;
        EntryUse use = EntryUse.Of(b, e, Math.Sqrt(2.0 * mu * (1.0 / re - 1.0 / (d + re))));
        double rp0 = re * Math.Pow(Math.Cos(use.From * Deg), 2.0);
        if (Apse.Of(r, normal, rp0, days, mu, -1) is not { } z)
            return null;
        double energy = z.PeSpeed * z.PeSpeed / 2.0 - mu / rp0, speed = Math.Sqrt(2.0 * (energy + mu / re));
        V3 u = b.ToBody(r).Unit();

        (double G, double H, double P, double E, double Far, double Near, double T, V3 Site, double Arc, double Miss, bool Long)? At(double g)
        {
            double h = re * speed * Math.Cos(g * Deg), p = h * h / mu, ec = Math.Sqrt(Math.Max(0.0, 1.0 + 2.0 * energy * p / mu)), rp = p / (1.0 + ec), c = (p / d - 1.0) / ec;
            if (!(c >= -1.0))
                return null;
            double far = Math.Acos(Math.Min(1.0, c)), near = Acos((p / re - 1.0) / ec), t = depart + TimeFromPeriapsis(ec, rp, mu, far) - TimeFromPeriapsis(ec, rp, mu, near);
            V3 site = Direction(b.Spin(t) + e.Lon, e.Lat);
            double arc = (far - near) / Deg + use.Glide, away = Acos(V3.Dot(u, site)) / Deg, x = away - arc, y = 360.0 - away - arc;
            bool longWay = Math.Abs(y) < Math.Abs(x);
            return (g, h, p, ec, far, near, t, site, arc, longWay ? y : x, longWay);
        }

        var a = At(use.From);
        var c = At(use.To);
        if (a == null && c == null)
            return null;
        a ??= c;
        c ??= a;
        var o = Math.Abs(a!.Value.Miss) <= Math.Abs(c!.Value.Miss) ? a.Value : c.Value;
        if (a.Value.Miss * c.Value.Miss < 0.0 && a.Value.Long == c.Value.Long)
        {
            for (int i = 0; i < 14; i++)
            {
                if (At((a.Value.G + c.Value.G) / 2.0) is not { } k)
                    break;
                if (k.Miss * a.Value.Miss > 0.0)
                    a = k;
                else
                    c = k;
                o = k;
                if (Math.Abs(k.Miss) < 1e-4)
                    break;
            }
        }
        V3 w = V3.Cross(u, o.Site);
        if (w.Length < 1e-7)
            w = b.ToBody(normal);
        w = w.Unit();
        if (o.Long)
            w = -w;
        V3 across = V3.Cross(w, u), velocity = u * (-mu / o.H * o.E * Math.Sin(o.Far)) + across * (o.H / d), sun = b.ToBody(-fromStar).Unit();
        double lst = SolarTime(b, o.Site, sun), el = SunElevation(o.Site, sun), outside = LightViolation(e, lst, el), miss = Math.Abs(o.Miss), down = (o.Arc - use.Glide) * Deg;
        bool ok = miss < 0.005, fast = speed > e.EntryVMax || !use.Bears;
        var land = new Landing
        {
            Mode = LandingMode.Return, Angles = use, FromMoon = true, Arrival = u * -speed, Sun = sun, Ok = ok, TooFast = fast, EntrySpeed = speed, MissDeg = miss, IncDeg = Acos(w.Z) / Deg,
            Site = new SitePass(o.Site, lst, el, outside, o.G), Arc = new BodyArc(u, w, o.E, o.P, o.Far, o.Near, d),
        };
        return new ReturnEntry(o.T, b.FromBody(velocity), b.FromBody(u * Math.Cos(down) + across * Math.Sin(down)), re, land,
            (ok ? 0.0 : 2500.0 + 300.0 * miss) + (fast ? 6000.0 + 4000.0 * Math.Max(0.0, speed - e.EntryVMax) : 0.0) + LightPenalty(e, outside));
    }

    /// <summary>The most full turns that a leg to this event may make on the way.</summary>
    internal static int Turns(PlanEvent to, bool aboutStar) => to.MostTurns ?? (aboutStar ? 0 : UsualTurns);

    /// <summary>What a leg about a planet may make when the event does not say. More turns take weeks and save little.</summary>
    internal const int UsualTurns = 8;
    // What a way with turns has to save for each day it takes longer, m/s.
    internal const double TurnDayDv = 1.0;

    /// <summary>The pole that a transfer between two bodies goes round. Moons of a tilted planet do not go round the pole of the star.</summary>
    internal static V3 Pole(PlanBody centre, PlanBody from, PlanBody to) => (to == centre ? from : to).Orbit.Normal;

    // The orbits between the capture and the transfer: half a turn up from the old periapsis, and then turns of the raised orbit.
    private static PlanLead[] Lead(PlanBody b, HeldOrbit o, V3 normal, double pe, double ap, int revs, double depart)
    {
        double rise = Math.Min(0.5 * PeriodOf(b, o.Pe, ap), 0.9 * (depart - o.T)), top = b.Radius + ap;
        var up = new PlanLead(o.T, o.T + rise, o.ToPeriapsis, o.Normal, b.Radius + o.Pe, top, 0.0, Math.PI);
        return new[] { up, new PlanLead(o.T + rise, depart, o.ToPeriapsis, normal, b.Radius + pe, top, Math.PI, revs > 1 ? 4.0 * Math.PI : 2.0 * Math.PI) };
    }

    /// <summary>The transfer from a round orbit in a fixed plane to a place out of that plane: the burn is where the orbit and the transfer cost least together.</summary>
    /// <param name="low">The lowest periapsis for a transfer to a place inside of the orbit, km.</param>
    /// <param name="flat">The transfer in the plane of the place.</param>
    private static (V3 From, V3 Velocity, V3 There, double Dv)? OutOfPlane(V3 normal, double rp, double low, double speed, V3 r, double days, double mu, in Apse flat)
    {
        V3 u = r.Unit(), along = (u - normal * V3.Dot(u, normal)).Unit(), across = V3.Cross(normal, along);
        if (along.Length < 0.5)
            return null;
        double angle = Acos(V3.Dot(flat.ToPeriapsis, u)), cos = Math.Cos(angle) / Math.Max(1e-9, V3.Dot(u, along));
        if (Math.Abs(cos) < 1.0)
        {
            // From the periapsis of the transfer, which is the best start while the two planes are close.
            V3 p = along * cos - across * Math.Sqrt(1.0 - cos * cos), n = V3.Cross(p, u).Unit();
            if (V3.Dot(n, normal) > 0.9986 && Apse.From(r, n, rp, days, mu) is { } a)
                return (a.ToPeriapsis * rp, a.PeVelocity, a.Velocity, 1000.0 * (a.PeVelocity - V3.Cross(normal, p) * speed).Length);
        }
        (V3 From, V3 Velocity, V3 There, double Dv)? At(double back)
        {
            V3 p = along * Math.Cos(back) - across * Math.Sin(back);
            return Lambert(p * rp, r, days, mu, normal) is { } arc ? (p * rp, arc.V1, arc.V2, 1000.0 * (arc.V1 - V3.Cross(normal, p) * speed).Length) : null;
        }
        const int Samples = 16;
        double from = 0.45 * Math.PI, step = 0.9 * Math.PI / Samples, best = double.PositiveInfinity, at = from;
        for (int i = 0; i <= Samples; i++)
        {
            double dv = At(from + i * step)?.Dv ?? 1e9;
            if (dv < best)
                (best, at) = (dv, from + i * step);
        }
        (double x, _) = PlanNext.Golden(b => At(b)?.Dv ?? 1e9, at - step, at + step, 18);
        // The lower side can't be under the ground.
        return At(x) is { } way && (V3.Dot(way.From, way.Velocity) >= 0.0 || PlanNext.Shape(way.From, way.Velocity, mu).Pe > (r.Length < rp ? low : 0.995 * rp - 100.0)) ? way : null;
    }

    // Low down a craft is at any place of its orbit within hours. Higher up it takes days, and the transfer has to start from where the craft really is.
    internal static bool Slow(PlanBody b, HeldOrbit o, PlanBody to) => o.HasPlane && !to.Craft && PeriodOf(b, o.Pe, o.Ap) > 0.08 * to.Period;

    /// <summary>The third number of a hop that leaves a long orbit with one burn, wherever the craft is on it at that time.</summary>
    internal const double Straight = -1.0;

    /// <summary>One coast. <paramref name="wait"/> is in days, or in turns of an orbit that is not round. <paramref name="raise"/> is the periapsis altitude to leave from, <see cref="Straight"/>, or the full turns between two moons.</summary>
    /// <param name="seed">A burn on the way, for a leg to a moon or a craft.</param>
    internal static Hop? Fly(PlanSystem system, PlanBody b, PlanEvent e, PlanEvent f, bool first, TourState state, double wait, double days, double raise, TourExit? exit = null, PlanSeed? seed = null)
    {
        double mu = b.Mu, depart, leave, aside = 0.0, passes = double.NaN;
        PlanBody from = system[e.Body], to = system[f.Body];
        PlanLeg leg;
        FlybyCost flyby = default;
        Phasing? phasing = null;
        if (from == b && state.Hyper is { } far)
        {
            if (PlanHyperbola.Meet(b, to, state.T, far, raise < 0.0 ? -1 : 1) is not { } z)
                return null;
            leg = PlanHyperbola.In(b, z.T, z.R, z.V, to.Orbit.At(z.T).V);
            (depart, days, leave) = (leg.Depart, leg.Days, 0.0);
        }
        else if (from == b)
        {
            HeldOrbit o = state.Orbit!.Value;
            double rp = b.Radius + o.Pe;
            if (o.Round && Slow(b, o, to))
            {
                depart = state.T + wait;
                (V3 r1, V3 v1) = Coast(o.ToPeriapsis * rp, V3.Cross(o.Normal, o.ToPeriapsis) * SpeedAtPe(b, o.Pe, o.Ap), depart - o.T, mu);
                (V3 r, V3 v) = to.Orbit.At(depart + days);
                if (Lambert(r1, r, days, mu, Pole(b, from, to)) is not { } arc)
                    return null;
                leg = new PlanLeg { Depart = depart, Arrive = depart + days, From = r1, Velocity = arc.V1, To = r, Arriving = arc.V2 - v, Mu = mu };
                if (seed != null && !PlanSolver.Kick(leg, seed, V3.Zero, v, null, to, Pole(b, from, to)))
                    return null;
                if (leg.Sweep().Lowest < b.Radius + b.EntryAlt)
                    return null;
                leg.Leaving = null;
                leave = 1000.0 * (leg.Velocity - v1).Length;
            }
            else if (o.Round)
            {
                depart = state.T + wait;
                (V3 r, V3 v) = to.Orbit.At(depart + days);
                V3 normal = Normal(to);
                double speed = SpeedAtPe(b, o.Pe, o.Ap);
                V3 start, go, there;
                if (to.Craft && r.Length < 1.0005 * rp)
                {
                    // Down to a craft on a lower orbit, or on one just as high, over half a turn.
                    days = Hohmann(mu, r.Length, rp);
                    (r, v) = to.Orbit.At(depart + days);
                    double low = r.Length, gone = Math.Sqrt(2.0 * mu * (1.0 / rp - 1.0 / (rp + low)));
                    start = r.Unit() * -rp;
                    go = V3.Cross(normal, start.Unit()) * gone;
                    there = V3.Cross(normal, r.Unit()) * (gone * rp / low);
                    leave = 1000.0 * Math.Abs(speed - gone);
                }
                else
                {
                    if (Apse.From(r, normal, rp, days, mu) is not { } a)
                        return null;
                    // A fall that goes on through the planet is no way to a moon.
                    if (r.Length < rp && PlanNext.Shape(a.ToPeriapsis * rp, a.PeVelocity, mu).Pe < b.Radius + b.EntryAlt)
                        return null;
                    leave = 1000.0 * Math.Abs(a.PeSpeed - speed);
                    (start, go, there) = (a.ToPeriapsis * rp, a.PeVelocity, a.Velocity);
                }
                // The craft is in this plane, so it leaves from it.
                if (first && state.Free && o.HasPlane && !to.Craft)
                {
                    if (Apse.From(r, normal, rp, days, mu) is not { } a || OutOfPlane(o.Normal, rp, b.Radius + b.EntryAlt, speed, r, days, mu, a) is not { } way)
                        return null;
                    (start, go, there, leave) = way;
                }
                // Meeting a craft needs its plane. A moon is far out, where the turn costs little.
                if (to.Craft && o.HasPlane)
                {
                    double plane = 2000.0 * speed * (o.Normal - normal).Length / 2.0;
                    leave += plane;
                    phasing = new Phasing(0, o.Ap, o.Pe, 0.0, plane, leave - plane);
                }
                leg = new PlanLeg { From = start, Velocity = go, To = r, Arriving = there - v };
            }
            else if (raise == Straight)
            {
                double period = PeriodOf(b, o.Pe, o.Ap), into = (wait - Math.Floor(wait)) * period;
                depart = o.T + wait * period;
                (V3 r1, V3 v1) = Coast(o.ToPeriapsis * rp, V3.Cross(o.Normal, o.ToPeriapsis) * SpeedAtPe(b, o.Pe, o.Ap), into, mu);
                (V3 r, V3 v) = to.Orbit.At(depart + days);
                if (InwardStart.Transfer(r1, v1, r, days, mu, Pole(b, from, to), 0, 0.98 * rp) is not { } arc)
                    return null;
                leg = new PlanLeg { Depart = depart, Arrive = depart + days, From = r1, Velocity = arc.V1, To = r, Arriving = arc.V2 - v, Mu = mu };
                if (seed != null && !PlanSolver.Kick(leg, seed, V3.Zero, v, null, to, Pole(b, from, to)))
                    return null;
                leg.Leaving = null;
                leave = 1000.0 * (leg.Velocity - v1).Length;
                phasing = new Phasing(0, o.Ap, o.Pe, 0.0, 0.0, leave);
                leg.Lead = new[] { new PlanLead(o.T, depart, o.ToPeriapsis, o.Normal, rp, b.Radius + o.Ap, 0.0, PlanMath.Turn(Math.Atan2(V3.Dot(o.Normal, V3.Cross(o.ToPeriapsis, r1)), V3.Dot(o.ToPeriapsis, r1)), 2.0 * Math.PI)) };
            }
            else
            {
                double period = PeriodOf(b, o.Pe, o.Ap), speed0 = SpeedAtPe(b, o.Pe, o.Ap), speed = speed0, trim = 0.0, ap = o.Ap, pe = o.Pe, atAp = 0.0;
                int revs = (int)Math.Max(1.0, Math.Round(wait));
                bool waits = wait > 1e-9;
                depart = o.T + wait * period;
                if (waits)
                {
                    pe = Math.Max(o.Pe, raise);
                    double a = Math.Cbrt(Math.Pow(wait * period / revs * DayS / 2.0 / Math.PI, 2.0) * mu);
                    ap = 2.0 * a - 2.0 * b.Radius - pe;
                    if (ap < pe * 1.02 || ap + b.Radius > b.Hill)
                        return null;
                    double raised = SpeedAtPe(b, o.Pe, ap);
                    trim = 1000.0 * Math.Abs(raised - speed0);
                    atAp = raised * rp / (b.Radius + ap);
                    speed = SpeedAtPe(b, pe, ap);
                }
                double rq = b.Radius + pe, plane = 0.0;
                (V3 r, V3 v) = to.Orbit.At(depart + days);
                V3 r1 = o.ToPeriapsis * rq;
                if (Lambert(r1, r, days, mu, Pole(b, from, to)) is not { } arc)
                    return null;
                leg = new PlanLeg { Depart = depart, Arrive = depart + days, From = r1, Velocity = arc.V1, To = r, Arriving = arc.V2 - v, Mu = mu };
                if (seed != null && !PlanSolver.Kick(leg, seed, V3.Zero, v, null, to, Pole(b, from, to)))
                    return null;
                leg.Leaving = null;
                V3 normal = o.Normal;
                if (waits)
                {
                    normal = V3.Cross(o.ToPeriapsis, leg.Velocity).Unit();
                    double turn = Acos(V3.Dot(normal, o.Normal)), after = speed * rq / (b.Radius + ap);
                    plane = 1000.0 * Math.Sqrt(Math.Max(0.0, after * after + atAp * atAp - 2.0 * after * atAp * Math.Cos(turn)));
                }
                double transfer = 1000.0 * (leg.Velocity - V3.Cross(normal, o.ToPeriapsis) * speed).Length;
                leave = trim + plane + transfer;
                phasing = new Phasing(waits ? revs : 0, ap, pe, trim, plane, transfer);
                if (waits)
                    leg.Lead = Lead(b, o, normal, pe, ap, revs, depart);
            }
        }
        else
        {
            depart = state.T + wait;
            (V3 r, V3 v) = from.Orbit.At(depart);
            V3 normal = V3.Cross(r, v).Unit();
            if (to == b && exit is { } gate)
            {
                if (PlanHyperbola.Out(b, r, gate.Leave, raise < 0.0 ? -1 : 1) is not { } z)
                    return null;
                leg = PlanHyperbola.Out(b, depart, r, z.V, v);
                days = leg.Days;
                // The leg after it starts at the planet at its date. Too early or too late, the craft is off its place by as much as it flies in between.
                passes = depart - z.Days;
                aside = 1000.0 * gate.Leave.Length * Math.Abs(passes - gate.At) / Math.Max(1.0, gate.Days);
            }
            else if (to == b && f.Then == Outcome.Craft)
            {
                PlanBody craft = system[f.Craft];
                V3 target = craft.Orbit.Normal, u = r.Unit();
                double k = V3.Dot(u, target), rs = b.Radius + craft.CraftAlt;
                V3 plane = (target - u * k).Unit();
                if (Apse.Of(r, plane, rs, days, mu, -1) is not { } z)
                    return null;
                leg = new PlanLeg { From = r, Velocity = z.Velocity, Leaving = z.Velocity - v, To = z.ToPeriapsis * rs, PeSpeed = z.PeSpeed, ToPeriapsis = z.ToPeriapsis, Normal = target };
                double vc = Math.Sqrt(mu / rs), off = Asin(Math.Min(1.0, Math.Abs(k)));
                leg.Meet = new Meeting
                {
                    FromMoon = true, OffPlaneDeg = off / Deg, ToPeriapsis = z.ToPeriapsis, Normal = plane, ArriveSpeed = z.PeSpeed, Radius = rs,
                    Estimate = 1000.0 * (z.PeSpeed - vc) + 2000.0 * vc * Math.Sin(off / 2.0),
                };
            }
            else if (to == b && f.Then == Outcome.Ground && !f.FromOrbit)
            {
                if (Entry(b, f, r, normal, depart, days, b.Orbit.At(depart + days).R) is not { } z)
                    return null;
                days = z.T - depart;
                leg = new PlanLeg { From = r, Velocity = z.Velocity, Leaving = z.Velocity - v, To = z.Towards * z.Radius, ToPeriapsis = z.Towards, Normal = normal, Entry = z };
            }
            else if (to == b)
            {
                double rp = b.Radius + (f.Dips ? f.Dip : f.Pe);
                // The pass of a moon turns the plane as well.
                bool pass = e.Then == Outcome.PassOn;
                V3 plane = ReturnPlane(b, f, r, pass && raise != 0.0 ? normal * Math.Cos(raise) + V3.Cross(r.Unit(), normal) * Math.Sin(raise) : normal);
                if (Apse.Of(r, plane, rp, days, mu, -1, pass) is not { } z)
                    return null;
                double over = 2.0 / rp - z.PeSpeed * z.PeSpeed / mu;
                if (pass && V3.Dot(r, z.Velocity) > 0.0 && (over <= 0.0 || 2.0 / over - rp > b.Hill))
                    return null;
                leg = new PlanLeg { From = r, Velocity = z.Velocity, Leaving = z.Velocity - v, To = z.ToPeriapsis * rp, PeSpeed = z.PeSpeed, ToPeriapsis = z.ToPeriapsis, Normal = plane };
            }
            else
            {
                (V3 r2, V3 v2) = to.Orbit.At(depart + days);
                int turns = (int)Math.Round(raise);
                if (Lambert(r, r2, days, mu, Pole(b, from, to), turns) is not { } arc)
                    return null;
                leg = new PlanLeg { Depart = depart, Arrive = depart + days, From = r, Velocity = arc.V1, Leaving = arc.V1 - v, To = r2, Arriving = arc.V2 - v2, Mu = mu, Turns = turns };
                if (seed != null && !PlanSolver.Kick(leg, seed, v, v2, from, to, Pole(b, from, to)))
                    return null;
            }
            if (e.Then == Outcome.PassOn)
            {
                flyby = PlanCosts.Flyby(from, state.Arriving!.Value, leg.Leaving!.Value, e);
                leave = flyby.Dv;
            }
            else
            {
                (double pe, double ap) = OrbitAfter(system, e);
                leave = first && e.Parked is { } parked ? PlanLeave.Burn(from, parked.ToPeriapsis, parked.Normal, from.Radius + pe, from.Radius + ap, leg.Leaving!.Value) : BurnFromOrbit(from, leg.Leaving!.Value.Length, pe, ap);
            }
        }

        // A coast may not pass inside the planet.
        if (to != b && from != b && (leg.Turns != 0 || leg.Burn != null))
        {
            if (leg.Sweep().Lowest < b.Radius + b.EntryAlt * 0.2)
                return null;
        }
        else if (to != b && from != b && (V3.Dot(leg.From, leg.Velocity) < 0.0 || leg.To.Length < leg.From.Length))
        {
            V3 h = V3.Cross(leg.From, leg.Velocity), ev = V3.Cross(leg.Velocity, h) * (1.0 / mu) - leg.From.Unit();
            if (V3.Dot(h, h) / mu / (1.0 + ev.Length) < b.Radius + b.EntryAlt * 0.2)
                return null;
        }

        double t2 = depart + days;
        leg.Depart = depart;
        leg.Arrive = t2;
        leg.Centre = b;
        leg.Mu = mu;
        var after2 = new TourState(t2, false, null, leg.Arriving);
        ArrivalCost arrival = default;
        if (exit != null && to == b)
            arrival = new ArrivalCost { Penalty = aside };
        else if (leg.Entry is { } entry)
            arrival = new ArrivalCost { Land = entry.Land, Penalty = entry.Penalty };
        else if (leg.Meet is { } meet)
        {
            var orbit = new HeldOrbit(t2, leg.ToPeriapsis, leg.Normal, meet.Radius - b.Radius, meet.Radius - b.Radius);
            arrival = new ArrivalCost { Dv = meet.Estimate, Meet = meet, Orbit = orbit };
            after2 = after2 with { Orbit = orbit };
        }
        else if (to == b)
        {
            (double pe, double ap) = OrbitAfter(system, f);
            bool brakes = f.Dips;
            double speed = SpeedAtPe(b, brakes ? f.Dip : f.Pe, f.Ap), days2 = 0.0;
            arrival.Dv = 1000.0 * (brakes ? Math.Max(0.0, leg.PeSpeed - speed) : Math.Abs(leg.PeSpeed - speed));
            if (brakes)
            {
                (days2, double raiseDv) = Braking(b, f);
                arrival.CaptureDv = arrival.Dv;
                arrival.RaiseDv = raiseDv;
                arrival.BrakeDays = days2;
                arrival.Braked = true;
                arrival.Dv += raiseDv;
            }
            var orbit = new HeldOrbit(t2 + days2, leg.ToPeriapsis, leg.Normal, pe, ap);
            arrival.Orbit = orbit;
            after2 = after2 with { T = t2 + days2, Orbit = orbit };
            if (f.Then == Outcome.Ground)
                arrival.Land = new Landing { Mode = LandingMode.Orbit, FromMoon = true };
        }
        else if (f.Then != Outcome.PassOn)
            arrival = Arrive(system, f, t2, leg.Arriving!.Value, b.Orbit.At(t2).R);
        if (to == b && exit == null && PlanLimits.HasPlane(f) && leg.Normal != V3.Zero)
            arrival.Penalty += PlanLimits.Tilted(PlanLimits.Plane(b.ToBody(leg.From), f, b.ToBody(leg.Normal)).OffDeg);
        if (f.Limits[LimitOn.Time] is { } dates)
            arrival.Penalty += LateDv * dates.Off(t2);
        arrival.Penalty += flyby.Penalty + PlanLimits.Burnt(e, leave) + PlanLimits.Burnt(f, arrival.Dv);
        return new Hop { Leg = leg, WayDv = leg.Burn?.Dv ?? 0.0, LeaveDv = leave, Flyby = flyby, Phasing = phasing, Arrival = arrival, After = after2, PassesAt = passes };
    }

    public static TourResult Solve(PlanSystem system, PlanBody b, List<(int Index, PlanEvent Event)> events, TourState start, MissionPlan plan, double window, CancellationToken stop, TourEntry? entry = null, V3? leaving = null)
        => new Tour(system, b, events, plan, stop, entry) { Leaving = leaving }.Solve(start, window);
}

/// <summary>The coasts of one tour, with the numbers that are free in it: for each a wait, the days and a third one, whose meaning depends on the ends.</summary>
internal sealed class Tour
{
    private readonly PlanSystem _system;
    private readonly PlanBody _b;
    private readonly IReadOnlyList<(int Index, PlanEvent Event)> _events;
    private readonly TourEntry? _entry;
    private readonly CancellationToken _stop;
    private readonly double _dayDv;
    private readonly int _n, _o0;
    private readonly bool _coasts;
    /// <summary>The longest leg with turns on the way, days.</summary>
    private const double LongestTurns = 90.0;

    /// <summary>The velocity of the leg after the tour, when that leaves the last orbit about the planet.</summary>
    public V3? Leaving { get; init; }
    /// <summary>The first event is only the way in: the craft meets a moon straight from the star.</summary>
    public bool WayIn { get; init; }
    /// <summary>The last event is only the way out: the craft goes from a moon straight to the star.</summary>
    public bool WayOut { get; init; }

    public Tour(PlanSystem system, PlanBody b, IReadOnlyList<(int Index, PlanEvent Event)> events, MissionPlan plan, CancellationToken stop, TourEntry? entry = null)
    {
        (_system, _b, _events, _stop, _entry) = (system, b, events, stop, entry);
        _dayDv = plan.Aim == PlanAim.LeastTime ? 20.0 : 0.3;
        _n = events.Count - 1;
        _coasts = plan.UnderWay && At(0).Craft;
        // With a free capture its apoapsis and roll come first in a path.
        _o0 = entry == null ? 0 : 2;
    }

    /// <summary>The moon of the way in.</summary>
    public PlanBody Moon => At(1);

    private PlanBody At(int k) => _system[_events[k].Event.Body];

    private bool In(int k) => k == 0 && WayIn;

    private bool Out(int k) => k == _n - 1 && WayOut;

    // A pass before a hop to an orbit about the planet turns its plane freely.
    private bool Rolls(int k) => !Out(k) && At(k) != _b && _events[k].Event.Then == Outcome.PassOn && At(k + 1) == _b && _events[k + 1].Event.Then == Outcome.Orbit && !PlanLimits.HasPlane(_events[k + 1].Event);

    private static bool Straight(PlanEvent f) => f.Then == Outcome.Ground && !f.FromOrbit;

    // The flights that end inside the dates, and the ones that end on an edge.
    private static double[] Inside(double[] flights, Bound dates, double depart)
        => flights.Select(days => dates.Clamp(depart + days) - depart).Where(days => days > 0.0).Distinct().OrderBy(days => days).ToArray();

    private static double[] Spread(double from, double to, int count) => Enumerable.Range(0, count).Select(i => from + (to - from) * i / (count - 1)).ToArray();

    // On a few threads, without the wrapper of the errors.
    private void Spread(int count, Action<int> one)
    {
        try
        {
            Parallel.For(0, count, new ParallelOptions { MaxDegreeOfParallelism = 4 }, one);
        }
        catch (AggregateException e) when (e.InnerExceptions.Any(x => x is OperationCanceledException))
        {
            _stop.ThrowIfCancellationRequested();
            throw;
        }
    }

    private static double[] SpreadByRatio(double from, double to, int count) => Enumerable.Range(0, count).Select(i => from * Math.Pow(to / from, (double)i / (count - 1))).ToArray();

    /// <summary>
    /// Coasts to the periapsis of an orbit about the planet that a pass of a moon gives without a burn: for each side to pass the moon on, the altitudes that lead to that periapsis, or the nearest one.
    /// Each is the days of the coast and the turn of its plane about the moon's place.
    /// </summary>
    private List<(double Days, double Roll)> Ballistic(PlanBody moon, PlanEvent pass, PlanEvent f, TourState state)
    {
        const int Sides = 36, Heights = 14;
        (V3 r, V3 v) = moon.Orbit.At(state.T);
        V3 arrive = state.Arriving!.Value, x = arrive.Unit(), y = V3.Cross(x, Math.Abs(x.Z) < 0.9 ? new V3(0.0, 0.0, 1.0) : new V3(1.0, 0.0, 0.0)).Unit(), z = V3.Cross(x, y);
        double speed = arrive.Length, mu = _b.Mu, wanted = _b.Radius + (f.Dips ? f.Dip : f.Pe), least = moon.Radius + pass.MinAlt, most = Math.Max(least * 1.01, pass.Limits[LimitOn.Pe]?.Most is { } top ? moon.Radius + top : moon.Sphere > 0.0 ? moon.Sphere : 100.0 * moon.Radius);
        // In the air the speed after the pass is free, and the turn comes with it.
        EntryWindow? air = PlanAir.Passes(moon, pass) ? moon.Air!.For(pass.Ship!.Value) : null;
        if (air != null)
            (least, most) = (0.05 * speed, 0.98 * speed);
        V3 Out(double angle, double pe)
        {
            if (air != null)
            {
                AirWay way = air.Through(speed, pe);
                double by = 0.5 * (way.TurnLow + way.TurnHigh) * Deg;
                return v + (x * Math.Cos(by) + (y * Math.Cos(angle) + z * Math.Sin(angle)) * Math.Sin(by)) * pe;
            }
            double turn = 2.0 * Math.Asin(1.0 / (1.0 + pe * speed * speed / moon.Mu));
            return v + (x * Math.Cos(turn) + (y * Math.Cos(angle) + z * Math.Sin(angle)) * Math.Sin(turn)) * speed;
        }
        double Low(V3 w)
        {
            V3 h = V3.Cross(r, w);
            double p = V3.Dot(h, h) / mu;
            return p / (1.0 + Math.Sqrt(Math.Max(0.0, 1.0 + p * (V3.Dot(w, w) / mu - 2.0 / r.Length))));
        }
        var found = new List<(double, double)>();
        void Add(V3 w)
        {
            double a = 2.0 / r.Length - V3.Dot(w, w) / mu, rp = Low(w), e = Math.Abs(1.0 - rp * a);
            V3 h = V3.Cross(r, w);
            double t = TimeFromPeriapsis(e, rp, mu, Acos((V3.Dot(h, h) / mu / r.Length - 1.0) / e));
            if (V3.Dot(r, w) > 0.0)
            {
                if (a <= 0.0)
                    return;
                t = 2.0 * Math.PI * Math.Sqrt(1.0 / (a * a * a * mu)) / DayS - t;
            }
            V3 n = V3.Cross(r, v).Unit(), own = h.Unit();
            if (double.IsFinite(t))
                found.Add((t, Math.Atan2(V3.Dot(own, V3.Cross(r.Unit(), n)), V3.Dot(own, n))));
        }
        for (int i = 0; i < Sides; i++)
        {
            double angle = 2.0 * Math.PI * i / Sides, before = 0.0, off = 0.0, near = 0.0, miss = double.PositiveInfinity;
            bool hit = false;
            for (int j = 0; j < Heights; j++)
            {
                double pe = least * Math.Pow(most / least, (double)j / (Heights - 1)), now = Low(Out(angle, pe)) - wanted;
                if (j > 0 && now * off < 0.0)
                {
                    (double lo, double hi, double at) = (before, pe, off);
                    for (int q = 0; q < 30; q++)
                    {
                        double m = (lo + hi) / 2.0, d = Low(Out(angle, m)) - wanted;
                        if (d * at > 0.0)
                            lo = m;
                        else
                            hi = m;
                    }
                    Add(Out(angle, (lo + hi) / 2.0));
                    hit = true;
                }
                if (Math.Abs(now) < miss)
                    (near, miss) = (pe, Math.Abs(now));
                (before, off) = (pe, now);
            }
            if (!hit)
                Add(Out(angle, near));
        }
        return found;
    }

    /// <summary>The hop goes from a body straight to another one, so a burn on the way can help and the third number is its turns.</summary>
    private bool Between(int k) => At(k) != _b && At(k + 1) != _b;

    /// <summary>The hop ends at a moon or a craft on a transfer of its own, so it can have a burn on the way.</summary>
    private bool Burns(int k, TourState from) => At(k + 1) != _b && !In(k) && (Between(k) || from.Orbit is { Round: false });

    // Full turns to try: none, then both transfers of each count.
    private double[] TurnsOf(int k) => Between(k) ? Enumerable.Range(0, 2 * PlanTour.Turns(_events[k + 1].Event, false) + 1).Select(i => (i + 1) / 2 * (i % 2 == 0 ? -1.0 : 1.0)).ToArray() : new[] { 0.0 };

    private Hop? Fly(int k, TourState state, double wait, double days, double third, TourExit? exit, PlanSeed? seed = null)
    {
        Hop? hop = PlanTour.Fly(_system, _b, _events[k].Event, _events[k + 1].Event, k == 0, state, wait, days, third, Out(k) ? exit : null, seed);
        // The orbit at the end is worth more where the way on leaves it with a small burn.
        if (k == _n - 1 && hop != null && Leaving is { } on && hop.After.Orbit is { HasPlane: true } o)
            hop.LeaveOnDv = PlanLeave.Burn(_b, o.ToPeriapsis, o.Normal, _b.Radius + o.Pe, _b.Radius + o.Ap, on);
        return hop;
    }

    private (TourState State, double Dv)? Begin(TourState start, double[] g)
        => _entry == null ? (start, 0.0) : g[0] >= _entry.Least && g[0] <= _entry.Most ? _entry.At(g[0], g[1]) : null;

    /// <summary>Ways through the tour from a grid, the best first. Each holds three numbers for every hop.</summary>
    /// <param name="keep">How many ways to return.</param>
    /// <param name="turns">The most full turns on the way that it tries.</param>
    public (string Failure, List<double[]> Ways) Search(TourState start, double window, TourExit? exit = null, int keep = 10, int turns = 0)
    {
        PlanBody b = _b;
        if (_entry != null)
            start = _entry.At(_entry.Most, _entry.Roll ?? 0.0).State;
        double arrivalPeriod = start.Orbit is { Round: false } held ? PeriodOf(b, held.Pe, held.Ap) : 0.0;
        var beam = new List<(TourState State, double Cost, double[] Path)>();
        if (_entry == null)
            beam.Add((start, 0.0, Array.Empty<double>()));
        else
        {
            foreach (double ap in SpreadByRatio(_entry.Least, _entry.Most, 7))
            {
                (TourState state, double dv) = _entry.At(ap, _entry.Roll ?? 0.0);
                beam.Add((state, dv, new[] { ap, _entry.Roll ?? 0.0 }));
            }
        }
        for (int k = 0; k < _n; k++)
        {
            PlanEvent e = _events[k].Event, f = _events[k + 1].Event;
            PlanBody from = At(k), to = At(k + 1);
            double moonPeriod = (to == b ? from : to).Period;
            var found = new List<(TourState State, double Cost, double[] Path)>();
            // Dates asked for need the whole grid.
            bool seeded = k == 0 && _entry != null && f.Limits[LimitOn.Time] == null && _entry.Starts.Count > 0;
            if (seeded)
            {
                foreach (double[] path in _entry!.Starts)
                {
                    _stop.ThrowIfCancellationRequested();
                    (TourState state, double dv) = _entry.At(path[0], path[1]);
                    if (Fly(k, state, path[2], path[3], path[4], exit) is { } hop)
                        found.Add((hop.After, dv + Price(hop, state), path));
                }
            }
            // The stop that the craft has to leave in time for the way out.
            double due = exit is { } gate && _events.Skip(k + 1).Take(_n - k - 1).All(x => !x.Event.Stops) ? gate.At : double.NaN;
            int width = seeded ? 0 : to.Craft && k > 0 ? 6 : to == b && Straight(f) ? 14 : beam.Count;
            var nodes = beam.Take(width).ToArray();
            var parts = new List<(TourState State, double Cost, double[] Path)>[nodes.Length];
            // The nodes do not touch each other, and their order stays.
            void One(int index)
            {
                var node = nodes[index];
                var found = parts[index] = new();
                _stop.ThrowIfCancellationRequested();
                TourState state = node.State;
                if (state.Arriving != null && from != b && e.Then == Outcome.PassOn && to == b && f.Then == Outcome.Orbit && !Out(k))
                {
                    foreach ((double days, double roll) in Ballistic(from, e, f, state))
                    {
                        double third = Rolls(k) ? roll : 0.0, on = f.Limits[LimitOn.Time] is { } at ? at.Clamp(state.T + days) - state.T : days;
                        if (on > 0.01 && Fly(k, state, 0.0, on, third, exit) is { } hop)
                            found.Add((hop.After, node.Cost + Price(hop, state), node.Path.Concat(new[] { 0.0, on, third }).ToArray()));
                    }
                    return;
                }
                double[] waits, flights, thirds = { 0.0 };
                if (In(k))
                    (waits, flights, thirds) = (new[] { 0.0 }, new[] { 1.0 }, new[] { -1.0, 1.0 });
                else if (from == b)
                {
                    HeldOrbit o = state.Orbit!.Value;
                    double h = Hohmann(b.Mu, b.Radius + o.Pe, PlanTour.Radius(to, b));
                    if (o.Round)
                    {
                        bool free = k == 0 && start.Free;
                        double least = free ? 0.0 : e.Stay, span = free ? window : Math.Max(2.0 * moonPeriod, 3.0);
                        if (!double.IsNaN(due))
                            (least, span) = (Math.Max(least, due - h - 0.8 * moonPeriod - state.T), Math.Max(1.6 * moonPeriod, 2.0));
                        bool slow = PlanTour.Slow(b, o, to);
                        waits = Waits(e, free, state.T, least, span, slow ? (int)Math.Clamp(24.0 * span / Math.Min(PeriodOf(b, o.Pe, o.Ap), moonPeriod), 120.0, 1200.0) : 120);
                        flights = slow ? Spread(h * 0.4, h * 1.6, 25) : Spread(h * 0.45, h * 0.999, 12);
                    }
                    else
                    {
                        bool free = k == 0 && start.Free;
                        double period = PeriodOf(b, o.Pe, o.Ap), least = Math.Max(0.0, (state.T + e.Stay - o.T) / period), latest = Math.Max(least, (state.T + (e.Limits[LimitOn.Stay]?.Most ?? double.PositiveInfinity) - o.T) / period);
                        int rounds = 3;
                        if (!double.IsNaN(due))
                        {
                            least = Math.Max(least, (due - h - 0.8 * moonPeriod - o.T) / period);
                            rounds = (int)Math.Clamp(Math.Ceiling(1.6 * moonPeriod / period) + 1.0, 3.0, 14.0);
                        }
                        var list = new List<double>();
                        if (least < 1e-6)
                            list.Add(0.0);
                        thirds = e.TourPe is { } pe ? new[] { pe } : new[] { 0.0, 0.35, 0.65, 0.85, 0.95 }.Select(x => x * (PlanTour.Radius(to, b) - b.Radius)).ToArray();
                        int m = (int)Math.Max(1.0, Math.Ceiling(least - 0.3));
                        if (free)
                        {
                            // The craft can go round for as long as the window lasts. Whole turns need no other orbit to wait in.
                            foreach (double days in Waits(e, true, o.T, 0.0, window, (int)Math.Clamp(window / period, 2.0, 60.0)))
                                list.Add(e.Hold != null ? days / period : Math.Round(days / period));
                            list = list.Distinct().ToList();
                            rounds = 0;
                        }
                        for (int q = 0; q < rounds; q++, m++)
                        {
                            double s = Math.Min(0.4 * m, 0.55 * moonPeriod / period);
                            for (int i = 0; i < 16; i++)
                            {
                                double x = m + s * (i / 7.5 - 1.0);
                                if (x >= least && x <= latest)
                                    list.Add(x);
                            }
                        }
                        if (double.IsFinite(latest))
                            list.Add(latest);
                        // Or with one burn on the way in, where the periapsis stays.
                        if (!free && e.TourPe == null && o.HasPlane && !to.Craft)
                        {
                            for (int turn = (int)Math.Ceiling(least + 1e-9), last = turn + Math.Max(rounds - 1, 0); turn <= last; turn++)
                            {
                                foreach ((double start1, double arrive) in InwardStart.Tries(o.T + turn * period, 0.5 * period, to))
                                {
                                    double wait = (start1 - o.T) / period, days = arrive - start1;
                                    if (wait >= least && wait <= latest && days > 0.01 && !(f.Limits[LimitOn.Time] is { } asked && asked.Off(arrive) > 0.0) && Fly(k, state, wait, days, PlanTour.Straight, exit) is { } hop)
                                        found.Add((hop.After, node.Cost + Price(hop, state), node.Path.Concat(new[] { wait, days, PlanTour.Straight }).ToArray()));
                                }
                            }
                        }
                        waits = list.ToArray();
                        flights = SpreadByRatio(0.12 * h, Math.Max(1.8 * h, Math.Min(period * 1.02, 60.0)), to.Craft ? 60 : 170);
                    }
                }
                else
                {
                    bool flyby = e.Then == Outcome.PassOn, free = k == 0 && start.Free;
                    double least = free ? 0.0 : e.Stay, span = Math.Max(1.2 * from.Period, Math.Min(1.2 * moonPeriod, 20.0));
                    // Moons on tilted orbits have good dates far apart, so a free start looks at the whole window.
                    if (free && window > 0.0)
                        span = Math.Max(span, window);
                    if (!double.IsNaN(due))
                        (least, span) = (Math.Max(least, due - 0.7 * from.Period - state.T), 1.4 * from.Period);
                    waits = flyby ? new[] { 0.0 } : Waits(e, free, state.T, least, span, free && double.IsNaN(due) ? (int)Math.Clamp(3.0 * span, 40.0, 480.0) : 40);
                    if (turns > 0)
                        thirds = TurnsOf(k).Where(n => Math.Abs(n) <= turns).ToArray();
                    if (Out(k))
                        (flights, thirds) = (new[] { 1.0 }, new[] { -1.0, 1.0 });
                    else if (to == b && Straight(f))
                    {
                        double h = Hohmann(b.Mu, b.Radius, PlanTour.Radius(from, b));
                        flights = Spread(h * 0.4, h * 0.999, (int)Math.Max(16.0, Math.Min(90.0, Math.Round(h * 0.6 * 24.0))));
                    }
                    else if (to == b)
                    {
                        double h = Hohmann(b.Mu, b.Radius + (f.Then == Outcome.Craft ? _system[f.Craft].CraftAlt : f.Pe), PlanTour.Radius(from, b));
                        flights = Spread(h * 0.4, h * 0.999, 14);
                    }
                    else
                    {
                        double h = Hohmann(b.Mu, PlanTour.Radius(from, b), PlanTour.Radius(to, b));
                        double most = from == to ? 1.9 * moonPeriod : Math.Max(2.5 * h, Math.Min(flyby ? arrivalPeriod : 0.0, 45.0));
                        // Turns on the way take turns of the moons.
                        int count = (thirds.Length - 1) / 2;
                        double far = count > 0 ? Math.Min((count + 1.5) * Math.Max(from.Period, to.Period), LongestTurns) : 0.0;
                        flights = SpreadByRatio(0.12 * h, most, flyby ? 320 : 70);
                        if (far > most)
                            flights = flights.Concat(Spread(most, far, (int)Math.Clamp(24.0 * (far - most) / Math.Min(from.Period, to.Period), 8.0, flyby ? 260.0 : 60.0)).Skip(1)).ToArray();
                    }
                }

                foreach (double third in thirds)
                {
                    foreach (double wait in waits)
                    {
                        if (from == b && !In(k) && third != 0.0 && wait == 0.0)
                            continue;
                        double depart = from == b && state.Orbit is { Round: false } o ? o.T + wait * PeriodOf(b, o.Pe, o.Ap) : state.T + wait;
                        double[] times = f.Limits[LimitOn.Time] is { } dates && !In(k) && !Out(k) ? Inside(flights, dates, depart) : flights;
                        var row = new (TourState State, double Cost)?[times.Length];
                        for (int i = 0; i < times.Length; i++)
                        {
                            if (times[i] > 0.01 && Fly(k, state, wait, times[i], third, exit) is { } hop)
                                row[i] = (hop.After, node.Cost + Price(hop, state));
                        }
                        for (int i = 0; i < row.Length; i++)
                        {
                            if (row[i] is not { } r)
                                continue;
                            bool dip = !(i > 0 && row[i - 1]?.Cost < r.Cost) && !(i + 1 < row.Length && row[i + 1]?.Cost < r.Cost);
                            if (!dip && !(k < _n - 1 && i % 6 == 0))
                                continue;
                            var path = new double[node.Path.Length + 3];
                            node.Path.CopyTo(path, 0);
                            path[^3] = wait;
                            path[^2] = times[i];
                            path[^1] = third;
                            found.Add((r.State, r.Cost, path));
                        }
                    }
                }
            }
            if (nodes.Length > 8)
                Spread(nodes.Length, One);
            else
                for (int i = 0; i < nodes.Length; i++)
                    One(i);
            foreach (var part in parts)
                found.AddRange(part);
            var kept = new List<(TourState State, double Cost, double[] Path)>();
            double gap = 0.03 * moonPeriod;
            foreach (var o in found.OrderBy(o => o.Cost))
            {
                if (kept.All(z => Math.Abs(z.State.T - o.State.T) > gap) && !(_clear && Strays(start, o.Path, exit)))
                    kept.Add(o);
                if (kept.Count >= (k == _n - 1 ? keep : 90))
                    break;
            }
            if (kept.Count == 0)
                return ("NO TRANSFER E" + (_events[k].Index + 1) + " TO E" + (_events[k + 1].Index + 1), new());
            beam = kept;
        }
        return ("", beam.Select(x => x.Path).ToList());
    }

    // The waits to try before a coast, inside the dates asked for at the start or the longest stay.
    private static double[] Waits(PlanEvent e, bool free, double at, double least, double span, int count)
    {
        if (free && e.Hold is { } hold)
            return new[] { Math.Max(0.0, hold - at) };
        Bound days = free ? e.Limits[LimitOn.Time] is { } dates ? new Bound(dates.Least - at, dates.Most - at) : default : new Bound(null, e.Limits[LimitOn.Stay]?.Most);
        double from = Math.Max(least, days.Least ?? least), to = Math.Max(from, Math.Min(from + span, days.Most ?? double.PositiveInfinity));
        return to > from ? Spread(from, to, count) : new[] { from };
    }

    // Too early or too late at the start, or too long at a stop, m/s.
    private double Overstays(int k, TourState state, double depart)
    {
        PlanEvent e = _events[k].Event;
        if (k == 0 && state.Free)
            return e.Limits[LimitOn.Time] is { } dates && e.Hold == null ? PlanTour.LateDv * dates.Off(depart) : 0.0;
        return !In(k) && e.Stops && e.Limits[LimitOn.Stay]?.Most is { } most ? PlanTour.LateDv * Math.Max(0.0, depart - state.T - most) : 0.0;
    }

    private double Price(Hop hop, TourState before) => hop.LeaveOnDv + hop.LeaveDv + hop.WayDv + hop.Arrival.Dv + hop.Arrival.Penalty + _dayDv * (hop.Leg.Arrive - before.T);

    /// <summary>The tour with these numbers and what it costs with its penalties, or null when it can't be flown.</summary>
    public (List<Hop> Hops, TourState End, double Cost)? Run(TourState start, double[] g, TourExit? exit = null, PlanSeed?[]? burns = null)
    {
        if (Begin(start, g) is not { } from)
            return null;
        (TourState state, double cost) = from;
        var hops = new List<Hop>(_n);
        for (int k = 0; k < _n; k++)
        {
            PlanEvent e = _events[k].Event;
            double wait = g[_o0 + 3 * k], days = g[_o0 + 3 * k + 1];
            if (!(days > 0.0))
                return null;
            double least = In(k) || (e.Then == Outcome.PassOn && At(k) != _b) ? 0.0
                : At(k) == _b && state.Orbit is { Round: false } o ? Math.Max(0.0, (state.T + e.Stay - o.T) / PeriodOf(_b, o.Pe, o.Ap))
                : k == 0 && start.Free ? 0.0 : e.Stay;
            if (wait < least - 1e-9 || Fly(k, state, wait, days, g[_o0 + 3 * k + 2], exit, burns?[k]) is not { } hop)
                return null;
            cost += hop.LeaveOnDv + hop.LeaveDv + hop.WayDv + hop.Arrival.Dv + hop.Arrival.Penalty + Overstays(k, state, hop.Leg.Depart);
            hops.Add(hop);
            state = hop.After;
        }
        cost += _dayDv * (state.T - start.T);
        // The look for moons takes longer than the rest, and a way that costs too much does not need it.
        return _clear && cost < _worth && hops.Where((h, k) => Strays(k, h, Wide)).Any() ? null : (hops, state, cost);
    }

    /// <summary>Holds the flights before dates asked for. It changes the numbers in place.</summary>
    public double[] Pin(TourState start, double[] g, TourExit? exit = null, PlanSeed?[]? burns = null)
    {
        if (_events.All(e => e.Event.Limits[LimitOn.Time] == null))
            return g;
        if (Begin(start, g) is not { } from)
            return g;
        TourState state = from.State;
        for (int k = 0; k < _n; k++)
        {
            double depart = At(k) == _b && state.Orbit is { Round: false } o ? o.T + g[_o0 + 3 * k] * PeriodOf(_b, o.Pe, o.Ap) : state.T + g[_o0 + 3 * k];
            if (_events[k + 1].Event.Limits[LimitOn.Time] is { } dates && !In(k) && !Out(k))
                g[_o0 + 3 * k + 1] = dates.Clamp(depart + g[_o0 + 3 * k + 1]) - depart;
            if (!(g[_o0 + 3 * k + 1] > 0.0) || Fly(k, state, g[_o0 + 3 * k], g[_o0 + 3 * k + 1], g[_o0 + 3 * k + 2], exit, burns?[k]) is not { } hop)
                return g;
            state = hop.After;
        }
        return g;
    }

    /// <summary>Which numbers of a way are free, with the size of a first step for each.</summary>
    public List<(int Index, Func<double, double> Step)> Open(double[] way)
    {
        static double Usual(double v) => Math.Max(0.002, Math.Abs(v)) * (v > 4000.0 ? 4.0 : 1.0);
        static double Turn(double v) => 10.0;
        var open = new List<(int, Func<double, double>)>();
        if (_entry != null)
        {
            open.Add((0, Usual));
            if (_entry.Roll == null)
                open.Add((1, Turn));
        }
        for (int k = 0; k < _n; k++)
        {
            PlanEvent e = _events[k].Event;
            if (In(k))
                continue;
            if (!(e.Then == Outcome.PassOn && At(k) != _b) && !(k == 0 && e.Hold != null))
                open.Add((_o0 + 3 * k, Usual));
            if (Out(k))
                continue;
            if (_events[k + 1].Event.Hold == null)
                open.Add((_o0 + 3 * k + 1, Usual));
            if (At(k) == _b ? e.TourPe == null && way[_o0 + 3 * k + 2] != PlanTour.Straight : Rolls(k))
                open.Add((_o0 + 3 * k + 2, At(k) == _b ? Usual : Turn));
        }
        return open;
    }

    /// <summary>The numbers of a way moved downhill.</summary>
    public double[] Settle(TourState start, double[] way, TourExit? exit, IEnumerable<double> steps, PlanSeed?[]? burns = null)
    {
        List<(int Index, Func<double, double> Step)> open = Open(way);
        if (open.Count == 0)
            return way;
        double[] Whole(double[] x)
        {
            var g = (double[])way.Clone();
            for (int i = 0; i < open.Count; i++)
                g[open[i].Index] = x[i];
            return Pin(start, g, exit, burns);
        }
        double[] at = open.Select(o => way[o.Index]).ToArray();
        foreach (double s in steps)
            at = Minimise(at, at.Select((v, i) => open[i].Step(v) * s).ToArray(), x => Run(start, Whole(x), exit, burns)?.Cost ?? 1e8, open.Count * 110, 0.05);
        return Whole(at);
    }

    /// <summary>Only ways without a moon in the way that the plan does not name there.</summary>
    private bool _clear;
    private double _worth = double.PositiveInfinity;
    // A craft that is a little off its coast has to stay clear as well.
    private const double Wide = 1.1;

    // The hop comes into the sphere of influence of another moon. The coast that a craft is on already can't be another one.
    private bool Strays(int k, Hop hop, double wide = 1.0) => !(k == 0 && _coasts) && PlanStray.Of(_system, hop.Leg, At(k), At(k + 1), wide) != null;

    // The same for the last hop of a path.
    private bool Strays(TourState start, double[] path, TourExit? exit)
    {
        if (Begin(start, path) is not { } from)
            return true;
        TourState state = from.State;
        Hop? hop = null;
        int hops = (path.Length - _o0) / 3;
        for (int k = 0; k < hops; k++)
        {
            int at = _o0 + 3 * k;
            if ((hop = Fly(k, state, path[at], path[at + 1], path[at + 2], exit)) == null)
                return true;
            state = hop.After;
        }
        return hop != null && Strays(hops - 1, hop, Wide);
    }

    /// <summary>The cheapest tour from a start that holds still. One that comes into the sphere of influence of a moon between its stops can't be flown, so it counts only when no other is found.</summary>
    public TourResult Solve(TourState start, double window, TourExit? exit = null)
    {
        TourResult? found = Known is { Around: true } ? null : Cheapest(start, window, exit);
        if (found != null && !found.Hops.Where((h, k) => Strays(k, h)).Any())
            return found;
        (_clear, _worth) = (true, double.PositiveInfinity);
        TourResult other = Cheapest(start, window, exit);
        (_clear, _worth) = (false, double.PositiveInfinity);
        return other.Failure.Length == 0 ? other with { Way = other.Way! with { Around = true } } : found ?? Cheapest(start, window, exit);
    }

    private TourResult Cheapest(TourState start, double window, TourExit? exit)
    {
        (string failure, List<double[]> ways) = Search(start, window, exit);
        ways = ways.Take(9).ToList();
        int plain = ways.Count;
        // With turns there are so many ways that the direct ones have no room in the same search.
        // Neither have the ones with a single turn among those with many.
        int turns = Enumerable.Range(0, _n).Where(k => !Out(k) && !In(k)).Select(k => TurnsOf(k).Length / 2).DefaultIfEmpty(0).Max();
        foreach (int most in new[] { 1, turns }.Where(n => n > 0 && n <= turns).Distinct())
        {
            if (Search(start, window, exit, turns: most) is { Failure: "" } more)
                (failure, ways) = ("", ways.Concat(more.Ways.Take(9)).ToList());
        }
        if (failure.Length > 0)
            return TourResult.Fail(failure);
        (List<Hop> Hops, TourState End, double Cost)? best = null;
        double[] way = Array.Empty<double>();
        double Days((List<Hop> Hops, TourState End, double Cost) q) => q.Hops[^1].Leg.Arrive - q.Hops[0].Leg.Depart;
        for (int i = 0; i < ways.Count; i++)
        {
            _stop.ThrowIfCancellationRequested();
            double[] whole = Settle(start, ways[i], exit, new[] { 0.012, 0.002 });
            // Turns have to earn the days they take.
            if (Run(start, whole, exit) is { } q && (best == null || q.Cost + (i < plain ? 0.0 : PlanTour.TurnDayDv * Math.Max(0.0, Days(q) - Days(best.Value))) < best.Value.Cost))
                (best, way) = (q, whole);
        }
        // A tour known before stands when the search finds nothing cheaper.
        PlanSeed?[] burns = new PlanSeed?[_n];
        // The start that a clearly cheaper one took the place of. It can still lead to the cheaper burns on the way.
        ((List<Hop> Hops, TourState End, double Cost) Run, double[] Way)? other = null;
        if (Known is { } known && Fit(start, known) is { } old)
        {
            double[] whole = Settle(start, old, exit, new[] { 0.012, 0.002 }, known.Burns);
            if (Run(start, whole, exit, known.Burns) is { } q && (best == null || q.Cost < best.Value.Cost))
            {
                if (best is { } found && known.Burns.All(burn => burn == null) && q.Cost < found.Cost - PlanSolver.LeastSaving)
                    other = (found, way);
                (best, way, burns) = (q, whole, known.Burns);
            }
        }
        // The way downhill can stop early, so another start from its end takes wider steps.
        if (best is { } stopped && burns.All(burn => burn == null))
        {
            double[] wider = Settle(start, way, exit, new[] { 0.03, 0.002 });
            if (Run(start, wider, exit) is { } q && q.Cost < stopped.Cost - PlanSolver.LeastSaving)
            {
                other ??= (stopped, way);
                (best, way) = (q, wider);
            }
        }
        if (best is { } first && How is { } how)
        {
            (best, way, burns) = Refine(start, first, way, burns, exit, how);
            if (other is { } second && Refine(start, second.Run, second.Way, new PlanSeed?[_n], exit, how) is var less && less.Run.Cost < best.Value.Cost)
                (best, way, burns) = less;
        }
        return best is { } result ? Result(start, result, way, burns) : TourResult.Fail("NO CONVERGENCE");
    }

    /// <summary>A tour like this one to start from as well.</summary>
    public TourWay? Known { get; init; }
    /// <summary>Also looks for burns on the way, or null.</summary>
    public PlanRefine? How { get; init; }

    private TourResult Result(TourState start, (List<Hop> Hops, TourState End, double Cost) run, double[] way, PlanSeed?[] burns)
    {
        TourState state = Begin(start, way)!.Value.State;
        return new TourResult("", run.Hops, run.End, state) { Cost = run.Cost, Way = new TourWay(_events.Select(e => e.Event.Body).ToArray(), start.T, way, burns) };
    }

    /// <summary>What the whole tour costs by the dates of the first leg, with the later dates held.</summary>
    public PlanChart? Chart(TourState start, TourWay way, double window)
    {
        const int Count = 90, MostTurns = 3;
        if (!start.Free || start.Orbit is { Round: false } || _entry != null || _events[0].Event.Hold != null && _events[1].Event.Hold != null)
            return null;
        PlanBody from = At(0), to = At(1), moon = to == _b ? from : to;
        double[] g = way.Numbers;
        double low = _b.Radius + (from == _b ? _events[0].Event.Pe : to == _b ? _events[1].Event.Pe : 0.0), h = from != _b && to != _b ? Hohmann(_b.Mu, PlanTour.Radius(from, _b), PlanTour.Radius(to, _b)) : Hohmann(_b.Mu, low, PlanTour.Radius(moon, _b));
        double least = Math.Min(0.3 * h, 0.8 * g[1]), most = Math.Max(Between(0) ? 2.5 * h : h, 1.2 * g[1]), span = Math.Max(window, 1.02 * g[0]), t0 = start.T + least, t1 = start.T + span + most;
        double[] thirds = TurnsOf(0).Where(n => Math.Abs(n) <= MostTurns).Append(g[2]).Distinct().ToArray();
        double[] arrives = new double[_n];
        if (Run(start, g, null, way.Burns) is not { } best)
            return null;
        for (int k = 0; k < _n; k++)
            arrives[k] = best.Hops[k].Leg.Arrive;
        var cells = new float[Count * Count];
        Array.Fill(cells, PlanChart.None);
        Spread(Count, i =>
        {
            _stop.ThrowIfCancellationRequested();
            for (int j = 0; j < Count; j++)
            {
                double wait = span * i / (Count - 1), arrive = t0 + (t1 - t0) * j / (Count - 1), days = arrive - start.T - wait;
                if (!(days > 0.5 * least) || days > most)
                    continue;
                var x = (double[])g.Clone();
                (x[0], x[1]) = (wait, days);
                if (_n > 1 && best.Hops[0].After.Orbit == null)
                {
                    // The leg after it still arrives at its date.
                    PlanEvent e = _events[1].Event;
                    double next = arrives[1] - arrive - (e.Then == Outcome.PassOn ? 0.0 : Math.Max(e.Stay, best.Hops[1].Leg.Depart - arrive));
                    if (!(next > 0.0))
                        continue;
                    (x[3], x[4]) = (e.Then == Outcome.PassOn ? 0.0 : Math.Max(e.Stay, best.Hops[1].Leg.Depart - arrive), next);
                }
                foreach (double third in thirds)
                {
                    x[2] = third;
                    if (Run(start, x) is { } run)
                        cells[i * Count + j] = Math.Min(cells[i * Count + j], (float)run.Cost);
                }
            }
        });
        return new PlanChart(start.T, start.T + span, t0, t1, Count, Count, cells);
    }

    // The numbers of a known tour for this start, or null when it is another tour.
    private double[]? Fit(TourState start, TourWay known)
    {
        if (known.Numbers.Length != _o0 + 3 * _n || !known.Bodies.SequenceEqual(_events.Select(e => e.Event.Body)))
            return null;
        // Fewer turns can be allowed by now.
        for (int k = 0; k < _n; k++)
        {
            if (Between(k) && Math.Abs(known.Numbers[_o0 + 3 * k + 2]) > PlanTour.Turns(_events[k + 1].Event, false))
                return null;
        }
        var g = (double[])known.Numbers.Clone();
        // The wait counts from the start, which has moved.
        if (start.Free && _o0 == 0)
            g[0] = Math.Max(0.0, g[0] + known.At - start.T);
        return g;
    }

    /// <summary>Looks for a cheaper tour with up to one burn on each leg to a moon or a craft.</summary>
    private ((List<Hop> Hops, TourState End, double Cost) Run, double[] Way, PlanSeed?[] Burns) Refine(TourState start, (List<Hop> Hops, TourState End, double Cost) known, double[] way, PlanSeed?[] burns, TourExit? exit, PlanRefine how)
    {
        TourState from = Begin(start, way)!.Value.State;
        var legs = new List<int>();
        for (int k = 0; k < _n; k++)
        {
            if (Burns(k, k == 0 ? from : known.Hops[k - 1].After))
                legs.Add(k);
        }
        List<(int Index, Func<double, double> Step)> open = Open(way);
        if (legs.Count == 0)
            return (known, way, burns);
        _worth = known.Cost;
        // One step of the evolution is about a day in a year of the moons.
        double[] unit = open.Select(o => 0.003 * o.Step(way[o.Index])).ToArray();
        (double[] Way, PlanSeed?[] Burns) Read(double[] moves, PlanSeed?[] seeds)
        {
            var g = (double[])way.Clone();
            for (int i = 0; i < open.Count; i++)
                g[open[i].Index] += moves[i] * unit[i];
            var all = new PlanSeed?[_n];
            for (int i = 0; i < legs.Count; i++)
                all[legs[i]] = seeds[i];
            return (Pin(start, g, exit, all), all);
        }
        var problem = new PlanSolver.BurnProblem(open.Count, legs.Count, (moves, seeds) => Read(moves, seeds) is var r && Run(start, r.Way, exit, r.Burns) is { } q ? q.Cost : 1e8, legs.Select(k => burns[k]).ToArray());
        (double[] moves, PlanSeed?[] seeds, double cost) = PlanSolver.Evolve(Enumerable.Repeat(problem, Math.Max(1, how.Islands)).ToArray(), _stop);
        if (!(cost < known.Cost - PlanSolver.LeastSaving))
            return (known, way, burns);
        var end = Read(moves, seeds);
        return Run(start, end.Way, exit, end.Burns) is { } better ? (better, end.Way, end.Burns) : (known, way, burns);
    }
}
