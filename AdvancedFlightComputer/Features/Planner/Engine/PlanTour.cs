using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using static AdvancedFlightComputer.Planner.Engine.PlanCosts;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>The craft between two hops of a tour: free to start at any time, in an orbit about the centre, or past a moon with an arrival velocity.</summary>
internal readonly record struct TourState(double T, bool Free, HeldOrbit? Orbit, V3? Arriving);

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
    public FlybyCost Flyby;
    public Phasing? Phasing;
    public ArrivalCost Arrival;
    public TourState After;
}

/// <summary>A tour that starts with a capture whose apoapsis altitude, km, and plane are free.</summary>
/// <param name="Roll">The roll of the plane when it is not free.</param>
/// <param name="Starts">Paths of the first coast to start from.</param>
internal sealed record TourEntry(Func<double, double, (TourState State, double Dv)> At, double Least, double Most, double? Roll, IReadOnlyList<double[]> Starts);

/// <param name="Start">The orbit the tour starts from, and what the capture into it costs when the solver picked it.</param>
internal sealed record TourResult(string Failure, List<Hop> Hops, TourState End, TourState Start = default, double EntryDv = 0.0)
{
    public static TourResult Fail(string why) => new(why, new(), default);
}

/// <summary>A climb from periapsis, or a fall to it, through a position in a plane, in a given time.</summary>
internal readonly record struct Apse(V3 Velocity, V3 ToPeriapsis, double PeSpeed, V3 PeVelocity)
{
    /// <param name="direction">1 climbs from periapsis to r, -1 falls from r to periapsis.</param>
    public static Apse? Of(V3 r, V3 normal, double rp, double days, double mu, int direction)
    {
        double d = r.Length;
        if (!(d > rp))
            return null;
        double Anomaly(double e) => Acos((rp * (1.0 + e) / d - 1.0) / e);
        double Time(double e) => TimeFromPeriapsis(e, rp, mu, Anomaly(e));
        double lo = (d - rp) / (d + rp) + 1e-9, hi = 60.0;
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
        double nu = Anomaly(lo), h = Math.Sqrt(mu * rp * (1.0 + lo));
        V3 u = r.Unit(), w = V3.Cross(normal, u);
        V3 toPe = u * Math.Cos(-direction * nu) + w * Math.Sin(-direction * nu);
        return new Apse(u * (direction * mu / h * lo * Math.Sin(nu)) + w * (h / d), toPe, h / rp, V3.Cross(normal, toPe) * (h / rp));
    }
}

/// <summary>Coasts about one planet between its moons, its craft and an orbit about itself: a beam search over waits and flight times, then a downhill polish.</summary>
internal static class PlanTour
{
    /// <summary>What the search counts for each day outside the dates of an event at a moon, m/s.</summary>
    internal const double LateDv = 1e4;

    private static double Radius(PlanBody body, PlanBody centre) => body == centre ? 0.0 : body.Orbit.SemiMajor;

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

    /// <summary>One coast. <paramref name="wait"/> is in days, or in turns of an orbit that is not round. <paramref name="raise"/> is the periapsis altitude to leave from.</summary>
    private static Hop? Fly(PlanSystem system, PlanBody b, PlanEvent e, PlanEvent f, bool first, TourState state, double wait, double days, double raise)
    {
        double mu = b.Mu, depart, leave;
        PlanBody from = system[e.Body], to = system[f.Body];
        PlanLeg leg;
        FlybyCost flyby = default;
        Phasing? phasing = null;
        if (from == b)
        {
            HeldOrbit o = state.Orbit!.Value;
            double rp = b.Radius + o.Pe;
            if (o.Round)
            {
                depart = state.T + wait;
                (V3 r, V3 v) = to.Orbit.At(depart + days);
                V3 normal = Normal(to);
                if (Apse.Of(r, normal, rp, days, mu, 1) is not { } a)
                    return null;
                double speed = SpeedAtPe(b, o.Pe, o.Ap);
                leave = 1000.0 * Math.Abs(a.PeSpeed - speed);
                // Meeting a craft needs its plane. A moon is far out, where the turn costs little.
                if (to.Craft && o.HasPlane && (!first || !state.Free))
                {
                    double plane = 2000.0 * speed * (o.Normal - normal).Length / 2.0;
                    leave += plane;
                    phasing = new Phasing(0, o.Ap, o.Pe, 0.0, plane, leave - plane);
                }
                leg = new PlanLeg { From = a.ToPeriapsis * rp, Velocity = a.PeVelocity, To = r, Arriving = a.Velocity - v };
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
                if (Lambert(r1, r, days, mu) is not { } arc)
                    return null;
                V3 normal = o.Normal;
                if (waits)
                {
                    normal = V3.Cross(o.ToPeriapsis, arc.V1).Unit();
                    double turn = Acos(V3.Dot(normal, o.Normal)), after = speed * rq / (b.Radius + ap);
                    plane = 1000.0 * Math.Sqrt(Math.Max(0.0, after * after + atAp * atAp - 2.0 * after * atAp * Math.Cos(turn)));
                }
                double transfer = 1000.0 * (arc.V1 - V3.Cross(normal, o.ToPeriapsis) * speed).Length;
                leave = trim + plane + transfer;
                phasing = new Phasing(waits ? revs : 0, ap, pe, trim, plane, transfer);
                leg = new PlanLeg { From = r1, Velocity = arc.V1, To = r, Arriving = arc.V2 - v };
            }
        }
        else
        {
            depart = state.T + wait;
            (V3 r, V3 v) = from.Orbit.At(depart);
            V3 normal = V3.Cross(r, v).Unit();
            if (to == b && f.Then == Outcome.Craft)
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
                double rp = b.Radius + (f.Lowers ? f.Dip : f.Pe);
                V3 plane = ReturnPlane(b, f, r, normal);
                if (Apse.Of(r, plane, rp, days, mu, -1) is not { } z)
                    return null;
                leg = new PlanLeg { From = r, Velocity = z.Velocity, Leaving = z.Velocity - v, To = z.ToPeriapsis * rp, PeSpeed = z.PeSpeed, ToPeriapsis = z.ToPeriapsis, Normal = plane };
            }
            else
            {
                (V3 r2, V3 v2) = to.Orbit.At(depart + days);
                if (Lambert(r, r2, days, mu) is not { } arc)
                    return null;
                leg = new PlanLeg { From = r, Velocity = arc.V1, Leaving = arc.V1 - v, To = r2, Arriving = arc.V2 - v2 };
            }
            if (e.Then == Outcome.PassOn)
            {
                flyby = PlanCosts.Flyby(from, state.Arriving!.Value, leg.Leaving!.Value, e);
                leave = flyby.Dv;
            }
            else
            {
                (double pe, double ap) = OrbitAfter(system, e);
                leave = BurnFromOrbit(from, leg.Leaving!.Value.Length, pe, ap);
            }
        }

        // A coast may not pass inside the planet.
        if (to != b && from != b && (V3.Dot(leg.From, leg.Velocity) < 0.0 || leg.To.Length < leg.From.Length))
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
        if (leg.Entry is { } entry)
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
            bool brakes = f.Lowers;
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
        if (to == b && PlanLimits.HasPlane(f) && leg.Normal != V3.Zero)
            arrival.Penalty += PlanLimits.Tilted(PlanLimits.Plane(b.ToBody(leg.From), f, b.ToBody(leg.Normal)).OffDeg);
        if (f.Limits[LimitOn.Time] is { } dates)
            arrival.Penalty += LateDv * dates.Off(t2);
        arrival.Penalty += flyby.Penalty + PlanLimits.Burnt(e, leave) + PlanLimits.Burnt(f, arrival.Dv);
        return new Hop { Leg = leg, LeaveDv = leave, Flyby = flyby, Phasing = phasing, Arrival = arrival, After = after2 };
    }

    // The flights that end inside the dates, and the ones that end on an edge.
    private static double[] Inside(double[] flights, Bound dates, double depart)
        => flights.Select(days => dates.Clamp(depart + days) - depart).Where(days => days > 0.0).Distinct().OrderBy(days => days).ToArray();

    private static double[] Spread(double from, double to, int count) => Enumerable.Range(0, count).Select(i => from + (to - from) * i / (count - 1)).ToArray();

    private static double[] SpreadByRatio(double from, double to, int count) => Enumerable.Range(0, count).Select(i => from * Math.Pow(to / from, (double)i / (count - 1))).ToArray();

    public static TourResult Solve(PlanSystem system, PlanBody b, List<(int Index, PlanEvent Event)> events, TourState start, MissionPlan plan, double window, CancellationToken stop, TourEntry? entry = null, V3? leaving = null)
    {
        int n = events.Count - 1;
        Hop? Fly(PlanSystem system, PlanBody b, PlanEvent e, PlanEvent f, bool first, TourState state, double wait, double days, double raise, bool ends = false)
        {
            Hop? hop = PlanTour.Fly(system, b, e, f, first, state, wait, days, raise);
            // The orbit at the end is worth more where the way on leaves it with a small burn.
            if (ends && hop != null && leaving is { } on && hop.After.Orbit is { HasPlane: true } o)
                hop.LeaveOnDv = PlanLeave.Burn(b, o.ToPeriapsis, o.Normal, b.Radius + o.Pe, b.Radius + o.Ap, on);
            return hop;
        }
        double dayDv = plan.Aim == PlanAim.LeastTime ? 20.0 : 0.3;
        PlanBody At(int k) => system[events[k].Event.Body];
        bool Straight(PlanEvent f) => f.Then == Outcome.Ground && !f.FromOrbit;
        // With a free capture its apoapsis and roll come first in a path.
        int o0 = entry == null ? 0 : 2;
        if (entry != null)
            start = entry.At(entry.Most, entry.Roll ?? 0.0).State;
        (TourState State, double Dv)? Begin(double[] g) => entry == null ? (start, 0.0) : g[0] >= entry.Least && g[0] <= entry.Most ? entry.At(g[0], g[1]) : null;
        double arrivalPeriod = start.Orbit is { Round: false } held ? PeriodOf(b, held.Pe, held.Ap) : 0.0;

        var beam = new List<(TourState State, double Cost, double[] Path)>();
        if (entry == null)
            beam.Add((start, 0.0, Array.Empty<double>()));
        else
        {
            foreach (double ap in SpreadByRatio(entry.Least, entry.Most, 7))
            {
                (TourState state, double dv) = entry.At(ap, entry.Roll ?? 0.0);
                beam.Add((state, dv, new[] { ap, entry.Roll ?? 0.0 }));
            }
        }
        for (int k = 0; k < n; k++)
        {
            PlanEvent e = events[k].Event, f = events[k + 1].Event;
            PlanBody from = At(k), to = At(k + 1);
            double moonPeriod = (to == b ? from : to).Period;
            var found = new List<(TourState State, double Cost, double[] Path)>();
            // Dates asked for need the whole grid.
            bool seeded = k == 0 && entry != null && f.Limits[LimitOn.Time] == null && entry.Starts.Count > 0;
            if (seeded)
            {
                foreach (double[] path in entry!.Starts)
                {
                    stop.ThrowIfCancellationRequested();
                    (TourState state, double dv) = entry.At(path[0], path[1]);
                    if (Fly(system, b, e, f, true, state, path[2], path[3], path[4]) is { } hop)
                        found.Add((hop.After, dv + hop.LeaveDv + hop.Arrival.Dv + hop.Arrival.Penalty + dayDv * (hop.Leg.Arrive - state.T), path));
                }
            }
            int width = seeded ? 0 : to.Craft && k > 0 ? 6 : to == b && Straight(f) ? 14 : beam.Count;
            foreach (var node in beam.Take(width))
            {
                stop.ThrowIfCancellationRequested();
                TourState state = node.State;
                double[] waits, flights, raises = { 0.0 };
                if (from == b)
                {
                    HeldOrbit o = state.Orbit!.Value;
                    double h = Hohmann(b.Mu, b.Radius + o.Pe, Radius(to, b));
                    if (o.Round)
                    {
                        bool free = k == 0 && start.Free;
                        double least = free ? 0.0 : e.Stay, span = free ? window : Math.Max(2.0 * moonPeriod, 3.0);
                        waits = free && e.Hold is { } at ? new[] { Math.Max(0.0, at - state.T) } : Spread(least, least + span, 120);
                        flights = Spread(h * 0.45, h * 0.999, 12);
                    }
                    else
                    {
                        double period = PeriodOf(b, o.Pe, o.Ap), least = Math.Max(0.0, (state.T + e.Stay - o.T) / period);
                        var list = new List<double>();
                        if (least < 1e-6)
                            list.Add(0.0);
                        raises = e.TourPe is { } pe ? new[] { pe } : new[] { 0.0, 0.35, 0.65, 0.85, 0.95 }.Select(x => x * (Radius(to, b) - b.Radius)).ToArray();
                        int m = (int)Math.Max(1.0, Math.Ceiling(least - 0.3));
                        for (int q = 0; q < 3; q++, m++)
                        {
                            double s = Math.Min(0.4 * m, 0.55 * moonPeriod / period);
                            for (int i = 0; i < 16; i++)
                            {
                                double x = m + s * (i / 7.5 - 1.0);
                                if (x >= least)
                                    list.Add(x);
                            }
                        }
                        waits = list.ToArray();
                        flights = SpreadByRatio(0.12 * h, Math.Max(1.8 * h, Math.Min(period * 1.02, 60.0)), to.Craft ? 60 : 170);
                    }
                }
                else
                {
                    bool flyby = e.Then == Outcome.PassOn;
                    waits = flyby ? new[] { 0.0 } : k == 0 && start.Free && e.Hold is { } at ? new[] { Math.Max(0.0, at - state.T) }
                        : Spread(k == 0 && start.Free ? 0.0 : e.Stay, (k == 0 && start.Free ? 0.0 : e.Stay) + Math.Max(1.2 * from.Period, Math.Min(1.2 * moonPeriod, 20.0)), 40);
                    if (to == b && Straight(f))
                    {
                        double h = Hohmann(b.Mu, b.Radius, Radius(from, b));
                        flights = Spread(h * 0.4, h * 0.999, (int)Math.Max(16.0, Math.Min(90.0, Math.Round(h * 0.6 * 24.0))));
                    }
                    else if (to == b)
                    {
                        double h = Hohmann(b.Mu, b.Radius + (f.Then == Outcome.Craft ? system[f.Craft].CraftAlt : f.Pe), Radius(from, b));
                        flights = Spread(h * 0.4, h * 0.999, 14);
                    }
                    else
                    {
                        double h = Hohmann(b.Mu, Radius(from, b), Radius(to, b));
                        flights = SpreadByRatio(0.12 * h, from == to ? 1.9 * moonPeriod : Math.Max(2.5 * h, Math.Min(flyby ? arrivalPeriod : 0.0, 45.0)), flyby ? 320 : 70);
                    }
                }

                foreach (double raise in raises)
                {
                    foreach (double wait in waits)
                    {
                        if (raise != 0.0 && wait == 0.0)
                            continue;
                        double depart = from == b && !state.Orbit!.Value.Round ? state.Orbit.Value.T + wait * PeriodOf(b, state.Orbit.Value.Pe, state.Orbit.Value.Ap) : state.T + wait;
                        double[] times = f.Limits[LimitOn.Time] is { } dates ? Inside(flights, dates, depart) : flights;
                        var row = new (TourState State, double Cost)?[times.Length];
                        for (int i = 0; i < times.Length; i++)
                        {
                            if (times[i] > 0.01 && Fly(system, b, e, f, k == 0, state, wait, times[i], raise, k == n - 1) is { } hop)
                                row[i] = (hop.After, node.Cost + hop.LeaveOnDv + hop.LeaveDv + hop.Arrival.Dv + hop.Arrival.Penalty + dayDv * (hop.Leg.Arrive - state.T));
                        }
                        for (int i = 0; i < row.Length; i++)
                        {
                            if (row[i] is not { } r)
                                continue;
                            bool dip = !(i > 0 && row[i - 1]?.Cost < r.Cost) && !(i + 1 < row.Length && row[i + 1]?.Cost < r.Cost);
                            if (!dip && !(k < n - 1 && i % 6 == 0))
                                continue;
                            var path = new double[node.Path.Length + 3];
                            node.Path.CopyTo(path, 0);
                            path[^3] = wait;
                            path[^2] = times[i];
                            path[^1] = raise;
                            found.Add((r.State, r.Cost, path));
                        }
                    }
                }
            }
            var kept = new List<(TourState State, double Cost, double[] Path)>();
            double gap = 0.03 * moonPeriod;
            foreach (var o in found.OrderBy(o => o.Cost))
            {
                if (kept.All(z => Math.Abs(z.State.T - o.State.T) > gap))
                    kept.Add(o);
                if (kept.Count >= (k == n - 1 ? 10 : 90))
                    break;
            }
            if (kept.Count == 0)
                return TourResult.Fail("NO TRANSFER E" + (events[k].Index + 1) + " TO E" + (events[k + 1].Index + 1));
            beam = kept;
        }

        (List<Hop> Hops, TourState End, double Cost)? Run(double[] g)
        {
            if (Begin(g) is not { } from)
                return null;
            (TourState state, double cost) = from;
            var hops = new List<Hop>(n);
            for (int k = 0; k < n; k++)
            {
                PlanEvent e = events[k].Event;
                double wait = g[o0 + 3 * k], days = g[o0 + 3 * k + 1];
                if (!(days > 0.0))
                    return null;
                double least = e.Then == Outcome.PassOn && At(k) != b ? 0.0
                    : At(k) == b && state.Orbit is { Round: false } o ? Math.Max(0.0, (state.T + e.Stay - o.T) / PeriodOf(b, o.Pe, o.Ap))
                    : k == 0 && start.Free ? 0.0 : e.Stay;
                if (wait < least - 1e-9 || Fly(system, b, e, events[k + 1].Event, k == 0, state, wait, days, g[o0 + 3 * k + 2], k == n - 1) is not { } hop)
                    return null;
                cost += hop.LeaveOnDv + hop.LeaveDv + hop.Arrival.Dv + hop.Arrival.Penalty;
                hops.Add(hop);
                state = hop.After;
            }
            return (hops, state, cost + dayDv * (state.T - start.T));
        }

        // Dates asked for hold the flight before them.
        double[] Pin(double[] g)
        {
            if (events.All(e => e.Event.Limits[LimitOn.Time] == null))
                return g;
            if (Begin(g) is not { } from)
                return g;
            TourState state = from.State;
            for (int k = 0; k < n; k++)
            {
                double depart = At(k) == b && state.Orbit is { Round: false } o ? o.T + g[o0 + 3 * k] * PeriodOf(b, o.Pe, o.Ap) : state.T + g[o0 + 3 * k];
                if (events[k + 1].Event.Limits[LimitOn.Time] is { } dates)
                    g[o0 + 3 * k + 1] = dates.Clamp(depart + g[o0 + 3 * k + 1]) - depart;
                if (!(g[o0 + 3 * k + 1] > 0.0) || Fly(system, b, events[k].Event, events[k + 1].Event, k == 0, state, g[o0 + 3 * k], g[o0 + 3 * k + 1], g[o0 + 3 * k + 2]) is not { } hop)
                    return g;
                state = hop.After;
            }
            return g;
        }

        var open = new List<int>();
        if (entry != null)
        {
            open.Add(0);
            if (entry.Roll == null)
                open.Add(1);
        }
        for (int k = 0; k < n; k++)
        {
            PlanEvent e = events[k].Event;
            if (!(e.Then == Outcome.PassOn && At(k) != b) && !(k == 0 && e.Hold != null))
                open.Add(o0 + 3 * k);
            if (events[k + 1].Event.Hold == null)
                open.Add(o0 + 3 * k + 1);
            if (At(k) == b && e.TourPe == null)
                open.Add(o0 + 3 * k + 2);
        }
        (List<Hop> Hops, TourState End, double Cost)? best = null;
        double[] way = Array.Empty<double>();
        foreach (var z in beam.Take(9))
        {
            stop.ThrowIfCancellationRequested();
            double[] Whole(double[] x)
            {
                var g = (double[])z.Path.Clone();
                for (int i = 0; i < open.Count; i++)
                    g[open[i]] = x[i];
                return Pin(g);
            }
            double[] at = open.Select(i => z.Path[i]).ToArray();
            foreach (double s in new[] { 0.012, 0.002 })
                at = Minimise(at, at.Select((v, i) => entry != null && open[i] == 1 ? 10.0 * s : Math.Max(0.002, Math.Abs(v)) * s * (v > 4000.0 ? 4.0 : 1.0)).ToArray(), x => Run(Whole(x))?.Cost ?? 1e8, open.Count * 110, 0.05);
            double[] whole = Whole(at);
            if (Run(whole) is { } q && (best == null || q.Cost < best.Value.Cost))
                (best, way) = (q, whole);
        }
        return best is { } result && Begin(way) is { } began ? new TourResult("", result.Hops, result.End, began.State, began.Dv) : TourResult.Fail("NO CONVERGENCE");
    }
}
