using System;
using System.Collections.Generic;
using System.Linq;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>An orbit held about a parent: the time at periapsis, and its direction and normal in the common frame, which are zero while the orbit can lie in any plane.</summary>
public readonly record struct HeldOrbit(double T, V3 ToPeriapsis, V3 Normal, double Pe, double Ap)
{
    public bool HasPlane => Normal != V3.Zero;

    /// <summary>Near enough to a circle to leave from any point.</summary>
    public bool Round => Ap - Pe < 0.05 * (Pe + 1000.0);

    /// <summary>The same orbit, with the first time at periapsis from a time on.</summary>
    public HeldOrbit From(PlanBody b, double t)
    {
        double period = PlanCosts.PeriodOf(b, Pe, Ap);
        return this with { T = T + period * Math.Ceiling((t - T) / period - 1e-9) };
    }
}

/// <summary>A conic seen from the body, for the picture: u to the far end, w the normal, and the true anomalies of the far and the near end, rad.</summary>
public sealed record BodyArc(V3 U, V3 W, double E, double P, double FarAnomaly, double NearAnomaly, double Far);

public enum LandingMode { Direct, Orbit, Return }

/// <summary>A place on the ground or at the entry interface, in the body frame, with its local solar time, sun elevation and flight path angle.</summary>
public sealed record SitePass(V3 P, double Lst, double SunEl, double Violation, double Fpa = 0.0, double RingAngle = 0.0);

/// <summary>One orbit that passes over the site in time.</summary>
public sealed record PassOption
{
    public required V3 P { get; init; }
    public double Lst { get; init; }
    public double SunEl { get; init; }
    public double Violation { get; init; }
    /// <summary>Days after capture.</summary>
    public double After { get; init; }
    /// <summary>The arrival moves by this many days, paid for as a correction long before.</summary>
    public double Shift { get; init; }
    public double ShiftDv { get; init; }
    public double IncDeg { get; init; }
    public V3 Normal { get; init; }
    /// <summary>The angle from periapsis to the site, rad.</summary>
    public double Angle { get; init; }
    public double DeorbitDv { get; init; }
    public double BrakeDv { get; init; }
    public double Fpa { get; init; }
    public double FromRadius { get; init; }
    public double ToRadius { get; init; }
    public bool Circular { get; init; }
    public int Rev { get; init; }
    public double Cost { get; init; }

    public double Dv => DeorbitDv + BrakeDv + ShiftDv;
}

/// <summary>A later pass of the same orbit, with how far it misses the site.</summary>
public readonly record struct LaterPass(double After, double OffKm, double Lst, double SunEl);

public sealed record SiteOrbit(PassOption Pass, V3 ToPeriapsis, double Period, double E, double Pe, double Ap, double CaptureAt, double PassAt, double DeorbitAt,
    IReadOnlyList<PassOption> Options, IReadOnlyList<LaterPass> Later);

public sealed record Landing
{
    /// <summary>The arrival velocity in the body frame.</summary>
    public V3 Arrival { get; init; }
    public V3 Sun { get; init; }
    public LandingMode Mode { get; init; }
    /// <summary>It comes back from a moon of the body.</summary>
    public bool FromMoon { get; init; }
    public bool Ok { get; init; } = true;
    public bool NoPass { get; init; }
    public bool TooFast { get; init; }
    public double Penalty { get; init; }
    public double Dv { get; init; }
    public double CaptureDv { get; init; }
    public double DeorbitDv { get; init; }
    public double BrakeDv { get; init; }
    public double Shift { get; init; }
    public double ShiftDv { get; init; }
    public double IncDeg { get; init; }
    public double EntrySpeed { get; init; }
    /// <summary>The flight path angle that would reach the site, or 0.</summary>
    public double FpaNeeded { get; init; }
    /// <summary>The angles this landing was planned with.</summary>
    public EntryUse Angles { get; init; }
    /// <summary>How far a return misses the site, deg.</summary>
    public double MissDeg { get; init; }
    public SitePass? Site { get; init; }
    public SitePass? Other { get; init; }
    public SiteOrbit? Orbit { get; init; }
    public BodyArc? Arc { get; init; }

    public bool Lit => Site == null || !(Site.Violation > 1e-6);
}

public readonly record struct RdvOption(double T, double ApRadius, double Dv);

/// <summary>A capture onto the radius of the target craft, a plane change at apoapsis, and a burn onto its orbit one revolution later.</summary>
public sealed record Meeting
{
    /// <summary>Days from capture to rendezvous.</summary>
    public double T { get; init; }
    public double ApRadius { get; init; }
    public double Radius { get; init; }
    public double CaptureDv { get; init; }
    public double PlaneDv { get; init; }
    public double CircleDv { get; init; }
    public double OffPlaneDeg { get; init; }
    public double TurnDeg { get; init; }
    /// <summary>Circular at once, with the plane change at the node.</summary>
    public bool AtNode { get; init; }
    public bool FromMoon { get; init; }
    public V3 ToPeriapsis { get; init; }
    public V3 Normal { get; init; }
    public V3 Arrival { get; init; }
    public double ArriveSpeed { get; init; }
    public double Estimate { get; init; }
    public bool Exact { get; init; }
    public int Picked { get; init; }
    public IReadOnlyList<RdvOption> Options { get; init; } = Array.Empty<RdvOption>();

    public double Dv => (FromMoon ? Math.Abs(CaptureDv) : CaptureDv) + PlaneDv + CircleDv;
}

/// <summary>What the arrival at a body costs.</summary>
public struct ArrivalCost
{
    public double Dv, Penalty, CaptureDv, RaiseDv, BrakeDays;
    public bool Braked;
    /// <summary>The width of the entry window of a capture by air, as a periapsis, km. 0 without a window, and null when the air does not capture.</summary>
    public double? WindowKm;
    public Landing? Land;
    public Meeting? Meet;
    public HeldOrbit? Orbit;
}

/// <param name="ShortDv">The part of the burns that the pass can't take off, for a turn or a plane out of its reach.</param>
/// <param name="Normal">The plane of the pass, body frame, when the event limits it. Else it is the one through both velocities, and this is zero.</param>
/// <param name="Penalty">What the search counts for a limit that the pass can't hold.</param>
public readonly record struct FlybyCost(double Dv, double PeRadius, double TurnDeg, double ShortDv, V3 Normal = default, double Penalty = 0.0)
{
    /// <summary>The velocity far from the body that a pass through the air comes out with, km/s, or zero.</summary>
    public V3 Air { get; init; }
    /// <summary>The width of the window of a pass through the air, as a periapsis, km. Null for another pass.</summary>
    public double? WindowKm { get; init; }
}

/// <summary>The entry angles to plan with, deg below the horizon, and the glide after them, deg of arc.</summary>
/// <param name="FromCraft">The angles are the window of the craft, and not the ones typed.</param>
/// <param name="Bears">The craft has a window at this speed.</param>
public readonly record struct EntryUse(double From, double To, double Glide, bool FromCraft, bool Bears = true)
{
    public const double UsualGlide = 10.0;
    /// <summary>The angles to look at, the best first: the middle of a window, or the shallowest typed.</summary>
    public IEnumerable<double> Tries()
    {
        if (FromCraft)
        {
            double middle = 0.5 * (From + To), half = 0.5 * (To - From);
            yield return middle;
            for (int i = 1; i <= 3 && half > 0.0; i++)
            {
                yield return middle - half * i / 3.0;
                yield return middle + half * i / 3.0;
            }
            yield break;
        }
        for (double g = From; g <= To + 0.01; g += 0.5)
            yield return g;
    }

    /// <param name="speed">At the top of the air, km/s.</param>
    public static EntryUse Of(PlanBody b, PlanEvent e, double speed)
    {
        if (b.Air == null || e.Ship is not { } ship || e.SetAngles)
            return new EntryUse(e.Fpa, e.FpaMax, UsualGlide, false);
        EntryAngles a = b.Air.For(ship).At(speed);
        // The site can be nearer or further than the middle of the glide, but not on the far side of the body.
        return a.Ok ? new EntryUse(a.Low, a.High, Math.Clamp(a.GlideDeg, 3.0, 90.0), true) : new EntryUse(a.Shallow, a.Shallow, UsualGlide, true, Bears: false);
    }
}

/// <summary>A capture by one pass through the air.</summary>
/// <param name="Speed">At the top of the air, km/s.</param>
/// <param name="Angles">The window, deg below the horizon.</param>
/// <param name="Pe">The periapsis altitude to aim at, km: the middle of the window.</param>
/// <param name="TrimDv">The burn at the apoapsis that brings the periapsis to the height of the drag passes, m/s.</param>
public readonly record struct Aerocapture(double Speed, EntryAngles Angles, double Pe, double PeLow, double PeHigh, double TrimDv)
{
    public bool Ok => Angles.Ok;
    public double WindowKm => Ok ? PeHigh - PeLow : 0.0;

    /// <summary>A window under this width needs trims that the errors of a flight may not allow, km.</summary>
    public const double ThinKm = 4.0;
    private const double WideKm = 10.0, NoWindowDv = 9000.0, ThinDv = 200.0;

    /// <summary>What the search counts for an arrival without a window or with a thin one, m/s.</summary>
    public double Penalty => Thin(WindowKm);

    internal static double Thin(double window) => window > 0.0 ? ThinDv * Math.Max(0.0, 1.0 - window / WideKm) : NoWindowDv;

    /// <summary>Null when the event does not capture by air.</summary>
    public static Aerocapture? Of(PlanBody b, PlanEvent e, double vinf)
    {
        if (e.Then != Outcome.Orbit || e.Means != Means.Air || b.Air == null || e.Ship is not { } ship)
            return null;
        EntryWindow w = b.Air.For(ship);
        double speed = Math.Sqrt(vinf * vinf + PlanCosts.EscapeSq(b, b.Radius + b.EntryAlt)), ra = b.Radius + e.Ap;
        EntryAngles a = w.ForOrbit(speed, ra);
        double high = w.PeOf(speed, a.Shallow) - b.Radius, low = w.PeOf(speed, a.Steep) - b.Radius, pe = a.Ok ? 0.5 * (low + high) : high;
        double At(double alt) => Math.Sqrt(2.0 * b.Mu * Math.Max(0.0, 1.0 / ra - 1.0 / (ra + b.Radius + alt)));
        return new Aerocapture(speed, a, pe, low, high, 1000.0 * Math.Abs(At(Math.Min(e.Dip, e.Ap)) - At(pe)));
    }
}

public readonly record struct EntryConic(double Impact, double E, double P, double Nu, double Inbound, double Speed)
{
    /// <summary>The way over the ground from the top of the air to the landing, deg.</summary>
    public double Glide { get; init; } = EntryUse.UsualGlide;
    /// <summary>Degrees from the approach axis to the landing.</summary>
    public double Down => Inbound - Nu + Glide;
}

/// <summary>The burns of a plan with every sphere of influence as a point, delta-v in m/s.</summary>
public static class PlanCosts
{
    public static double EscapeSq(PlanBody b, double r) => 2.0 * b.Mu / r;

    public static double BurnFromOrbit(PlanBody b, double vInf, double pe, double ap)
    {
        double p = b.Radius + pe, q = EscapeSq(b, p);
        return 1000.0 * (Math.Sqrt(Math.Max(0.0, b.FarSq(vInf) + q)) - Math.Sqrt(q - 2.0 * b.Mu / (p + b.Radius + Math.Max(ap, pe))));
    }

    public static double SpeedAtPe(PlanBody b, double pe, double ap) => Math.Sqrt(2.0 * b.Mu * (1.0 / (b.Radius + pe) - 1.0 / (2.0 * b.Radius + pe + ap)));

    public static double PeriodOf(PlanBody b, double pe, double ap) => 2.0 * Math.PI * Math.Sqrt(Math.Pow(b.Radius + (pe + ap) / 2.0, 3.0) / b.Mu) / DayS;

    /// <summary>The orbit an event leaves the craft in, altitudes.</summary>
    public static (double Pe, double Ap) OrbitAfter(PlanSystem system, PlanEvent e) => e.Then switch
    {
        Outcome.Craft => (system[e.Craft].CraftAlt, system[e.Craft].CraftAlt),
        Outcome.Orbit when e.Lowers => (e.FinalAp, e.FinalAp),
        _ => (e.Pe, e.Ap),
    };

    public static FlybyCost Flyby(PlanBody b, V3 arrive, V3 leave, double minAlt)
    {
        // Nothing turns the path at a craft.
        if (!(b.Mu > 0.0))
            return new FlybyCost(1000.0 * (leave - arrive).Length, 0.0, 0.0, 0.0);
        double a = arrive.Length, c = leave.Length, cos = Math.Clamp(V3.Dot(arrive, leave) / a / c, -1.0, 1.0);
        double s = Math.Max(1e-6, Math.Sqrt((1.0 - cos) / 2.0)), v = (a * a + c * c) / 2.0, least = b.Radius + minAlt;
        double rp = b.Mu / v * (1.0 / s - 1.0), shortDv = 0.0;
        if (rp < least)
        {
            double limit = 1.0 / (1.0 + least * v / b.Mu);
            shortDv = 2.0 * Math.Sqrt(v) * Math.Sin(Math.Max(0.0, Math.Asin(Math.Min(1.0, s)) - Math.Asin(limit))) * 1000.0;
            rp = least;
        }
        double q = EscapeSq(b, rp);
        return new FlybyCost(Math.Abs(Math.Sqrt(a * a + q) - Math.Sqrt(c * c + q)) * 1000.0 + shortDv, rp, 2.0 * Math.Asin(Math.Min(1.0, s)) / Deg, shortDv);
    }

    /// <summary>A pass inside the limits of its event. What it leaves of the turn is a burn after it.</summary>
    public static FlybyCost Flyby(PlanBody b, V3 arrive, V3 leave, PlanEvent e)
    {
        if (PlanAir.Passes(b, e))
            return PlanAir.Pass(b, arrive, leave, e);
        Bound pe = e.Limits[LimitOn.Pe] ?? default;
        bool plane = PlanLimits.HasPlane(e);
        double fast = PlanLimits.Fast(e, arrive.Length);
        if (!(b.Mu > 0.0) || (!plane && pe.Most == null))
            return Flyby(b, arrive, leave, e.MinAlt) with { Penalty = fast };
        V3 x = b.ToBody(arrive), z = b.ToBody(leave), n = V3.Cross(x, z);
        double a = x.Length, c = z.Length, v = (a * a + c * c) / 2.0, off = 0.0;
        if (plane)
            (n, off) = PlanLimits.Plane(x, e, n.Length > 1e-9 * a * c ? n : null);
        else
            n = n.Length > 1e-9 * a * c ? n.Unit() : PlanLimits.Plane(x, e).Normal;
        (x, z) = (x * (1.0 / a), z * (1.0 / c));
        V3 y = V3.Cross(n, x);
        double Reach(double r) => 2.0 * Math.Asin(1.0 / (1.0 + r * v / b.Mu));
        double turn = Math.Max(1e-6, Math.Atan2(V3.Dot(z, y), V3.Dot(z, x))), far = b.Sphere > 0.0 ? 0.5 * b.Sphere : 1e6 * b.Radius;
        double rp = Math.Clamp(b.Mu / v * (1.0 / Math.Sin(turn / 2.0) - 1.0), b.Radius + (pe.Least ?? 0.0), Math.Max(b.Radius + (pe.Most ?? far), b.Radius + (pe.Least ?? 0.0)));
        turn = Reach(rp);
        double q = EscapeSq(b, rp), rest = 2000.0 * Math.Sqrt(v) * Math.Sin(Acos(V3.Dot(x * Math.Cos(turn) + y * Math.Sin(turn), z)) / 2.0);
        rest = rest < 0.01 ? 0.0 : rest;
        return new FlybyCost(Math.Abs(Math.Sqrt(a * a + q) - Math.Sqrt(c * c + q)) * 1000.0 + rest, rp, turn / Deg, rest, plane ? n : V3.Zero, fast + PlanLimits.Tilted(off));
    }

    public static EntryConic Entry(PlanBody b, double v, double fpaDeg)
    {
        double r = b.Radius + b.EntryAlt, speed = Math.Sqrt(v * v + EscapeSq(b, r)), impact = r * speed * Math.Cos(fpaDeg * Deg) / v;
        double e = Math.Sqrt(1.0 + Math.Pow(impact * v * v / b.Mu, 2.0)), p = Math.Pow(impact * v, 2.0) / b.Mu;
        return new EntryConic(impact, e, p, Acos((p / r - 1.0) / e) / Deg, Math.Acos(-1.0 / e) / Deg, speed);
    }

    /// <summary>The landing point of an entry at an angle around the approach axis.</summary>
    public static V3 RingPoint(PlanBody b, V3 arrive, double fpaDeg, double angle, double glide)
    {
        V3 v = arrive.Unit();
        (V3 u, V3 w) = Basis(v);
        double z = (180.0 - (Entry(b, arrive.Length, fpaDeg) with { Glide = glide }).Down) * Deg;
        return v * Math.Cos(z) + (u * Math.Cos(angle) + w * Math.Sin(angle)) * Math.Sin(z);
    }

    public static double SolarTime(PlanBody b, V3 p, V3 sun) => Turn(12.0 + Math.Sign(b.SpinRate) * Wrap(Longitude(p) - Longitude(sun), 360.0) / 15.0, 24.0);

    public static double SunElevation(V3 p, V3 sun) => Asin(V3.Dot(p, sun)) / Deg;

    private static double MidLst(PlanEvent e) => e.LstFrom <= e.LstTo ? (e.LstFrom + e.LstTo) / 2.0 : (e.LstFrom + e.LstTo + 24.0) / 2.0;

    /// <summary>How far a time and a sun elevation lie outside the light asked for, about in hours.</summary>
    public static double LightViolation(PlanEvent e, double lst, double sunEl)
    {
        if (e.Light == LightLimit.Off)
            return 0.0;
        double half = (e.LstFrom <= e.LstTo ? e.LstTo - e.LstFrom : e.LstTo - e.LstFrom + 24.0) / 2.0;
        return Math.Max(0.0, Math.Abs(Wrap(lst - MidLst(e), 24.0)) - half) + Math.Max(0.0, e.SunElMin - sunEl) / 15.0;
    }

    public static double LightPenalty(PlanEvent e, double violation)
        => violation > 1e-6 ? e.Light == LightLimit.Require ? 9000.0 + 400.0 * violation : e.LightDv + 20.0 * Math.Min(violation, 12.0) : 0.0;

    public static V3 Direction(double lonDeg, double latDeg)
        => new(Math.Cos(latDeg * Deg) * Math.Cos(lonDeg * Deg), Math.Cos(latDeg * Deg) * Math.Sin(lonDeg * Deg), Math.Sin(latDeg * Deg));

    private static SitePass Pass(PlanBody b, PlanEvent e, V3 p, V3 sun, double fpa = 0.0, double angle = 0.0)
    {
        double lst = SolarTime(b, p, sun), el = SunElevation(p, sun);
        return new SitePass(p, lst, el, LightViolation(e, lst, el), fpa, angle);
    }

    /// <summary>The landing of an arrival from interplanetary space. One through an orbit is an estimate here: <see cref="SitePasses"/> finds the pass.</summary>
    public static Landing Land(PlanBody b, PlanEvent e, double t, V3 arrive, V3 fromStar)
    {
        V3 vb = b.ToBody(arrive), sun = b.ToBody(-fromStar).Unit();
        double v = vb.Length;
        double site = b.Spin(t + (b.Slow ? Math.Min(e.PassMin + 2.0, e.PassMax) / 24.0 : 0.0)) + e.Lon;
        bool orbit = b.LandsFromOrbit || e.FromOrbit;
        SitePass? pass, other = null;
        double capture = 0.0, deorbit = 0.0, brake = 0.0, dv = 0.0;
        EntryUse use = orbit ? default : EntryUse.Of(b, e, Math.Sqrt(v * v + EscapeSq(b, b.Radius + b.EntryAlt)));
        if (orbit)
        {
            double at = site;
            if (!b.Slow)
                at = Longitude(sun) + ((e.Light == LightLimit.Off ? 12.5 : MidLst(e) % 24.0) - 12.0) * 15.0 * Math.Sign(b.SpinRate);
            pass = Pass(b, e, Direction(at, e.Lat), sun);
            double rp = b.Radius + e.Pe, ap = b.Radius + Math.Max(e.Pe, e.Ap);
            double AtAp(double q) => Math.Sqrt(Math.Max(0.0, 2.0 * b.Mu * (1.0 / ap - 1.0 / (ap + q))));
            capture = BurnFromOrbit(b, v, e.Pe, e.Ap);
            deorbit = 1000.0 * Math.Abs(AtAp(rp) - AtAp(b.Radius + b.EntryAlt / 2.0));
            brake = b.EntryAlt > 0.0 ? 0.0 : 1000.0 * Math.Sqrt(EscapeSq(b, b.Radius) - 2.0 * b.Mu / (rp + ap));
            dv = capture + deorbit + brake;
        }
        else
        {
            V3 axis = vb.Unit();
            double cos = Math.Sqrt(1.0 - axis.Z * axis.Z), gap = 9.0;
            pass = null;
            double Reach(double fpa)
            {
                double z = (180.0 - (Entry(b, v, fpa) with { Glide = use.Glide }).Down) * Deg;
                return (Math.Sin(e.Lat * Deg) - Math.Cos(z) * axis.Z) / (Math.Sin(z) * cos);
            }
            foreach (double g in use.Tries())
            {
                double c = Reach(g);
                if (!(Math.Abs(c) <= 1.0))
                {
                    gap = Math.Min(gap, Math.Abs(c) - 1.0);
                    continue;
                }
                double angle = Math.Acos(c);
                SitePass one = Pass(b, e, RingPoint(b, vb, g, angle, use.Glide), sun, g, angle), two = Pass(b, e, RingPoint(b, vb, g, -angle, use.Glide), sun, g, -angle);
                if (two.Violation < one.Violation || (two.Violation == one.Violation && two.SunEl > one.SunEl))
                    (one, two) = (two, one);
                if (pass == null || one.Violation < pass.Violation - 1e-6)
                    (pass, other) = (one, two);
                if (pass.Violation == 0.0)
                    break;
            }
            if (pass == null)
            {
                double need = 0.0;
                for (double g = use.To; g <= 80.0; g += 0.5)
                {
                    if (Math.Abs(Reach(g)) <= 1.0)
                    {
                        need = g;
                        break;
                    }
                }
                return new Landing { Arrival = vb, Sun = sun, Mode = LandingMode.Direct, Angles = use, Ok = false, Penalty = 9000.0 + 4000.0 * gap, FpaNeeded = need };
            }
        }
        double shift = b.Slow ? 0.0 : Wrap(Longitude(pass.P) - site, 360.0) / b.SpinRate;
        double speed = orbit ? 0.0 : Entry(b, v, pass.Fpa).Speed;
        bool fast = speed > e.EntryVMax, burns = !orbit && !use.Bears;
        return new Landing
        {
            Angles = use,
            Arrival = vb,
            Sun = sun,
            Mode = orbit ? LandingMode.Orbit : LandingMode.Direct,
            Dv = dv,
            CaptureDv = capture,
            DeorbitDv = deorbit,
            BrakeDv = brake,
            Site = pass,
            Other = other,
            Shift = shift,
            ShiftDv = orbit ? 0.0 : v * Math.Abs(shift) / 100.0 * 1000.0,
            IncDeg = Acos(Math.Abs(V3.Cross(vb.Unit(), pass.P).Unit().Z)) / Deg,
            EntrySpeed = speed,
            TooFast = fast || burns,
            Penalty = LightPenalty(e, pass.Violation) + (burns ? 6000.0 + 400.0 * speed : 0.0) + (fast ? 6000.0 + 4000.0 * (speed - e.EntryVMax) : 0.0),
        };
    }

    /// <summary>
    /// Capture to land: the plane through the approach axis and the site at the time of the pass, so that the orbit is over the site inside the window. Free are the time of the pass, the
    /// plane, and on a fast rotator the arrival within half a turn. <paramref name="inbound"/> is the angle from the approach axis to periapsis of a return from a moon, whose arrival can't move.
    /// </summary>
    public static SiteOrbit? SitePasses(PlanBody b, PlanEvent e, double t, V3 arrive, V3 sun, double? inbound = null)
    {
        double v = arrive.Length, mu = b.Mu, pe = e.Pe, ap = Math.Max(pe, e.Ap), rp = b.Radius + pe, ra = b.Radius + ap, a = (rp + ra) / 2.0, ec = (ra - rp) / (ra + rp);
        double rate = Math.Sqrt(mu / (a * a * a)) * DayS, period = 2.0 * Math.PI / rate, ni = inbound ?? Math.Acos(-1.0 / (1.0 + rp * v * v / mu));
        bool circular = ec < 0.03;
        V3 axis = arrive.Unit(), a0 = -axis;
        double Anomaly(double q) => TrueAnomaly(ec, Turn(q * rate, 2.0 * Math.PI));
        double from = e.PassMin / 24.0, to = Math.Max(from + 0.02, e.PassMax / 24.0);
        // Even steps in the eccentric anomaly, because a long orbit is past its periapsis within minutes.
        double Eccentric(double q)
        {
            double mean = q * rate, x = mean + ec * Math.Sin(mean);
            for (int i = 0; i < 30; i++)
                x -= Math.Clamp((x - ec * Math.Sin(x) - mean) / (1.0 - ec * Math.Cos(x)), -1.0, 1.0);
            return x;
        }
        double fromE = Eccentric(from), toE = Eccentric(to);
        int n = (int)Math.Min(1800.0, Math.Ceiling((toE - fromE) / (2.0 * Math.PI) * (inbound != null ? 160.0 : 40.0)) + 12.0);
        double SiteLon(double q) => b.Spin(t + q) + e.Lon;
        static double Half(double x) => x - 2.0 * Math.PI * Math.Round(x / (2.0 * Math.PI));
        var times = new double[n + 1];
        var anomalies = new double[n + 1];
        var lons = new double[n + 1];
        for (int i = 0; i <= n; i++)
        {
            double x = fromE + (toE - fromE) * i / n;
            times[i] = i == 0 ? from : i == n ? to : (x - ec * Math.Sin(x)) / rate;
            anomalies[i] = Anomaly(times[i]);
            lons[i] = SiteLon(times[i]);
        }
        double[] shifts = b.Slow || inbound != null ? new[] { 0.0 } : Enumerable.Range(0, 37).Select(i => (i - 18) / 36.0 * 360.0 / Math.Abs(b.SpinRate)).ToArray();
        double turn = b.Slow ? 0.0 : b.SpinRate;

        (V3 N, double Angle) Plane(double sign, V3 s)
        {
            V3 c = V3.Cross(axis, s), normal = c * (sign / Math.Max(c.Length, 1e-300)), a1 = V3.Cross(normal, a0);
            return (normal, Math.Atan2(V3.Dot(s, a1), V3.Dot(s, a0)) - ni);
        }

        // The descent from this orbit: from apoapsis, or from the point opposite the site when the orbit is circular.
        PassOption? Down(double angle)
        {
            double r = b.Radius + b.EntryAlt, va = Math.Sqrt(mu * (2.0 / ra - 1.0 / a));
            if (circular)
            {
                double low = b.Radius + b.EntryAlt * 0.3, a2 = (ra + low) / 2.0, vs = Math.Sqrt(Math.Max(0.0, 2.0 * mu / r - mu / a2)), h = ra * Math.Sqrt(mu * (2.0 / ra - 1.0 / a2));
                return new PassOption
                {
                    P = default, DeorbitDv = 1000.0 * (va - Math.Sqrt(mu * (2.0 / ra - 1.0 / a2))), Fpa = Math.Acos(Math.Min(1.0, h / r / vs)) / Deg,
                    BrakeDv = b.EntryAlt > 0.0 ? 0.0 : 1000.0 * vs, FromRadius = ra, ToRadius = low, Circular = true,
                };
            }
            EntryUse use = EntryUse.Of(b, e, Math.Sqrt(2.0 * mu * (1.0 / r - 1.0 / (ra + r))));
            double x = Half(angle) - (b.EntryAlt > 0.0 ? use.Glide * Deg : 0.0);
            if (x > 0.0 || x < -150.0 * Deg)
                return null;
            double e2 = (ra - r) / (ra + r * Math.Cos(x)), rq = ra * (1.0 - e2) / (1.0 + e2);
            if (!(e2 < 1.0) || rq <= 0.0 || (b.EntryAlt > 0.0 && rq > b.Radius + 0.6 * b.EntryAlt))
                return null;
            double fpa = Math.Abs(Math.Atan(e2 * Math.Sin(x) / (1.0 + e2 * Math.Cos(x)))) / Deg;
            if (fpa > (b.EntryAlt > 0.0 ? use.To : 30.0) || (use.FromCraft && fpa < use.From))
                return null;
            double half = (ra + rq) / 2.0;
            return new PassOption
            {
                P = default, DeorbitDv = 1000.0 * (va - Math.Sqrt(mu * (2.0 / ra - 1.0 / half))), Fpa = fpa,
                BrakeDv = b.EntryAlt > 0.0 ? 0.0 : 1000.0 * Math.Sqrt(2.0 * mu / r - mu / half), FromRadius = ra, ToRadius = rq,
            };
        }

        var found = new List<PassOption>();
        foreach (double shift in shifts)
        {
            foreach (double sign in new[] { 1.0, -1.0 })
            {
                double Miss(double lon, double anomaly) => Half(Plane(sign, Direction(lon + turn * shift, e.Lat)).Angle - anomaly);
                double before = double.NaN;
                for (int i = 0; i <= n; i++)
                {
                    double miss = Miss(lons[i], anomalies[i]);
                    if (!double.IsNaN(before) && before * miss <= 0.0 && Math.Abs(before - miss) < 2.0)
                    {
                        double x = times[i - 1], y = times[i], fx = before;
                        for (int k = 0; k < 22; k++)
                        {
                            double m = (x + y) / 2.0, fm = Miss(SiteLon(m), Anomaly(m));
                            if (fx * fm <= 0.0)
                                y = m;
                            else
                            {
                                x = m;
                                fx = fm;
                            }
                        }
                        double q = (x + y) / 2.0;
                        V3 p = Direction(SiteLon(q) + turn * shift, e.Lat);
                        (V3 normal, double angle) = Plane(sign, p);
                        if (Down(angle) is { } down)
                        {
                            double lst = SolarTime(b, p, sun), el = SunElevation(p, sun), outside = LightViolation(e, lst, el), inc = Acos(normal.Z) / Deg;
                            if (outside < 0.05)
                                outside = 0.0;
                            PassOption option = down with
                            {
                                P = p, Lst = lst, SunEl = el, Violation = outside, After = q, Shift = shift, ShiftDv = v * Math.Abs(shift) / 100.0 * 1000.0,
                                IncDeg = inc, Normal = normal, Angle = angle, Rev = (int)Math.Floor(q / period) + 1,
                            };
                            found.Add(option with { Cost = option.Dv + LightPenalty(e, outside) + 2.0 * q + (inc > 90.0 ? 25.0 : 0.0) });
                        }
                    }
                    before = miss;
                }
            }
        }
        var options = new List<PassOption>();
        foreach (PassOption c in found.OrderBy(o => o.Cost))
        {
            if (options.All(z => Math.Abs(z.After - c.After) > 0.4 * period || Math.Abs(Wrap(z.IncDeg - c.IncDeg, 360.0)) > 12.0))
                options.Add(c);
            if (options.Count >= 5)
                break;
        }
        if (options.Count == 0)
            return null;

        PassOption best = options[0];
        V3 toPe = a0 * Math.Cos(ni) + V3.Cross(best.Normal, a0) * Math.Sin(ni), along = V3.Cross(best.Normal, toPe);
        V3 At(double q)
        {
            double k = Anomaly(q);
            return toPe * Math.Cos(k) + along * Math.Sin(k);
        }
        V3 SiteAt(double q) => Direction(SiteLon(q) + turn * best.Shift, e.Lat);
        var later = new List<LaterPass>();
        for (int i = 0; i < 60 && later.Count < 3; i++)
        {
            double m = best.After + (i + 1) * period, nearest = 9.0, when = 0.0;
            void Try(double x)
            {
                double g = Acos(V3.Dot(At(x), SiteAt(x)));
                if (g < nearest)
                    (nearest, when) = (g, x);
            }
            for (int j = -40; j <= 40; j++)
                Try(m + j / 80.0 * period);
            for (double step = period / 160.0; step > 1e-6; step /= 2.0)
            {
                double middle = when;
                Try(middle - step);
                Try(middle + step);
            }
            V3 p = SiteAt(when);
            later.Add(new LaterPass(when, nearest * b.Radius, SolarTime(b, p, sun), SunElevation(p, sun)));
        }

        double descent = 0.5 * period;
        if (!best.Circular)
        {
            double x = (best.FromRadius - best.ToRadius) / (best.FromRadius + best.ToRadius), half = (best.FromRadius + best.ToRadius) / 2.0;
            double k = 2.0 * Math.Atan(Math.Sqrt(1.0 - x) / Math.Sqrt(1.0 + x) * Math.Tan(Half(best.Angle) / 2.0));
            descent = (Math.PI + (k - x * Math.Sin(k))) / (Math.Sqrt(mu / (half * half * half)) * DayS);
        }
        double passAt = t + best.Shift + best.After;
        return new SiteOrbit(best, toPe, period, ec, pe, ap, t + best.Shift, passAt, passAt - descent, options, later);
    }

    /// <summary>The time of braking down from the capture orbit in the air, and its burns: those that keep the height of the passes, and the last one that ends them.</summary>
    public static (double Days, double RaiseDv) Braking(PlanBody b, PlanEvent e)
    {
        // One pass, and the burn at the apoapsis after it.
        if (!e.Lowers)
        {
            double low = b.Radius + e.Dip, high = b.Radius + e.Ap, up = b.Radius + Math.Min(e.Pe, e.Ap);
            return (0.5 * PeriodOf(b, e.Dip, e.Ap), 1000.0 * Math.Abs(Math.Sqrt(2.0 * b.Mu * (1.0 / high - 1.0 / (high + up))) - Math.Sqrt(2.0 * b.Mu * (1.0 / high - 1.0 / (high + low)))));
        }
        double p = b.Radius + e.Dip, a = e.Ap, days = 0.0, k = Math.Pow(Math.Max(1.0, e.FinalAp) / e.Ap, 1.0 / e.BrakePasses);
        for (int i = 0; i < e.BrakePasses; i++)
        {
            days += 2.0 * Math.PI * Math.Sqrt(Math.Pow((p + b.Radius + a) / 2.0, 3.0) / b.Mu) / DayS;
            a *= k;
        }
        if (e.Ap <= 1.001 * e.FinalAp)
            days = 0.0;
        double r = b.Radius + e.FinalAp;
        // The passes move the periapsis too, and burns between them put it back.
        (double trims, double pe) = days > 0.0 && b.Air != null ? b.Air.Trims(e.Dip, e.Ap, e.FinalAp) : (0.0, e.Dip);
        p = b.Radius + pe;
        return (days, trims + 1000.0 * (Math.Sqrt(b.Mu / r) - Math.Sqrt(2.0 * b.Mu * (1.0 / r - 1.0 / (r + p)))));
    }

    /// <summary>The periods that bring the craft back to its capture point when the target is there.</summary>
    private static List<Meeting> Phased(PlanBody b, PlanBody craft, V3 normal, V3 p, double t, double longest, double shortest, Func<double, Meeting> make)
    {
        double w = craft.Orbit.Rate;
        V3 r0 = b.ToBody(craft.Orbit.At(t).R), y = V3.Cross(normal, p);
        double d = Turn(-Math.Atan2(V3.Dot(r0, y), V3.Dot(r0, p)), 2.0 * Math.PI);
        var list = new List<Meeting>();
        int m = (int)Math.Floor((longest * w - d) / (2.0 * Math.PI));
        for (int i = 0; m >= 0 && i < 400; m--, i++)
        {
            double period = (d + 2.0 * Math.PI * m) / w;
            if (period < shortest * 1.0001)
                break;
            list.Add(make(period));
        }
        return list;
    }

    // The cheapest, with a few quicker ones to choose from.
    private static Meeting Pick(List<Meeting> all, double? wanted)
    {
        List<Meeting> sorted = all.OrderBy(o => o.Dv).ToList();
        var kept = new List<Meeting>();
        double quickest = 1e9;
        foreach (Meeting o in sorted)
        {
            if (o.T < quickest * 0.72)
            {
                kept.Add(o);
                quickest = o.T;
            }
            if (kept.Count >= 6)
                break;
        }
        double limit = kept[0].Dv + 3.0;
        Meeting best = kept[0];
        foreach (Meeting o in sorted)
        {
            if (o.Dv <= limit && o.T < best.T)
                best = o;
        }
        if (!kept.Contains(best))
            kept.Add(best);
        if (wanted is { } hours)
        {
            best = kept[0];
            foreach (Meeting o in kept)
            {
                if (Math.Abs(o.T * 24.0 - hours) < Math.Abs(best.T * 24.0 - hours))
                    best = o;
            }
        }
        return best with { Picked = kept.IndexOf(best), Options = kept.Select(o => new RdvOption(o.T, o.ApRadius, o.Dv)).ToArray() };
    }

    private static double LongestPhase(PlanEvent e, PlanBody b, double rs, double craftPeriod)
        => Math.Max(1.01 * craftPeriod, Math.Min(e.RdvMax / 24.0, 2.0 * Math.PI * Math.Sqrt(Math.Pow((rs + 0.6 * (b.Sphere > 0.0 ? b.Sphere : b.Hill)) / 2.0, 3.0) / b.Mu) / DayS));

    /// <summary>Meets a craft around the body after an arrival from outside. The search uses a free period, <paramref name="exact"/> only the periods that meet the craft.</summary>
    public static (double Dv, Meeting Meet) Rendezvous(PlanSystem system, PlanEvent e, double t, V3 arrive, bool exact)
    {
        PlanBody b = system[e.Body], craft = system[e.Craft];
        V3 v = b.ToBody(arrive), n = craft.NormalInParent;
        double speed = v.Length, rs = b.Radius + craft.CraftAlt, vc = Math.Sqrt(b.Mu / rs), vh = Math.Sqrt(speed * speed + 2.0 * b.Mu / rs);
        V3 a0 = v * (-1.0 / speed);
        double along = V3.Dot(a0, n), across = Math.Sqrt(Math.Max(0.0, 1.0 - along * along)), ni = Math.Acos(-1.0 / (1.0 + rs * speed * speed / b.Mu));
        double period = craft.Period, longest = LongestPhase(e, b, rs, period), g = -along / Math.Tan(ni);
        double off = Asin(Math.Min(1.0, Math.Abs(along)));
        var shape = new Meeting { Radius = rs, OffPlaneDeg = off / Deg, Arrival = v, Exact = exact };

        Meeting Cost(double turn, double time)
        {
            double a = Math.Cbrt(Math.Pow(time * DayS / 2.0 / Math.PI, 2.0) * b.Mu), ra = Math.Max(rs, 2.0 * a - rs), vp = Math.Sqrt(2.0 * b.Mu * (1.0 / rs - 1.0 / (rs + ra))), va = vp * rs / ra;
            return shape with { T = time, ApRadius = ra, CaptureDv = 1000.0 * (vh - vp), PlaneDv = 2000.0 * va * Math.Sin(turn / 2.0), CircleDv = 1000.0 * (vp - vc), TurnDeg = turn / Deg };
        }

        (V3 Normal, V3 P, double Turn)? apse = null;
        if (across > 1e-9 && Math.Abs(g) <= across)
        {
            V3 u = (n - a0 * along).Unit(), y = V3.Cross(a0, u);
            double c = g / across, k = Math.Sqrt(Math.Max(0.0, 1.0 - c * c));
            foreach (double z in new[] { k, -k })
            {
                V3 d = u * c + y * z, normal = V3.Cross(a0, d);
                double turn = Acos(V3.Dot(normal, n));
                if (apse == null || turn < apse.Value.Turn)
                    apse = (normal, a0 * Math.Cos(ni) + d * Math.Sin(ni), turn);
            }
        }

        // With no apse line in the plane of the craft, or for a cheaper turn: circular at once, then the turn at the node.
        V3 nodeNormal = across > 1e-9 ? (n - a0 * along).Unit() : Basis(a0).U;
        Meeting node = shape with
        {
            ApRadius = rs, CaptureDv = 1000.0 * (vh - vc), PlaneDv = 2000.0 * vc * Math.Sin(off / 2.0), AtNode = true, TurnDeg = off / Deg,
            Normal = nodeNormal, ToPeriapsis = a0 * Math.Cos(ni) + V3.Cross(nodeNormal, a0) * Math.Sin(ni),
        };
        if (!exact)
            return (Math.Min(apse is { } free ? Cost(free.Turn, longest).Dv : 1e9, node.Dv), shape);

        List<Meeting> all = apse is { } s
            ? Phased(b, craft, n, s.P, t, longest, period, time => Cost(s.Turn, time) with { Normal = s.Normal, ToPeriapsis = s.P })
            : new List<Meeting>();
        const int PhaseRevs = 8;
        V3 at = b.ToBody(craft.Orbit.At(t).R), ahead = V3.Cross(n, node.ToPeriapsis);
        double phase = Wrap(Math.Atan2(V3.Dot(at, ahead), V3.Dot(at, node.ToPeriapsis)), 2.0 * Math.PI);
        all.Add(node with { CircleDv = 2000.0 * vc * Math.Abs(phase) / (6.0 * Math.PI * PhaseRevs) * 2.0, T = (PhaseRevs + 1) * period });
        Meeting best = Pick(all, e.RdvWanted);
        return (best.Dv, best);
    }

    /// <summary>The same for an arrival from a moon of the body: the plane was set at the moon, with periapsis at the radius of the craft.</summary>
    public static Meeting RendezvousFromMoon(PlanSystem system, PlanEvent e, double t, Meeting estimate)
    {
        PlanBody b = system[e.Body], craft = system[e.Craft];
        double rs = b.Radius + craft.CraftAlt, vc = Math.Sqrt(b.Mu / rs), period = craft.Period;
        V3 p = b.ToBody(estimate.ToPeriapsis);
        Meeting shape = estimate with { Radius = rs, Exact = true, ToPeriapsis = p, Normal = b.ToBody(estimate.Normal), TurnDeg = estimate.OffPlaneDeg };
        List<Meeting> all = Phased(b, craft, craft.NormalInParent, p, t, LongestPhase(e, b, rs, period), period, time =>
        {
            double ra = 2.0 * Math.Cbrt(Math.Pow(time * DayS / 2.0 / Math.PI, 2.0) * b.Mu) - rs, vp = Math.Sqrt(2.0 * b.Mu * (1.0 / rs - 1.0 / (rs + ra)));
            return shape with
            {
                T = time, ApRadius = ra, CaptureDv = 1000.0 * (estimate.ArriveSpeed - vp), CircleDv = 1000.0 * (vp - vc),
                PlaneDv = 2000.0 * vp * rs / ra * Math.Sin(estimate.OffPlaneDeg * Deg / 2.0),
            };
        });
        return all.Count > 0 ? Pick(all, e.RdvWanted) : shape with { T = period, ApRadius = rs, CaptureDv = 1000.0 * (estimate.ArriveSpeed - vc), PlaneDv = 2000.0 * vc * Math.Sin(estimate.OffPlaneDeg * Deg / 2.0) };
    }

    public static ArrivalCost Arrive(PlanSystem system, PlanEvent e, double t, V3 arrive, V3 fromStar)
    {
        ArrivalCost cost = ArriveFree(system, e, t, arrive, fromStar);
        cost.Penalty += Outside(system[e.Body], e, arrive);
        return cost;
    }

    /// <summary>What the search counts for limits that an arrival velocity can't hold, m/s.</summary>
    public static double Outside(PlanBody b, PlanEvent e, V3 arrive)
        => PlanLimits.Fast(e, arrive.Length) + (e.Then == Outcome.Orbit && !b.Craft && PlanLimits.HasPlane(e) ? PlanLimits.Tilted(PlanLimits.Plane(b.ToBody(arrive), e).OffDeg) : 0.0);

    private static ArrivalCost ArriveFree(PlanSystem system, PlanEvent e, double t, V3 arrive, V3 fromStar)
    {
        PlanBody b = system[e.Body];
        switch (e.Then)
        {
            case Outcome.Craft:
                (double dv, Meeting meet) = Rendezvous(system, e, t, arrive, exact: false);
                return new ArrivalCost { Dv = dv, Meet = meet };
            case Outcome.Ground:
                Landing land = Land(b, e, t, arrive, fromStar);
                return new ArrivalCost { Dv = land.Dv, Penalty = land.Penalty, Land = land };
            case Outcome.Orbit when !e.Dips:
                return new ArrivalCost { Dv = BurnFromOrbit(b, arrive.Length, e.Pe, e.Ap) };
            case Outcome.Orbit:
                (double days, double raise) = Braking(b, e);
                if (Aerocapture.Of(b, e, arrive.Length) is { } air)
                    return new ArrivalCost { Dv = air.TrimDv + raise, Penalty = air.Penalty, WindowKm = air.WindowKm, RaiseDv = air.TrimDv + raise, BrakeDays = days, Braked = true };
                double capture = BurnFromOrbit(b, arrive.Length, e.Dip, e.Ap);
                return new ArrivalCost { Dv = capture + raise, CaptureDv = capture, RaiseDv = raise, BrakeDays = days, Braked = true };
            default:
                return default;
        }
    }

    /// <summary>The periapsis altitude an arrival aims at.</summary>
    public static double ArrivalPe(PlanBody b, PlanEvent e, double vinf)
        => !e.Dips ? e.Pe : Aerocapture.Of(b, e, vinf)?.Pe ?? e.Dip;

    /// <summary>The orbit about the parent of a tour after an arrival from outside.</summary>
    public static HeldOrbit OrbitOfArrival(PlanSystem system, PlanEvent e, V3 arrive, double t)
    {
        PlanBody b = system[e.Body];
        (double after, double ap) = OrbitAfter(system, e);
        return OrbitOfArrival(b, arrive, t, PlanLimits.Plane(b.ToBody(arrive), e).Normal, ArrivalPe(b, e, arrive.Length), after, ap);
    }

    /// <param name="n">The normal of the orbit, in the body frame.</param>
    /// <param name="pe">Where the craft arrives, altitude. The orbit goes from <paramref name="after"/> to <paramref name="ap"/>.</param>
    public static HeldOrbit OrbitOfArrival(PlanBody b, V3 arrive, double t, V3 n, double pe, double after, double ap)
    {
        V3 v = b.ToBody(arrive), a0 = -v.Unit(), a1 = V3.Cross(n, a0);
        double ni = Math.Acos(-1.0 / (1.0 + (b.Radius + pe) * V3.Dot(v, v) / b.Mu));
        return new HeldOrbit(t, b.FromBody(a0 * Math.Cos(ni) + a1 * Math.Sin(ni)), b.FromBody(n), after, ap);
    }
}
