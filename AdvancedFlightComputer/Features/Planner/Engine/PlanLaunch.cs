using System;
using System.Collections.Generic;
using System.Linq;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>One lift-off: the plane it reaches, and what the site and the azimuth cost. Directions are in the body frame.</summary>
public sealed record LiftOffOption
{
    /// <summary>The ignition. The site comes under the plane <see cref="PlanLaunch.LeadS"/> later, in the middle of the climb.</summary>
    public double T { get; init; }
    public V3 Site { get; init; }
    public V3 Normal { get; init; }
    /// <summary>The horizontal launch direction.</summary>
    public V3 Heading { get; init; }
    public double AzimuthDeg { get; init; }
    public double IncDeg { get; init; }
    public double LanDeg { get; init; }
    /// <summary>What the azimuth loses of the turn of the body, against a launch due east, m/s.</summary>
    public double RotationLoss { get; init; }
    /// <summary>How far the site is from the plane of the target craft, and the burn to close it.</summary>
    public double OffPlaneDeg { get; init; }
    public double OffPlaneDv { get; init; }
    public bool InLimits { get; init; }
    /// <summary>The departure burn, and the direction to it.</summary>
    public double BurnAt { get; init; } = double.NaN;
    public V3 Burn { get; init; }
}

/// <param name="Asymptote">The departure velocity in the body frame, or null when the leg goes to a moon or a craft around the body.</param>
/// <param name="Aim">The direction in the body frame that the plane of the launch holds, or null for the plane of a craft.</param>
public sealed record LaunchPlan(LiftOffOption? Best, IReadOnlyList<LiftOffOption> Options, bool ToCraftPlane, V3? Asymptote, V3? Aim);

/// <summary>
/// A launch from a site into the plane of a departure. A plane through the site and the departure asymptote exists at every time, and the time sets its azimuth and inclination. A leg to a moon
/// takes the plane through the moon at arrival, and a leg to a craft around the body takes the plane of that craft, which the site crosses twice per turn.
/// </summary>
public static class PlanLaunch
{
    private const double AscentArcDeg = 18.0;
    internal const double AscentDays = 520.0 / DayS;
    /// <summary>How long the ignition comes before the site is in the plane, s. The ascent of the game launches by the same number.</summary>
    public const double LeadS = 180.0;
    // Lift-offs this close in loss count as equal, m/s, and the later one waits less in orbit.
    private const double EqualDv = 2.0;
    // An inclination asked for comes before the loss, m/s per degree off it.
    private const double IncDv = 1e4;
    /// <summary>A lift-off this far off the inclination asked for misses it, deg.</summary>
    public const double IncOffDeg = 0.25;

    /// <summary>The days before a departure in which one of all planes over a site comes by: a turn of the body, but no more than a day, because any time serves where the body turns slowly.</summary>
    public static double Span(PlanBody b, PlanEvent e)
    {
        double r = b.Radius + e.Pe;
        return Math.Min(b.SpinRate != 0.0 ? 360.0 / Math.Abs(b.SpinRate) : 1.0, 1.0) + AscentDays + 2.0 * Math.PI * Math.Sqrt(r * r * r / b.Mu) / DayS;
    }

    /// <summary>The inclinations a launch from a latitude reaches with a direction in its plane, deg. Every one between them comes by twice a turn.</summary>
    public static (double Least, double Most) Inclinations(double latDeg, V3 away)
    {
        double least = Math.Max(Math.Abs(latDeg), Math.Abs(Asin(away.Unit().Z)) / Deg);
        return (least, 180.0 - least);
    }

    /// <summary>No lift-off in time goes into the inclination asked for.</summary>
    public static bool Misses(PlanEvent e, LiftOffOption? o) => o != null && e.LiftOff == LiftOff.Best && e.Inc is { } inc && Math.Abs(o.IncDeg - inc) > IncOffDeg;

    /// <param name="now">The soonest lift-off, days.</param>
    /// <param name="anchor">The first row of the list of lift-offs, or null for the one picked. It keeps the list in its place while the player picks from it.</param>
    public static LaunchPlan Find(PlanSystem system, PlanEvent e, PlanEvent next, PlanLeg leg, double now, double? anchor = null)
    {
        PlanBody b = system[e.Body], target = system[next.Body];
        V3? craftPlane = target.Craft && target.Parent == b ? target.NormalInParent : null;
        double r = b.Radius + e.Pe, vc = Math.Sqrt(b.Mu / r), period = 2.0 * Math.PI * Math.Sqrt(r * r * r / b.Mu) / DayS;
        double turnDeg = Math.Abs(b.SpinRate), ground = turnDeg * Deg / DayS * b.Radius * Math.Cos(e.Lat * Deg), day = turnDeg > 0.0 ? 360.0 / turnDeg : 1.0;
        V3? away = leg.Centre == null && leg.Leaving is { } v ? b.ToBody(v) : null;
        V3 aim = away is { } out1 ? out1.Unit() : b.ToBody(leg.To).Unit();
        double ahead = away is { } out2 ? Math.Acos(-1.0 / (1.0 + r * V3.Dot(out2, out2) / b.Mu)) : Acos(V3.Dot(leg.From.Unit(), leg.To.Unit()));

        LiftOffOption At(double t)
        {
            double lon = b.Spin(t + LeadS / DayS) + e.Lon;
            V3 p = PlanCosts.Direction(lon, e.Lat), east = new(-Math.Sin(lon * Deg), Math.Cos(lon * Deg), 0.0), n;
            double off = 0.0;
            if (craftPlane is { } plane)
            {
                double up = V3.Dot(plane, p);
                n = (plane - p * up).Unit();
                off = Asin(Math.Abs(up)) / Deg;
            }
            else
            {
                n = V3.Cross(p, aim);
                n = n.Length < 1e-6 ? V3.UnitZ : n.Unit();
                if (n.Z < 0.0)
                    n = -n;
            }
            V3 d = V3.Cross(n, p), north = V3.Cross(p, east);
            double azimuth = Turn(Math.Atan2(V3.Dot(d, east), V3.Dot(d, north)) / Deg, 360.0);
            double eastSpeed = vc * V3.Dot(d, east) - ground, northSpeed = vc * V3.Dot(d, north);
            var option = new LiftOffOption
            {
                T = t, Site = p, Normal = n, Heading = d, AzimuthDeg = azimuth, IncDeg = Acos(n.Z) / Deg, LanDeg = Turn(Math.Atan2(n.X, -n.Y) / Deg, 360.0),
                RotationLoss = 1000.0 * (Math.Sqrt(eastSpeed * eastSpeed + northSpeed * northSpeed) - Math.Abs(vc - ground)), OffPlaneDeg = off, OffPlaneDv = 2000.0 * vc * Math.Sin(off * Deg / 2.0),
                InLimits = e.AzMin <= e.AzMax ? azimuth >= e.AzMin - 0.05 && azimuth <= e.AzMax + 0.05 : azimuth >= e.AzMin - 0.05 || azimuth <= e.AzMax + 0.05,
            };
            if (craftPlane != null)
                return option;
            double arc = Math.Atan2(V3.Dot(aim, d), V3.Dot(aim, p)) - ahead, coast = Turn(arc / Deg - AscentArcDeg, 360.0) / 360.0 * period;
            return option with { BurnAt = t + AscentDays + coast, Burn = p * Math.Cos(arc) + d * Math.Sin(arc) };
        }

        double Loss(LiftOffOption o) => o.RotationLoss + o.OffPlaneDv + (e.Inc is { } inc && craftPlane == null ? IncDv * Math.Abs(o.IncDeg - inc) : 0.0);

        // The latest of the cheapest ones. In time for the departure burn, or at any time.
        LiftOffOption? Best(double from, double to, bool inTime)
        {
            const int Steps = 720;
            double h = (to - from) / Steps;
            var good = new List<LiftOffOption>();
            LiftOffOption? least = null;
            void Look(double t)
            {
                LiftOffOption o = At(t);
                if (!o.InLimits || (inTime && !(craftPlane != null ? o.T + AscentDays <= leg.Depart : o.BurnAt <= leg.Depart + 1e-3)))
                    return;
                good.Add(o);
                if (least == null || Loss(o) < Loss(least))
                    least = o;
            }
            for (int i = 0; i <= Steps; i++)
                Look(from + i * h);
            // The cheapest places are sharp, so each gets a closer look.
            foreach (LiftOffOption o in good.OrderBy(Loss).Take(6).ToArray())
                for (int k = -60; k <= 60; k++)
                    if (o.T + k * h / 60.0 is var t && t >= from && t <= to)
                        Look(t);
            return least == null ? null : good.Where(o => Loss(o) <= Loss(least) + EqualDv).MaxBy(o => o.T);
        }

        LiftOffOption? pick;
        if (e.LiftOff == LiftOff.Best)
        {
            double near = Span(b, e), early = Math.Max(now, leg.Depart - near);
            pick = (early < leg.Depart ? Best(early, leg.Depart, true) : null)
                // On a slow body the azimuths asked for can take a whole turn to come by.
                ?? (day > 1.0 && now < leg.Depart ? Best(Math.Max(now, leg.Depart - day - near), leg.Depart, true) : null)
                ?? Best(early, early + Math.Max(day, near), false);
            // So can an inclination.
            if (day > 1.0 && now < leg.Depart && Misses(e, pick) && Best(Math.Max(now, leg.Depart - day - near), leg.Depart, true) is { } sooner && !Misses(e, sooner))
                pick = sooner;
        }
        else
            pick = At(e.LiftOff == LiftOff.Now ? now : e.LiftOffAt ?? leg.Depart);

        double centre = anchor ?? pick?.T ?? leg.Depart;
        var options = new List<LiftOffOption>();
        if (craftPlane != null)
        {
            double a = centre - 0.02;
            LiftOffOption y = At(a), z = At(a + day / 720.0);
            for (int i = 2; i < 1500 && options.Count < 5; i++)
            {
                LiftOffOption w = At(a + day * i / 720.0);
                if (z.OffPlaneDeg < y.OffPlaneDeg && z.OffPlaneDeg <= w.OffPlaneDeg && z.OffPlaneDeg < 1.5)
                {
                    LiftOffOption m = z;
                    for (int k = -60; k <= 60; k++)
                    {
                        LiftOffOption o = At(z.T + k * day / 43200.0);
                        if (o.OffPlaneDeg < m.OffPlaneDeg)
                            m = o;
                    }
                    options.Add(m);
                }
                y = z;
                z = w;
            }
        }
        else
        {
            for (int i = 0; i < 8; i++)
                options.Add(At(centre + Math.Min(day, 1.0) * i / 8.0));
        }
        // The one picked is always in the list.
        if (pick != null && !options.Any(o => Math.Abs(o.T - pick.T) < 1.0 / 1440.0))
        {
            options.Add(pick);
            options.Sort((x, y) => x.T.CompareTo(y.T));
        }
        return new LaunchPlan(pick, options, craftPlane != null, away, craftPlane != null ? null : aim);
    }
}
