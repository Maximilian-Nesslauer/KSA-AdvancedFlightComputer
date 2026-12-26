using System;
using System.Collections.Generic;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>One lift-off: the plane it reaches, and what the site and the azimuth cost. Directions are in the body frame.</summary>
public sealed record LiftOffOption
{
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
public sealed record LaunchPlan(LiftOffOption? Best, IReadOnlyList<LiftOffOption> Options, bool ToCraftPlane, V3? Asymptote);

/// <summary>
/// A launch from a site into the plane of a departure. A plane through the site and the departure asymptote exists at every time, and the time sets its azimuth and inclination. A leg to a moon
/// takes the plane through the moon at arrival, and a leg to a craft around the body takes the plane of that craft, which the site crosses twice per turn.
/// </summary>
public static class PlanLaunch
{
    private const double AscentArcDeg = 18.0;
    private const double AscentDays = 520.0 / DayS;

    public static LaunchPlan Find(PlanSystem system, PlanEvent e, PlanEvent next, PlanLeg leg, double earliest)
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
            double lon = b.Spin(t) + e.Lon;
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

        LiftOffOption? Best(double from, double to, int steps)
        {
            LiftOffOption? best = null;
            for (int i = 0; i <= steps; i++)
            {
                LiftOffOption o = At(from + (to - from) * i / steps);
                if (o.InLimits && (best == null || o.RotationLoss + o.OffPlaneDv < best.RotationLoss + best.OffPlaneDv))
                    best = o;
            }
            return best;
        }

        LiftOffOption? pick;
        if (e.LiftOff == LiftOff.Best)
        {
            double a = Math.Max(earliest, leg.Depart - 0.6 * day), h = day / 720.0;
            pick = Best(a, a + day, 720);
            if (pick != null)
                pick = Best(Math.Max(a, pick.T - h), pick.T + h, 240);
        }
        else
            pick = At(e.LiftOff == LiftOff.Now ? earliest : e.LiftOffAt ?? leg.Depart);

        double centre = pick?.T ?? leg.Depart;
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
                options.Add(At(centre + day * i / 8.0));
        }
        return new LaunchPlan(pick, options, craftPlane != null, away);
    }
}
