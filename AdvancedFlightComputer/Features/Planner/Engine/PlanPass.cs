using System;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>The hyperbola of an arrival or a departure, in the frame of its body. Lengths in km, speeds in km/s.</summary>
/// <param name="Speed">Velocity far from the body, before the pass when <paramref name="Inbound"/> and after it otherwise.</param>
/// <param name="ToPeriapsis">Unit vector to the periapsis.</param>
public sealed record PlanPass(double Mu, V3 Speed, V3 Normal, V3 ToPeriapsis, double PeRadius, bool Inbound)
{
    /// <summary>The direction of the asymptote, S.</summary>
    public V3 Along => Speed.Unit();

    private double Energy => V3.Dot(Speed, Speed);

    public double Eccentricity => 1.0 + PeRadius * Energy / Mu;

    /// <summary>Speed at periapsis.</summary>
    public double PeSpeed => Math.Sqrt(Energy + 2.0 * Mu / PeRadius);

    /// <summary>Direction of flight at periapsis.</summary>
    public V3 Prograde => V3.Cross(Normal, ToPeriapsis);

    /// <summary>Distance between the asymptote and the centre of the body.</summary>
    public double Miss => PeRadius * Math.Sqrt(1.0 + 2.0 * Mu / (PeRadius * Energy));

    /// <summary>From the centre of the body to the asymptote, square to it.</summary>
    public V3 B => V3.Cross(Along, Normal) * Miss;

    /// <summary>The axis of the b-plane that lies in the equator of the body, S x pole.</summary>
    public V3 T => V3.Cross(Along, V3.UnitZ) is var t && t.Length > 1e-9 ? t.Unit() : new V3(1.0, 0.0, 0.0);

    /// <summary>The other axis, S x T. It points south.</summary>
    public V3 R => V3.Cross(Along, T);

    public double BT => V3.Dot(B, T);
    public double BR => V3.Dot(B, R);

    /// <summary>Angle of B from T toward R, deg.</summary>
    public double BAngle => Math.Atan2(BR, BT) / Deg;

    /// <summary>Right ascension and declination of the asymptote in the frame of the body, deg.</summary>
    public (double Ra, double Dec) Asymptote => (Turn(Longitude(Speed), 360.0), Asin(Along.Z) / Deg);

    public double IncDeg => Acos(Normal.Z) / Deg;

    /// <summary>Days between periapsis and a distance from the body.</summary>
    public double DaysTo(double radius)
    {
        if (!(radius > PeRadius))
            return 0.0;
        double e = Eccentricity, a = Mu / Energy, h = Math.Acosh((radius / a + 1.0) / e);
        return (e * Math.Sinh(h) - h) * Math.Sqrt(a * a * a / Mu) / DayS;
    }

    /// <summary>Latitude and longitude, deg, under a direction in a body frame whose prime meridian stands at <paramref name="spin"/>.</summary>
    public static (double Lat, double Lon) Ground(V3 direction, double spin) => (Asin(direction.Unit().Z) / Deg, Wrap(Longitude(direction) - spin, 360.0));
}
