namespace AdvancedFlightComputer.Routes.Engine;

/// <summary>An orbit plane by its inclination and the longitude of its ascending node, degrees.</summary>
public readonly record struct OrbitPlane(double IncDeg, double LanDeg);

/// <summary>
/// The parking orbit planes that suit a departure. The craft leaves along an asymptote that is fixed in space, so any plane that holds it lets the burn stay in plane.
/// The asymptote is a direction in the frame of the body left, with the pole of the body on Z.
/// </summary>
public static class DepartureAim
{
    /// <summary>Keeps the plane this far above the latitude of the site, so the site passes under it twice a day and not only at one tangent point.</summary>
    public const double LatitudeMarginDeg = 0.1;

    private const double Deg = 180.0 / Math.PI;

    public static double DeclinationDeg(Vector asymptote) => Math.Asin(Math.Clamp(asymptote.Z / asymptote.Length, -1.0, 1.0)) * Deg;

    /// <summary>The angle between the asymptote and the plane of an orbit with this normal, degrees. NaN without a normal.</summary>
    public static double OffPlaneDeg(Vector normal, Vector asymptote)
        => Math.Asin(Math.Clamp(Math.Abs(Dot(normal, asymptote)) / (normal.Length * asymptote.Length), 0.0, 1.0)) * Deg;

    /// <summary>The two prograde planes of the least inclination that hold the asymptote and pass over the latitude.</summary>
    public static (OrbitPlane First, OrbitPlane Second) Planes(Vector asymptote, double latitudeDeg)
    {
        double declination = DeclinationDeg(asymptote);
        double inc = Math.Min(90.0, Math.Max(Math.Abs(latitudeDeg) + LatitudeMarginDeg, Math.Abs(declination)));
        double along = Math.Atan2(asymptote.Y, asymptote.X);
        double fromNode = Math.Asin(Math.Clamp(Math.Tan(declination / Deg) / Math.Tan(inc / Deg), -1.0, 1.0));
        return (new OrbitPlane(inc, Turn((along - fromNode) * Deg)), new OrbitPlane(inc, Turn((along - Math.PI + fromNode) * Deg)));
    }

    /// <summary>The parts of a burn along the velocity, along the orbit normal and away from the centre.</summary>
    public static (double Prograde, double Normal, double Radial) Parts(Vector burn, Vector position, Vector velocity)
    {
        Vector normal = Vector.Cross(position, velocity);
        Vector radial = Vector.Cross(velocity, normal);
        return (Dot(burn, velocity) / velocity.Length, Dot(burn, normal) / normal.Length, Dot(burn, radial) / radial.Length);
    }

    private static double Turn(double degrees) => (degrees % 360.0 + 360.0) % 360.0;

    private static double Dot(Vector a, Vector b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
}
