using AdvancedFlightComputer.Routes.Engine;

/// <summary>Orbital mechanics written apart from the library, to check its answers: a numerical integrator, and ellipses from elements.</summary>
internal static class Kepler
{
    /// <summary>Two-body motion by fourth-order Runge-Kutta, with steps that shrink near the centre.</summary>
    public static (Vector Position, Vector Velocity) Propagate(double mu, Vector r, Vector v, double seconds)
    {
        double t = 0.0;
        while (t < seconds)
        {
            double h = Math.Min(0.002 * Math.Sqrt(Math.Pow(r.Length, 3) / mu), seconds - t);
            Vector Pull(Vector p) => p * (-mu / Math.Pow(p.Length, 3));
            Vector k1r = v, k1v = Pull(r);
            Vector k2r = v + k1v * (h / 2), k2v = Pull(r + k1r * (h / 2));
            Vector k3r = v + k2v * (h / 2), k3v = Pull(r + k2r * (h / 2));
            Vector k4r = v + k3v * h, k4v = Pull(r + k3r * h);
            r += (k1r + k2r * 2 + k3r * 2 + k4r) * (h / 6);
            v += (k1v + k2v * 2 + k3v * 2 + k4v) * (h / 6);
            t += h;
        }
        return (r, v);
    }

    /// <summary>State on an ellipse. Angles in degrees.</summary>
    public static (Vector Position, Vector Velocity) State(double mu, double a, double e, double inclination, double node, double periapsis, double meanAnomaly, double seconds)
    {
        double n = Math.Sqrt(mu / (a * a * a));
        double m = meanAnomaly * Math.PI / 180.0 + n * seconds;
        double x = m;
        for (int k = 0; k < 100; k++)
            x -= (x - e * Math.Sin(x) - m) / (1 - e * Math.Cos(x));
        double b = a * Math.Sqrt(1 - e * e), rate = n / (1 - e * Math.Cos(x));
        double i = inclination * Math.PI / 180.0, o = node * Math.PI / 180.0, w = periapsis * Math.PI / 180.0;
        Vector p = new(Math.Cos(o) * Math.Cos(w) - Math.Sin(o) * Math.Sin(w) * Math.Cos(i), Math.Sin(o) * Math.Cos(w) + Math.Cos(o) * Math.Sin(w) * Math.Cos(i), Math.Sin(w) * Math.Sin(i));
        Vector q = new(-Math.Cos(o) * Math.Sin(w) - Math.Sin(o) * Math.Cos(w) * Math.Cos(i), -Math.Sin(o) * Math.Sin(w) + Math.Cos(o) * Math.Cos(w) * Math.Cos(i), Math.Cos(w) * Math.Sin(i));
        return (p * (a * (Math.Cos(x) - e)) + q * (b * Math.Sin(x)), p * (-a * Math.Sin(x) * rate) + q * (b * Math.Cos(x) * rate));
    }
}

/// <summary>Test systems with an independent source of where the bodies are.</summary>
internal sealed record TestSystem(double Mu, (string Name, double A, double E, double I, double Node, double Peri, double M, double BodyMu, double Radius)[] Bodies)
{
    public (Vector Position, Vector Velocity) State(int k, double t)
    {
        var b = Bodies[k];
        return Kepler.State(Mu, b.A, b.E, b.I, b.Node, b.Peri, b.M, t);
    }

    public double Period(int k) => Math.Tau * Math.Sqrt(Math.Pow(Bodies[k].A, 3) / Mu);

    public Vector Pole(int k)
    {
        (Vector r, Vector v) = State(k, 0.0);
        return Vector.Cross(r, v);
    }

    public RouteSystem Create(int from = 0) => RouteSystem.Create(Mu, Pole(from), [.. Bodies.Select((b, k) =>
    {
        (Vector r, Vector v) = State(k, 0.0);
        return new RouteBody(b.Name, r, v, Period(k), b.BodyMu, b.Radius, b.Radius * 1.05);
    })]);

    /// <summary>The moons of Jupiter, a small station among them, and an orbit nearly over the poles.</summary>
    public static readonly TestSystem Jupiter = new(1.26687e17,
    [
        ("Io", 421.8e6, 0.0041, 0.04, 43, 84, 342, 5.9599e12, 1821.6e3),
        ("Europa", 671.1e6, 0.0094, 0.47, 219, 89, 172, 3.2027e12, 1560.8e3),
        ("Ganymede", 1070.4e6, 0.0013, 0.18, 63, 192, 317, 9.8878e12, 2631.2e3),
        ("Callisto", 1882.7e6, 0.0074, 0.19, 298, 53, 181, 7.1793e12, 2410.3e3),
        ("Station", 850e6, 0.02, 1.5, 30, 10, 200, 0, 0),
        ("Leda", 11165e6, 0.16, 27, 217, 272, 228, 7.3e8, 10.8e3),
    ]);

    /// <summary>Planets at about a tenth of real size, the scale some system mods use.</summary>
    public static readonly TestSystem Small = new(1.1723328e18,
    [
        ("Moho", 5.263e9, 0.2, 7, 70, 15, 180, 1.6860938e11, 250e3),
        ("Eve", 9.832e9, 0.01, 2.1, 15, 0, 180, 8.1717302e12, 790e3),
        ("Kerbin", 13.599e9, 0.0, 0, 0, 0, 180, 3.5316e12, 670e3),
        ("Duna", 20.726e9, 0.051, 0.06, 135.5, 0, 180, 3.0136321e11, 370e3),
        ("Jool", 68.773e9, 0.05, 1.304, 52, 0, 6, 2.82528e14, 6200e3),
    ]);
}
