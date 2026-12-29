using AdvancedFlightComputer.Planner.Engine;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Tests;

/// <summary>The air of the bodies as the game has it (Content/Core of build 2026.12.16.6121), and the bodies that the mock-up leaves out: Uranus, Neptune and Triton.</summary>
internal static class GameAir
{
    /// <summary>The profile of a body in the game: the pressure at zero altitude, Pa, the molar mass, kg/mol, and temperatures, K, at altitudes, km.</summary>
    private sealed record Profile(double Pressure, double Molar, (double Km, double K)[] Points);

    private static readonly Dictionary<string, Profile> Profiles = new()
    {
        ["VENUS"] = new(9.21e6, 0.043454, new[] { (0.0, 735.3), (5.0, 697.0), (10.0, 658.0), (15.0, 621.0), (20.0, 581.0), (25.0, 537.0), (30.0, 497.0), (35.0, 453.0), (40.0, 418.0), (45.0, 383.0), (50.0, 350.0), (55.0, 300.0),
            (60.0, 263.0), (65.0, 243.0), (70.0, 230.0), (75.0, 214.0), (80.0, 197.0), (85.0, 183.0), (90.0, 169.0), (100.0, 161.0), (110.0, 158.0), (120.0, 159.0), (130.0, 167.0), (140.0, 176.0), (150.0, 194.0) }),
        ["EARTH"] = new(101325.0, 0.028965, new[] { (0.0, 288.15), (11.019, 216.65), (20.063, 216.65), (32.162, 228.65), (47.35, 270.65), (51.413, 270.65), (71.802, 214.65), (86.0, 186.87), (91.0, 186.87), (95.0, 188.42), (100.0, 195.08),
            (105.0, 208.84), (110.0, 240.0), (115.0, 300.0), (120.0, 360.0), (130.0, 469.27), (140.0, 559.63), (150.0, 634.39) }),
        ["MARS"] = new(636.0, 0.043488, new[] { (0.0, 214.0), (5.0, 209.5), (10.0, 205.0), (20.0, 186.0), (30.0, 174.0), (40.0, 162.0), (50.0, 153.0), (60.0, 146.0), (70.0, 140.0), (80.0, 135.0), (90.0, 130.0), (100.0, 128.0), (110.0, 130.0),
            (120.0, 140.0), (130.0, 160.0), (150.0, 190.0), (200.0, 210.0) }),
        ["JUPITER"] = new(1e5, 0.0023141, new[] { (0.0, 166.0), (20.0, 128.0), (35.0, 109.0), (50.0, 114.0), (70.0, 135.0), (100.0, 155.0), (150.0, 165.0), (200.0, 158.0), (300.0, 180.0), (350.0, 210.0), (400.0, 370.0), (500.0, 545.0),
            (600.0, 670.0), (800.0, 875.0), (1000.0, 900.0) }),
        ["SATURN"] = new(1e5, 0.0021983, new[] { (0.0, 135.0), (50.0, 96.0), (90.0, 83.0), (106.0, 82.0), (150.0, 94.0), (200.0, 123.0), (250.0, 138.0), (300.0, 141.0), (350.0, 147.0), (400.0, 145.0), (600.0, 150.0), (870.0, 150.0), (1000.0, 200.0),
            (1500.0, 350.0), (2000.0, 400.0) }),
        ["TITAN"] = new(146700.0, 0.027311, new[] { (0.0, 93.65), (5.0, 88.0), (10.0, 83.0), (20.0, 77.0), (30.0, 72.5), (44.0, 70.4), (60.0, 75.0), (100.0, 135.0), (150.0, 160.0), (200.0, 175.0), (250.0, 186.0), (300.0, 180.0), (400.0, 165.0),
            (500.0, 152.0), (1000.0, 170.0) }),
        ["URANUS"] = new(1e5, 0.0023305, new[] { (0.0, 76.0), (25.0, 62.0), (50.0, 53.0), (70.0, 54.0), (100.0, 60.0), (200.0, 85.0), (320.0, 120.0), (400.0, 148.0), (480.0, 170.0), (800.0, 500.0), (2000.0, 600.0), (3000.0, 680.0), (5000.0, 800.0) }),
        ["NEPTUNE"] = new(1e5, 0.0024095, new[] { (0.0, 72.0), (20.0, 61.0), (45.0, 52.0), (100.0, 90.0), (175.0, 125.0), (275.0, 150.0), (500.0, 150.0), (900.0, 250.0), (1500.0, 480.0), (2300.0, 750.0) }),
        ["TRITON"] = new(1.4, 0.028005, new[] { (0.0, 38.0), (10.0, 50.0), (25.0, 48.0), (50.0, 49.0), (100.0, 55.0), (200.0, 65.0), (400.0, 95.0), (600.0, 100.0) }),
    };

    /// <summary>The air of a body with the density of the game, up to the top that the body has here. Null without one.</summary>
    public static EntryAir? Of(PlanBody b) => b.EntryAlt > 0.0 && Profiles.TryGetValue(b.Name, out Profile? p) && Conditions(p, b.Mu, b.Radius) is var at ? new EntryAir(b.Mu, b.Radius, b.EntryAlt, h => at(h).Density) : null;

    // As PhysicalAtmosphere of the game: layers with a steady lapse rate over the geopotential altitude, and the last temperature above them.
    private static Func<double, (double Pressure, double Density)> Conditions(Profile p, double mu, double radius)
    {
        double gas = 8.31446261815324 / p.Molar, pull = mu / (radius * radius) * 1000.0 / gas;
        double High(double h) => 1000.0 * radius * h / (radius + h);
        int n = p.Points.Length;
        double[] high = p.Points.Select(x => High(x.Km)).ToArray(), kelvin = p.Points.Select(x => x.K).ToArray(), rate = new double[n], pressure = new double[n];
        for (int i = 0; i < n - 1; i++)
            rate[i] = (kelvin[i + 1] - kelvin[i]) / (high[i + 1] - high[i]);
        double Layer(int i, double above) => rate[i] == 0.0 ? pressure[i] * Math.Exp(-pull * above / kelvin[i]) : pressure[i] * Math.Pow(1.0 + rate[i] * above / kelvin[i], -pull / rate[i]);
        pressure[0] = p.Pressure;
        for (int i = 1; i < n; i++)
            pressure[i] = Layer(i - 1, high[i] - high[i - 1]);
        return h =>
        {
            double at = High(Math.Max(0.0, h));
            int i = n - 1;
            while (i > 0 && high[i] > at)
                i--;
            double here = Layer(i, at - high[i]);
            return (here, here / (gas * (kelvin[i] + rate[i] * (at - high[i]))));
        };
    }

    // Where the game ends the air: under 1e-4 Pa and 1e-9 kg/m^3.
    private static double Top(Profile p, double mu, double radius)
    {
        Func<double, (double Pressure, double Density)> at = Conditions(p, mu, radius);
        bool Above(double h) => at(h) is { Pressure: < 1e-4, Density: < 1e-9 };
        double low = 0.0, high = 1.0;
        while (!Above(high))
            (low, high) = (high, 2.0 * high);
        for (int i = 0; i < 64; i++)
        {
            double middle = 0.5 * (low + high);
            (low, high) = Above(middle) ? (low, middle) : (middle, high);
        }
        return high;
    }

    /// <summary>The clock of the game starts this many days after that of the mock-up, which counts from J2000.</summary>
    private const double GameStart = 9464.5;
    private const double G = 6.6743e-20;

    /// <summary>The system with Uranus, Neptune and Triton in it. The mock-up does not have them, so its own comparisons run without.</summary>
    public static PlanSystem WithIceGiants(PlanSystem system)
    {
        PlanBody uranus = Planet(system.Mu, "URANUS", 25362.0, 8.6813e25, 2.884868668009094e9, 0.04674030784521282, 0.7715046771137, 74.04163324936681, 91.30136405887312, 749579493.83722992, 167.646683, 82.278322, 166.177439, -(17.0 + 14.0 / 60.0 + 24.0 / 3600.0));
        PlanBody neptune = Planet(system.Mu, "NEPTUNE", 24622.0, 1.02409e26, 4.50724231576114e9, 0.01138133706260087, 1.76859727763164, 131.7269095031692, 274.3220743935685, 642412304.1308462688, 228.99362, 28.52341, 255.080843, 16.0 + 6.0 / 60.0 + 36.0 / 3600.0);
        // Its orbit stands in the frame of Neptune. It goes round the other way.
        double mu = 2.1389e22 * G, rate = Math.Sqrt(neptune.Mu / Math.Pow(354759.0, 3.0)) * DayS;
        (V3 p, V3 q) = Axes(156.865, 131.721, 272.846);
        double top = Top(Profiles["TRITON"], mu, 1353.4);
        var triton = new PlanBody
        {
            Name = "TRITON", Mu = mu, Radius = 1353.4, EntryAlt = top, Parent = neptune, LowAlt = Math.Max(Low(top), 80.0), Sphere = 354759.0 * Math.Pow(mu / neptune.Mu, 0.4), SpinRate = rate / Deg, FacesParent = true,
            AxisX = neptune.AxisX, AxisY = neptune.AxisY, AxisZ = neptune.AxisZ, Orbit = new PlanEllipse(neptune.FromBody(p), neptune.FromBody(q), 354759.0, 0.0, -rate * GameStart, rate, neptune.Mu),
        };
        return new PlanSystem(system.Star, system.Mu, system.All.Concat(new[] { uranus, neptune, triton }));
    }

    private static double Low(double top) => Math.Ceiling(1.2 * top / 10.0) * 10.0;

    private static (V3 P, V3 Q) Axes(double inc, double node, double arg)
    {
        double i = inc * Deg, o = node * Deg, w = arg * Deg;
        return (new V3(Math.Cos(w) * Math.Cos(o) - Math.Sin(w) * Math.Sin(o) * Math.Cos(i), Math.Cos(w) * Math.Sin(o) + Math.Sin(w) * Math.Cos(o) * Math.Cos(i), Math.Sin(w) * Math.Sin(i)),
            new V3(-Math.Sin(w) * Math.Cos(o) - Math.Cos(w) * Math.Sin(o) * Math.Cos(i), -Math.Sin(w) * Math.Sin(o) + Math.Cos(w) * Math.Cos(o) * Math.Cos(i), Math.Cos(w) * Math.Sin(i)));
    }

    /// <param name="periapsis">Seconds on the clock of the game.</param>
    /// <param name="azimuth">Of the equator on the ecliptic, deg, as <paramref name="tilt"/>.</param>
    /// <param name="facing">The longitude that faces the star when the clock of the game starts, deg.</param>
    /// <param name="hours">The sidereal day, negative for a turn the other way.</param>
    private static PlanBody Planet(double star, string name, double radius, double mass, double a, double e, double inc, double node, double arg, double periapsis, double azimuth, double tilt, double facing, double hours)
    {
        double mu = mass * G, rate = Math.Sqrt(star / (a * a * a)) * DayS, top = Top(Profiles[name], mu, radius), az = azimuth * Deg, t = tilt * Deg, sphere = a * Math.Pow(mu / star, 0.4), spin = 24.0 * 360.0 / hours;
        (V3 p, V3 q) = Axes(inc, node, arg);
        var orbit = new PlanEllipse(p, q, a, e, -rate * (GameStart + periapsis / DayS), rate, star);
        V3 x = new(Math.Cos(az), Math.Sin(az), 0.0), z = new(-Math.Sin(az) * Math.Sin(t), Math.Cos(az) * Math.Sin(t), Math.Cos(t)), y = V3.Cross(z, x), sun = -orbit.At(GameStart).R;
        return new PlanBody
        {
            Name = name, Mu = mu, Radius = radius, EntryAlt = top, Giant = true, LowAlt = Low(top), Hill = sphere, Orbit = orbit, AxisX = x, AxisY = y, AxisZ = z,
            SpinRate = spin, Spin0 = Turn(Math.Atan2(V3.Dot(sun, y), V3.Dot(sun, x)) / Deg - facing - spin * GameStart, 360.0),
        };
    }
}
