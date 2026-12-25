namespace AdvancedFlightComputer.Routes.Engine;

/// <summary>
/// Search ranges that suit a pair of bodies, scaled by their orbits so a moon system gets hours where a planet system gets months.
/// For Earth to the outer planets they are those of the Yarnball web app: 2 to 5 years of launch dates, two Hohmann times and a year of flight, steps of 3 to 15 days.
/// </summary>
/// <param name="LaunchWindow">Length of the launch window, s.</param>
/// <param name="MaxLegTime">s.</param>
/// <param name="Step">Step of the date grid, s.</param>
public readonly record struct RouteDefaults(double LaunchWindow, double MaxLegTime, double Step)
{
    /// <summary>Dates the grid may have. The library allows more, but time and memory grow with the square.</summary>
    private const double MostDates = 3000.0;

    public static RouteDefaults For(double mu, double periodFrom, double periodTo)
    {
        double shorter = Math.Min(periodFrom, periodTo);
        double hohmann = Hohmann(mu, periodFrom, periodTo);
        double window = Math.Clamp(Synodic(periodFrom, periodTo), 2.0 * shorter, 5.0 * shorter);
        double longest = Math.Max(Math.Min(2.0 * hohmann + shorter, 15.0 * shorter), 1.2 * hohmann);
        return new RouteDefaults(window, longest, StepFor(mu, periodFrom, periodTo, window, longest));
    }

    /// <summary>The step for a launch window and leg time the player set.</summary>
    public static double StepFor(double mu, double periodFrom, double periodTo, double window, double maxLegTime)
    {
        double shorter = Math.Min(periodFrom, periodTo);
        double step = Math.Clamp(Hohmann(mu, periodFrom, periodTo) / 150.0, shorter / 122.0, shorter / 24.0);
        step = Math.Min(step, maxLegTime / 20.0);
        return Math.Max(step, (window + maxLegTime) / MostDates);
    }

    /// <summary>s. Infinite for equal periods.</summary>
    public static double Synodic(double a, double b) => 1.0 / Math.Abs(1.0 / a - 1.0 / b);

    /// <summary>Half the period of the ellipse between two circular orbits, s.</summary>
    public static double Hohmann(double mu, double periodA, double periodB)
        => Math.PI * Math.Sqrt(Math.Pow((Axis(mu, periodA) + Axis(mu, periodB)) / 2.0, 3) / mu);

    private static double Axis(double mu, double period) => Math.Cbrt(mu * period * period / (4.0 * Math.PI * Math.PI));

    /// <summary>
    /// The capture orbit from the lowest safe periapsis out to half of the sphere of influence, the cheapest one that stays well inside it. Circular where that leaves no room.
    /// </summary>
    public static EndOrbit LooseCapture(double safeRadius, double sphereOfInfluence)
    {
        double far = 0.5 * sphereOfInfluence;
        return far > safeRadius && safeRadius > 0.0 ? new EndOrbit(safeRadius, (far - safeRadius) / (far + safeRadius)) : new EndOrbit(safeRadius, 0.0);
    }
}
