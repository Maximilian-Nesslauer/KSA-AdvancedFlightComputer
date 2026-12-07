using AdvancedFlightComputer.Guidance.Numerics;
using AdvancedFlightComputer.Guidance.Numerics.Flight;

namespace AdvancedFlightComputer.Guidance.Scvx.Ascent;

/// <summary>
/// The air an ascent flies through and the drag law it flies by, in SI, as <see cref="Dual"/>s so the dynamics can differentiate through them.
///
/// Abstract because two models use it. The game supplies KSA's own atmosphere, sampled, and the drag table sampled off the vehicle (<see cref="KsaAscentAtmosphere"/>); the offline check supplies the atmosphere launch3dof.py uses, so the port can be compared against that script number for number.
/// </summary>
public abstract class AscentAtmosphere
{
    /// <summary>Density at a geometric altitude above the mean radius, kg/m^3.</summary>
    public abstract Dual Density(Dual altitude);

    /// <summary>Speed of sound at an altitude, m/s. Only the drag coefficient's Mach axis reads it.</summary>
    public abstract Dual SpeedOfSound(Dual altitude);

    /// <summary>Ambient pressure at an altitude, Pa: the engines' back pressure.</summary>
    public abstract Dual Pressure(Dual altitude);

    /// <summary>Drag coefficient at a Mach number, nose-first, referenced to each stage's <see cref="AscentStage.DragArea"/>.</summary>
    public abstract Dual DragCoefficient(Dual mach);

    /// <summary>
    /// Drag coefficient at a Mach number and an angle of attack, radians from nose-first: the angle between the thrust axis and the air-relative velocity. The drag still acts straight against the relative wind; only its size depends on the attitude. The default ignores the attitude, which is launch3dof.py's law.
    /// </summary>
    public virtual Dual DragCoefficient(Dual mach, Dual angleOfAttack) => DragCoefficient(mach);

    /// <summary>
    /// The craft's body-axis force nose first (BodyAeroTable.NoseFirst, KsaAeroSweep.Result.NoseBodyAero), referenced like the drag to each stage's <see cref="AscentStage.DragArea"/>, or null for drag alone. Where set, the dynamics fly the whole force - lift and side force too - in place of the drag law (AscentDynamics, #216).
    /// </summary>
    public virtual BodyAeroTable? BodyForce => null;

    /// <summary>The same air with drag alone, no body-axis force: the plan job's last fall-back (AscentPlanJob).</summary>
    public virtual AscentAtmosphere DragOnly() => this;
}

/// <summary>
/// No air at all: an airless body. Density and pressure are zero everywhere, so drag, dynamic pressure and the q-alpha limit all drop out and every engine runs at its vacuum thrust.
/// </summary>
public sealed class VacuumAscentAtmosphere : AscentAtmosphere
{
    public static readonly VacuumAscentAtmosphere Instance = new();

    public override Dual Density(Dual altitude) => new(0.0);
    public override Dual SpeedOfSound(Dual altitude) => new(1.0);
    public override Dual Pressure(Dual altitude) => new(0.0);
    public override Dual DragCoefficient(Dual mach) => new(0.0);
}

/// <summary>
/// KSA's air: the game's layered atmosphere as KsaAeroSweep samples it, and the drag table sampled off the vehicle.
///
/// DRAG DEPENDS ON THE ANGLE OF ATTACK. launch3dof.py's drag depends on Mach alone. The game integrates pressure and skin friction over the surface of the craft, so the flanks add drag as soon as the body turns off the airflow, and a planner that treats the attitude as free flies degrees off the airflow wherever q-alpha allows it and meets much more drag there than it planned. So the table is read at the flown angle: alpha from nose-first, which is pi minus the table's retrograde-first angle. The drag acts straight against the relative wind.
///
/// LIFT AND SIDE FORCE come with a nose-first body-axis table (<see cref="BodyForce"/>, #216): the force the game applies at the pointing and roll flown, kept whole, which the dynamics then fly in place of the drag table. The drag table stays for the readouts and as the law of a problem without one.
///
/// The Mach axis carries what the game's pressure law does with the Mach number. The sweep measures every Mach row at sea level density and temperature, and the Mach number of a lookup is the airspeed over the sea level speed of sound (see AtmosphereModel), so the Reynolds number and the lower speed of sound at altitude are not modelled.
/// </summary>
public sealed class KsaAscentAtmosphere : AscentAtmosphere
{
    private readonly AtmosphereModel _atmosphere;
    private readonly AeroTable? _table;
    private readonly double _cd;

    /// <param name="atmosphere">The body's atmosphere, as KsaAeroSweep mirrors it.</param>
    /// <param name="table">Sampled drag table, or null to use <paramref name="constantCd"/>.</param>
    /// <param name="constantCd">Drag coefficient when there is no table.</param>
    /// <param name="bodyForce">The nose-first body-axis table (<see cref="AscentAtmosphere.BodyForce"/>), or null for drag alone.</param>
    public KsaAscentAtmosphere(AtmosphereModel atmosphere, AeroTable? table, double constantCd = 0.0, BodyAeroTable? bodyForce = null)
    {
        _atmosphere = atmosphere ?? throw new ArgumentNullException(nameof(atmosphere));
        _table = table;
        _cd = constantCd;
        if (bodyForce is { NoseFirst: false })
            throw new ArgumentException("The ascent's body-axis table must be taken nose first.", nameof(bodyForce));
        _bodyForce = bodyForce;
    }

    private readonly BodyAeroTable? _bodyForce;

    public override BodyAeroTable? BodyForce => _bodyForce;

    public override AscentAtmosphere DragOnly() => _bodyForce == null ? this : new KsaAscentAtmosphere(_atmosphere, _table, _cd);

    public AtmosphereModel Atmosphere => _atmosphere;

    /// <summary>The sampled drag table, or null for a constant coefficient.</summary>
    public AeroTable? Table => _table;

    public override Dual Density(Dual altitude) => _atmosphere.Density(altitude);
    public override Dual SpeedOfSound(Dual altitude) => _atmosphere.SpeedOfSoundAt(altitude);
    public override Dual Pressure(Dual altitude) => _atmosphere.Pressure(altitude);

    public override Dual DragCoefficient(Dual mach)
        => _table != null ? _table.Cd(mach, new Dual(_table.AlphaMaxRad)) : new Dual(_cd);

    public override Dual DragCoefficient(Dual mach, Dual angleOfAttack)
        => _table != null ? _table.Cd(mach, _table.AlphaMaxRad - angleOfAttack) : new Dual(_cd);
}

/// <summary>
/// One burn of the ascent, as launch3dof.py describes a stage: what it burns, what it drops when it is empty, and how hard it pushes.
///
/// THRUST CAN DEPEND ON BACK PRESSURE, which is the one place this departs from the script, where thrust is a constant per stage. KSA's engines lose thrust at sea level (and its nozzle model includes flow separation, so the loss is not linear in pressure), so a stage built from the game carries its thrust at a few pressures, and a spline through them gives the thrust at any altitude. The MASS FLOW does not depend on back pressure (DeLavalNozzleConfig.ComputePerformance), so the burn time to depletion is the same either way. A stage with no pressure table has constant thrust, which is exactly the script's model.
///
/// SOLID MOTORS RIDE ON TOP of the throttleable engines (issue #73). A stage splits into its liquid engines - the thrust, mass flow and pressure table above, scaled by the throttle - and the solids burning through it, a <see cref="AscentSolidBurn"/> against the stage's clock that the throttle cannot touch. Each of KSA's phases is a stage of its own, so a stage ends either where a solid burns out or where a liquid load runs dry, and one with a solid in it always has its duration pinned (<see cref="FixedBurnTime"/>). A liquid load can span stages: a core lit with its boosters keeps burning after they are gone, and <see cref="LiquidCarriesOver"/> says the next stage draws on the same load.
/// </summary>
public sealed class AscentStage
{
    private readonly CubicBSplineNd? _thrustVsPressure;

    /// <param name="thrust">Full-throttle thrust of the liquid engines, N. Used when there is no pressure table, and as the reference thrust otherwise. Zero only for a stage that burns solids alone.</param>
    /// <param name="massFlow">Full-throttle propellant mass flow of the liquid engines, kg/s; zero with them.</param>
    /// <param name="propellantMass">Propellant this stage burns, kg: its solids' grain plus the liquid it burns. For a stage whose liquid carries over, the liquid the seed burns in it; only the sum over the stages that share the load is binding.</param>
    /// <param name="jettisonMass">Structure dropped when this stage separates, kg. Zero for the last stage.</param>
    /// <param name="dragArea">Area the drag coefficient is referenced to, m^2.</param>
    /// <param name="pressureGrid">Strictly increasing back pressures, Pa, or null for constant thrust.</param>
    /// <param name="thrustAtPressure">Full-throttle thrust at each grid pressure, N.</param>
    /// <param name="throttleMin">This stage's throttle floor, a fraction of full thrust; NaN takes <see cref="AscentSettings.ThrottleMin"/>. A stage that cannot throttle keeps the script's 99 % whatever the vehicle-wide floor is: one of solids alone, whose thrust ignores the throttle anyway, and one whose liquid engines are held at full thrust.</param>
    /// <param name="solid">The solids burning through this stage, or null for none.</param>
    /// <param name="fixedBurnTime">This stage's duration, s, when something other than its liquid load ends it; NaN for a free burn time. Required with <paramref name="solid"/>.</param>
    /// <param name="liquidCarriesOver">The liquid engines keep burning the same load into the next stage.</param>
    /// <param name="seedThrottle">The liquid throttle the seed flies this stage at: below 1 for a core that has to outlast its boosters.</param>
    /// <param name="accelerationLimit">The highest thrust acceleration the plan may give this stage, m/s^2, as its thrust over its mass. Positive infinity for none. Only a stage of liquid engines alone can hold one, because solids follow their grain, not the throttle.</param>
    /// <param name="physicalThrottleMin">The hardware floor as a fraction of full thrust, including where the acceleration limit binds.</param>
    public AscentStage(double thrust, double massFlow, double propellantMass, double jettisonMass,
                       double dragArea, double[]? pressureGrid = null, double[]? thrustAtPressure = null,
                       double throttleMin = double.NaN, AscentSolidBurn? solid = null,
                       double fixedBurnTime = double.NaN, bool liquidCarriesOver = false, double seedThrottle = 1.0,
                       double accelerationLimit = double.PositiveInfinity, double physicalThrottleMin = 0.0)
    {
        bool liquid = thrust > 0.0 || massFlow > 0.0;
        if (liquid || solid == null)
        {
            if (!(thrust > 0.0) || !double.IsFinite(thrust))
                throw new ArgumentOutOfRangeException(nameof(thrust), thrust, "Thrust must be finite and positive.");
            if (!(massFlow > 0.0) || !double.IsFinite(massFlow))
                throw new ArgumentOutOfRangeException(nameof(massFlow), massFlow, "Mass flow must be finite and positive.");
        }
        else if (thrust != 0.0 || massFlow != 0.0)
        {
            throw new ArgumentException("A stage of solids alone has no liquid thrust or mass flow.");
        }
        if (solid != null && (!(fixedBurnTime > 0.0) || !double.IsFinite(fixedBurnTime) || fixedBurnTime > solid.Duration * (1.0 + 1e-9)))
            throw new ArgumentOutOfRangeException(nameof(fixedBurnTime), fixedBurnTime, "A stage with solids needs a burn time within its table.");
        if (!double.IsNaN(fixedBurnTime) && (!(fixedBurnTime > 0.0) || !double.IsFinite(fixedBurnTime)))
            throw new ArgumentOutOfRangeException(nameof(fixedBurnTime), fixedBurnTime, "A fixed burn time must be finite and positive.");
        if (liquidCarriesOver && !liquid)
            throw new ArgumentException("Only liquid engines can carry a load into the next stage.", nameof(liquidCarriesOver));
        if (!(seedThrottle > 0.0 && seedThrottle <= 1.0))
            throw new ArgumentOutOfRangeException(nameof(seedThrottle), seedThrottle, "The seed throttle must be in (0, 1].");
        if (!(propellantMass > 0.0) || !double.IsFinite(propellantMass))
            throw new ArgumentOutOfRangeException(nameof(propellantMass), propellantMass, "Propellant must be finite and positive.");
        if (!(jettisonMass >= 0.0) || !double.IsFinite(jettisonMass))
            throw new ArgumentOutOfRangeException(nameof(jettisonMass), jettisonMass, "Jettisoned mass must be finite and non-negative.");
        if (!(dragArea >= 0.0) || !double.IsFinite(dragArea))
            throw new ArgumentOutOfRangeException(nameof(dragArea), dragArea, "Drag area must be finite and non-negative.");
        if (!(accelerationLimit > 0.0))
            throw new ArgumentOutOfRangeException(nameof(accelerationLimit), accelerationLimit, "The acceleration limit must be positive.");
        if (double.IsFinite(accelerationLimit) && (solid != null || !liquid))
            throw new ArgumentException("Only a stage of liquid engines alone can hold an acceleration limit.", nameof(accelerationLimit));
        if (!(physicalThrottleMin >= 0.0 && physicalThrottleMin <= 1.0))
            throw new ArgumentOutOfRangeException(nameof(physicalThrottleMin));

        Thrust = thrust;
        MassFlow = massFlow;
        PropellantMass = propellantMass;
        JettisonMass = jettisonMass;
        DragArea = dragArea;
        if (!double.IsNaN(throttleMin) && !(throttleMin > 0.0 && throttleMin <= 1.0))
            throw new ArgumentOutOfRangeException(nameof(throttleMin), throttleMin, "The throttle floor must be in (0, 1].");
        ThrottleMin = throttleMin;
        PhysicalThrottleMin = physicalThrottleMin;
        Solid = solid;
        FixedBurnTime = fixedBurnTime;
        LiquidCarriesOver = liquidCarriesOver;
        SeedThrottle = seedThrottle;
        AccelerationLimit = accelerationLimit;

        if (liquid && pressureGrid != null && thrustAtPressure != null && pressureGrid.Length >= 2)
        {
            if (thrustAtPressure.Length != pressureGrid.Length)
                throw new ArgumentException("One thrust per grid pressure.", nameof(thrustAtPressure));
            foreach (double t in thrustAtPressure)
                if (!(t > 0.0) || !double.IsFinite(t))
                    throw new ArgumentException("Every tabulated thrust must be finite and positive.", nameof(thrustAtPressure));
            PressureGrid = (double[])pressureGrid.Clone();
            ThrustAtPressure = (double[])thrustAtPressure.Clone();
            // Linear edges: a pressure past the table (a pad below the mean radius, say) extrapolates along the slope rather than flattening, so the derivative stays continuous.
            _thrustVsPressure = CubicBSplineNd.Fit(PressureGrid, ThrustAtPressure, EdgeMode.Linear);
        }
    }

    private AscentStage(double dragArea, double coastMinSeconds, double coastMaxSeconds,
                        double jettisonMass, double coastSeedSeconds, bool liquidCarriesOver)
    {
        if (!(dragArea >= 0.0) || !double.IsFinite(dragArea))
            throw new ArgumentOutOfRangeException(nameof(dragArea), dragArea, "Drag area must be finite and non-negative.");
        if (!(coastMinSeconds >= 0.0) || !double.IsFinite(coastMinSeconds))
            throw new ArgumentOutOfRangeException(nameof(coastMinSeconds), coastMinSeconds, "Coast minimum duration must be finite and non-negative.");
        if (!(coastMaxSeconds >= coastMinSeconds) || !double.IsFinite(coastMaxSeconds))
            throw new ArgumentOutOfRangeException(nameof(coastMaxSeconds), coastMaxSeconds, "Coast maximum duration must be finite and at least the minimum.");
        if (!(jettisonMass >= 0.0) || !double.IsFinite(jettisonMass))
            throw new ArgumentOutOfRangeException(nameof(jettisonMass), jettisonMass, "Jettisoned mass must be finite and non-negative.");
        if (!double.IsNaN(coastSeedSeconds) && (!(coastSeedSeconds >= 0.0) || !double.IsFinite(coastSeedSeconds)))
            throw new ArgumentOutOfRangeException(nameof(coastSeedSeconds), coastSeedSeconds, "Coast seed duration must be finite and non-negative, or NaN.");

        IsCoast = true;
        CoastMinSeconds = coastMinSeconds;
        CoastMaxSeconds = coastMaxSeconds;
        CoastSeedSeconds = coastSeedSeconds;
        DragArea = dragArea;
        JettisonMass = jettisonMass;
        ThrottleMin = double.NaN;
        FixedBurnTime = double.NaN;
        LiquidCarriesOver = liquidCarriesOver;
        SeedThrottle = 1.0;
        AccelerationLimit = double.PositiveInfinity;
    }

    /// <summary>Creates a variable-duration ballistic coast stage with zero thrust and zero propellant flow.</summary>
    public static AscentStage Coast(double dragArea, double minSeconds = 0.0, double maxSeconds = 1800.0,
                                    double jettisonMass = 0.0, double seedSeconds = double.NaN,
                                    bool liquidCarriesOver = false)
        => new(dragArea, minSeconds, maxSeconds, jettisonMass, seedSeconds, liquidCarriesOver);

    public bool IsCoast { get; }
    public double CoastMinSeconds { get; }
    public double CoastMaxSeconds { get; }
    /// <summary>Seed coast duration, s, or NaN to seed analytically from the Keplerian orbit.</summary>
    public double CoastSeedSeconds { get; }

    public double Thrust { get; }
    public double MassFlow { get; }
    public double PropellantMass { get; }
    public double JettisonMass { get; }
    public double DragArea { get; }
    /// <summary>This stage's own throttle floor, or NaN for the problem's.</summary>
    public double ThrottleMin { get; }
    public double PhysicalThrottleMin { get; }
    public double[]? PressureGrid { get; }
    public double[]? ThrustAtPressure { get; }

    /// <summary>The solids burning through this stage, or null.</summary>
    public AscentSolidBurn? Solid { get; }

    /// <summary>This stage's duration when a solid burn or a held throttle fixes it, s; NaN when its liquid load does.</summary>
    public double FixedBurnTime { get; }

    /// <summary>The liquid engines keep burning the same load in the next stage.</summary>
    public bool LiquidCarriesOver { get; }

    /// <summary>The liquid throttle the seed flies this stage at.</summary>
    public double SeedThrottle { get; }

    /// <summary>The highest thrust acceleration the plan may give this stage, m/s^2, or positive infinity.</summary>
    public double AccelerationLimit { get; }

    public bool HasLiquid => MassFlow > 0.0;
    public bool IsPinned => !double.IsNaN(FixedBurnTime);

    /// <summary>A copy with another jettison mass, propellant and carry-over: what the planner does to the last stage of a truncated stack.</summary>
    public AscentStage With(double propellantMass, double jettisonMass, bool liquidCarriesOver)
        => IsCoast
            ? Coast(DragArea, CoastMinSeconds, CoastMaxSeconds, jettisonMass, CoastSeedSeconds, liquidCarriesOver)
            : new(Thrust, MassFlow, propellantMass, jettisonMass, DragArea, PressureGrid, ThrustAtPressure,
                  ThrottleMin, Solid, FixedBurnTime, liquidCarriesOver, SeedThrottle, AccelerationLimit, PhysicalThrottleMin);

    /// <summary>A copy with another throttle floor, a fraction of full thrust. The acceleration limit still scales it down where full thrust would pass the limit.</summary>
    public AscentStage WithThrottleMin(double throttleMin)
        => IsCoast
            ? this
            : new(Thrust, MassFlow, PropellantMass, JettisonMass, DragArea, PressureGrid, ThrustAtPressure,
                  throttleMin, Solid, FixedBurnTime, LiquidCarriesOver, SeedThrottle, AccelerationLimit, PhysicalThrottleMin);

    /// <summary>Exhaust velocity at the reference thrust, m/s, solids at their mean over the stage - for the dV readout only.</summary>
    public double ExhaustVelocity
    {
        get
        {
            if (IsCoast)
                return 0.0;
            if (Solid == null)
                return Thrust / MassFlow;
            double t = FixedBurnTime;
            return (Thrust * t + Solid.Impulse(0.0, t)) / (MassFlow * t + Solid.Propellant(0.0, t));
        }
    }

    /// <summary>Full-throttle burn time, s: the pinned one if there is one, or the nominal coast seed for a coast stage.</summary>
    public double FullBurnTime => IsCoast
        ? (double.IsFinite(CoastSeedSeconds) ? CoastSeedSeconds : 0.5 * (CoastMinSeconds + CoastMaxSeconds))
        : (IsPinned ? FixedBurnTime : PropellantMass / MassFlow);

    /// <summary>Full-throttle thrust of the liquid engines at a back pressure, N.</summary>
    public Dual MaxThrust(Dual pressure)
    {
        if (!HasLiquid)
            return new Dual(0.0);
        if (_thrustVsPressure == null)
            return new Dual(Thrust);
        Span<double> p = stackalloc double[1] { pressure.V };
        Span<double> value = stackalloc double[1];
        Span<double> grad = stackalloc double[1];
        _thrustVsPressure.EvaluateWithGradient(p, value, grad);
        return new Dual(value[0], grad[0] * pressure.D);
    }
}

/// <summary>
/// Tuning of the ascent SCvx, with launch3dof.py's values as the defaults. Scales and tolerances are in the script's canonical units (length = body radius, mu = 1, mass = lift-off mass) except where a name says seconds or metres.
///
/// THE STATE TRUST SCALES ARE THE SCRIPT'S, CARRIED TO OTHER BODIES BY THE CANONICAL UNITS. The script sets 500 km and 1000 m/s for Earth; here they are that fraction of the body radius and of the canonical speed, which is the same thing on Earth and shrinks sensibly on a small moon, where a 500 km box would never bind.
/// </summary>
public sealed class AscentSettings
{
    public int NodesPerStage = 60;
    public int CoastNodes = 25;

    /// <summary>
    /// Throttle floor as a fraction of full thrust, for every stage that does not set its own. The script's 99 %.
    ///
    /// NOT 100 %. The floor is imposed as the halfspace tangent to it in the reference thrust direction, and together with the ceiling cone that leaves a spherical cap: at 99 % the thrust can turn up to arccos(0.99) = 8.1 deg per iteration. At 100 % the cap closes to a point and the thrust direction could never move from the seed's.
    /// </summary>
    public double ThrottleMin = 0.99;

    /// <summary>
    /// How far the drag's angle of attack is rounded at alpha = 0, in sin(alpha): |w| becomes |w|^2 / sqrt(|w|^2 + e^2) (see AscentDynamics). KSA's drag grows with |sin alpha| from a corner at alpha = 0, and SCvx cannot linearise through a corner. Rounding it keeps nose-on drag exact and underestimates the drag of flying off the airflow, by at most 0.3 e in sin(alpha), at sin(alpha) = 0.8 e (2.3 deg at 0.05). A smaller e models more of that drag and costs more iterations: on 2stage_new, 0.02 to 0.1 leave 7 to 34 m/s of it out (263 m/s nose-first) and take 264 to 70 iterations (27 nose-first), and all deliver within 30 kg of each other once that is paid; 0.05 leaves 18 m/s out in 83.
    /// </summary>
    public double AlphaRounding = 0.05;

    /// <summary>Fraction of the q and q-alpha limits the linearised constraints enforce.</summary>
    public double PathBackoff = 0.98;

    /// <summary>q and q-alpha are imposed only where the reference q exceeds this, Pa.</summary>
    public double QActive = 100.0;

    // Trust region and defect scales (launch3dof.py XS_POS, XS_VEL, Dscale, SIG_SCALE).
    public double PositionTrust = 500e3 / 6378137.0;
    public double VelocityTrust = 1000.0 / Math.Sqrt(3.986004418e14 / 6378137.0);
    public double PositionDefectScale = 0.05;
    public double SigmaTrustSeconds = 300.0;
    public double SigmaMinSeconds = 20.0;
    public double SigmaMaxSeconds = 700.0;

    // Weights.
    public double RhoVirtualControl = 1e5;
    public double RhoTerminal = 1e5;
    public double RhoPath = 1.0;
    /// <summary>Linear penalty weight on thrust-acceleration limit slacks s_g.</summary>
    public double RhoAccel = 100.0;
    public double SmoothingWeight = 4e-3;
    /// <summary>Scales per-node control trust box by local throttle cap on high-TWR stages.</summary>
    public bool ScaleControlTrust = true;
    /// <summary>Evaluates nonlinear acceleration merit against PathBackoff (s_g only; q and q-alpha stay at 1.0).</summary>
    public bool ExactBackoffMerit = true;

    // Convergence.
    public double PredictedTolerance = 1e-5;
    public double DefectTolerance = 1e-4;
    public double TerminalTolerance = 2e-5;
    public double PathTolerance = 2e-3;
    public int MaxIterations = 350;

    // Trust-region schedule.
    public double TrustInitial = 0.10;
    /// <summary>
    /// The script's floor is 2e-3. Drag that grows with the angle of attack (AscentDynamics) is curved in the thrust direction, and the subproblem, linear in it, runs every step to the edge of its box. At 2e-3 that overshoot leaves dynamics defects whose penalty the next step promises to remove, the predicted gain never falls below about 3e-5, and the plan crawls a kilogram an iteration until it stalls short of converging - 400 kg short on 2stage_new with AlphaRounding 0.02. A smaller floor lets the ratio test shrink the box until the curvature no longer shows. The Saturn V check never shrinks below 8e-3, so its runs are the script's.
    /// </summary>
    public double TrustMin = 5e-4;
    public double TrustMax = 0.30;
    public double RhoAccept = 0.0;
    public double RhoShrink = 0.25;
    public double RhoGrow = 0.7;
    public double Shrink = 0.5;
    public double Grow = 1.5;
    public int StallMax = 6;

    /// <summary>
    /// The most predicted gain, as a fraction of the lift-off mass, a stall may leave and still be flown (<see cref="AscentSolution.Usable"/>). Its reference must also pass every feasibility gate.
    ///
    /// A STALL WITH THE GATES MET IS A PLAN THAT CANNOT BE PROVEN OPTIMAL, NOT ONE THAT CANNOT BE FLOWN. At the smallest trust region the box cannot shrink, so each rejection repeats the same subproblem and the same step. The model's last promise can then sit above PredictedTolerance only because the curvature its linearisation leaves out is larger than the gain. #120's interstellar mk1 (a 461 km/s exhaust, 24 g limit) stalled at 6e-5, about 2 kg, on the plan that a TrustMin of 1e-4 or 2e-4, or a PredictedTolerance of 1e-4, each converge to exactly. 1e-3 (35 kg on that vehicle) allows such a stall and refuses one stopped far from the optimum. The 3-DOF entry guidance publishes a stalled cold solve inside its physical gate for the same reason.
    /// </summary>
    public double StallAcceptGain = 1e-3;

    /// <summary>The plane turn's trust box, radians per unit of trust region (see <see cref="AscentProblem.PlaneTurnMin"/>): at the largest region, 0.3, about 0.9 deg, or 3.4 minutes of Earth's spin, a step.</summary>
    public double PlaneTurnTrust = 0.05;

    /// <summary>
    /// The price of turning the plane at all, as lift-off mass per radian of turn. A tie-break, so a plan whose propellant does not care keeps the plane, and the launch, where it was asked for rather than wandering inside the bounds; LINEAR, so it holds a flat case exactly at no turn while moving a real optimum only where the propellant it saves per radian falls below the price. A QUADRATIC price could not do both: one strong enough to hold GS-2 (whose last stage only burns its shortest allowed burn, so its mass to orbit is the same at every launch time, and which wandered 377 to 450 s late at weaker prices) held the Saturn V into 51.6 deg 160 s short of its best launch time, 50 kg down. At 1e-3 GS-2 stays exactly on its window, 2stage_controlled and NewRocket_1 leave 118 and 114 s early for the 40 and 80 kg the sweep finds there, and the Saturn V lands within 60 s of its sweep's best; 1e-4 and 3e-4 let GS-2 wander again.
    /// </summary>
    public double PlaneTurnPrice = 1e-3;

    /// <summary>
    /// The booster reserve's trust box, as lift-off mass per unit of trust region (AscentProblem.Recovery).
    ///
    /// NOT TIGHT. The reserve enters the subproblem only through linear rows - the stage's burn and the drop at separation - so it needs no box of its own beyond keeping a step near where the booster's need was linearised. At 0.02 a trust region shrunk by an unrelated rejection to 0.002 let it move 6.5 kg a step on a 164 t stack, and the solve stopped when its gain per step fell below PredictedTolerance, keeping 16 t for a booster that needed 4 t. At 0.2 the same problem converges in 43 iterations with the reserve at the need.
    /// </summary>
    public double RecoveryTrust = 0.2;

    /// <summary>
    /// Solve a booster's free reserve from the plan with the reserve held as set, rather than from a seed (AscentScvx.Solve).
    ///
    /// OFF: ONE SOLVE, straight from the seed. The warm start's two held solves found a better local optimum, but not by much for their cost, measured in Release on the dumped problems of 2026-11-05: boosters_controlled 27.18 t to orbit in 18 s against 25.85 t in 7 s from the seed, 2stage_controlled 10.51 t in 25 s against 10.42 t in 4 s. Skipping only the second hold was the worst of both, 24.62 t in 15 s.
    /// </summary>
    public bool RecoveryWarmStart = false;

    /// <summary>With RecoveryWarmStart, when the plan held at the reserve as set falls short of its own booster's need, hold it once more at that need before freeing it (AscentScvx.Solve).</summary>
    public bool RecoveryHoldAtNeed = true;

    /// <summary>Price of the recovery row's slack, per unit of lift-off mass the booster is short. Far above the propellant's own price of one, so a plan never buys mass to orbit by leaving the booster short.</summary>
    public double RhoRecovery = 1e3;

    /// <summary>The recovery gate: the booster may be short by at most this fraction of the lift-off mass. 1e-4 is 16 kg on a 160 t stack.</summary>
    public double RecoveryTolerance = 1e-4;

    // Seed: a flown gravity turn with a searched kick angle.
    public double PitchOverSpeed = 130.0;       // m/s, air-relative
    public double FinalBurnFraction = 0.8;

    /// <summary>
    /// End the seed's last burn when the orbital energy reaches the target's, rather than after FinalBurnFraction of its load (the script). See AscentSeed.Build. Off reproduces the script's seed exactly.
    /// </summary>
    public bool SeedEnergyCutoff = true;

    /// <summary>Seeds whose path violation is within this fraction of the least any seed manages (plus as much again) tie on it; see AscentSeed.Search. Zero is the script's cost.</summary>
    public double SeedPathBand = 0.1;

    /// <summary>launch3dof.py's own seed: the last stage burns 80 % of its load, and the kick is scanned linearly over 1-4 deg. It reproduces the script's run iteration for iteration; the default converges to the same optimum from a better start.</summary>
    public AscentSettings UseScriptSeed()
    {
        SeedEnergyCutoff = false;
        SeedPathBand = 0.0;
        KickMinDeg = 1.0;
        KickMaxDeg = 4.0;
        KickScan = 13;
        KickScanLog = false;
        return this;
    }
    public int SeedSubsteps = 20;
    /// <summary>
    /// The kick scan. The script scans 1 to 4 deg linearly, which brackets a Saturn V; a KSA stack at twice its thrust-to-weight needs ten times the kick to turn over at all before its first stage burns out, so the default scans 0.25 to 30 deg on a log scale, fine where small kicks live and coarse where large ones do. <see cref="UseScriptSeed"/> restores the script's.
    /// </summary>
    public double KickMinDeg = 0.25;
    public double KickMaxDeg = 30.0;
    public int KickScan = 25;
    public bool KickScanLog = true;
    public double KickToleranceDeg = 1e-3;
    public double BadSeedCost = 1e3;

    /// <summary>
    /// How many times the kick scan may slide its window when the best sample lands on an edge. The script only warns there; sliding keeps the scan usable for a vehicle whose best kick is outside 1-4 deg, and never runs for one whose best kick is inside it, so the script's own case is unchanged.
    /// </summary>
    public int KickWindowSlides = 4;

    /// <summary>Clarabel tolerance, iteration cap, and persistent workspace settings per subproblem.</summary>
    public double SubproblemEps = 1e-6;
    public int SubproblemMaxIterations = 200;
    public bool UseClarabelPersistent = true;
    public bool ClarabelIterativeRefinement = false;
    /// <summary>Ruiz equilibration iterations on Clarabel workspace build (-1 for Clarabel default 10, 0 to disable).</summary>
    public int ClarabelEquilibrateMaxIter = -1;
}

/// <summary>
/// The minimum-propellant ascent, in SI, in a body-centred inertial frame whose +z is the spin axis - KSA's CCI, and the script's ECI.
///
/// Five insertion conditions: the radius, the speed, r . v, and the two plane conditions. The script targets a circular orbit, where r . v is zero; <see cref="TargetRadialRate"/> generalises it to any point on an ellipse, so an elliptical target orbit is inserted into at a point with its own flight-path angle. Where along the orbit the vehicle arrives is left free, exactly as in the script.
/// </summary>
public sealed class AscentProblem
{
    public required double Mu { get; init; }
    /// <summary>Mean radius: the canonical length unit and the atmosphere's datum.</summary>
    public required double BodyRadius { get; init; }
    /// <summary>Spin rate about +z, rad/s. The atmosphere co-rotates.</summary>
    public required double Omega { get; init; }

    /// <summary>Lift-off position and velocity, inertial, m and m/s.</summary>
    public required double[] R0 { get; init; }
    public required double[] V0 { get; init; }
    /// <summary>Lift-off mass, kg: every stage's propellant, every jettison, and what reaches orbit.</summary>
    public required double M0 { get; init; }

    public required AscentStage[] Stages { get; init; }
    public required AscentAtmosphere Atmosphere { get; init; }

    /// <summary>Radius the trajectory must stay above, m.</summary>
    public required double GroundRadius { get; init; }

    public required double TargetRadius { get; init; }
    public required double TargetSpeed { get; init; }
    /// <summary>r . v at insertion, m^2/s: r v sin(flight-path angle). Zero for a circular orbit or at an apsis.</summary>
    public double TargetRadialRate { get; init; }
    /// <summary>Unit normal of the target plane, along r x v.</summary>
    public required double[] PlaneNormal { get; init; }

    public double QMax { get; init; } = 35000.0;
    public double QAlphaMax { get; init; } = 3500.0;

    /// <summary>
    /// How far the solver may turn the target plane about the body's spin axis (z), radians, east positive; both zero hold it where <see cref="PlaneNormal"/> puts it. The plan reports the turn it chose in <see cref="AscentSolution.PlaneTurn"/>.
    ///
    /// ONE VARIABLE, TWO MEANINGS. The body and its air are symmetric about the spin axis and turn with it, so a lift-off delayed by t is the same problem as lifting off now into the plane turned by -Omega t: only the insertion's two plane rows read the turn. For a plane fixed in space (a target's) the turn is a launch delay, -turn / Omega. For a plane that is only an inclination, it is a change of LAN, flown now.
    /// </summary>
    public double PlaneTurnMin { get; init; }
    public double PlaneTurnMax { get; init; }

    /// <summary>
    /// The boosters the plan brings home, each with the reserve the solve chooses for it (AscentRecovery); empty keeps the stage list's reserves fixed.
    ///
    /// SEVERAL AT ONCE (#130). A heavy's side boosters and its core each keep their own reserve, from their own separations. Boosters that leave on one stage share that stage's reserve, since one throttle drains them alike: each of them is an entry with the same stage, flow share, dry mass and starting reserve, and its own site, and the shared reserve is held to the costliest of their sites.
    /// </summary>
    public IReadOnlyList<AscentRecovery> Recoveries { get; init; } = [];

    /// <summary>The first booster the plan brings home (<see cref="Recoveries"/>), or null; setting it makes it the only one.</summary>
    public AscentRecovery? Recovery
    {
        get => Recoveries.Count > 0 ? Recoveries[0] : null;
        init => Recoveries = value == null ? [] : [value];
    }

    /// <summary>This problem with <paramref name="recovery"/> as its only booster, or none; the settings object is shared.</summary>
    public AscentProblem WithRecovery(AscentRecovery? recovery) => WithRecoveries(recovery == null ? [] : [recovery]);

    /// <summary>This problem with <paramref name="recoveries"/> as its boosters; the settings object is shared.</summary>
    public AscentProblem WithRecoveries(IReadOnlyList<AscentRecovery> recoveries) => new()
    {
        Mu = Mu, BodyRadius = BodyRadius, Omega = Omega, R0 = R0, V0 = V0, M0 = M0, Stages = Stages,
        Atmosphere = Atmosphere, GroundRadius = GroundRadius, TargetRadius = TargetRadius, TargetSpeed = TargetSpeed,
        TargetRadialRate = TargetRadialRate, PlaneNormal = PlaneNormal, QMax = QMax, QAlphaMax = QAlphaMax,
        PlaneTurnMin = PlaneTurnMin, PlaneTurnMax = PlaneTurnMax, LiftoffDirection = LiftoffDirection, PadRoll = PadRoll, PadClearanceM = PadClearanceM, RollAngleRad = RollAngleRad, Settings = Settings,
        Recoveries = recoveries,
    };

    /// <summary>This problem with the first booster's reserve, and that of every booster leaving on its stage, starting at <paramref name="reserveKg"/> instead (AscentProblem.Recovery): that much more dropped with it, its stage burning that much over its flow share less, and a side booster's core burning its own share of that in the next stage (AscentRecovery.FlowShare).</summary>
    public AscentProblem WithInitialReserve(double reserveKg)
    {
        AscentRecovery rec = Recovery ?? throw new InvalidOperationException("no booster to keep a reserve in");
        var stages = (AscentStage[])Stages.Clone();
        AscentStage b = stages[rec.Stage];
        double d = reserveKg - rec.InitialReserveKg;
        stages[rec.Stage] = b.With(b.PropellantMass - d / rec.FlowShare, b.JettisonMass + d, b.LiquidCarriesOver);
        if (rec.FlowShare < 1.0)
        {
            AscentStage core = stages[rec.Stage + 1];
            stages[rec.Stage + 1] = core.With(core.PropellantMass + d * (1.0 / rec.FlowShare - 1.0), core.JettisonMass, core.LiquidCarriesOver);
        }
        return new AscentProblem
        {
            Mu = Mu, BodyRadius = BodyRadius, Omega = Omega, R0 = R0, V0 = V0, M0 = M0, Stages = stages,
            Atmosphere = Atmosphere, GroundRadius = GroundRadius, TargetRadius = TargetRadius, TargetSpeed = TargetSpeed,
            TargetRadialRate = TargetRadialRate, PlaneNormal = PlaneNormal, QMax = QMax, QAlphaMax = QAlphaMax,
            PlaneTurnMin = PlaneTurnMin, PlaneTurnMax = PlaneTurnMax, LiftoffDirection = LiftoffDirection, PadRoll = PadRoll, PadClearanceM = PadClearanceM, RollAngleRad = RollAngleRad, Settings = Settings,
            Recoveries = Recoveries.Select(r => r.Stage == rec.Stage ? r.WithInitialReserve(reserveKg) : r).ToArray(),
        };
    }

    /// <summary>This problem with its pad clearance pinned straight up through <paramref name="clearanceM"/> (<see cref="PadClearanceM"/>; NaN for none); the settings object is shared.</summary>
    public AscentProblem WithPadClearance(double clearanceM) => new()
    {
        Mu = Mu, BodyRadius = BodyRadius, Omega = Omega, R0 = R0, V0 = V0, M0 = M0, Stages = Stages,
        Atmosphere = Atmosphere, GroundRadius = GroundRadius, TargetRadius = TargetRadius, TargetSpeed = TargetSpeed,
        TargetRadialRate = TargetRadialRate, PlaneNormal = PlaneNormal, QMax = QMax, QAlphaMax = QAlphaMax,
        PlaneTurnMin = PlaneTurnMin, PlaneTurnMax = PlaneTurnMax, LiftoffDirection = LiftoffDirection, PadRoll = PadRoll, PadClearanceM = clearanceM, RollAngleRad = RollAngleRad, Settings = Settings,
        Recoveries = Recoveries,
    };

    /// <summary>This problem with the plane free to turn between <paramref name="min"/> and <paramref name="max"/>, radians; the settings object is shared.</summary>
    public AscentProblem WithPlaneTurn(double min, double max) => new()
    {
        Mu = Mu, BodyRadius = BodyRadius, Omega = Omega, R0 = R0, V0 = V0, M0 = M0, Stages = Stages,
        Atmosphere = Atmosphere, GroundRadius = GroundRadius, TargetRadius = TargetRadius, TargetSpeed = TargetSpeed,
        TargetRadialRate = TargetRadialRate, PlaneNormal = PlaneNormal, QMax = QMax, QAlphaMax = QAlphaMax,
        PlaneTurnMin = min, PlaneTurnMax = max, LiftoffDirection = LiftoffDirection, PadRoll = PadRoll, PadClearanceM = PadClearanceM, RollAngleRad = RollAngleRad, Settings = Settings, Recoveries = Recoveries,
    };

    /// <summary>This problem with another atmosphere and q-alpha limit, Pa rad: the plan job's fall-backs when lift cannot be solved for (AscentPlanJob). The settings object is shared.</summary>
    public AscentProblem WithAero(AscentAtmosphere atmosphere, double qAlphaMax) => new()
    {
        Mu = Mu, BodyRadius = BodyRadius, Omega = Omega, R0 = R0, V0 = V0, M0 = M0, Stages = Stages,
        Atmosphere = atmosphere, GroundRadius = GroundRadius, TargetRadius = TargetRadius, TargetSpeed = TargetSpeed,
        TargetRadialRate = TargetRadialRate, PlaneNormal = PlaneNormal, QMax = QMax, QAlphaMax = qAlphaMax,
        PlaneTurnMin = PlaneTurnMin, PlaneTurnMax = PlaneTurnMax, LiftoffDirection = LiftoffDirection, PadRoll = PadRoll, PadClearanceM = PadClearanceM, RollAngleRad = RollAngleRad, Settings = Settings,
        Recoveries = Recoveries,
    };

    /// <summary>
    /// Straight up at lift-off: the first thrust is pinned parallel to this. Null takes the lift-off air-relative velocity, as the script does.
    /// </summary>
    public double[]? LiftoffDirection { get; init; }

    /// <summary>The clearance height, roll timeout and steering rate of a solid launch with a pinned first burn: straight up until ClearanceM is climbed and MaxSeconds more have passed (0: none, the pitch-over from the clearance), and the first stage's steering turned at no more than MaxTurnRateDegS from node to node.</summary>
    public sealed record RollProgram(double ClearanceM, double MaxSeconds, double MaxTurnRateDegS = 5.0);

    public RollProgram? PadRoll { get; init; }

    /// <summary>
    /// THE PAD CLEARANCE, m, for a pad ascent: the plan's thrust is pinned straight up (the pad's zenith, turning with the body) at every first-stage node up to the first at or after the time it takes to climb this far, liquid first stage or solid alike. NaN (the default) pins node 0 alone. A <see cref="PadRoll"/> plans its own hold to its own ClearanceM and takes precedence.
    ///
    /// WHY THE PLAN HOLDS IT TOO (2026-12-07). The flight holds the command straight up until the vehicle is 1.25 times its height above the pad (GuidanceWindow.PadHold) whatever the plan says. A plan pinned at node 0 alone was already some degrees off vertical by then - 4.7 deg at the clearance on Test Vehicle 1 - so the command was let go behind the plan and had to catch it up, at 2.6 deg/s. The user asked for the plan to be pinned vertical through the clearance instead, so the two agree and nothing is left to catch up on release. Pinned directions only: no turn-rate or attitude-rate rows, which the user rejected for the solver on #171.
    /// </summary>
    public double PadClearanceM { get; init; } = double.NaN;

    /// <summary>
    /// The roll the ascent holds about its thrust axis, radians, as GuidanceWindow.AscentRollRef builds it: body y is the plane's -n square to the thrust axis, turned by this about it. Only a body-axis force reads it (AscentAtmosphere.BodyForce), and only an airframe that is not symmetric about its axis cares.
    /// </summary>
    public double RollAngleRad { get; init; }

    public AscentSettings Settings { get; init; } = new();

    /// <summary>What is left when the last stage is empty, kg: the mass floor.</summary>
    public double FinalMassFloor
    {
        get
        {
            double m = M0;
            for (int i = 0; i < Stages.Length; i++)
            {
                m -= Stages[i].PropellantMass;
                if (i < Stages.Length - 1)
                    m -= Stages[i].JettisonMass;
            }
            return m;
        }
    }

    /// <summary>Why this problem cannot be solved, or empty if it can.</summary>
    public string Validate()
    {
        if (!(Mu > 0.0) || !(BodyRadius > 0.0) || !double.IsFinite(Omega))
            return "the body is not valid";
        if (R0 is not { Length: 3 } || V0 is not { Length: 3 } || PlaneNormal is not { Length: 3 })
            return "the lift-off state is not valid";
        foreach (double x in R0.Concat(V0).Concat(PlaneNormal))
            if (!double.IsFinite(x))
                return "the lift-off state is not finite";
        if (Stages == null || Stages.Length == 0)
            return "there are no stages";
        if (Stages[0].IsCoast)
            return "the first stage cannot be a coast";
        for (int i = 0; i < Stages.Length; i++)
        {
            if (!Stages[i].LiquidCarriesOver)
                continue;
            if (Stages[i].IsCoast && (i == 0 || !Stages[i - 1].LiquidCarriesOver))
                return $"coast stage {i + 1} cannot carry a liquid load without a preceding carry-over stage";
            int next = i + 1;
            while (next < Stages.Length && Stages[next].IsCoast && Stages[next].LiquidCarriesOver)
                next++;
            if (next >= Stages.Length || !Stages[next].HasLiquid)
                return $"stage {i + 1} carries its liquid load into {(next >= Stages.Length ? "nothing" : "a stage with no liquid engines")}";
        }
        if (!(M0 > 0.0))
            return "the lift-off mass is not positive";
        if (!(FinalMassFloor > 0.0))
            return $"the stages burn and drop more than the vehicle weighs ({FinalMassFloor:F0} kg left)";
        if (!(TargetRadius > BodyRadius) || !(TargetSpeed > 0.0))
            return "the target orbit is not above the surface";
        if (!(QMax > 0.0) || !(QAlphaMax > 0.0))
            return "the structural limits must be positive";
        if (PadRoll is { } roll && (!Stages[0].IsPinned || Stages[0].Solid == null
            || !double.IsFinite(roll.ClearanceM) || !(roll.ClearanceM > 0.0)
            || !double.IsFinite(roll.MaxSeconds) || !(roll.MaxSeconds >= 0.0)
            || !double.IsFinite(roll.MaxTurnRateDegS) || !(roll.MaxTurnRateDegS > 0.0)))
            return "the pad roll program needs a fixed solid burn, clearance height, roll timeout and turn rate";
        if (!double.IsNaN(PadClearanceM) && !(double.IsFinite(PadClearanceM) && PadClearanceM > 0.0))
            return "the pad clearance must be a positive height, or none";
        if (!double.IsFinite(PlaneTurnMin) || !double.IsFinite(PlaneTurnMax) || PlaneTurnMin > PlaneTurnMax)
            return "the plane-turn bounds are not valid";
        for (int i = 0; i < Recoveries.Count; i++)
        {
            AscentRecovery r = Recoveries[i];
            if (r == null)
                return "a recovered booster is missing";
            if (r.Validate(this) is { Length: > 0 } recovery)
                return recovery;
            // Boosters leaving on one stage share its reserve, so they must agree on everything that reserve is.
            for (int j = 0; j < i; j++)
            {
                AscentRecovery o = Recoveries[j];
                if (o.Stage == r.Stage && (o.FlowShare != r.FlowShare || o.BoosterDryKg != r.BoosterDryKg || o.BoostersOnStage != r.BoostersOnStage || o.InitialReserveKg != r.InitialReserveKg))
                    return $"the boosters leaving at stage {r.Stage + 1} disagree on the reserve they share";
            }
        }
        return "";
    }
}
