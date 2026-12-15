#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System;
using Brutal.Numerics;
using KSA;
using AdvancedFlightComputer.Guidance.Numerics.Flight;
using AdvancedFlightComputer.Guidance.Scvx.ThreeDof;

/// <summary>
/// Measures the live vehicle and body into the 3-DOF glide-and-burn problem: the point-mass model in the landing-site frame, and the solver configs. The 3-DOF's counterpart of Ksa6DofSetup.
/// </summary>
public static class Ksa3DofSetup
{
    /// <summary>Attitude rate the plans may ask of the vehicle, rad/s.</summary>
    public const double RateMax = 10.0 * Math.PI / 180.0;

    /// <summary>Share of the flight computer's own turn-rate limit the plan may use; the rest is the attitude loop's.</summary>
    public const double RateLimitShare = 0.8;

    /// <summary>
    /// The fastest turn the plan may ask for, rad/s: RateMax, or less if the flight computer is limited to less. The stock profiles limit it to 30 (Strict), 5 (Balanced) or 1 deg/s (Relaxed); planned at 10 deg/s on Balanced, a booster fell 10 deg behind a burn's opening attitude (2026-11-18).
    /// </summary>
    public static double PlanRateMax(Vehicle vehicle)
    {
        double limit = vehicle?.FlightComputer?.RateLimit ?? 0.0;
        return limit > 0.0 && double.IsFinite(limit) ? Math.Min(RateMax, RateLimitShare * limit) : RateMax;
    }

    /// <summary>Share of the vehicle's turn acceleration the plan may use, the rest left to the attitude loop that follows it - the same idea as the throttle ceilings.</summary>
    public const double TurnAccelShare = 0.75;

    /// <summary>
    /// Fraction of the weaker lateral angular acceleration reported by stock, in rad/s^2.
    /// Uses gimbal authority when RCS cannot steer the craft.
    /// </summary>
    public static double TurnAccelLimit(Vehicle vehicle)
    {
        FlightComputer fc = vehicle?.FlightComputer;
        if (fc == null) return 0.0;
        double rcs = CoastTurnAccelLimit(vehicle);
        if (rcs > 0.0)
            return rcs;
        double tvc = Math.Min(fc.TvcTorqueAuthority.Y, fc.TvcTorqueAuthority.Z);
        if (!(tvc > 0.0) || !double.IsFinite(tvc))
        {
            // In the coast the live gimbal authority is zero until ignition.
            Ksa6DofSetup.Inertia(vehicle, out double ixx, out double iyy, out _);
            double inertia = Math.Max(ixx, iyy);
            double throttle = Math.Clamp(vehicle.GetMinThrottle(), 0.01, 1.0);
            tvc = inertia > 0.0 ? Ksa6DofSetup.LateralTorqueLimit(vehicle) * throttle / inertia : 0.0;
        }
        return tvc > 0.0 && double.IsFinite(tvc) ? TurnAccelShare * tvc : 0.0;
    }

    internal static double CoastTurnAccelLimit(Vehicle vehicle)
    {
        var fc = vehicle.FlightComputer;
        double rcs = Math.Min(fc.RcsTorqueAuthority.Y, fc.RcsTorqueAuthority.Z);
        return rcs > 0.0 && double.IsFinite(rcs) ? TurnAccelShare * rcs : 0.0;
    }

    /// <summary>
    /// The planner's model of this vehicle over this body, in the site frame: central gravity and the frame's rotation from the body, the aerodynamics from the boostback's sweep, and the lit engines' thrust and flow sampled from the game over throttle and pressure (<see cref="EngineTable"/>).
    /// </summary>
    /// <param name="rollRefLocal">The held roll's reference direction in the site frame (KsaPointMassModel.RollRef), or zero for a craft whose roll is not held: then the body-axis table is not read.</param>
    public static KsaPointMassModel BuildModel(Vehicle vehicle, IParentBody parent, KsaFrameBridge.SiteFrame frame,
                                               KsaAeroSweep.Result aero, out string error, double3 rollRefLocal = default)
    {
        error = "";
        (double vacuum, double flow) = KsaEnginePerf.UncappedAtPressure(vehicle, 0.0);
        if (!(vacuum > 0.0) || !(flow > 0.0))
        {
            error = "No active, supplied engine to plan a landing burn with.";
            return null;
        }
        double p0 = aero.Atmosphere?.SeaLevelPressure ?? 0.0;
        double seaLevel = p0 > 0.0 ? KsaEnginePerf.UncappedAtPressure(vehicle, p0).thrust : vacuum;
        double exitArea = p0 > 0.0 ? Math.Max((vacuum - seaLevel) / p0, 0.0) : 0.0;

        double3 centre = frame.PosToLocal(double3.Zero);
        double3 omega = frame.VecToLocal(parent.GetAngularVelocityCci());
        return new KsaPointMassModel
        {
            Mu = parent.Mu,
            MeanRadius = parent.MeanRadius,
            CentreX = centre.X, CentreY = centre.Y, CentreZ = centre.Z,
            OmegaX = omega.X, OmegaY = omega.Y, OmegaZ = omega.Z,
            Atmosphere = aero.Atmosphere,
            Drag = aero.Table,
            BodyAero = rollRefLocal.Length() > 0.5 ? aero.BodyAero : null,
            RollRefX = rollRefLocal.X, RollRefY = rollRefLocal.Y, RollRefZ = rollRefLocal.Z,
            LiftSlope = aero.LiftTable != null
                ? KsaPointMassModel.LiftSlopeTable(aero.MachGrid, aero.AlphaGridDeg, aero.LiftTable)
                : null,
            ReferenceArea = aero.ReferenceArea,
            VacuumThrust = vacuum,
            ExitArea = exitArea,
            MassFlow = flow,
            Engine = p0 > 0.0 ? EngineTable(vehicle, p0) : null,
        };
    }

    // Throttle breakpoints as fractions of the way from the minimum to full: close together near the minimum, where the nozzle's loss bends most.
    private static readonly double[] ThrottleSpacing = [0.0, 0.03, 0.07, 0.12, 0.18, 0.26, 0.35, 0.45, 0.56, 0.68, 0.84, 1.0];

    // Pressure breakpoints as fractions of sea level, a little past it for a site below the datum.
    private static readonly double[] PressureSpacing = [0.0, 0.05, 0.15, 0.3, 0.45, 0.6, 0.75, 0.9, 1.0, 1.1];

    /// <summary>
    /// The lit engines as the game computes them, over throttle from the minimum to full and over pressure from vacuum to past sea level. Read once, here on the main thread, so the solves on the worker read nothing of the game's. See EngineThrustTable for why the constant-loss law is not enough. Null if the game returns nothing usable, which leaves the model on that law.
    /// </summary>
    public static EngineThrustTable EngineTable(Vehicle vehicle, double seaLevelPressure)
    {
        double floor = Math.Clamp(vehicle.GetMinThrottle(), 0.01, 0.95);
        var throttles = new double[ThrottleSpacing.Length];
        for (int j = 0; j < throttles.Length; j++)
            throttles[j] = floor + (1.0 - floor) * ThrottleSpacing[j];
        var pressures = new double[PressureSpacing.Length];
        for (int i = 0; i < pressures.Length; i++)
            pressures[i] = PressureSpacing[i] * seaLevelPressure;

        var thrust = new double[pressures.Length * throttles.Length];
        var flow = new double[throttles.Length];
        for (int i = 0; i < pressures.Length; i++)
            for (int j = 0; j < throttles.Length; j++)
            {
                (double t, double m) = KsaEnginePerf.UncappedAtThrottle(vehicle, throttles[j], pressures[i]);
                if (!double.IsFinite(t) || !double.IsFinite(m) || !(m > 0.0))
                    return null;
                thrust[i * throttles.Length + j] = t;
                // The flow is the chamber's, the same at every pressure; read at the first.
                if (i == 0)
                    flow[j] = m;
            }
        return new EngineThrustTable(pressures, throttles, thrust, flow);
    }

    /// <summary>
    /// The glide-and-burn config (glideIntervals &gt; 0) or the burn-only one (0). Path limits soft and the terminal soft, the weights the offline closed loop was tuned with; ground and dry mass as state floors.
    /// </summary>
    /// <param name="comFloorM">The CoM's height over the site with the legs on the ground - the vehicle height - which is where the ground is for a plan that flies the CoM.</param>
    /// <param name="accelMaxMs2">Largest thrust acceleration the burn may plan, m/s^2, or 0 for none; see Scvx3DofConfig.AccelMax.</param>
    /// <param name="turnAccelRadS2">Largest turn acceleration the plan may use, rad/s^2, or 0 for none; see Scvx3DofConfig.AttitudeAccelMax and TurnAccelLimit.</param>
    /// <param name="floorMargin">The share of the thrust range the plan keeps in hand above the engines' minimum, for the burn tracker; see VehicleAutopilotState.LandingPlanFloorMargin.</param>
    /// <param name="sitePressurePa">Ambient pressure at the landing site, Pa, the thrust range is read at; NaN for the body's surface.</param>
    public static Scvx3DofConfig Config(Vehicle vehicle, int nodes, int glideIntervals, double alphaMaxDeg,
                                        double comFloorM = 0.0, double accelMaxMs2 = 0.0, double floorMargin = 0.0,
                                        double turnAccelRadS2 = 0.0, bool fixedGlideAttitude = false,
                                        double burnTiltPerSDeg = 0.0, double sitePressurePa = double.NaN)
    {
        var min = new double[PointMass3Dof.NX];
        var max = new double[PointMass3Dof.NX];
        Array.Fill(min, double.NegativeInfinity);
        Array.Fill(max, double.PositiveInfinity);
        // A CATCH'S GROUND IS ITS END, UNDER ITS SITE: the site is the catch point and the plan ends with the CoM a fitting's height below it (CatchAimRules.VehicleHeightM,
        // negative), so the floor goes down with it, as touchdown's does (Scvx6DofConfig.GroundFloorFor). Held at the site's 0, the retro glide's plans for a catch
        // ended on the floor, the fitting's height (about 30 m for a Super Heavy) short of their own soft end. A landing's vehicle height is never negative.
        min[PointMass3Dof.IR + 2] = double.IsFinite(comFloorM) ? comFloorM : 0.0;
        min[PointMass3Dof.IM] = Math.Max(vehicle.TotalMass - vehicle.PropellantMass, 1.0);
        double minimum = Math.Clamp(vehicle.GetMinThrottle(), 0.01, 0.95);
        // The margin as a share of the thrust range at the site, held under the hover line when the engines can go under the craft's weight (KsaEnginePerf.LandingPlanFloorThrottle): in throttle points it made the stock booster's planned minimum 1.24 of its weight against the engines' 0.85. The weight is the craft's now, at the glide, which the burn only lightens: the line it sets stays under the weight at the end of a burn that takes off up to a tenth of it.
        double floor = minimum;
        if (floorMargin > 0.0)
        {
            IParentBody body = vehicle.Orbit?.Parent;
            double pressure = double.IsFinite(sitePressurePa) ? sitePressurePa
                : body != null ? KsaEnginePerf.AmbientPressureAt(body, 0.0) : 0.0;
            double gravity = body != null ? body.Mu / (body.MeanRadius * body.MeanRadius) : 9.81;
            floor = KsaEnginePerf.LandingPlanFloorThrottle(vehicle, minimum, floorMargin, pressure, vehicle.TotalMass * gravity);
        }
        // Never under what the minimum throttle already gives at this mass: a limit below it could only ever be met through its slack.
        double minimumAccel = floor * KsaEnginePerf.UncappedAtPressure(vehicle, 0.0).thrust / Math.Max(vehicle.TotalMass, 1.0);
        return new Scvx3DofConfig
        {
            Nodes = nodes,
            GlideIntervals = glideIntervals,
            GlideAttitudeFixed = fixedGlideAttitude,
            ThrottleFloor = floor,
            AccelMax = accelMaxMs2 > 0.0 ? Math.Max(accelMaxMs2, 1.05 * minimumAccel) : 0.0,
            AlphaMaxDeg = Math.Clamp(alphaMaxDeg, 1.0, 45.0),
            StateMin = min,
            StateMax = max,
            TerminalAttitude = [0, 0, 1],
            AttitudeRateMax = PlanRateMax(vehicle),
            AttitudeAccelMax = Math.Max(turnAccelRadS2, 0.0),
            BurnTiltPerS = Math.Max(burnTiltPerSDeg, 0.0) * Math.PI / 180.0,
            UseAugmentedLagrangian = true,
            AttitudeAnchor = true,
            PathSlackWeight = 1e3,
            // Position above speed, as the 6-DOF's (see Ksa6DofSetup.TryBuild): a squeezed burn should arrive a little fast rather than stop at rest above the pad, which a booster that cannot throttle below its weight cannot recover from.
            TerminalMissWeight = 1e5,
            TerminalSpeedWeight = 1e4,
            // The approach line's rows are always there and bind only for a catch (Guidance3Dof.SetApproachLine): a tenth of the miss's weight, so lining up never moves the landing.
            ApproachLineWeight = 1e4,
            // The approach gate's rows likewise (2026-12-13, CatchApproachRules.RetroGateWeight): the speed along the line at ignition over its dead band, bound only for a
            // retro catch (ThreeDof.KeepApproachLine). AFC_X_GLIDE_GATE_W=0 allocates nothing.
            ApproachGateWeight = AdvancedFlightComputer.Features.LandingSites.CatchApproachRules.RetroGateWeightFor(TouchdownSwitches.GlideGateWeight),
            // The approach funnel's rows likewise (2026-12-13, CatchApproachRules.RetroFunnelWeight): the speed along the line on every glide node, bound only for a retro
            // catch (ThreeDof.KeepApproachLine). AFC_X_GLIDE_FUNNEL_W=0 allocates nothing.
            ApproachFunnelWeight = TouchdownSwitches.GlideFunnelOff ? 0.0 : AdvancedFlightComputer.Features.LandingSites.CatchApproachRules.RetroFunnelWeightFor(TouchdownSwitches.GlideFunnelWeight),
            GlideSigmaMax = 400,
            BurnSigmaMin = 1,
            BurnSigmaMax = 120,
        };
    }
}
