#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System;
using Brutal.Numerics;
using KSA;
using AdvancedFlightComputer.Core;

// FlightComputer.VehicleConfigInfo has no main-engine totals, so this adapter calculates them.
internal static class KsaEnginePerf
{
    // FlightComputer.SolveGLoadThrottleCap holds thrust to this fraction of the structural load limit FlightComputer.MaxGLoad.
    private const float StockGLoadMargin = 0.9f;
    private const float StandardGravity = 9.80665f;

    // Configuration totals include inactive engines and do not depend on fuel supply.
    // Thrust is in N and mass flow is in kg/s.
    internal static (double thrust, double massFlow) Vacuum(Vehicle vehicle)
    {
        if (vehicle?.Parts == null)
            return (0.0, 0.0);
        double thrust = 0.0, massFlow = 0.0;
        foreach (EngineController engine in vehicle.Parts.Modules.Get<EngineController>())
        {
            thrust += engine.VacuumData.ThrustMax.Length();
            massFlow += engine.VacuumData.MassFlowRateMax;
        }
        return (thrust, massFlow);
    }

    internal static double VacuumThrust(Vehicle vehicle) => Vacuum(vehicle).thrust;

    /// <summary>The vacuum thrust of the ACTIVE engines only, N: the engines a landing group or staging left off push nothing, unlike in VacuumThrust's configuration total.</summary>
    internal static double ActiveVacuumThrust(Vehicle vehicle)
    {
        double thrust = 0.0;
        foreach (EngineController engine in vehicle.Parts.Modules.Get<EngineController>())
            if (engine.IsActive)
                thrust += engine.VacuumData.ThrustMax.Length();
        return thrust;
    }

    /// <summary>
    /// The thrust the craft's engines (EngineController) give now, N, summed over their nozzles: the main engines only. Not Vehicle.ComputeLiveThrust, which sums every rocket nozzle on the craft, the RCS thrusters' among them, so any RCS pulse reads as an engine burning (2026-11-20: the first pulse in the boostback glide handed the attitude back to the stock flight computer for the rest of the glide).
    /// </summary>
    internal static double LiveEngineThrust(Vehicle vehicle)
    {
        if (vehicle?.Parts?.States == null
            || !ModuleStateful<RocketNozzle, RocketNozzleState, EmptyStruct, RocketNozzleFxState>
                .TryGetFrom(vehicle.Parts.States, out var nozzles))
            return 0.0;
        double thrust = 0.0;
        foreach (EngineController engine in vehicle.Parts.Modules.Get<EngineController>())
        {
            if (engine.Rockets == null)
                continue;
            foreach (Rocket rocket in engine.Rockets)
                foreach (RocketCore core in rocket.Cores)
                    foreach (RocketNozzle nozzle in core.Nozzles)
                    {
                        double t = nozzles.States[nozzle.StatesIdx].Performance.TotalThrust;
                        if (double.IsFinite(t))
                            thrust += Math.Abs(t);
                    }
        }
        return thrust;
    }

    internal static double VacuumExhaustVelocity(Vehicle vehicle)
    {
        (double thrust, double massFlow) = Vacuum(vehicle);
        return massFlow > 0.0 ? thrust / massFlow : 0.0;
    }

    // Full-throttle capability includes active, supplied engines even when EngineOn is false.
    // Like every throttle evaluation below except the configuration totals, it stops at StructuralThrottleCap, because stock never delivers more in Manual.
    internal static (double thrust, double massFlow) AtPressure(Vehicle vehicle, double ambientPressure)
        => ActivePerformance(vehicle, 1.0, ambientPressure);

    internal static double ActiveThrustCapability(Vehicle vehicle, double ambientPressure)
        => AtPressure(vehicle, ambientPressure).thrust;

    // Full-throttle capability without StructuralThrottleCap, for a planner that receives StructuralAccelerationLimit as its own bound.
    // The capped figure is a thrust at the present mass, and planning with it as a constant would let the planned acceleration grow as propellant burns.
    internal static (double thrust, double massFlow) UncappedAtPressure(Vehicle vehicle, double ambientPressure)
        => RawPerformance(vehicle, 1.0, ambientPressure);

    // The same at any throttle, held to the vehicle's minimum below it, for a planner sampling the whole thrust curve.
    internal static (double thrust, double massFlow) UncappedAtThrottle(Vehicle vehicle, double throttle, double ambientPressure)
        => RawPerformance(vehicle, throttle, ambientPressure);

    // The thrust acceleration FlightComputer.SolveGLoadThrottleCap holds, m/s^2, computed in float as stock does.
    // Before the worker has measured the vehicle, FlightComputer.MaxGLoad is still 0, so the limit comes from VehicleStructuralLimits.EffectiveMaxGLoad of the bounding sphere, the same source FlightComputer.ReadMeasurements uses.
    // Positive infinity when there is no flight computer.
    internal static double StructuralAccelerationLimit(Vehicle vehicle)
    {
        FlightComputer fc = vehicle?.FlightComputer;
        if (fc == null)
            return double.PositiveInfinity;
        float maxGLoad = fc.MaxGLoad > 0f
            ? fc.MaxGLoad
            : (float)VehicleStructuralLimits.EffectiveMaxGLoad(vehicle.Props.ComputeBoundingSphereRadiusAsmb());
        double limit = StockGLoadMargin * maxGLoad * StandardGravity;
        return limit > 0.0 && double.IsFinite(limit) ? limit : double.PositiveInfinity;
    }

    // The same limit for a vehicle of bounding radius radiusM that is not flying on its own yet (a booster still on the stack), m/s^2: VehicleStructuralLimits.EffectiveMaxGLoad with stock's margin.
    internal static double StructuralAccelerationLimitAtRadius(double radiusM)
    {
        double limit = StockGLoadMargin * (float)VehicleStructuralLimits.EffectiveMaxGLoad(radiusM) * StandardGravity;
        return limit > 0.0 && double.IsFinite(limit) ? limit : double.PositiveInfinity;
    }

    internal static double ThrustAtThrottle(Vehicle vehicle, double throttle, double ambientPressure)
        => ActivePerformance(vehicle, throttle, ambientPressure).thrust;

    internal static (double thrust, double massFlow) AtThrottle(Vehicle vehicle, double throttle, double ambientPressure)
        => ActivePerformance(vehicle, throttle, ambientPressure);

    internal static double MinimumPulse(Vehicle vehicle)
    {
        double pulse = 0;
        foreach (EngineController engine in vehicle.Parts.Modules.Get<EngineController>())
            if (engine.IsActive)
                foreach (Rocket rocket in engine.Rockets)
                    pulse = Math.Max(pulse, rocket.MinimumPulseTime);
        return pulse;
    }

    // Rocket.ApplyCommand can keep a started minimum pulse burning after the engine-off command.
    internal static double RemainingMinimumPulse(Vehicle vehicle)
    {
        ReadOnlySpan<RocketState> states = RocketStates.Of(vehicle.Parts);
        if (states.IsEmpty) return 0;
        double remaining = 0;
        foreach (EngineController engine in vehicle.Parts.Modules.Get<EngineController>())
            foreach (Rocket rocket in engine.Rockets)
                remaining = Math.Max(remaining, states[rocket.StatesIdx].MinThrustTimeRemaining);
        return remaining;
    }

    private static (double thrust, double massFlow) ActivePerformance(Vehicle vehicle, double throttle, double ambientPressure)
        => RawPerformance(vehicle, Math.Min(throttle, StructuralThrottleCap(vehicle, ambientPressure)), ambientPressure);

    // FlightComputer.ComputeControl caps a Manual engine throttle at FlightComputer.SolveGLoadThrottleCap, and guidance flies in Manual, so a command above this throttle is never delivered.
    // Mirrors that solve from the MaxGLoad and mass FlightComputer.CopyFrom brings back to the main thread, with the linear estimate followed by two fixed-point refinements, clamped to the minimum throttle.
    // Returns 1 when the flight computer has not measured the vehicle yet or the engines cannot reach the limit.
    internal static double StructuralThrottleCap(Vehicle vehicle, double ambientPressure)
    {
        FlightComputer fc = vehicle?.FlightComputer;
        if (fc == null)
            return 1.0;
        double limitN = StockGLoadMargin * fc.MaxGLoad * StandardGravity * fc.TotalMassPropsBody.Mass;
        if (!(limitN > 0.0))
            return 1.0;
        // EngineController.VacuumData is the full-throttle thrust of every engine with no ambient pressure, which only lowers nozzle thrust.
        // Engines whose vacuum total stays under the limit cannot reach it, so the usual case returns here without a performance evaluation.
        if (!(VacuumThrust(vehicle) > limitN))
            return 1.0;
        double full = RawPerformance(vehicle, 1.0, ambientPressure).thrust;
        if (!(full > limitN))
            return 1.0;
        double minimum = Math.Clamp(vehicle.GetMinThrottle(), 0.0, 1.0);
        double cap = Math.Clamp(limitN / full, minimum, 1.0);
        for (int i = 0; i < 2; i++)
        {
            double thrust = RawPerformance(vehicle, cap, ambientPressure).thrust;
            if (!(thrust > 0.0))
                break;
            cap = Math.Clamp(cap * limitN / thrust, minimum, 1.0);
        }
        return cap;
    }

    // A combustion or thermal core sets its chamber pressure from the throttle, which is what RocketControllerData.ComputeFromRockets models.
    // A gas generator follows the throttle too, because GasGeneratorRocket.ComputeGasGeneratorConditions derives its flow from the conditions of the chamber at that throttle.
    // A solid motor ignores the throttle, and an AntimatterRamCore delivers what its ram speed and jet power allow rather than what ComputeConditions reports, so neither can follow a guidance command.
    internal static bool FollowsThrottle(RocketCore core) => core is Combustor or ThermalCore or GasGeneratorCore;

    internal static bool FollowsThrottle(Rocket rocket)
    {
        foreach (RocketCore core in rocket.Cores)
            if (!FollowsThrottle(core))
                return false;
        return true;
    }

    // Uncapped performance at a commanded throttle.
    // liquidOnly leaves out every engine with a core that does not follow the throttle.
    private static (double thrust, double massFlow) RawPerformance(Vehicle vehicle, double throttle, double ambientPressure,
                                                                   bool liquidOnly = false)
    {
        if (vehicle?.Parts?.States == null || !double.IsFinite(throttle) || !double.IsFinite(ambientPressure)
            || !ModuleStateful<EngineController, EngineControllerState, EngineControllerGlobalState, EmptyStruct>
                .TryGetFrom(vehicle.Parts.States, out var states)
            || !ModuleStateful<Rocket, RocketState, EmptyStruct, EmptyStruct>
                .TryGetFrom(vehicle.Parts.States, out var rocketStates))
            return (0.0, 0.0);

        // Vehicle.PrepareWorker applies the vehicle floor. ComputeActivePerformance then applies each rocket's floor through RocketControllerData.ComputeFromRockets.
        float command = (float)Math.Clamp(throttle, vehicle.GetMinThrottle(), 1.0);
        float pressure = (float)Math.Clamp(ambientPressure, 0.0, float.MaxValue);
        double thrust = 0.0, massFlow = 0.0;
        foreach (var engine in states.ModulesAndStates)
        {
            if (!engine.Module.IsActive || !engine.State.IsPropellantAvailable
                || engine.Module.Rockets == null || engine.Module.Rockets.Length == 0)
                continue;
            Rocket[] rockets = engine.Module.Rockets;
            if (liquidOnly && Array.Exists(rockets, rocket => !FollowsThrottle(rocket)))
                continue;
            bool allSupplied = true;
            foreach (Rocket rocket in rockets)
                allSupplied &= rocketStates.States[rocket.StatesIdx].IsPropellantAvailable;
            RocketControllerData data;
            if (allSupplied)
                data = engine.Module.ComputeActivePerformance(in engine.State, vehicle.TotalMassPropsAsmb.Offset, pressure, command);
            else
            {
                // Rocket.UpdateRockets marks a controller supplied when any rocket has fuel.
                // Sum only supplied rockets, while preserving the controller's vector sum.
                data = RocketControllerData.Zero;
                for (int i = 0; i < rockets.Length; i++)
                {
                    if (!rocketStates.States[rockets[i].StatesIdx].IsPropellantAvailable)
                        continue;
                    RocketControllerData rocketData = RocketControllerData.ComputeFromRockets(
                        rockets.AsSpan(i, 1), pressure, command);
                    data.ThrustMax += rocketData.ThrustMax;
                    data.MassFlowRateMax += rocketData.MassFlowRateMax;
                }
            }
            double force = data.ThrustMax.Length();
            if (!double.IsFinite(force) || !float.IsFinite(data.MassFlowRateMax))
                return (0.0, 0.0);
            thrust += force;
            massFlow += data.MassFlowRateMax;
        }
        return (thrust, massFlow);
    }

    internal static bool SupportsThrottleControl(Vehicle vehicle)
        => GetThrottleControlStatus(vehicle) == ThrustStatus.Available;

    internal static ThrustStatus GetThrottleControlStatus(Vehicle vehicle)
    {
        if (vehicle?.Parts?.States == null
            || !ModuleStateful<EngineController, EngineControllerState, EngineControllerGlobalState, EmptyStruct>
                .TryGetFrom(vehicle.Parts.States, out var states)
            || !ModuleStateful<Rocket, RocketState, EmptyStruct, EmptyStruct>
                .TryGetFrom(vehicle.Parts.States, out var rocketStates))
            return ThrustStatus.NoAuthority;
        bool any = false;
        foreach (var engine in states.ModulesAndStates)
        {
            bool supplied = engine.Module.IsActive && engine.State.IsPropellantAvailable;
            if (engine.Module.Rockets == null || engine.Module.Rockets.Length == 0)
            {
                if (supplied)
                    return ThrustStatus.NoAuthority;
                continue;
            }
            foreach (Rocket rocket in engine.Module.Rockets)
            {
                RocketState state = rocketStates.States[rocket.StatesIdx];
                if (!FollowsThrottle(rocket))
                {
                    // SolidRocket.Update can keep a motor burning after its controller is disabled.
                    // IsNonzero also covers ignition and shutdown transitions.
                    // An inactive, unignited motor does not block liquid control.
                    if (state.IsNonzero() || (supplied && state.IsPropellantAvailable))
                        return ThrustStatus.UnsupportedEngine;
                    continue;
                }
                if (supplied && state.IsPropellantAvailable)
                    any = true;
            }
        }
        return any ? ThrustStatus.Available : ThrustStatus.NoAuthority;
    }

    internal enum ThrustStatus { Off, Available, BelowMinimum, AboveMaximum, NoAuthority, UnsupportedEngine, InvalidDemand }

    internal readonly record struct ThrustCommand(double Throttle, double DeliveredThrust, ThrustStatus Status)
    {
        internal bool EngineOn => Throttle > 0.0;
        internal string Message => Status switch
        {
            ThrustStatus.BelowMinimum => "Thrust demand is below the engine minimum.",
            ThrustStatus.AboveMaximum => "Thrust demand exceeds available thrust.",
            ThrustStatus.NoAuthority => "No active engine has thrust available.",
            ThrustStatus.UnsupportedEngine => "Throttle control requires active liquid engines.",
            ThrustStatus.InvalidDemand => "Thrust demand is not finite.",
            _ => ""
        };
    }

    internal static ThrustCommand CommandForThrust(Vehicle vehicle, double demandN, double ambientPressure)
    {
        if (!double.IsFinite(demandN))
            return new(0.0, 0.0, ThrustStatus.InvalidDemand);
        ThrustStatus status = GetThrottleControlStatus(vehicle);
        if (status != ThrustStatus.Available)
            return new(0.0, 0.0, status);
        return InvertThrust(demandN, vehicle.GetMinThrottle(),
            throttle => RawPerformance(vehicle, throttle, ambientPressure).thrust,
            StructuralThrottleCap(vehicle, ambientPressure));
    }

    /// <summary>A landing plan's floor is held under this share of the craft's weight whenever the engines' own minimum is (LandingPlanFloorThrottle).</summary>
    internal const double LandingFloorHoverTwr = 0.9;

    /// <summary>
    /// The throttle a landing plan's floor sits at (VehicleAutopilotState.LandingPlanFloorMargin): the engines' minimum plus <paramref name="margin"/> of the THRUST range above it, at <paramref name="ambientPressure"/>, so the tracker has thrust to take off. Held under LandingFloorHoverTwr of <paramref name="weightN"/> when the engines' minimum is, so a craft that can hover is planned as one that can.
    ///  WHY IN THRUST. The margin was throttle points, and under back pressure the thrust is steepest at the bottom of the range: the nozzle loses the same newtons at any throttle. On the 2026-11-21 stock booster, 10 % throttle gave 149 kN at the pad and 15 % gave 249 kN, so five points made the plan's minimum 1.24 of the weight against the engines' 0.85. A plan whose minimum lifts the craft cannot sink near the ground, has to end its braking exactly at the plan end, and stopped 2.3 m above it, rising, which the stop-short rule cut.
    /// </summary>
    /// <param name="hoverWeightN">The weight the plan flies, N, for the hover line (gravity less the plan's acceleration bias, at its end mass); NaN takes <paramref name="weightN"/>. Whether the craft can throttle under its weight - the branch - is always judged on <paramref name="weightN"/>, so a bias moving the line never flips a craft whose minimum is near its weight into the whole margin: on the 2026-11-28 booster the minimum sat 7 kN under the biased weight, and past it the floor would have jumped from 136 to about 225 kN (review of 40ed8b6).</param>
    internal static double LandingPlanFloorThrottle(Vehicle vehicle, double minimumThrottle, double margin, double ambientPressure, double weightN, double hoverWeightN = double.NaN)
    {
        if (!(margin > 0.0))
            return minimumThrottle;
        double ceiling = Math.Max(minimumThrottle, 0.8);
        double floorThrust = ThrustAtThrottle(vehicle, minimumThrottle, ambientPressure);
        double fullThrust = ThrustAtThrottle(vehicle, 1.0, ambientPressure);
        if (!(floorThrust > 0.0 && fullThrust > floorThrust))
            return Math.Clamp(minimumThrottle + margin, minimumThrottle, ceiling);
        double target = floorThrust + margin * (fullThrust - floorThrust);
        // A craft whose minimum is under its weight keeps a margin only up to the hover line, and none past its own minimum when that is already above the line; one that cannot throttle under its weight keeps the whole margin, which is what it is for.
        double lineN = double.IsFinite(hoverWeightN) && hoverWeightN > 0.0 ? hoverWeightN : weightN;
        if (weightN > 0.0 && floorThrust < weightN)
            target = Math.Min(target, Math.Max(floorThrust, LandingFloorHoverTwr * lineN));
        if (!(target > floorThrust))
            return minimumThrottle;
        ThrustCommand command = CommandForThrust(vehicle, target, ambientPressure);
        return command.Status == ThrustStatus.Available && command.Throttle > 0.0
            ? Math.Clamp(command.Throttle, minimumThrottle, ceiling)
            : Math.Clamp(minimumThrottle + margin, minimumThrottle, ceiling);
    }

    // The throttle that gets a fraction of the liquid engines' full thrust out of them alone, for a plan whose throttle is theirs: solid motors burning alongside ignore it and add their own thrust on top. Everything the throttle reaches is liquid, so CommandForThrust's refusal while a solid burns does not apply.
    internal static ThrustCommand CommandLiquidFraction(Vehicle vehicle, double fraction, double ambientPressure)
    {
        if (!double.IsFinite(fraction))
            return new(0.0, 0.0, ThrustStatus.InvalidDemand);
        double full = RawPerformance(vehicle, 1.0, ambientPressure, liquidOnly: true).thrust;
        if (!(full > 0.0))
            return new(0.0, 0.0, ThrustStatus.NoAuthority);
        return InvertThrust(fraction * full, vehicle.GetMinThrottle(),
            throttle => RawPerformance(vehicle, throttle, ambientPressure, liquidOnly: true).thrust,
            StructuralThrottleCap(vehicle, ambientPressure));
    }

    // Returns -1 when throttle control is unavailable.
    // Callers that need saturation status must use CommandForThrust.
    internal static double ThrottleForThrust(Vehicle vehicle, double demandN, double ambientPressure)
    {
        ThrustCommand command = CommandForThrust(vehicle, demandN, ambientPressure);
        return command.Status is ThrustStatus.NoAuthority or ThrustStatus.UnsupportedEngine or ThrustStatus.InvalidDemand
            ? -1.0 : command.Throttle;
    }

    // Needs a monotone thrust curve. Zero demand switches the engine off instead of commanding its minimum throttle.
    // maximumThrottle is the highest throttle that is delivered, so a demand above its thrust reports AboveMaximum.
    internal static ThrustCommand InvertThrust(double demandN, double minimumThrottle, Func<double, double> thrustAtThrottle,
                                               double maximumThrottle = 1.0)
    {
        if (!double.IsFinite(demandN))
            return new(0.0, 0.0, ThrustStatus.InvalidDemand);
        if (demandN <= 0.0)
            return new(0.0, 0.0, ThrustStatus.Off);
        if (!double.IsFinite(minimumThrottle) || minimumThrottle < 0.0 || minimumThrottle > 1.0
            || !double.IsFinite(maximumThrottle))
            return new(0.0, 0.0, ThrustStatus.NoAuthority);

        double lo = Math.Max(minimumThrottle, float.Epsilon), hi = Math.Clamp(maximumThrottle, lo, 1.0);
        double full = thrustAtThrottle(hi), minimum = thrustAtThrottle(lo);
        if (!double.IsFinite(full) || !double.IsFinite(minimum) || full <= 0.0 || minimum < 0.0 || minimum > full)
            return new(0.0, 0.0, ThrustStatus.NoAuthority);
        if (demandN < minimum)
            return new(lo, minimum, ThrustStatus.BelowMinimum);
        if (demandN >= full)
            return new(hi, full, demandN > full ? ThrustStatus.AboveMaximum : ThrustStatus.Available);

        // Illinois false position: keeps the bracket thrust(lo) < demand <= thrust(hi) like bisection, and takes the midpoint when the secant point is degenerate or the bracket stops halving.
        double fLo = minimum - demandN, fHi = full - demandN;
        double tolerance = full * 1e-7;
        int lastSide = 0, stalls = 0;
        for (int i = 0; i < 60 && hi - lo > 1e-9; i++)
        {
            double width = hi - lo;
            double mid = stalls >= 2 ? 0.5 * (lo + hi) : hi - fHi * width / (fHi - fLo);
            if (!(mid > lo && mid < hi))
                mid = 0.5 * (lo + hi);
            double f = thrustAtThrottle(mid) - demandN;
            if (!double.IsFinite(f))
                return new(0.0, 0.0, ThrustStatus.NoAuthority);
            if (f < 0.0)
            {
                lo = mid;
                fLo = f;
                if (lastSide < 0) fHi *= 0.5;
                lastSide = -1;
            }
            else
            {
                hi = mid;
                fHi = f;
                if (lastSide > 0) fLo *= 0.5;
                lastSide = 1;
                if (f <= tolerance)
                    break;
            }
            stalls = hi - lo > 0.5 * width ? stalls + 1 : 0;
        }
        // Return the realizable upper endpoint, including the game's float rounding.
        float throttle = (float)hi;
        return new(throttle, thrustAtThrottle(throttle), ThrustStatus.Available);
    }

    internal static double AmbientPressureAt(IParentBody parent, double altitudeAslM)
    {
        PhysicalAtmosphere physical = parent?.GetPhysicalAtmosphere();
        // Same cutoff and the same clamp at mean radius as PhysicsEnvironment.RecomputePositionalValues, so vacuum reads exactly zero and a site below mean radius reads sea level pressure.
        if (physical == null || altitudeAslM >= physical.Height)
            return 0.0;
        double pressure = physical.ComputePressureAtAltitude(Math.Max(altitudeAslM, 0.0));
        return double.IsFinite(pressure) && pressure > 0.0 ? pressure : 0.0;
    }
}
