#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System;
using Brutal.Numerics;
using KSA;
using AdvancedFlightComputer.Guidance.Numerics.Flight;

// THE ENTRY BURN (#170), a part of the boostback's glide.
//
// WHY. A booster that comes back from far enough meets the air fast enough to be destroyed by it: KSA breaks a craft past its g limit (VehicleStructuralLimits.EffectiveMaxGLoad, 6.25 g for Super Heavy) or past
// 200 kPa, and a flight on 2026-12-06 reached 5 g at 20 km and rising against the 5.6 g stock holds it to. So before the air builds, it burns some speed off.
//
// WHEN. The glide's coast prediction carries the entry's loads (EntryLoads: peak aerodynamic acceleration, dynamic pressure, a heating proxy that limits nothing, since KSA has no heating). Over the limits
// (FlightEntryLimits, BoosterEntryLoadShare of the destroying ones), the burn is sized from the present state (EntryBurn.Size) and timed to end where the coast reaches the entry interface - the dynamic
// pressure where the 3-DOF starts planning - so the landing plan sees the booster as it will enter.
//
// WHICH WAY. Along the null direction of the impact's velocity Jacobian, signed to slow the booster: thrust that leaves the impact where the boostback put it. Not the cheapest way to shed the load, which is
// straight retrograde, but one that leaves the landing where it was. Re-read from every glide prediction while it burns. Where no such direction slows the booster (it is nearly square to the airflow), it burns
// retrograde instead and says so: a booster in one piece a little off its site is still a landing.
//
// WHEN IT STOPS. When the coast from where it is - the glide's own prediction, which is the coast if it cut now - stays under the limits; when the propellant is down to what the landing keeps
// (EntryBurnLandingReserveKg); or when the air gets to the 3-DOF's take-over pressure first, which hands the booster on.
//
// THE ENGINES are the boostback's (BoostbackEngineCount): only as many lit as keep the burn's own acceleration under the structural limit, the throttle held to it.
public static partial class GuidanceWindow
{
    /// <summary>How long before its lighting time the booster starts turning to the burn's direction, s.</summary>
    private const double EntryBurnTurnS = 25.0;
    /// <summary>Lit this much before the burn's time to the interface, s: the shutdowns the engine count sends land, and the engines spool.</summary>
    private const double EntryBurnLeadS = 2.0;
    /// <summary>Lit only once the thrust axis is this close to the burn's direction, degrees.</summary>
    private const double EntryBurnAlignDeg = 10.0;
    /// <summary>How often the burn is sized again before it lights, s.</summary>
    private const double EntryBurnSizeIntervalS = 1.0;
    /// <summary>The coast's peaks fall under this share of the limits before the burn stops: the engines' tail-off and the prediction's step are inside it.</summary>
    private const double EntryBurnCutRatio = 0.99;

    /// <summary>The entry interface, Pa: where the 3-DOF goes on standby to plan the landing (ThreeDofStandbyQkPa), and where the entry burn ends.</summary>
    private static double EntryInterfaceQPa()
    {
        double engage = _s.ThreeDofEngageQkPa;
        double standby = _s.ThreeDofStandbyQkPa > 0.0 ? Math.Min(_s.ThreeDofStandbyQkPa, engage > 0.0 ? engage : double.PositiveInfinity) : engage;
        return standby > 0.0 && double.IsFinite(standby) ? standby * 1000.0 : 500.0;
    }

    /// <summary>The limits the flight holds the entry to: BoosterEntryLoadShare of the g that destroys the craft as it flies now (with stock's margin) and of BreakupQ. No heating: KSA has none.</summary>
    private static EntryLimits FlightEntryLimits(Vehicle vehicle)
        => new(BoosterEntryLoadShare * BreakupQ, BoosterEntryLoadShare * KsaEnginePerf.StructuralAccelerationLimit(vehicle), double.PositiveInfinity);

    private static bool EntryBurnLit => _s.BoostbackPhase == BoostbackPhase.Glide && _s.EntryBurn == VehicleAutopilotState.EntryBurnStage.Burning;

    private static void ResetEntryBurn()
    {
        _s.EntryBurn = VehicleAutopilotState.EntryBurnStage.None;
        _s.EntryBurnDv = _s.EntryBurnTime = _s.EntryBurnLitAt = _s.EntryBurnReserveKg = _s.EntryBurnRatio = double.NaN;
        _s.EntryBurnSizedAt = double.NegativeInfinity;
        _s.EntryBurnDir = default;
        _s.EntryBurnBinding = "";
    }

    /// <summary>
    /// The entry burn's step in the glide: judges the loads on the glide's latest prediction, sizes and times the burn, and lights and stops it. True while it owns the attitude (turning to the burn, or lit), with
    /// <paramref name="dir"/> the thrust axis it wants; the glide's own attitude and the 3-DOF's hand-over wait meanwhile.
    /// </summary>
    private static bool StepEntryBurn(Vehicle vehicle, Orbit orbit, IParentBody parent, double now, double vUp, out double3 dir)
    {
        dir = default;
        if (_s.EntryBurn == VehicleAutopilotState.EntryBurnStage.Done || !_s.GlideCoastValid || !_s.GlideCoastLoads.Tracked)
            return false;
        if (_s.EntryBurn != VehicleAutopilotState.EntryBurnStage.Burning && vUp >= 0.0)
            return false;

        EntryLimits limits = FlightEntryLimits(vehicle);
        EntryLoads loads = _s.GlideCoastLoads;
        _s.EntryBurnRatio = limits.Ratio(in loads);
        _s.EntryBurnBinding = limits.Binding(in loads);
        double3 r = orbit.StateVectors.PositionCci;
        double3 vAir = orbit.StateVectors.VelocityCci - double3.Cross(parent.GetAngularVelocityCci(), r);
        double speed = vAir.Length();
        double q = 0.5 * vehicle.PhysicsEnvironment.AtmosphericDensity * speed * speed;
        double engageQ = _s.ThreeDofEngageQkPa > 0.0 ? _s.ThreeDofEngageQkPa * 1000.0 : double.PositiveInfinity;
        bool lastChance = double.IsFinite(_s.GlideTgo) && _s.GlideTgo <= _s.ThreeDofEngageTgoS;

        if (_s.EntryBurn == VehicleAutopilotState.EntryBurnStage.Burning)
        {
            // Judged on a prediction made since it lit, so it is the coast from the burn so far.
            bool fresh = _s.GlideCoastTime > _s.EntryBurnLitAt;
            string cut = fresh && _s.EntryBurnRatio <= EntryBurnCutRatio ? "THE ENTRY IS UNDER ITS LIMITS"
                : vehicle.PropellantMass <= _s.EntryBurnReserveKg ? "DOWN TO THE LANDING'S PROPELLANT"
                : q >= engageQ || lastChance ? "THE AIR IS THICK ENOUGH FOR THE LANDING TO TAKE OVER"
                : !vehicle.IsAnyEnginePropellantAvailable() && now - _s.EntryBurnLitAt > 1.0 ? "PROPELLANT EXHAUSTED"
                : "";
            if (cut.Length > 0)
            {
                EndEntryBurn(vehicle, now, cut, loads, limits);
                return false;
            }
            dir = EntryBurnDirection(vAir, _s.EntryBurnDir);
            _s.EntryBurnDir = dir;
            return true;
        }

        // Not over its limits: nothing to burn, and anything planned is called off.
        if (!(_s.EntryBurnRatio > 1.0))
        {
            if (_s.EntryBurn != VehicleAutopilotState.EntryBurnStage.None)
            {
                GuidanceLog.Info(vehicle, FormattableString.Invariant($"Entry burn: no longer needed, the entry peaks at {_s.EntryBurnRatio:P0} of its limits."));
                _s.EntryBurn = VehicleAutopilotState.EntryBurnStage.None;
            }
            return false;
        }
        // Too late to burn before the landing takes the booster.
        if (q >= engageQ || lastChance)
            return false;

        // SIZED from the glide's prediction, on its own cadence.
        double age = now - _s.GlideCoastTime;
        if (now - _s.EntryBurnSizedAt >= EntryBurnSizeIntervalS || !double.IsFinite(_s.EntryBurnDv))
        {
            _s.EntryBurnSizedAt = now;
            SizeEntryBurn(vehicle, parent, limits, loads);
            if (_s.EntryBurn == VehicleAutopilotState.EntryBurnStage.Done)
                return false;
        }
        double toInterface = loads.InterfaceReached ? loads.InterfaceTime - age : 0.0;
        double lightIn = toInterface - _s.EntryBurnTime - EntryBurnLeadS;

        if (lightIn > EntryBurnTurnS)
        {
            if (_s.EntryBurn == VehicleAutopilotState.EntryBurnStage.None)
            {
                _s.EntryBurn = VehicleAutopilotState.EntryBurnStage.Waiting;
                GuidanceLog.Info(vehicle, FormattableString.Invariant(
                    $"Entry burn: the entry would reach {loads.PeakAeroAccel / StandardGravity:F2} g and {loads.PeakQPa / 1000.0:F0} kPa against {limits.AeroAccel / StandardGravity:F2} g and {limits.QPa / 1000.0:F0} kPa ({_s.EntryBurnBinding} binds, {_s.EntryBurnRatio:P0}); {_s.EntryBurnDv:F0} m/s, about {_s.EntryBurnTime:F0} s lit, from {lightIn:F0} s."));
            }
            _s.BoostbackStatus = FormattableString.Invariant($"ENTRY BURN {_s.EntryBurnDv:F0} m/s IN {lightIn:F0} s");
            return false;
        }

        dir = EntryBurnDirection(vAir, _s.EntryBurnDir);
        _s.EntryBurnDir = dir;
        if (_s.EntryBurn != VehicleAutopilotState.EntryBurnStage.Pointing)
        {
            _s.EntryBurn = VehicleAutopilotState.EntryBurnStage.Pointing;
            GuidanceLog.Info(vehicle, FormattableString.Invariant($"Entry burn: turning to its direction, {AngleBetween(dir, -vAir / Math.Max(speed, 1e-9)) * 180.0 / Math.PI:F0} deg off retrograde; {_s.EntryBurnDv:F0} m/s from {Math.Max(lightIn, 0.0):F0} s."));
        }
        double offDeg = AngleBetween(KsaFrameBridge.ThrustAxisCci(vehicle), dir) * 180.0 / Math.PI;
        if (lightIn <= 0.0 && offDeg <= EntryBurnAlignDeg)
        {
            _s.EntryBurn = VehicleAutopilotState.EntryBurnStage.Burning;
            _s.EntryBurnLitAt = now;
            GuidanceLog.Info(vehicle, FormattableString.Invariant(
                $"Entry burn: lit at {(r.Length() - parent.MeanRadius) / 1000.0:F1} km, q {q / 1000.0:F2} kPa, {speed:F0} m/s, for {_s.EntryBurnDv:F0} m/s ({offDeg:F1} deg off its direction); the landing keeps {_s.EntryBurnReserveKg / 1000.0:F1} t of {vehicle.PropellantMass / 1000.0:F1} t."));
            _s.BoostbackStatus = FormattableString.Invariant($"ENTRY BURN: {_s.EntryBurnDv:F0} m/s");
        }
        else
            _s.BoostbackStatus = FormattableString.Invariant($"ENTRY BURN {_s.EntryBurnDv:F0} m/s: TURNING ({offDeg:F0} deg)");
        return true;
    }

    /// <summary>The burn's thrust direction now: the slowing null direction of the glide's latest Jacobian, or the last one where it has none, or retrograde.</summary>
    private static double3 EntryBurnDirection(double3 vAir, double3 last)
    {
        if (EntryBurn.SlowingDirection(_s.GlideCoastDG, vAir.X, vAir.Y, vAir.Z, out double nx, out double ny, out double nz))
            return new double3(nx, ny, nz);
        if (last.Length() > 0.5)
            return last;
        return vAir.Length() > 1.0 ? -double3.Normalize(vAir) : default;
    }

    /// <summary>Sizes the burn from the glide's latest prediction (EntryBurn.Size), and the landing's propellant it may not touch; Done where there is none to spend.</summary>
    private static void SizeEntryBurn(Vehicle vehicle, IParentBody parent, EntryLimits limits, in EntryLoads loads)
    {
        bool first = !double.IsFinite(_s.EntryBurnDv);
        _s.EntryBurnReserveKg = EntryBurnLandingReserveKg(vehicle);
        double spare = vehicle.PropellantMass - _s.EntryBurnReserveKg;
        if (!(spare > 0.0))
        {
            _s.EntryBurn = VehicleAutopilotState.EntryBurnStage.Done;
            _s.WarnBoostback(FormattableString.Invariant($"ENTRY OVER LIMITS ({_s.EntryBurnBinding} {_s.EntryBurnRatio:P0}): NO PROPELLANT FOR AN ENTRY BURN"));
            GuidanceLog.Info(vehicle, FormattableString.Invariant($"Entry burn: needed ({_s.EntryBurnBinding} at {_s.EntryBurnRatio:P0} of its limit) but the {vehicle.PropellantMass / 1000.0:F1} t aboard is all the landing's ({_s.EntryBurnReserveKg / 1000.0:F1} t)."));
            return;
        }
        // SIZED AT THE INTERFACE, as the plan sizes it (BoostbackOracle.EntryDv), not from where the booster is: the burn ends there, and from near the apex no impulse along the null direction
        // brought the loads under - three flights on 2026-12-06 fell back to the speed scaling every time, which started at 93 m/s on a burn that needed 700-830. Where the coast is past the interface
        // already, from where it is.
        _s.ImpactScratch ??= new AdvancedFlightComputer.Guidance.Numerics.Dual[ImpactPredictor.ScratchLength];
        Span<double> xi = stackalloc double[ImpactPredictor.N];
        if (loads.InterfaceReached && loads.InterfaceTime > 0.0)
        {
            xi[0] = loads.InterfaceRx; xi[1] = loads.InterfaceRy; xi[2] = loads.InterfaceRz;
            xi[3] = loads.InterfaceVx; xi[4] = loads.InterfaceVy; xi[5] = loads.InterfaceVz;
        }
        else
            _s.GlideCoastX0.CopyTo(xi);
        Span<double> n = stackalloc double[3];
        double dv = EntryBurn.Size(in _s.GlideCoastSys, xi, _s.GlideCoastOpt, _s.ImpactScratch, limits, AdvancedFlightComputer.Guidance.Scvx.Ascent.BoostbackOracle.MaxEntryDvMs, n, out _, out _);
        if (!(dv >= 0.0) || !double.IsFinite(dv))
        {
            // No impact-holding burn does it: priced from the entry's scaling at the interface (peak g and q go as the speed squared), flown along the slowing direction it has, retrograde where it has none.
            double vx = xi[3] + _s.GlideCoastSys.OmegaZ * xi[1], vy = xi[4] - _s.GlideCoastSys.OmegaZ * xi[0], vz = xi[5];
            double speed = Math.Sqrt(vx * vx + vy * vy + vz * vz);
            dv = speed * (1.0 - 1.0 / Math.Sqrt(Math.Max(_s.EntryBurnRatio, 1.0)));
            if (first)
                GuidanceLog.Info(vehicle, FormattableString.Invariant($"Entry burn: no impact-holding direction brings the loads under; sized from the speed at the interface, {speed:F0} m/s, flown along the slowing direction it has, retrograde where it has none."));
        }
        _s.EntryBurnDv = dv;

        // HOW LONG IT BURNS: at the structural limit, or at full thrust where that is less.
        double mass = vehicle.TotalMass;
        double altAsl = vehicle.Orbit.StateVectors.PositionCci.Length() - parent.MeanRadius;
        (double thrust, double flow) = KsaEnginePerf.UncappedAtPressure(vehicle, KsaEnginePerf.AmbientPressureAt(parent, altAsl));
        double accel = Math.Min(KsaEnginePerf.StructuralAccelerationLimit(vehicle), thrust > 0.0 ? thrust / mass : double.PositiveInfinity);
        _s.EntryBurnTime = accel > 0.0 && double.IsFinite(accel) ? dv / accel : 0.0;
        double ve = flow > 0.0 ? thrust / flow : double.NaN;
        if (double.IsFinite(ve) && ve > 0.0 && dv > ve * Math.Log(mass / (mass - spare)) && first)
            GuidanceLog.Info(vehicle, FormattableString.Invariant($"Entry burn: {dv:F0} m/s wanted, {ve * Math.Log(mass / (mass - spare)):F0} m/s spare above the landing's propellant; it burns what it has."));
    }

    /// <summary>
    /// What the landing keeps, kg: braking from the booster's terminal velocity at sea level at its landing acceleration, with the ascent planner's margin (BoostbackOracle.LandingBurn), on the sea-level exhaust
    /// velocity of the engines lit now. Zero where it cannot be worked out.
    /// </summary>
    private static double EntryBurnLandingReserveKg(Vehicle vehicle)
    {
        KsaAeroSweep.Result aero = _s.Aero;
        IParentBody parent = vehicle.Orbit?.Parent;
        double dry = vehicle.TotalMass - vehicle.PropellantMass;
        if (aero?.Table == null || aero.Atmosphere == null || parent == null || !(dry > 0.0) || !(aero.ReferenceArea > 0.0))
            return 0.0;
        double g = parent.Mu / (parent.MeanRadius * parent.MeanRadius);
        double cd = aero.Table.Cd(0.3, 0.0);
        double rho = aero.Atmosphere.SeaLevelDensity;
        if (!(cd > 0.0) || !(rho > 0.0))
            return 0.0;
        double terminal = Math.Sqrt(2.0 * dry * g / (rho * cd * aero.ReferenceArea));
        (double thrust, double flow) = KsaEnginePerf.UncappedAtPressure(vehicle, aero.Atmosphere.SeaLevelPressure);
        double ve = flow > 0.0 ? thrust / flow : double.NaN;
        if (!(ve > 0.0) || !double.IsFinite(ve))
            return 0.0;
        double a = thrust / dry;
        if (_s.LandingAccelLimitG > 0.0)
            a = Math.Min(a, _s.LandingAccelLimitG * StandardGravity);
        a = Math.Max(a, 1.2 * g);
        double dv = 1.1 * terminal * a / (a - g);
        return dry * (Math.Exp(dv / ve) - 1.0);
    }

    private static void EndEntryBurn(Vehicle vehicle, double now, string why, in EntryLoads loads, EntryLimits limits)
    {
        _s.EntryBurn = VehicleAutopilotState.EntryBurnStage.Done;
        // The glide takes over again from its planned angle: the trim it wound against an attitude it was not flying means nothing now.
        _s.GlideTrimUpDeg = _s.GlideTrimLeftDeg = 0.0;
        GuidanceLog.Info(vehicle, FormattableString.Invariant(
            $"Entry burn: cut off after {now - _s.EntryBurnLitAt:F1} s, {why}: the coast now peaks at {loads.PeakAeroAccel / StandardGravity:F2} g and {loads.PeakQPa / 1000.0:F0} kPa ({limits.Ratio(in loads):P0} of its limits), {vehicle.PropellantMass / 1000.0:F1} t aboard."));
        _s.BoostbackStatus = "ENTRY BURN CUTOFF: " + why;
    }
}
