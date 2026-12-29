using System;
using System.Collections.Generic;
using System.Diagnostics;
using AdvancedFlightComputer.Features.Guidance.Upfg;
using AdvancedFlightComputer.Features.LandingSites;
using Brutal.Numerics;
using KSA;

namespace AdvancedFlightComputer.Features.Guidance;

internal readonly record struct DeorbitSettings(double Latitude, double Longitude, double BrakingAltitude,
    double GateAltitude, double GateUprange, double SinkRate, double DownrangeFactor, double? ArrivalDescentDeg = null,
    double? EntryPeriapsis = null)
{
    internal bool IsValid => double.IsFinite(Latitude) && Math.Abs(Latitude) <= 90
        && double.IsFinite(Longitude) && Math.Abs(Longitude) <= 180
        && double.IsFinite(BrakingAltitude) && BrakingAltitude > GateAltitude
        && double.IsFinite(GateAltitude) && GateAltitude > 0
        && double.IsFinite(GateUprange) && GateUprange >= 0
        && double.IsFinite(SinkRate) && SinkRate > 0
        && double.IsFinite(DownrangeFactor) && DownrangeFactor >= 1
        && (!ArrivalDescentDeg.HasValue || (double.IsFinite(ArrivalDescentDeg.Value)
            && ArrivalDescentDeg.Value >= 0 && ArrivalDescentDeg.Value <= 30));
}

internal readonly record struct DeorbitEngine(double Throttle, double Thrust, double MassFlow);

internal sealed record DeorbitPlan(double DepartureTime, double ArrivalTime, double3 DeparturePosition,
    double3 DepartureVelocity, double3 DeltaV, double3 ArrivalPosition, double3 ArrivalVelocity,
    double BrakingDistance, double Clearance, double CutoffMass);

internal static class EntryDeorbitPlanner
{
    internal static string Refusal(IParentBody parent, double altitude)
    {
        double entryRadius = parent.GetAtmosphereRadius();
        if (!(entryRadius > parent.MeanRadius))
            return "DEORBIT ONLY NEEDS AN ATMOSPHERE.";
        double periapsis = parent.MeanRadius + altitude;
        if (!double.IsFinite(periapsis) || !(periapsis > 0.0 && periapsis < entryRadius))
            return $"SET ENTRY PERIAPSIS BELOW {(entryRadius - parent.MeanRadius) / 1000.0:F1} km.";
        return "";
    }

    internal static DeorbitPlan? Plan(DeorbitRequest request, out string refusal,
        double measuredPreparation = 0.0, double? scheduleFrom = null)
    {
        double periapsis = request.Parent.MeanRadius + request.Settings.EntryPeriapsis!.Value;
        double entry = request.Parent.GetAtmosphereRadius();
        double mu = request.Parent.Mu;
        refusal = "DEORBIT ONLY NEEDS A BOUND PARKING ORBIT ABOVE THE ATMOSPHERE.";
        if (!request.Source.IsBound())
            return null;
        double epoch = Math.Max(request.Epoch, scheduleFrom ?? request.Epoch);
        StateVectors current = request.Source.GetStateVectorsAt(new UniverseTime(epoch));
        if (!(current.PositionCci.Length() > entry) || !(request.Source.GetPeriapsisPositionOrb().Length() > entry))
            return null;
        refusal = "NO SUPPLIED ENGINE FOR DEORBIT.";
        if (request.Engines.Length == 0)
            return null;
        // Entry burns execute at the minimum-throttle preview point, so cutoff mass and duration both use Engines[0].
        DeorbitEngine minimum = request.Engines[0];
        double exhaustVelocity = minimum.MassFlow > 0.0 ? minimum.Thrust / minimum.MassFlow : double.NaN;
        if (!(exhaustVelocity > 0.0) || !(minimum.MassFlow > 0.0))
            return null;

        const double schedulingMargin = 45.0;
        double preparation = Math.Max(request.StockPreparation, measuredPreparation);
        double soon = epoch + preparation + schedulingMargin;
        for (int attempt = 0; attempt < 4; attempt++)
        {
            UniverseTime departure = new(soon);
            if (request.Source.Eccentricity > 1e-6)
            {
                if (request.Source.GetNextApoapsisTime(departure) is not { } apoapsis)
                {
                    refusal = "NO FUTURE APOAPSIS FOR THE ENTRY BURN.";
                    return null;
                }
                departure = apoapsis;
            }
            StateVectors state = request.Source.GetStateVectorsAt(departure);
            double radius = state.PositionCci.Length();
            double3 radial = state.PositionCci / radius;
            double3 transverse = state.VelocityCci - double3.Dot(state.VelocityCci, radial) * radial;
            double semiMajor = (radius + periapsis) * 0.5;
            double speed = Math.Sqrt(mu * (2.0 / radius - 1.0 / semiMajor));
            double3 velocity = transverse.NormalizeOrZero() * speed;
            double3 dv = velocity - state.VelocityCci;
            if (!(radius > entry) || !(speed < transverse.Length()) || !DeorbitPlanner.Finite(dv))
            {
                refusal = "NO RETROGRADE BURN TO THAT ENTRY PERIAPSIS.";
                return null;
            }
            double cutoff = request.Mass * Math.Exp(-dv.Length() / exhaustVelocity);
            if (request.Model.Stages.Count == 0 || cutoff < request.Model.Stages[0].MassDry)
            {
                refusal = "INSUFFICIENT PROPELLANT FOR THE ENTRY BURN.";
                return null;
            }
            double duration = (request.Mass - cutoff) / minimum.MassFlow;
            double earliestDeparture = epoch + preparation + schedulingMargin + duration * 0.6;
            if (departure.Seconds() < earliestDeparture)
            {
                // Allow for the next candidate's duration and for UniverseTime rounding.
                soon = earliestDeparture + 1.0;
                continue;
            }
            Orbit lowered = Orbit.CreateFromStateCci(request.Parent, departure, state.PositionCci, velocity,
                request.Source.OrbitLineColor);
            double hi = InterfaceTime(lowered, departure, entry);
            if (!(hi > departure.Seconds() + duration * 0.5 + request.StockPreparation))
            {
                refusal = "ENTRY STARTS TOO CLOSE TO THE STOCK BURN.";
                return null;
            }
            StateVectors arrival = lowered.GetStateVectorsAt(new UniverseTime(hi));
            refusal = "";
            return new DeorbitPlan(departure.Seconds(), hi, state.PositionCci, velocity, dv,
                arrival.PositionCci, arrival.VelocityCci, 0.0, entry - request.Parent.MeanRadius, cutoff);
        }
        refusal = "NO ENTRY BURN WITH TIME TO PREPARE.";
        return null;
    }

    /// <summary>
    /// The entry burn at a chosen departure time, the same burn as <see cref="Plan"/> makes (horizontal, down to the entry periapsis) but not snapped to apoapsis: an orbital entry aimed at its site picks the time (OrbitalEntryAim). Null, with the reason, where that time leaves too little to prepare, there is no propellant for it, or the lowered orbit does not meet the air in time.
    /// </summary>
    internal static DeorbitPlan? PlanAt(DeorbitRequest request, double departureSeconds, out string refusal, double measuredPreparation = 0.0)
    {
        if (!request.Source.IsBound())
        {
            refusal = "DEORBIT ONLY NEEDS A BOUND PARKING ORBIT ABOVE THE ATMOSPHERE.";
            return null;
        }
        if (request.Engines.Length == 0 || !(request.ExhaustVelocity > 0.0))
        {
            refusal = request.Engines.Length == 0
                ? "NO SUPPLIED ENGINE FOR THE ENTRY BURN: THE ENGINE MODEL HAS NO THROTTLE CONTROL (ACTIVE, FUELLED LIQUID ENGINES NEEDED)."
                : "NO EXHAUST VELOCITY FOR THE ENTRY BURN.";
            return null;
        }
        if (!TryLowered(request, departureSeconds, out StateVectors state, out double3 velocity, out double3 dv, out Orbit? lowered, out refusal))
            return null;
        return Finish(request, departureSeconds, state, velocity, dv, lowered, measuredPreparation, out refusal);
    }

    /// <summary>
    /// The entry burn at a chosen departure time to a chosen velocity, as Maxi's Lambert transfer of DEORBIT + LAND gives it (DeorbitPlanner.TryLambert): an orbital entry aims it at the entry point itself (OrbitalEntryAim), which a horizontal burn cannot reach off its plane. The same checks as <see cref="PlanAt"/>: time to prepare, propellant, and an orbit that meets the air in time.
    /// </summary>
    internal static DeorbitPlan? PlanAtVelocity(DeorbitRequest request, double departureSeconds, double3 velocity, out string refusal, double measuredPreparation = 0.0)
    {
        if (!request.Source.IsBound())
        {
            refusal = "DEORBIT ONLY NEEDS A BOUND PARKING ORBIT ABOVE THE ATMOSPHERE.";
            return null;
        }
        if (request.Engines.Length == 0 || !(request.ExhaustVelocity > 0.0))
        {
            refusal = request.Engines.Length == 0
                ? "NO SUPPLIED ENGINE FOR THE ENTRY BURN: THE ENGINE MODEL HAS NO THROTTLE CONTROL (ACTIVE, FUELLED LIQUID ENGINES NEEDED)."
                : "NO EXHAUST VELOCITY FOR THE ENTRY BURN.";
            return null;
        }
        UniverseTime departure = new(departureSeconds);
        StateVectors state = request.Source.GetStateVectorsAt(departure);
        double3 dv = velocity - state.VelocityCci;
        if (!DeorbitPlanner.Finite(dv) || !(state.PositionCci.Length() > request.Parent.GetAtmosphereRadius()))
        {
            refusal = "NO ENTRY BURN TO THE AIMED ENTRY POINT.";
            return null;
        }
        Orbit lowered = Orbit.CreateFromStateCci(request.Parent, departure, state.PositionCci, velocity, request.Source.OrbitLineColor);
        return Finish(request, departureSeconds, state, velocity, dv, lowered, measuredPreparation, out refusal);
    }

    private static DeorbitPlan? Finish(DeorbitRequest request, double departureSeconds, StateVectors state, double3 velocity, double3 dv, Orbit lowered,
        double measuredPreparation, out string refusal)
    {
        // As Plan (main #300): the entry burn flies at the minimum-throttle preview point, so cutoff mass and duration both use Engines[0].
        DeorbitEngine minimum = request.Engines[0];
        double exhaustVelocity = minimum.MassFlow > 0.0 ? minimum.Thrust / minimum.MassFlow : double.NaN;
        if (!(exhaustVelocity > 0.0))
        {
            refusal = "NO EXHAUST VELOCITY FOR THE ENTRY BURN.";
            return null;
        }
        double cutoff = request.Mass * Math.Exp(-dv.Length() / exhaustVelocity);
        if (request.Model.Stages.Count == 0 || cutoff < request.Model.Stages[0].MassDry)
        {
            refusal = "INSUFFICIENT PROPELLANT FOR THE ENTRY BURN.";
            return null;
        }
        double duration = (request.Mass - cutoff) / minimum.MassFlow;
        double preparation = Math.Max(request.StockPreparation, measuredPreparation);
        if (departureSeconds < request.Epoch + preparation + 45.0 + duration * 0.6)
        {
            refusal = "THE AIMED ENTRY BURN IS TOO SOON TO PREPARE.";
            return null;
        }
        UniverseTime departure = new(departureSeconds);
        double entry = request.Parent.GetAtmosphereRadius();
        double hi = InterfaceTime(lowered, departure, entry);
        if (!(hi > departureSeconds + duration * 0.5 + request.StockPreparation))
        {
            refusal = "ENTRY STARTS TOO CLOSE TO THE STOCK BURN.";
            return null;
        }
        StateVectors arrival = lowered.GetStateVectorsAt(new UniverseTime(hi));
        refusal = "";
        return new DeorbitPlan(departureSeconds, hi, state.PositionCci, velocity, dv,
            arrival.PositionCci, arrival.VelocityCci, 0.0, entry - request.Parent.MeanRadius, cutoff);
    }

    /// <summary>The velocity right after the horizontal burn of <see cref="PlanAt"/> at <paramref name="departureSeconds"/>, CCI, for comparing another burn with it.</summary>
    internal static bool TryHorizontalBurn(DeorbitRequest request, double departureSeconds, out double3 dv)
        => TryLowered(request, departureSeconds, out _, out _, out dv, out _, out _);

    /// <summary>
    /// Where a horizontal burn down to the entry periapsis at <paramref name="departureSeconds"/> meets the top of the air: the time and the state there, CCI. The cheap part of <see cref="PlanAt"/>, for a search over departure times.
    /// </summary>
    internal static bool TryArrival(DeorbitRequest request, double departureSeconds, out double arrivalSeconds, out StateVectors arrival)
    {
        arrivalSeconds = double.NaN;
        arrival = default;
        if (!TryLowered(request, departureSeconds, out _, out _, out _, out Orbit? lowered, out _))
            return false;
        double hi = InterfaceTime(lowered, new UniverseTime(departureSeconds), request.Parent.GetAtmosphereRadius());
        if (!double.IsFinite(hi))
            return false;
        arrivalSeconds = hi;
        arrival = lowered.GetStateVectorsAt(new UniverseTime(hi));
        return true;
    }

    private static bool TryLowered(DeorbitRequest request, double departureSeconds, out StateVectors state, out double3 velocity,
                                   out double3 dv, [System.Diagnostics.CodeAnalysis.NotNullWhen(true)] out Orbit? lowered, out string refusal)
    {
        double periapsis = request.Parent.MeanRadius + request.Settings.EntryPeriapsis!.Value;
        double entry = request.Parent.GetAtmosphereRadius();
        UniverseTime departure = new(departureSeconds);
        state = request.Source.GetStateVectorsAt(departure);
        double radius = state.PositionCci.Length();
        double3 radial = state.PositionCci / radius;
        double3 transverse = state.VelocityCci - double3.Dot(state.VelocityCci, radial) * radial;
        double semiMajor = (radius + periapsis) * 0.5;
        double speed = Math.Sqrt(request.Parent.Mu * (2.0 / radius - 1.0 / semiMajor));
        velocity = transverse.NormalizeOrZero() * speed;
        dv = velocity - state.VelocityCci;
        lowered = null;
        refusal = "NO RETROGRADE BURN TO THAT ENTRY PERIAPSIS.";
        if (!(radius > entry) || !(speed < transverse.Length()) || !DeorbitPlanner.Finite(dv))
            return false;
        lowered = Orbit.CreateFromStateCci(request.Parent, departure, state.PositionCci, velocity, request.Source.OrbitLineColor);
        refusal = "";
        return true;
    }

    internal static double InterfaceTime(Orbit orbit, UniverseTime cutoff, double entry)
    {
        if (!orbit.IsBound() || !(orbit.GetPeriapsisPositionOrb().Length() < entry)
            || !(orbit.GetStateVectorsAt(cutoff).PositionCci.Length() > entry)
            || orbit.GetNextPeriapsisTime(cutoff) is not { } periapsis)
            return double.NaN;
        double lo = cutoff.Seconds(), hi = periapsis.Seconds();
        for (int i = 0; i < 48; i++)
        {
            double mid = (lo + hi) * 0.5;
            if (orbit.GetStateVectorsAt(new UniverseTime(mid)).PositionCci.Length() > entry)
                lo = mid;
            else
                hi = mid;
        }
        return hi;
    }
}

internal sealed record DirectBrakingPlan(double IgnitionTime, double3 Position, double3 Velocity,
    double Downrange, string Refusal);

// All epochs and vectors belong to the captured parent body, even when another vehicle is stepped.
internal sealed class DeorbitRequest
{
    internal readonly Orbit Source;
    internal readonly IParentBody Parent;
    internal readonly double Epoch;
    internal readonly double Mass;
    internal readonly double VehicleRadius;
    internal readonly double MinimumPulse;
    internal readonly double ControlStep;
    // The player's g-limit, 0 when it is off.
    internal readonly double GLimit;
    // The structural limit of the stack at capture, in g. A staging or a part change invalidates the request through the engine signature, so it does not have to be compared again.
    internal readonly double StructuralGLimit;
    // Stock Auto needs this long before ignition to turn the craft onto the node.
    internal readonly double StockPreparation;
    internal readonly DeorbitSettings Settings;
    internal readonly UpfgVehicle Model;
    // Sorted by throttle. The planner uses the full-throttle entry, and the search log reports both ends.
    internal readonly DeorbitEngine[] Engines;
    internal readonly double SiteHeight;
    internal readonly double3 SiteCcf;
    internal double GateRadius => Parent.MeanRadius + SiteHeight + Settings.GateAltitude;
    internal double BrakingRadius => Parent.MeanRadius + SiteHeight + Settings.BrakingAltitude;
    internal double ExhaustVelocity => Engines.Length == 0 ? double.NaN : Engines[^1].Thrust / Engines[^1].MassFlow;

    internal DeorbitRequest(Orbit source, double epoch, double mass, double vehicleRadius,
        DeorbitSettings settings, UpfgVehicle model, DeorbitEngine[] engines, double minimumPulse, double controlStep, double gLimit = 0,
        double stockPreparation = DeorbitPlanner.PrepSeconds, double structuralGLimit = double.PositiveInfinity)
    {
        Parent = source.Parent;
        StateVectors state = source.GetStateVectorsAt(new UniverseTime(epoch));
        Source = Orbit.CreateFromStateCci(Parent, new UniverseTime(epoch), state.PositionCci,
            state.VelocityCci, source.OrbitLineColor);
        Epoch = epoch;
        Mass = mass;
        VehicleRadius = vehicleRadius;
        Settings = settings;
        Model = CopyModel(model);
        Engines = engines;
        MinimumPulse = minimumPulse;
        ControlStep = controlStep;
        GLimit = gLimit;
        StructuralGLimit = structuralGLimit > 0 ? structuralGLimit : double.PositiveInfinity;
        StockPreparation = double.IsFinite(stockPreparation) ? Math.Max(stockPreparation, DeorbitPlanner.PrepSeconds) : DeorbitPlanner.PrepSeconds;
        SiteCcf = GuidanceWindow.SiteDirCcf(settings.Latitude, settings.Longitude);
        SiteHeight = LandingSiteRegistry.TryFixedHeight(Parent, settings.Latitude, settings.Longitude, out double deckM) ? deckM : Terrain(SiteCcf);
    }

    internal double3 SiteAt(double time) => SiteCcf.Transform(Parent.GetCcf2Cci(new UniverseTime(time)));

    internal double3 GateAt(double time, double3 normal) =>
        GuidanceWindow.RotateAbout(SiteAt(time), normal, -Settings.GateUprange / Parent.MeanRadius) * GateRadius;

    // The surface, the sea where it covers the ground (KsaSurfaceHeight), so a site at sea sits on the water.
    internal double Terrain(double3 directionCcf) => Parent is Celestial
        ? KsaSurfaceHeight.At(Parent, directionCcf) : double.NaN;

    internal double Clearance(double3 position, double time)
    {
        double radius = position.Length();
        if (!(radius > 0) || !DeorbitPlanner.Finite(position)) return double.NaN;
        double terrain = Terrain((position / radius).Transform(Parent.GetCci2Ccf(new UniverseTime(time))));
        return radius - Parent.MeanRadius - terrain - VehicleRadius;
    }

    internal UpfgVehicle ModelAt(double mass)
    {
        UpfgVehicle result = CopyModel(Model);
        if (result.Stages.Count > 0) result.Stages[0].MassTotal = mass;
        double limit = Math.Min(GLimit > 0 ? GLimit : double.PositiveInfinity, StructuralGLimit);
        if (double.IsFinite(limit)) GuidanceWindow.ApplyGLimit(result, limit);
        return result;
    }

    private static UpfgVehicle CopyModel(UpfgVehicle source)
    {
        var copy = new UpfgVehicle();
        foreach (UpfgStage stage in source.Stages)
            copy.Stages.Add(new UpfgStage { Mode = stage.Mode, Thrust = stage.Thrust, Isp = stage.Isp,
                MassTotal = stage.MassTotal, MassDry = stage.MassDry, GLim = stage.GLim,
                Seq = stage.Seq, Engines = stage.Engines });
        return copy;
    }
}

// The search is an iterator that yields after each Lambert solve, UPFG step or terrain sample, so Step can stop it on the simulation thread's time budget.
// A nested search returns its value through a Result holder, because an iterator cannot have an out parameter.
internal sealed class DeorbitPlanner : IDisposable
{
    internal const double ClearanceMargin = 1000;
    internal const double PrepSeconds = 30;
    internal const int CandidateLimit = 8;
    internal const double WorkLimitMilliseconds = 500;
    internal const double ArrivalAngleToleranceDeg = 1;
    // Two propagations of one state are treated as the same state within these bounds.
    internal const double PositionToleranceM = 100;
    internal const double VelocityToleranceMs = 0.1;
    private const double BadCost = 1e12;
    private const int DepartureSamples = 16;
    private const int FlightSamples = 24;
    private const int PredictionIterations = 400;
    private const int BrakingFitIterations = 12;
    private const double BrakingFitToleranceM = 100;
    private const double RefineToleranceSeconds = 1;
    // Planning runs for a few simulation seconds before stock can load the node.
    private const double PlanningAllowanceSeconds = 10;
    private const int ApproachSamplesPerOrbit = 720;
    private const int ApproachOrbits = 5;
    // The transfer must arrive between this far below and this far above the local horizon.
    private const double MaximumArrivalDescentDeg = 10;
    private const double MaximumArrivalClimbDeg = 0.5;
    private const int ArrivalAngleFitIterations = 8;
    // Direct braking is refused when the craft sits above this slope over the gate, or when UPFG steers further below the horizon.
    private const double DirectApproachSlopeDeg = 30;
    private const double LowestBrakingPitchDeg = -30;
    // How far from the gate a direct braking burn may end when it is flown ahead, m. Touchdown guidance takes the rest.
    private const double FlownGateMissM = 2000;

    private readonly DeorbitRequest _request;
    private readonly IEnumerator<bool> _search;
    private readonly bool _brakingOnly;
    private readonly DeorbitPlan? _arrivalHint;
    private double _firstDeparture;
    private double _lastDeparture;
    private double _departureStep;
    private double _shortestFlight;
    private double _longestFlight;
    private double _flightStep;
    private double _seedDistance;

    internal DeorbitPlan? Plan { get; private set; }
    internal DirectBrakingPlan? Direct { get; private set; }
    internal bool Complete { get; private set; }
    internal string Status { get; private set; } = "PLANNING APPROACH";
    internal string DirectRefusal { get; private set; } = "";
    internal int Evaluations { get; private set; }
    internal double WorkMilliseconds { get; private set; }
    internal int CandidatesChecked { get; private set; }
    internal int RefinementSamples { get; private set; }

    internal DeorbitPlanner(DeorbitRequest request, bool brakingOnly = false, DeorbitPlan? arrivalHint = null)
    {
        _request = request;
        _brakingOnly = brakingOnly;
        _arrivalHint = arrivalHint;
        _search = Search().GetEnumerator();
    }

    internal void Step(double budgetMilliseconds = 3)
    {
        if (Complete) return;
        long start = Stopwatch.GetTimestamp();
        try
        {
            do
            {
                if (WorkMilliseconds + Stopwatch.GetElapsedTime(start).TotalMilliseconds >= WorkLimitMilliseconds)
                {
                    Status = Plan != null ? "STOCK DEORBIT BURN READY. CHECKED PLAN IN USE."
                        : "NO SAFE APPROACH WITHIN WORK LIMIT. CHANGE SITE OR BRAKING ALTITUDE.";
                    // An accepted direct approach that was still being checked becomes a refusal. An earlier refusal keeps its reason.
                    if (Direct is { Refusal.Length: 0 }) Direct = Direct with { Refusal = Status };
                    Complete = true;
                    _search.Dispose();
                    return;
                }
                if (!_search.MoveNext()) { Complete = true; return; }
            } while (Stopwatch.GetElapsedTime(start).TotalMilliseconds < budgetMilliseconds);
        }
        // A failed iterator cannot continue, so the refusal names the failure instead of the last progress status.
        catch (Exception error)
        {
            Status = "DEORBIT PLANNING FAILED: " + error.Message;
            if (Direct is { Refusal.Length: 0 }) Direct = Direct with { Refusal = Status };
            Plan = null;
            Complete = true;
            _search.Dispose();
        }
        finally { WorkMilliseconds += Stopwatch.GetElapsedTime(start).TotalMilliseconds; }
    }

    public void Dispose() => _search.Dispose();

    private IEnumerable<bool> Search()
    {
        DeorbitRequest request = _request;
        if (!request.Settings.IsValid || !double.IsFinite(request.SiteHeight)
            || !(request.Source.Period > 0) || !double.IsFinite(request.Source.Period)
            || !request.Source.IsBound() || !(request.Mass > 0) || request.Model.Stages.Count == 0)
        {
            Status = "APPROACH NEEDS: BOUND ORBIT, TERRAIN, ENGINE MODEL.";
            yield break;
        }
        foreach (bool step in DirectSteps()) yield return step;
        if (Direct is { Refusal.Length: 0 })
        {
            Status = "DIRECT BRAKING APPROACH READY";
            yield break;
        }
        yield return true;
        if (_brakingOnly)
        {
            Status = "NO SAFE BRAKING APPROACH ON ACTUAL ORBIT. " + DirectRefusal;
            yield break;
        }
        if (request.Engines.Length == 0)
        {
            Status = DirectRefusal + " DEORBIT BURN NEEDS ACTIVE, SUPPLIED LIQUID ENGINES.";
            yield break;
        }
        foreach (bool step in TransferSteps()) yield return step;
    }

    // Sets Direct and DirectRefusal. An accepted direct approach has also passed the flown-arc check.
    private IEnumerable<bool> DirectSteps()
    {
        var found = new Result<DirectBrakingPlan?>();
        foreach (bool step in FindDirectSteps(_request, found, _arrivalHint)) yield return step;
        Direct = found.Value;
        DirectRefusal = Direct?.Refusal ?? $"NO BRAKING POINT WITHIN {ApproachOrbits} ORBITS.";
        if (Direct is not { Refusal.Length: 0 }) yield break;
        // After the node, the measured orbit decides braking. Execution error must not demand another node.
        if (!_brakingOnly && _request.Settings.ArrivalDescentDeg.HasValue
            && !MatchesArrivalAngle(_request.Settings, Direct.Position, Direct.Velocity))
        {
            RefuseDirect("ORBIT MISSES ARRIVAL ANGLE. DEORBIT TRANSFER REQUIRED.");
            yield break;
        }
        var arc = new DeorbitArcCheck(_request, _request.Source, _request.Epoch, Direct.IgnitionTime);
        while (arc.Advance()) yield return true;
        if (arc.Refusal.Length > 0) { RefuseDirect(arc.Refusal); yield break; }
        // Only while a transfer can still replace it: after the node there is no other way down.
        if (_brakingOnly) yield break;
        var flown = new Result<string>();
        foreach (bool step in FlyBrakingSteps(_request, Direct.Position, Direct.Velocity, Direct.IgnitionTime, _request.Mass, flown)) yield return step;
        if (flown.Value.Length > 0) RefuseDirect(flown.Value);
    }

    /// <summary>
    /// Flies the braking burn ahead with the guidance that will fly it. One converged solve does not show a burn that dives from a high orbit and runs out of thrust, or that also has to turn the orbit over a site beside it.
    /// </summary>
    private static IEnumerable<bool> FlyBrakingSteps(DeorbitRequest request, double3 position, double3 velocity, double time, double mass, Result<string> result)
    {
        const double Step = 1.0, EndTgo = 5.0, Longest = 3000.0;
        double mu = request.Parent.Mu;
        var solver = new UpfgGuidance();
        UpfgTarget Target()
        {
            double3 normal = double3.Normalize(double3.Cross(position, velocity));
            return new UpfgTarget { Radius = request.GateRadius, Velocity = 0, DescentRate = request.Settings.SinkRate, Normal = normal, Rdes = request.GateAt(time, normal) };
        }
        for (int i = 0; i < PredictionIterations && !solver.Converged; i++)
        {
            solver.Step(position, velocity, mass, mu, Target(), request.ModelAt(mass), 3);
            yield return true;
        }
        double dry = request.Model.Stages[0].MassDry;
        for (double t = 0.0; t < Longest; t += Step)
        {
            UpfgTarget target = Target();
            UpfgVehicle model = request.ModelAt(mass);
            for (int i = 0; i < 3; i++)
                solver.Step(position, velocity, mass, mu, target, model, 3);
            yield return true;
            if (!Finite(solver.Steering) || !double.IsFinite(solver.Tgo))
                break;
            double miss = (position - target.Rdes).Length(), height = position.Length() - request.GateRadius;
            if (solver.Tgo <= EndTgo)
            {
                result.Value = miss <= FlownGateMissM ? ""
                    : FormattableString.Invariant($"REFUSED: DIRECT BRAKING ENDS {miss / 1000:F1} km FROM THE GATE.");
                yield break;
            }
            if (height < 0)
            {
                result.Value = FormattableString.Invariant($"REFUSED: DIRECT BRAKING MEETS THE GROUND {miss / 1000:F1} km FROM THE GATE AT {velocity.Length():F0} m/s.");
                yield break;
            }
            double thrust = model.Stages[0].Thrust * Math.Clamp(solver.Throttle, 0.0, 1.0);
            double next = mass - thrust / (model.Stages[0].Isp * 9.80665) * Step;
            if (next <= dry)
                break;
            double r = position.Length();
            double3 a = solver.Steering * (thrust / (0.5 * (mass + next))) - position * (mu / (r * r * r));
            position += velocity * Step + a * (0.5 * Step * Step);
            velocity += a * Step;
            (mass, time) = (next, time + Step);
        }
        result.Value = "REFUSED: DIRECT BRAKING DOES NOT REACH THE GATE.";
    }

    private void RefuseDirect(string reason)
    {
        DirectRefusal = reason;
        Direct = Direct! with { Refusal = reason };
    }

    // Scans departures and flight times within the next source orbit, then fully checks the cheapest candidates.
    private IEnumerable<bool> TransferSteps()
    {
        double period = _request.Source.Period;
        _firstDeparture = _request.Epoch + 2 * PrepSeconds;
        _lastDeparture = _request.Epoch + period;
        _shortestFlight = 2 * PrepSeconds + 1;
        _longestFlight = 0.9 * period;
        if (_lastDeparture <= _firstDeparture || _longestFlight <= _shortestFlight)
        {
            Status = "NO TRANSFER WINDOW WITH ENOUGH PREPARATION TIME IN NEXT ORBIT.";
            yield break;
        }
        _departureStep = (_lastDeparture - _firstDeparture) / DepartureSamples;
        _flightStep = (_longestFlight - _shortestFlight) / (FlightSamples - 1);

        // A circular orbit at the braking altitude over the site gives the first braking distance for every endpoint.
        double3 seedPosition = _request.SiteAt(_firstDeparture) * _request.BrakingRadius;
        double3 seedVelocity = double3.Normalize(double3.Cross(_request.Source.GetOrbitNormalCci(), seedPosition))
            * Math.Sqrt(_request.Parent.Mu / _request.BrakingRadius);
        var seed = new Result<double>();
        foreach (bool step in PredictBrakingDistanceSteps(_request, seedPosition, seedVelocity, _request.Mass, seed)) yield return step;
        _seedDistance = seed.Value;
        if (!(_seedDistance > 0))
        {
            Status = "BRAKING PREDICTION: NO SOLUTION AT SELECTED ALTITUDE.";
            yield break;
        }

        var candidates = new List<DeorbitPlan>();
        foreach (bool step in ScanSteps(candidates)) yield return step;
        candidates.Sort((a, b) => Cost(a).CompareTo(Cost(b)));
        foreach (DeorbitPlan candidate in candidates.Take(CandidateLimit))
        {
            CandidatesChecked++;
            var checkedPlan = new Result<DeorbitPlan?>();
            foreach (bool step in CheckTransferSteps(candidate.DepartureTime, candidate.ArrivalTime - candidate.DepartureTime, checkedPlan))
                yield return step;
            if (checkedPlan.Value is not DeorbitPlan plan) continue;
            Plan = plan;
            foreach (bool step in RefineSteps(plan)) yield return step;
            Status = "STOCK DEORBIT BURN READY";
            yield break;
        }
        Status = candidates.Count > CandidateLimit
            ? $"NO SAFE APPROACH IN {CandidateLimit} CANDIDATES. CHANGE SITE OR BRAKING ALTITUDE."
            : "REFUSED: NO SAFE TRANSFER IN NEXT ORBIT. CHANGE SITE, BRAKING ALTITUDE OR ARRIVAL ANGLE.";
    }

    // A narrow selected angle band can fall between coarse flight times, so every interval that brackets it is fitted as well.
    private IEnumerable<bool> ScanSteps(List<DeorbitPlan> candidates)
    {
        double? selectedAngle = _request.Settings.ArrivalDescentDeg;
        int total = (DepartureSamples + 1) * FlightSamples;
        for (int i = 0; i <= DepartureSamples; i++)
        {
            double departure = _firstDeparture + i * _departureStep;
            DeorbitPlan? previous = null;
            for (int j = 1; j <= FlightSamples; j++)
            {
                double flight = _shortestFlight + (j - 1) * _flightStep;
                DeorbitPlan? candidate = Transfer(departure, flight, _seedDistance, checkAngle: !selectedAngle.HasValue);
                if (candidate != null)
                {
                    if (MatchesArrivalAngle(_request.Settings, candidate.ArrivalPosition, candidate.ArrivalVelocity)
                        && FitsStockBurn(candidate))
                        candidates.Add(candidate);
                    if (previous != null && selectedAngle is double angle
                        && AngleError(previous, angle) * AngleError(candidate, angle) < 0)
                    {
                        var fitted = new Result<DeorbitPlan?>();
                        foreach (bool step in FitArrivalAngleSteps(previous, candidate, angle, fitted)) yield return step;
                        if (fitted.Value != null && FitsStockBurn(fitted.Value)) candidates.Add(fitted.Value);
                    }
                }
                previous = candidate;
                Status = $"SEARCHING DEORBIT TRANSFERS ({i * FlightSamples + j}/{total})";
                yield return true;
            }
        }
    }

    private IEnumerable<bool> FitArrivalAngleSteps(DeorbitPlan lower, DeorbitPlan upper, double descentAngle,
        Result<DeorbitPlan?> result)
    {
        result.Value = null;
        double departure = lower.DepartureTime;
        double lo = lower.ArrivalTime - departure, hi = upper.ArrivalTime - departure;
        double loError = AngleError(lower, descentAngle);
        for (int i = 0; i < ArrivalAngleFitIterations; i++)
        {
            double flight = (lo + hi) / 2;
            DeorbitPlan? sample = Transfer(departure, flight, _seedDistance, checkAngle: false);
            if (sample == null) yield break;
            yield return true;
            double error = AngleError(sample, descentAngle);
            if (Math.Abs(error) <= ArrivalAngleToleranceDeg
                && (result.Value == null || Math.Abs(error) < Math.Abs(AngleError(result.Value, descentAngle))))
                result.Value = sample;
            if (Math.Abs(error) <= ArrivalAngleToleranceDeg * 0.25) yield break;
            if (loError * error < 0) hi = flight;
            else { lo = flight; loError = error; }
        }
    }

    private static double AngleError(DeorbitPlan plan, double descentAngle) => ArrivalAngleDegrees(plan) + descentAngle;

    // The full check fits the braking point, then checks braking, stock propagation, and terrain along both flown arcs.
    private IEnumerable<bool> CheckTransferSteps(double departure, double flight, Result<DeorbitPlan?> result)
    {
        result.Value = null;
        var fitted = new Result<DeorbitPlan?>();
        foreach (bool step in FitBrakingPointSteps(departure, flight, fitted)) yield return step;
        if (fitted.Value is not DeorbitPlan candidate) yield break;
        Status = $"CHECKING DEPARTURE CLEARANCE ({CandidatesChecked}/{CandidateLimit})";
        var sourceArc = new DeorbitArcCheck(_request, _request.Source, _request.Epoch, candidate.DepartureTime);
        while (sourceArc.Advance()) yield return true;
        if (sourceArc.Refusal.Length > 0) yield break;
        Orbit transfer = Orbit.CreateFromStateCci(_request.Parent, new UniverseTime(candidate.DepartureTime),
            candidate.DeparturePosition, candidate.DepartureVelocity, _request.Source.OrbitLineColor);
        Status = $"CHECKING TRANSFER CLEARANCE ({CandidatesChecked}/{CandidateLimit})";
        var transferArc = new DeorbitArcCheck(_request, transfer, candidate.DepartureTime, candidate.ArrivalTime);
        while (transferArc.Advance()) yield return true;
        if (transferArc.Refusal.Length == 0 && FitsStockBurn(candidate)) result.Value = candidate;
    }

    // The endpoint moves until the UPFG braking distance from its arrival state matches the distance the endpoint assumed.
    private IEnumerable<bool> FitBrakingPointSteps(double departure, double flight, Result<DeorbitPlan?> result)
    {
        result.Value = null;
        DeorbitRequest r = _request;
        double distance = _seedDistance;
        for (int iteration = 1; iteration <= BrakingFitIterations; iteration++)
        {
            DeorbitPlan? transfer = Transfer(departure, flight, distance, checkAngle: true);
            if (transfer == null) yield break;
            yield return true;
            Status = $"FITTING BRAKING POINT ({CandidatesChecked}/{CandidateLimit}, CORRECTION {iteration}/{BrakingFitIterations})";
            var prediction = new Result<double>();
            foreach (bool step in PredictBrakingDistanceSteps(r, transfer.ArrivalPosition, transfer.ArrivalVelocity,
                transfer.CutoffMass, prediction)) yield return step;
            double predicted = prediction.Value;
            if (!(predicted > 0)) yield break;
            if (Math.Abs(predicted - distance) * r.Settings.DownrangeFactor > BrakingFitToleranceM)
            {
                distance = 0.5 * (distance + predicted);
                continue;
            }
            Status = $"CHECKING BRAKING BURN ({CandidatesChecked}/{CandidateLimit})";
            var brake = new Result<string>();
            foreach (bool step in CanBrakeSteps(r, transfer.ArrivalPosition, transfer.ArrivalVelocity,
                transfer.ArrivalTime, transfer.CutoffMass, brake)) yield return step;
            if (brake.Value.Length > 0) yield break;
            Orbit orbit = Orbit.CreateFromStateCci(r.Parent, new UniverseTime(departure), transfer.DeparturePosition,
                transfer.DepartureVelocity, r.Source.OrbitLineColor);
            if (!SameState(orbit.GetStateVectorsAt(new UniverseTime(transfer.ArrivalTime)),
                transfer.ArrivalPosition, transfer.ArrivalVelocity)) yield break;
            double clearance = r.Clearance(transfer.ArrivalPosition, transfer.ArrivalTime);
            if (!(clearance >= ClearanceMargin)) yield break;
            result.Value = transfer with { BrakingDistance = predicted, Clearance = clearance };
            yield break;
        }
    }

    // A checked plan is kept while one departure and one flight-time pass try to lower its delta-v.
    private IEnumerable<bool> RefineSteps(DeorbitPlan plan)
    {
        double flight = plan.ArrivalTime - plan.DepartureTime;
        var departure = new Result<double>();
        Status = "SAFE BURN READY. REFINING DEPARTURE TIME.";
        foreach (bool step in MinimizeSteps(t => TransferCost(t, flight),
            Math.Max(_firstDeparture, plan.DepartureTime - _departureStep),
            Math.Min(_lastDeparture, plan.DepartureTime + _departureStep), departure)) yield return step;
        var refinedFlight = new Result<double>();
        Status = "SAFE BURN READY. REFINING FLIGHT TIME.";
        foreach (bool step in MinimizeSteps(t => TransferCost(departure.Value, t),
            Math.Max(_shortestFlight, flight - _flightStep), Math.Min(_longestFlight, flight + _flightStep),
            refinedFlight)) yield return step;
        var improvement = new Result<DeorbitPlan?>();
        foreach (bool step in CheckTransferSteps(departure.Value, refinedFlight.Value, improvement)) yield return step;
        if (improvement.Value is DeorbitPlan better && Cost(better) < Cost(Plan)) Plan = better;
    }

    // Golden-section search with one Lambert solve per yield, so the planner budget can stop it between samples.
    private IEnumerable<bool> MinimizeSteps(Func<double, double> cost, double lower, double upper, Result<double> result)
    {
        double ratio = (Math.Sqrt(5) - 1) / 2;
        double a = lower, b = upper;
        double c = b - ratio * (b - a), d = a + ratio * (b - a);
        double costC = Sample(c);
        yield return true;
        double costD = Sample(d);
        yield return true;
        while (b - a > RefineToleranceSeconds)
        {
            if (costC <= costD)
            {
                (b, d, costD) = (d, c, costC);
                c = b - ratio * (b - a);
                costC = Sample(c);
            }
            else
            {
                (a, c, costC) = (c, d, costD);
                d = a + ratio * (b - a);
                costD = Sample(d);
            }
            yield return true;
        }
        result.Value = costC <= costD ? c : d;

        double Sample(double x)
        {
            RefinementSamples++;
            return cost(x);
        }
    }

    // FlightComputer.UpdateBurnTarget ignites half the burn duration before the node, timed at the minimum-throttle preview.
    // A candidate is kept only if that ignition leaves time for the stock turn and the burn ends before braking preparation.
    private bool FitsStockBurn(DeorbitPlan plan)
    {
        DeorbitEngine minimum = _request.Engines[0];
        double exhaustVelocity = minimum.Thrust / minimum.MassFlow;
        double duration = _request.Mass * (1 - Math.Exp(-plan.DeltaV.Length() / exhaustVelocity)) / minimum.MassFlow;
        return double.IsFinite(duration)
            && plan.DepartureTime - duration / 2 >= _request.Epoch + _request.StockPreparation + PlanningAllowanceSeconds
            && plan.DepartureTime + duration / 2 + _request.MinimumPulse < plan.ArrivalTime - PrepSeconds;
    }

    private double TransferCost(double departure, double flight) =>
        Cost(Transfer(departure, flight, _seedDistance, checkAngle: true));

    private static double Cost(DeorbitPlan? plan) => plan?.DeltaV.Length() ?? BadCost;

    // One impulsive transfer to the braking point `distance` uprange of the site at arrival, without clearance or braking checks.
    private DeorbitPlan? Transfer(double departure, double flight, double distance, bool checkAngle)
    {
        DeorbitRequest r = _request;
        if (!(flight > 2 * PrepSeconds) || !double.IsFinite(departure + flight)) return null;
        StateVectors source = r.Source.GetStateVectorsAt(new UniverseTime(departure));
        double arrival = departure + flight;
        double3 site = r.SiteAt(arrival);
        double3 normal = double3.Cross(source.PositionCci, site);
        if (normal.Length() < 1) return null;
        if (double3.Dot(normal, r.Source.GetOrbitNormalCci()) < 0) normal = -normal;
        normal = double3.Normalize(normal);
        double3 endpoint = GuidanceWindow.RotateAbout(site, normal,
            -(r.Settings.GateUprange + distance * r.Settings.DownrangeFactor) / r.Parent.MeanRadius) * r.BrakingRadius;
        Evaluations++;
        if (!TryLambert(r.Parent.Mu, source.PositionCci, endpoint, flight, normal, out double3 v1, out double3 v2)) return null;
        if (checkAngle && !MatchesArrivalAngle(r.Settings, endpoint, v2)) return null;
        double3 dv = v1 - source.VelocityCci;
        double mass = r.Mass * Math.Exp(-dv.Length() / r.ExhaustVelocity);
        if (!double.IsFinite(mass) || mass <= r.Model.Stages[0].MassDry) return null;
        return new(departure, arrival, source.PositionCci, v1, dv, endpoint, v2, distance, 0, mass);
    }

    internal static bool TryLambert(double mu, double3 start, double3 end, double duration,
        double3 normal, out double3 departure, out double3 arrival)
    {
        departure = arrival = default;
        if (!(mu > 0) || !(duration > 0) || !double.IsFinite(duration) || !Finite(start) || !Finite(end)
            || !Finite(normal) || start.Length() < 1 || end.Length() < 1)
            return false;
        double3 cross = double3.Cross(start / start.Length(), end / end.Length());
        if (cross.Length() < 1e-6) return false;

        // The stock solver chooses its transfer direction from global Z, so make the requested orbit normal local Z.
        double3 x = start / start.Length();
        double3 z = normal - x * double3.Dot(normal, x);
        if (z.Length() < 1e-6) return false;
        z = z.Normalized();
        double3 y = double3.Cross(z, x);
        OrbitalTransfers.SuperiorLambert(mu, ToLocal(start), ToLocal(end), new UniverseTime(duration),
            out double3 localDeparture, out double3 localArrival);
        departure = ToWorld(localDeparture);
        arrival = ToWorld(localArrival);
        return Finite(departure) && Finite(arrival)
            && double3.Dot(double3.Cross(start, departure), z) > 0;

        double3 ToLocal(double3 value) => new(double3.Dot(value, x), double3.Dot(value, y), double3.Dot(value, z));
        double3 ToWorld(double3 value) => x * value.X + y * value.Y + z * value.Z;
    }

    internal static DirectBrakingPlan? FindDirect(DeorbitRequest request) =>
        RunToEnd<DirectBrakingPlan?>(result => FindDirectSteps(request, result));

    private static IEnumerable<bool> FindDirectSteps(DeorbitRequest request, Result<DirectBrakingPlan?> result, DeorbitPlan? arrivalHint = null)
    {
        StateVectors initial = request.Source.GetStateVectorsAt(new UniverseTime(arrivalHint?.ArrivalTime ?? request.Epoch));
        var distance = new Result<double>();
        foreach (bool step in PredictBrakingDistanceSteps(request, initial.PositionCci, initial.VelocityCci, request.Mass, distance)) yield return step;
        double downrange = distance.Value;
        if (!(downrange > 0)) yield break;
        // The braking distance depends on the ignition state, so the ignition time is searched twice.
        double time = double.NaN;
        for (int pass = 0; pass < 2; pass++)
        {
            var approach = new Result<double>();
            foreach (bool step in FindApproachSteps(request, downrange * request.Settings.DownrangeFactor, approach)) yield return step;
            time = approach.Value;
            if (!double.IsFinite(time)) yield break;
            StateVectors state = request.Source.GetStateVectorsAt(new UniverseTime(time));
            foreach (bool step in PredictBrakingDistanceSteps(request, state.PositionCci, state.VelocityCci, request.Mass, distance)) yield return step;
            double prediction = distance.Value;
            if (!(prediction > 0)) yield break;
            if (pass == 0) downrange = prediction;
        }
        StateVectors final = request.Source.GetStateVectorsAt(new UniverseTime(time));
        var brake = new Result<string>();
        foreach (bool step in CanBrakeSteps(request, final.PositionCci, final.VelocityCci, time, request.Mass, brake)) yield return step;
        result.Value = new(time, final.PositionCci, final.VelocityCci, downrange, brake.Value);
    }

    private static IEnumerable<bool> FindApproachSteps(DeorbitRequest request, double distance, Result<double> result)
    {
        result.Value = double.NaN;
        double period = request.Source.Period;
        if (!(distance > 0) || distance >= Math.PI * request.Parent.MeanRadius) yield break;
        double step = period / ApproachSamplesPerOrbit;
        double previous = Distance(request.Epoch);
        for (int i = 1; i <= ApproachOrbits * ApproachSamplesPerOrbit; i++)
        {
            double t = request.Epoch + i * step;
            double current = Distance(t);
            yield return true;
            if (previous > distance && current <= distance && previous - current < Math.PI * request.Parent.MeanRadius)
            {
                double lo = t - step, hi = t;
                for (int j = 0; j < 30; j++)
                {
                    double mid = (lo + hi) / 2;
                    if (Distance(mid) > distance) lo = mid; else hi = mid;
                    yield return true;
                }
                result.Value = hi;
                yield break;
            }
            previous = current;
        }

        double Distance(double time)
        {
            StateVectors state = request.Source.GetStateVectorsAt(new UniverseTime(time));
            double3 normal = double3.Normalize(double3.Cross(state.PositionCci, state.VelocityCci));
            return SignedDistance(state.PositionCci, request.GateAt(time, normal), normal, request.Parent.MeanRadius);
        }
    }

    private static IEnumerable<bool> PredictBrakingDistanceSteps(DeorbitRequest request, double3 position, double3 velocity, double mass, Result<double> result)
    {
        result.Value = double.NaN;
        if (!Finite(position) || !Finite(velocity) || !(mass > 0)) yield break;
        var target = new UpfgTarget { Radius = request.GateRadius, Velocity = request.Settings.SinkRate,
            Fpa = -Math.PI / 2, Normal = double3.Normalize(double3.Cross(position, velocity)) };
        var solver = new UpfgGuidance();
        UpfgVehicle model = request.ModelAt(mass);
        for (int i = 0; i < PredictionIterations; i++)
        {
            solver.Step(position, velocity, mass, request.Parent.Mu, target, model, 1);
            yield return true;
            if (solver.Converged)
            {
                result.Value = SignedDistance(position, solver.Rd, target.Normal, request.Parent.MeanRadius);
                yield break;
            }
        }
    }

    internal static bool CanBrake(DeorbitRequest request, double3 position, double3 velocity,
        double time, double mass, out string refusal)
    {
        refusal = RunToEnd<string>(result => CanBrakeSteps(request, position, velocity, time, mass, result));
        return refusal.Length == 0;
    }

    private static IEnumerable<bool> CanBrakeSteps(DeorbitRequest request, double3 position, double3 velocity,
        double time, double mass, Result<string> result)
    {
        result.Value = "BRAKING STATE NOT FINITE";
        if (!Finite(position) || !Finite(velocity) || !double.IsFinite(time) || !(mass > 0)) yield break;
        double3 normal = double3.Normalize(double3.Cross(position, velocity));
        double3 gate = request.GateAt(time, normal);
        double distance = SignedDistance(position, gate, normal, request.Parent.MeanRadius);
        double height = position.Length() - request.GateRadius;
        if (!(distance > 0) || height > distance * Math.Tan(DirectApproachSlopeDeg * Math.PI / 180))
        {
            result.Value = FormattableString.Invariant($"REFUSED: DIRECT BRAKING AT {(position.Length() - request.Parent.MeanRadius) / 1000:F1} km ALTITUDE, {distance / 1000:F1} km UPRANGE. LOWER APPROACH FIRST.");
            yield break;
        }
        var solver = new UpfgGuidance();
        var target = new UpfgTarget { Radius = request.GateRadius, Velocity = 0,
            DescentRate = request.Settings.SinkRate, Normal = normal, Rdes = gate };
        UpfgVehicle model = request.ModelAt(mass);
        string failure = "DOES NOT CONVERGE";
        for (int i = 0; i < PredictionIterations; i++)
        {
            solver.Step(position, velocity, mass, request.Parent.Mu, target, model, 3);
            yield return true;
            if (!solver.Converged) continue;
            double pitch = Math.Asin(Math.Clamp(double3.Dot(solver.Steering, position / position.Length()), -1, 1));
            if (!double.IsFinite(pitch) || pitch < LowestBrakingPitchDeg * Math.PI / 180 || !(solver.Tgo > 0)
                || !double.IsFinite(solver.Tgo) || !double.IsFinite(solver.VgoMag))
            {
                failure = $"CONVERGES AT PITCH {pitch * 180 / Math.PI:F0} deg, {solver.Tgo:F0} s TO GO: NOT A SHALLOW APPROACH";
                break;
            }
            double capacity = 0;
            foreach (UpfgStage stage in model.Stages)
            {
                if (!(stage.MassTotal > stage.MassDry) || !(stage.MassDry > 0) || !(stage.Isp > 0)) continue;
                capacity += stage.Isp * 9.80665 * Math.Log(stage.MassTotal / stage.MassDry);
            }
            if (solver.VgoMag > capacity) { result.Value = "BRAKING BURN EXCEEDS PROPELLANT"; yield break; }
            result.Value = "";
            yield break;
        }
        result.Value = $"BRAKING SOLVE {failure}. LOWER ORBIT OR CHANGE BRAKING ALTITUDE.";
    }

    // Without a selected angle, the automatic range applies.
    internal static bool MatchesArrivalAngle(DeorbitSettings settings, double3 position, double3 velocity)
    {
        const double rounding = 1e-9;
        double angle = ArrivalAngleDegrees(position, velocity);
        if (!double.IsFinite(angle)) return false;
        return settings.ArrivalDescentDeg is double requested
            ? Math.Abs(angle + requested) <= ArrivalAngleToleranceDeg + rounding
            : angle >= -MaximumArrivalDescentDeg - rounding && angle <= MaximumArrivalClimbDeg + rounding;
    }

    internal static double ArrivalAngleDegrees(DeorbitPlan plan) => ArrivalAngleDegrees(plan.ArrivalPosition, plan.ArrivalVelocity);

    private static double ArrivalAngleDegrees(double3 position, double3 velocity) => Math.Asin(Math.Clamp(
        double3.Dot(position, velocity) / (position.Length() * velocity.Length()), -1, 1)) * 180 / Math.PI;

    internal static bool SameState(StateVectors state, double3 position, double3 velocity) =>
        (state.PositionCci - position).Length() <= PositionToleranceM
        && (state.VelocityCci - velocity).Length() <= VelocityToleranceMs;

    internal static double SignedDistance(double3 from, double3 to, double3 normal, double radius) =>
        Math.Atan2(double3.Dot(double3.Cross(from, to), normal), double3.Dot(from, to)) * radius;

    internal static bool Finite(double3 value) => double.IsFinite(value.X) && double.IsFinite(value.Y) && double.IsFinite(value.Z);

    private static T RunToEnd<T>(Func<Result<T>, IEnumerable<bool>> steps)
    {
        var result = new Result<T>();
        foreach (bool _ in steps(result)) { }
        return result.Value;
    }

    private sealed class Result<T> { internal T Value = default!; }
}

internal sealed class DeorbitArcCheck
{
    private const int SampleLimit = 100000;
    // A sampled local minimum is resampled by dividing its two neighboring intervals into this many parts.
    private const int RefineSamples = 8;
    private const double LowArcHeightM = 50000;
    private const double LowArcSpacingM = 250;
    private const double HighArcSpacingM = 5000;
    private const double LongestStepSeconds = 5;
    private readonly DeorbitRequest _request;
    private readonly Orbit _orbit;
    private readonly double _end;
    private readonly double _safeRadius;
    private double _time;
    private int _samples;
    private bool _last;
    private double _beforeTime = double.NaN;
    private double _previousTime = double.NaN;
    private double _beforeClearance = double.NaN;
    private double _previousClearance = double.NaN;
    private double _refineStart;
    private double _refineStep;
    private int _refineIndex;
    internal string Refusal { get; private set; } = "";

    internal DeorbitArcCheck(DeorbitRequest request, Orbit orbit, double start, double end)
    {
        _request = request;
        _orbit = orbit;
        _time = start;
        _end = end;
        _safeRadius = Math.Max(Math.Max(request.Parent.MaxTerrainRadius, request.Parent.MeanRadius)
            + request.VehicleRadius + DeorbitPlanner.ClearanceMargin + 50, request.Parent.GetAtmosphereRadius());
        // PatchedConic.MarchImpactSearch also uses the maximum terrain radius to exclude clear orbits.
        if (orbit.Periapsis > _safeRadius) { _last = true; return; }
        // The next periapsis counts only if it belongs to the flown interval.
        double pe = orbit.TimeAtPeriapsis.Seconds();
        if (orbit.IsBound() && orbit.Period > 0)
            pe += Math.Ceiling((start - pe) / orbit.Period) * orbit.Period;
        if (pe >= start && pe <= end) Check(pe);
    }

    internal bool Advance()
    {
        if (_last || Refusal.Length > 0) return false;
        if (++_samples > SampleLimit) { Refusal = "TERRAIN CHECK EXCEEDED SAMPLE BUDGET"; return false; }
        if (_refineIndex > 0)
        {
            Check(_refineStart + _refineStep * _refineIndex);
            _refineIndex = _refineIndex < RefineSamples - 1 ? _refineIndex + 1 : 0;
            return Refusal.Length == 0;
        }
        StateVectors state = _orbit.GetStateVectorsAt(new UniverseTime(_time));
        if (state.PositionCci.Length() > _safeRadius + 1)
        {
            // Orbit.GetNextTimeOfRadius locates the first possible entry into the terrain or atmosphere band.
            var entry = _orbit.GetNextTimeOfRadius(new UniverseTime(_time), new Radius(_safeRadius));
            if (!entry.HasValue || entry.Value.Item1.Seconds() > _end) { _last = true; return false; }
            double entryTime = entry.Value.Item1.Seconds();
            if (!double.IsFinite(entryTime) || entryTime <= _time)
            { Refusal = "TERRAIN BAND ENTRY NOT RESOLVED"; return false; }
            _time = entryTime;
            _beforeTime = _previousTime = double.NaN;
            return true;
        }
        double clearance = Check(_time);
        // Refine a sampled local minimum without blocking the next planner budget check.
        if (double.IsFinite(_beforeTime) && _previousClearance < _beforeClearance && _previousClearance < clearance)
        {
            _refineStart = _beforeTime;
            _refineStep = (_time - _beforeTime) / RefineSamples;
            _refineIndex = 1;
        }
        (_beforeTime, _beforeClearance) = (_previousTime, _previousClearance);
        (_previousTime, _previousClearance) = (_time, clearance);
        if (Refusal.Length > 0 || _time >= _end)
        {
            if (_refineIndex > 0 && Refusal.Length == 0) return true;
            _last = true;
            return false;
        }
        double height = state.PositionCci.Length() - _request.Parent.MaxTerrainRadius;
        double spacing = height < LowArcHeightM ? LowArcSpacingM : HighArcSpacingM;
        double speedBound = state.VelocityCci.Length() + Math.Abs(_request.Parent.GetAngularVelocity()) * state.PositionCci.Length();
        _time = Math.Min(_end, _time + Math.Min(LongestStepSeconds, spacing / Math.Max(speedBound, 1)));
        return true;
    }

    private double Check(double time)
    {
        StateVectors state = _orbit.GetStateVectorsAt(new UniverseTime(time));
        double clearance = _request.Clearance(state.PositionCci, time);
        if (!(clearance >= DeorbitPlanner.ClearanceMargin))
            Refusal = "ARC DOES NOT CLEAR TERRAIN BY PLANNING MARGIN";
        else if (state.PositionCci.Length() < _request.Parent.GetAtmosphereRadius())
            Refusal = "COAST ENTERS ATMOSPHERE BEFORE BRAKING";
        return clearance;
    }
}
