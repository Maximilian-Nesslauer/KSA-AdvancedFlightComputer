using System.Text.Json;
using AdvancedFlightComputer.Guidance.Numerics;
using AdvancedFlightComputer.Guidance.Numerics.Flight;

namespace AdvancedFlightComputer.Guidance.Scvx.Ascent;

/// <summary>
/// An ascent problem as plain JSON, so a problem the game built can be solved again offline - the test console's --ascent-replay reads it back. Every number is SI. The drag coefficient is written as the whole table, Mach by angle of attack, since the dynamics read it at the flown attitude; a file from before that carries only the nose-first curve, which reads back flat across the angle.
/// </summary>
public static class AscentProblemFile
{
    private sealed class StageDto
    {
        public bool IsCoast { get; set; }
        public double? CoastMinSeconds { get; set; }
        public double? CoastMaxSeconds { get; set; }
        public double? CoastSeedSeconds { get; set; }
        public double Thrust { get; set; }
        public double MassFlow { get; set; }
        public double PropellantMass { get; set; }
        public double JettisonMass { get; set; }
        public double DragArea { get; set; }
        public double[]? PressureGrid { get; set; }
        public double[]? ThrustAtPressure { get; set; }
        public double? ThrottleMin { get; set; }
        public double PhysicalThrottleMin { get; set; }
        public double? FixedBurnTime { get; set; }
        public bool LiquidCarriesOver { get; set; }
        public double? SeedThrottle { get; set; }
        // Null for no limit, which is also how a file written before the limit existed reads back.
        public double? AccelerationLimit { get; set; }
        // The solids, as AscentSolidBurn holds them: stage time, mass flow, and thrust row-major against the pressure grid.
        public double[]? SolidTime { get; set; }
        public double[]? SolidMassFlow { get; set; }
        public double[]? SolidPressureGrid { get; set; }
        public double[]? SolidThrust { get; set; }
    }

    private sealed class SampledAtmosphereDto
    {
        public double[] Altitude { get; set; } = [];
        public double[] Density { get; set; } = [];
        public double[] Pressure { get; set; } = [];
        public double TopAltitude { get; set; }
        public double SpeedOfSound { get; set; }
        public double[]? SpeedOfSoundSamples { get; set; }
        public double[]? DynamicViscositySamples { get; set; }
    }

    private sealed class ProblemDto
    {
        public double Mu { get; set; }
        public double BodyRadius { get; set; }
        public double Omega { get; set; }
        public double[] R0 { get; set; } = [];
        public double[] V0 { get; set; } = [];
        public double M0 { get; set; }
        public StageDto[] Stages { get; set; } = [];
        public double[]? Atmosphere { get; set; }       // rho0, p0, scale height, gamma of an exponential atmosphere; null for none or a sampled one
        public SampledAtmosphereDto? SampledAtmosphere { get; set; }
        public double[]? CdMach { get; set; }
        public double[]? Cd { get; set; }
        // The whole table, attitude and all, when the problem has one: angles retrograde-first as AeroTable holds them, values row-major Mach by angle. Cd above is its nose-first column, which a file without the table falls back to.
        public double[]? CdAlphaDeg { get; set; }
        public double[]? CdTable { get; set; }
        // The nose-first body-axis force (#216), as BodyAeroTable holds it: Mach rows, alpha and beta about the nose in degrees, and C_x, C_y, C_z row-major over them. Null for drag alone, as in a file from before it.
        public double[]? BodyMach { get; set; }
        public double[]? BodyAlphaDeg { get; set; }
        public double[]? BodyBetaDeg { get; set; }
        public double[]? BodyCoefficients { get; set; }
        public double RollAngleRad { get; set; }
        public double GroundRadius { get; set; }
        public double TargetRadius { get; set; }
        public double TargetSpeed { get; set; }
        public double TargetRadialRate { get; set; }
        public double[] PlaneNormal { get; set; } = [];
        public double QMax { get; set; }
        public double QAlphaMax { get; set; }
        public double? PlaneTurnMin { get; set; }
        public double? PlaneTurnMax { get; set; }
        public AscentProblem.RollProgram? PadRoll { get; set; }
        // The first node's thrust direction, CCI unit vector; the game pins it to the local vertical for every pad ascent (2026-12-07). Null, and missing in an older dump, for the air-relative velocity - without it a replay of a plan asked for while the craft was settling (10-30 m/s, not straight up) pinned node 0 somewhere else than the game did.
        public double[]? LiftoffDirection { get; set; }
        // The pad clearance the plan climbs straight up through, m (AscentProblem.PadClearanceM, 2026-12-07); null, and missing in an older dump, for none.
        public double? PadClearanceM { get; set; }
        // The first booster, for a reader older than Recoveries; a dump from before them has only this.
        public RecoveryDto? Recovery { get; set; }
        public RecoveryDto[]? Recoveries { get; set; }
    }

    /// <summary>AscentRecovery. Its drag is the problem's own table and its air the problem's; only the lift is its own, sampled on the same grid.</summary>
    private sealed class RecoveryDto
    {
        public int Stage { get; set; }
        public double InitialReserveKg { get; set; }
        public double BoosterDryKg { get; set; }
        public int BoostersOnStage { get; set; } = 1;
        // Missing in an older dump, which reads as a booster that is all its stage burns.
        public double FlowShare { get; set; } = 1.0;
        public bool OptimalReturn { get; set; }
        // Null, and missing in an older dump: the vacuum exhaust velocity is taken (JSON has no NaN).
        public double? LandingExhaustVelocity { get; set; }
        public double? LandingAccel { get; set; }
        public double LandingMargin { get; set; } = 1.1;
        public double CorrectionDv { get; set; }
        public double ExhaustVelocity { get; set; }
        public double[] SiteCci { get; set; } = [];
        public double ReferenceArea { get; set; }
        public double Alpha { get; set; }
        public double LandingFactor { get; set; }
        public double BoostbackMargin { get; set; }
        public double[]? LiftTable { get; set; }
        // The entry's limits (#170): null is off, and missing in an older dump, which keeps no entry burn.
        public double? EntryQLimitPa { get; set; }
        public double? EntryAccelLimit { get; set; }
        public double? EntryHeatFluxLimitWm2 { get; set; }
        public double EntryInterfaceQPa { get; set; } = 500.0;
        public double EntryMargin { get; set; } = 1.2;
    }

    private static readonly double[] MachSamples = AeroTable.DefaultMachBreakpoints;

    public static string ToJson(AscentProblem p)
    {
        var dto = new ProblemDto
        {
            Mu = p.Mu,
            BodyRadius = p.BodyRadius,
            Omega = p.Omega,
            R0 = p.R0,
            V0 = p.V0,
            M0 = p.M0,
            Stages = p.Stages.Select(s => new StageDto
            {
                IsCoast = s.IsCoast,
                CoastMinSeconds = s.IsCoast ? s.CoastMinSeconds : null,
                CoastMaxSeconds = s.IsCoast ? s.CoastMaxSeconds : null,
                CoastSeedSeconds = s.IsCoast && double.IsFinite(s.CoastSeedSeconds) ? s.CoastSeedSeconds : null,
                Thrust = s.Thrust,
                MassFlow = s.MassFlow,
                PropellantMass = s.PropellantMass,
                JettisonMass = s.JettisonMass,
                DragArea = s.DragArea,
                PressureGrid = s.PressureGrid,
                ThrustAtPressure = s.ThrustAtPressure,
                ThrottleMin = double.IsNaN(s.ThrottleMin) ? null : s.ThrottleMin,
                PhysicalThrottleMin = s.PhysicalThrottleMin,
                FixedBurnTime = s.IsPinned ? s.FixedBurnTime : null,
                LiquidCarriesOver = s.LiquidCarriesOver,
                SeedThrottle = s.SeedThrottle < 1.0 ? s.SeedThrottle : null,
                AccelerationLimit = double.IsFinite(s.AccelerationLimit) ? s.AccelerationLimit : null,
                SolidTime = s.Solid?.Time,
                SolidMassFlow = s.Solid?.MassFlow,
                SolidPressureGrid = s.Solid?.PressureGrid,
                SolidThrust = s.Solid?.Thrust,
            }).ToArray(),
            GroundRadius = p.GroundRadius,
            TargetRadius = p.TargetRadius,
            TargetSpeed = p.TargetSpeed,
            TargetRadialRate = p.TargetRadialRate,
            PlaneNormal = p.PlaneNormal,
            QMax = p.QMax,
            QAlphaMax = p.QAlphaMax,
            PlaneTurnMin = p.PlaneTurnMin != 0.0 ? p.PlaneTurnMin : null,
            PlaneTurnMax = p.PlaneTurnMax != 0.0 ? p.PlaneTurnMax : null,
            PadRoll = p.PadRoll,
            LiftoffDirection = p.LiftoffDirection,
            PadClearanceM = double.IsFinite(p.PadClearanceM) ? p.PadClearanceM : null,
            RollAngleRad = p.RollAngleRad,
        };
        if (p.Atmosphere.BodyForce is { } body)
        {
            dto.BodyMach = body.MachGrid;
            dto.BodyAlphaDeg = body.AlphaGridDeg;
            dto.BodyBetaDeg = body.BetaGridDeg;
            dto.BodyCoefficients = body.Values;
        }
        if (p.Atmosphere is KsaAscentAtmosphere ksa)
        {
            switch (ksa.Atmosphere)
            {
                case ExponentialAtmosphere a:
                    dto.Atmosphere = [a.SeaLevelDensity, a.SeaLevelPressure, a.ScaleHeight, a.Gamma];
                    break;
                case SampledAtmosphere a:
                    dto.SampledAtmosphere = new SampledAtmosphereDto
                    {
                        Altitude = a.AltitudeSamples,
                        Density = a.DensitySamples,
                        Pressure = a.PressureSamples,
                        TopAltitude = a.TopAltitude,
                        SpeedOfSound = a.SpeedOfSound,
                        SpeedOfSoundSamples = a.SpeedOfSoundSamples,
                        DynamicViscositySamples = a.DynamicViscositySamples,
                    };
                    break;
                default:
                    throw new NotSupportedException($"{ksa.Atmosphere.GetType().Name} has no file form.");
            }
            dto.CdMach = MachSamples;
            dto.Cd = MachSamples.Select(m => ksa.DragCoefficient(new Dual(m)).V).ToArray();
            if (ksa.Table is { } table)
            {
                dto.CdAlphaDeg = AeroTable.DefaultAlphaBreakpointsDeg;
                dto.CdTable = MachSamples.SelectMany(m => dto.CdAlphaDeg.Select(a => table.Cd(m, a * Math.PI / 180.0))).ToArray();
            }
        }
        if (p.Recoveries.Count > 0)
        {
            dto.Recoveries = p.Recoveries.Select(ToDto).ToArray();
            dto.Recovery = dto.Recoveries[0];
        }
        return JsonSerializer.Serialize(dto, new JsonSerializerOptions { WriteIndented = true });
    }

    private static RecoveryDto ToDto(AscentRecovery rec) => new()
    {
                Stage = rec.Stage,
                InitialReserveKg = rec.InitialReserveKg,
                BoosterDryKg = rec.BoosterDryKg,
                BoostersOnStage = rec.BoostersOnStage,
                FlowShare = rec.FlowShare,
                OptimalReturn = rec.OptimalReturn,
                LandingExhaustVelocity = double.IsFinite(rec.LandingExhaustVelocity) ? rec.LandingExhaustVelocity : null,
                LandingAccel = double.IsFinite(rec.LandingAccel) ? rec.LandingAccel : null,
                LandingMargin = rec.LandingMargin,
                CorrectionDv = rec.CorrectionDv,
                ExhaustVelocity = rec.ExhaustVelocity,
                SiteCci = rec.SiteCci,
                ReferenceArea = rec.ReferenceArea,
                Alpha = rec.Alpha,
                LandingFactor = rec.LandingFactor,
                BoostbackMargin = rec.BoostbackMargin,
                LiftTable = rec.Lift is { } lift
                    ? MachSamples.SelectMany(m => AeroTable.DefaultAlphaBreakpointsDeg.Select(a => lift.Cd(m, a * Math.PI / 180.0))).ToArray()
                    : null,
                EntryQLimitPa = Limit(rec.EntryLimits.QPa),
                EntryAccelLimit = Limit(rec.EntryLimits.AeroAccel),
                EntryHeatFluxLimitWm2 = Limit(rec.EntryLimits.HeatFluxWm2),
                EntryInterfaceQPa = rec.EntryInterfaceQPa,
                EntryMargin = rec.EntryMargin,
    };

    private static double? Limit(double v) => v > 0.0 && double.IsFinite(v) ? v : null;

    public static AscentProblem FromJson(string json)
    {
        ProblemDto dto = JsonSerializer.Deserialize<ProblemDto>(json)
            ?? throw new InvalidDataException("not an ascent problem");
        AscentAtmosphere air = VacuumAscentAtmosphere.Instance;
        AtmosphereModel? atm = dto.SampledAtmosphere is { } sampled
            ? new SampledAtmosphere(sampled.Altitude, sampled.Density, sampled.Pressure, sampled.TopAltitude, sampled.SpeedOfSound,
                sampled.SpeedOfSoundSamples, sampled.DynamicViscositySamples)
            : dto.Atmosphere is { Length: 4 } a ? new ExponentialAtmosphere(a[0], a[1], a[2], a[3]) : null;
        if (atm != null)
        {
            AeroTable? table = null;
            if (dto.CdMach is { Length: >= 2 } machs && dto.CdAlphaDeg is { Length: >= 2 } alphas
                && dto.CdTable is { } grid && grid.Length == machs.Length * alphas.Length)
            {
                table = new AeroTable(machs, alphas, grid);
            }
            else if (dto.CdMach is { Length: >= 2 } mach && dto.Cd is { } cd && cd.Length == mach.Length)
            {
                // The curve is all the dynamics read, so it is laid down flat across alpha.
                double[] alpha = [0.0, 180.0];
                var values = new double[mach.Length * 2];
                for (int i = 0; i < mach.Length; i++)
                    values[i * 2] = values[i * 2 + 1] = cd[i];
                table = new AeroTable(mach, alpha, values);
            }
            BodyAeroTable? body = dto.BodyMach is { Length: >= 2 } bm && dto.BodyAlphaDeg is { Length: >= 2 } ba
                                  && dto.BodyBetaDeg is { Length: >= 2 } bb && dto.BodyCoefficients is { } bc
                                  && bc.Length == 3 * bm.Length * ba.Length * bb.Length
                ? new BodyAeroTable(bm, ba, bb, bc, noseFirst: true)
                : null;
            air = new KsaAscentAtmosphere(atm, table, bodyForce: body);
        }
        var recoveries = new List<AscentRecovery>();
        if (air is KsaAscentAtmosphere ka && ka.Table is { } drag)
            foreach (RecoveryDto r in dto.Recoveries ?? (dto.Recovery is { } one ? [one] : []))
                recoveries.Add(new AscentRecovery
            {
                Stage = r.Stage,
                InitialReserveKg = r.InitialReserveKg,
                BoosterDryKg = r.BoosterDryKg,
                BoostersOnStage = Math.Max(r.BoostersOnStage, 1),
                FlowShare = r.FlowShare,
                OptimalReturn = r.OptimalReturn,
                LandingExhaustVelocity = r.LandingExhaustVelocity ?? double.NaN,
                LandingAccel = r.LandingAccel ?? double.NaN,
                LandingMargin = r.LandingMargin,
                CorrectionDv = r.CorrectionDv,
                ExhaustVelocity = r.ExhaustVelocity,
                SiteCci = r.SiteCci,
                ReferenceArea = r.ReferenceArea,
                Drag = drag,
                Lift = r.LiftTable is { } lt && lt.Length == MachSamples.Length * AeroTable.DefaultAlphaBreakpointsDeg.Length
                    ? new AeroTable(MachSamples, AeroTable.DefaultAlphaBreakpointsDeg, lt) : null,
                Alpha = r.Alpha,
                Air = ka.Atmosphere,
                LandingFactor = r.LandingFactor,
                BoostbackMargin = r.BoostbackMargin,
                EntryLimits = new EntryLimits(r.EntryQLimitPa ?? double.PositiveInfinity, r.EntryAccelLimit ?? double.PositiveInfinity, r.EntryHeatFluxLimitWm2 ?? double.PositiveInfinity),
                EntryInterfaceQPa = r.EntryInterfaceQPa,
                EntryMargin = r.EntryMargin,
            });
        return new AscentProblem
        {
            Mu = dto.Mu,
            BodyRadius = dto.BodyRadius,
            Omega = dto.Omega,
            R0 = dto.R0,
            V0 = dto.V0,
            M0 = dto.M0,
            Stages = dto.Stages.Select(s => s.IsCoast
                ? AscentStage.Coast(s.DragArea, s.CoastMinSeconds ?? 0.0, s.CoastMaxSeconds ?? 1800.0,
                                    s.JettisonMass, s.CoastSeedSeconds ?? double.NaN, s.LiquidCarriesOver)
                : new AscentStage(s.Thrust, s.MassFlow, s.PropellantMass, s.JettisonMass,
                                  s.DragArea, s.PressureGrid, s.ThrustAtPressure,
                                  s.ThrottleMin ?? double.NaN,
                                  s.SolidTime is { } st && s.SolidMassFlow is { } sm
                                      && s.SolidPressureGrid is { } sg && s.SolidThrust is { } sf
                                      ? new AscentSolidBurn(st, sm, sg, sf) : null,
                                  s.FixedBurnTime ?? double.NaN, s.LiquidCarriesOver,
                                  s.SeedThrottle ?? 1.0,
                                  s.AccelerationLimit ?? double.PositiveInfinity,
                                  s.PhysicalThrottleMin)).ToArray(),
            Atmosphere = air,
            GroundRadius = dto.GroundRadius,
            TargetRadius = dto.TargetRadius,
            TargetSpeed = dto.TargetSpeed,
            TargetRadialRate = dto.TargetRadialRate,
            PlaneNormal = dto.PlaneNormal,
            QMax = dto.QMax,
            QAlphaMax = dto.QAlphaMax,
            PlaneTurnMin = dto.PlaneTurnMin ?? 0.0,
            PlaneTurnMax = dto.PlaneTurnMax ?? 0.0,
            PadRoll = dto.PadRoll,
            LiftoffDirection = dto.LiftoffDirection,
            PadClearanceM = dto.PadClearanceM ?? double.NaN,
            RollAngleRad = dto.RollAngleRad,
            Recoveries = recoveries,
        };
    }
}
