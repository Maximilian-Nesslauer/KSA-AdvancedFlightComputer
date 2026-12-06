using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Features.Ui.Logic;

internal static partial class Program
{
    private static void GuidanceModeGuardsRules()
    {
        // #245: Hover-aware climb-cut guard in 6-DOF touchdown guidance.
        Check("hoverable craft with live 6-DOF plan does not cut on brief +0.18 m/s gust",
            !GuidanceModeGuards.ShouldCutSixDofOnClimb(verticalSpeedMs: 0.18, minTwr: 0.70, hasLivePlan: true,
                climbCutMs: 0.1, hoverMaxMinTwr: 0.9));
        Check("hoverable craft with live 6-DOF plan does not cut on +0.50 m/s gust",
            !GuidanceModeGuards.ShouldCutSixDofOnClimb(verticalSpeedMs: 0.50, minTwr: 0.445, hasLivePlan: true,
                climbCutMs: 0.1, hoverMaxMinTwr: 0.9));
        Check("hoverable craft without live plan still cuts on climb above threshold",
            GuidanceModeGuards.ShouldCutSixDofOnClimb(verticalSpeedMs: 0.18, minTwr: 0.70, hasLivePlan: false,
                climbCutMs: 0.1, hoverMaxMinTwr: 0.9));
        Check("hoverable craft without live plan does not cut below climb threshold",
            !GuidanceModeGuards.ShouldCutSixDofOnClimb(verticalSpeedMs: 0.05, minTwr: 0.70, hasLivePlan: false,
                climbCutMs: 0.1, hoverMaxMinTwr: 0.9));
        Check("non-hoverable craft cuts immediately at zero vertical speed even with live plan",
            GuidanceModeGuards.ShouldCutSixDofOnClimb(verticalSpeedMs: 0.0, minTwr: 1.15, hasLivePlan: true,
                climbCutMs: 0.1, hoverMaxMinTwr: 0.9));
        Check("non-hoverable craft does not cut while descending",
            !GuidanceModeGuards.ShouldCutSixDofOnClimb(verticalSpeedMs: -0.5, minTwr: 1.15, hasLivePlan: true,
                climbCutMs: 0.1, hoverMaxMinTwr: 0.9));

        CatchStallBackstopRules();

        // #239: Vacuum climb attitude hold prevents engines-up flip over apogee and meets retrograde smoothly at vUp = 0.
        Check("vacuum climb hold activates when q < 10 Pa and climbing",
            GuidanceModeGuards.ShouldHoldVacuumClimbAttitude(dynamicPressurePa: 0.0, verticalSpeedMs: 120.0));
        Check("vacuum climb hold deactivates once descending",
            !GuidanceModeGuards.ShouldHoldVacuumClimbAttitude(dynamicPressurePa: 0.0, verticalSpeedMs: -1.0));
        Check("vacuum climb hold deactivates in sensible air",
            !GuidanceModeGuards.ShouldHoldVacuumClimbAttitude(dynamicPressurePa: 25.0, verticalSpeedMs: 120.0));

        // Climbing west (-x) and up (+z) over local vertical (+z): mirrored retrograde points east (+x) and UP (+z).
        bool dirOk = GuidanceModeGuards.VacuumClimbHoldDirection(-300.0, 0.0, 400.0, 0.0, 0.0, 1.0,
            out double ux, out double uy, out double uz);
        Check("vacuum climb hold points engines downward (positive radial component) while climbing",
            dirOk && Math.Abs(ux - 0.6) < 1e-12 && Math.Abs(uy) < 1e-12 && Math.Abs(uz - 0.8) < 1e-12);

        // Continuity across apogee (vUp -> 0+ matches surface retrograde -vHat at vUp = 0).
        bool apogeeOk = GuidanceModeGuards.VacuumClimbHoldDirection(-300.0, 0.0, 1e-9, 0.0, 0.0, 1.0,
            out double ax, out double ay, out double az);
        Check("vacuum climb hold joins retrograde continuously at apogee",
            apogeeOk && Math.Abs(ax - 1.0) < 1e-9 && Math.Abs(ay) < 1e-9 && Math.Abs(az) < 1e-9);

        // #240: Non-sticky AeroError retry guard.
        Check("non-stale aero table with prior transient error retries once retry cooldown elapses",
            GuidanceModeGuards.ShouldStartAeroSweep(force: false, now: 12.0, retryAt: 11.0,
                hasError: true, meshActivelyRebuilding: false, wrongKind: false, isStale: false));
        Check("non-stale aero table with prior error waits during retry cooldown",
            !GuidanceModeGuards.ShouldStartAeroSweep(force: false, now: 10.5, retryAt: 11.0,
                hasError: true, meshActivelyRebuilding: false, wrongKind: false, isStale: false));
        Check("active mesh rebuild error does not spam sweeps until rebuild finishes",
            !GuidanceModeGuards.ShouldStartAeroSweep(force: false, now: 12.0, retryAt: 11.0,
                hasError: true, meshActivelyRebuilding: true, wrongKind: false, isStale: false));
        Check("clean non-stale aero table does not trigger a sweep",
            !GuidanceModeGuards.ShouldStartAeroSweep(force: false, now: 12.0, retryAt: 11.0,
                hasError: false, meshActivelyRebuilding: false, wrongKind: false, isStale: false));
        Check("forced resample bypasses cooldown and staleness",
            GuidanceModeGuards.ShouldStartAeroSweep(force: true, now: 10.0, retryAt: 15.0,
                hasError: false, meshActivelyRebuilding: true, wrongKind: false, isStale: false));

        // #234: Unpowered-impact emergency braking backstop.
        // 55 t booster, 1.55 MN thrust, g = 9.81 m/s^2 -> aNet = 18.37 m/s^2.
        // At 170 m/s sink, hStop = 786.5 m -> hTrigger = 1.35 * 786.5 + 85 = 1146.8 m.
        Check("emergency brake does not trigger high in the glide at 5 km",
            !GuidanceModeGuards.ShouldTriggerEmergencyBrake(legsAltM: 5000.0, verticalSpeedMs: -170.0,
                maxThrustN: 1.55e6, massKg: 55_000.0, gravityMs2: 9.81));
        Check("emergency brake triggers when descending inside stopping margin",
            GuidanceModeGuards.ShouldTriggerEmergencyBrake(legsAltM: 1000.0, verticalSpeedMs: -170.0,
                maxThrustN: 1.55e6, massKg: 55_000.0, gravityMs2: 9.81));
        Check("emergency brake does not trigger while climbing or hovering",
            !GuidanceModeGuards.ShouldTriggerEmergencyBrake(legsAltM: 50.0, verticalSpeedMs: -2.0,
                maxThrustN: 1.55e6, massKg: 55_000.0, gravityMs2: 9.81));
        // 2026-12-06: Super Heavy handed to entry guidance at 57 km, 1498 m/s sink, on INNER 3 (7.3 MN on 250 t): past the vacuum trigger at once, 38 s from the ground at that sink, so the cold solve's grace holds it.
        Check("a booster handed over at 57 km, 1498 m/s, is already past the vacuum trigger",
            GuidanceModeGuards.ShouldTriggerEmergencyBrake(legsAltM: 57_200.0, verticalSpeedMs: -1498.0,
                maxThrustN: 7.3e6, massKg: 250_000.0, gravityMs2: 9.7));
        Check("but 38 s from the ground, beyond twice the cold solve's grace",
            Math.Abs(GuidanceModeGuards.SecondsToGround(57_200.0, -1498.0) - 38.2) < 0.1);
        Check("seconds to the ground: infinite when not descending", double.IsPositiveInfinity(GuidanceModeGuards.SecondsToGround(1000.0, 3.0)));
        Check("emergency brake does not trigger without thrust",
            !GuidanceModeGuards.ShouldTriggerEmergencyBrake(legsAltM: 200.0, verticalSpeedMs: -150.0,
                maxThrustN: 0.0, massKg: 55_000.0, gravityMs2: 9.81));

        double demandHigh = GuidanceModeGuards.ComputeEmergencyBrakeDemandN(
            legsAltM: 800.0, verticalSpeedMs: -160.0, massKg: 55_000.0, gravityMs2: 9.81,
            verticalCos: 1.0, minTwr: 1.2, hoverMaxMinTwr: 0.9);
        double expectedHigh = 55_000.0 * (160.0 * 160.0 / 1600.0 + 9.81);
        Check("emergency brake demand matches exact vertical stopping curve",
            Math.Abs(demandHigh - expectedHigh) < 1e-6);

        double demandCut = GuidanceModeGuards.ComputeEmergencyBrakeDemandN(
            legsAltM: 10.0, verticalSpeedMs: 0.2, massKg: 55_000.0, gravityMs2: 9.81,
            verticalCos: 1.0, minTwr: 1.2, hoverMaxMinTwr: 0.9);
        Check("emergency brake cuts non-hoverable engine once descent stops", demandCut == 0.0);

        double demandHover = GuidanceModeGuards.ComputeEmergencyBrakeDemandN(
            legsAltM: 10.0, verticalSpeedMs: -0.3, massKg: 55_000.0, gravityMs2: 9.81,
            verticalCos: 1.0, minTwr: 0.4, hoverMaxMinTwr: 0.9);
        Check("emergency brake holds hoverable craft gently near zero sink",
            Math.Abs(demandHover - 55_000.0 * 9.81) < 1e-6);
    }

    // STOPPED JUST ABOVE THE RAILS (GuidanceModeGuards.CatchStallState, the user's 2026-11-29 stall cut): a catch whose pins stay within CatchStallMoveM of one height,
    // within CatchStallDropM over the strips, lit, with no tower hold, near the axis and on the line, is cut after CatchStallForS. Then the four 13:20-13:36 catches'
    // own end states replayed, as touchdown guidance computes them from cycle.csv: the pins at the fitting along the thrust axis, their distance off the axis, their
    // twist off the north-south rails.
    private sealed class StallClock
    {
        public double Since = double.NaN, From = double.NaN;
    }

    private static void CatchStallBackstopRules()
    {
        const double strip = CatchAimRules.StripStrokeM;
        const double forS = GuidanceModeGuards.CatchStallForS;
        // Stopped 0.10 m over the strips, centred and on the line.
        GuidanceModeGuards.CatchStall State(StallClock c, double now, bool catchAim = true, bool held = false, bool waveOff = false, bool lit = true,
                                            double vz = -0.01, double pins = strip + 0.10, double off = 0.1, double twist = 1.0, double stripTop = strip)
            => GuidanceModeGuards.CatchStallState(catchAim, held, waveOff, lit, vz, pins, stripTop, off, twist, now, ref c.Since, ref c.From);
        bool Stall(StallClock c, double now, bool catchAim = true, bool held = false, bool waveOff = false, bool lit = true,
                   double vz = -0.01, double pins = strip + 0.10, double off = 0.1, double twist = 1.0, double stripTop = strip)
            => GuidanceModeGuards.ShouldCutStalledOnCatch(catchAim, held, waveOff, lit, vz, pins, stripTop, off, twist, now, ref c.Since, ref c.From);

        StallClock k = new();
        Check("catch stall: the first stopped step starts the clock and does not cut", State(k, 10.0) == GuidanceModeGuards.CatchStall.Waiting && k.Since == 10.0);
        Check("catch stall: not yet 0.05 s short of CatchStallForS", !Stall(k, 10.0 + forS - 0.05) && k.Since == 10.0);
        Check("catch stall: cut after CatchStallForS stopped over the strips", State(k, 10.0 + forS) == GuidanceModeGuards.CatchStall.Cut);
        Check("catch stall: CatchStallForS is at least 1 s (13:24's starboard pin came over its strip 0.76 s after the plan's end)", forS >= 1.0);

        // Any gate that fails resets the clock, so a stop is counted only while every condition holds together.
        k = new();
        Stall(k, 20.0);
        Check("catch stall: a step at 0.2 m/s is not stopped, and resets the clock", !Stall(k, 20.3, vz: -0.2) && double.IsNaN(k.Since));
        Check("catch stall: the clock restarts from the next stopped step",
            !Stall(k, 20.4) && k.Since == 20.4 && !Stall(k, 20.4 + forS - 0.05) && Stall(k, 20.4 + forS));

        // The pins' height decides, over the whole of CatchStallForS: a still ship or one creeping under CatchStallMoveM in it is stopped; one sinking or picking its
        // sink back up is not, whatever one step's speed reads.
        static bool Never(System.Func<double, bool> step)
        {
            bool any = false;
            for (int i = 0; i <= 30; i++)
                any |= step(i * 0.1);
            return !any;
        }
        StallClock[] s = new StallClock[24];
        for (int i = 0; i < s.Length; i++)
            s[i] = new StallClock();
        double hang = strip + 0.30;
        Check("catch stall: never for a landing that is not a catch", Never(t => Stall(s[0], t, catchAim: false)));
        Check("catch stall: never once the tower holds the ship (the Held cut ends the landing)", Never(t => Stall(s[1], t, held: true)));
        Check("catch stall: never in a wave-off", Never(t => Stall(s[2], t, waveOff: true)));
        Check("catch stall: never with the engine off (nothing to cut)", Never(t => Stall(s[3], t, lit: false)));
        Check("catch stall: never stopped more than CatchStallDropM over the strips (a fall from higher meets them over 3 m/s)", Never(t => Stall(s[4], t, pins: strip + 0.46)));
        Check("catch stall: stopped CatchStallDropM over the strips counts", !Never(t => Stall(s[5], t, pins: strip + GuidanceModeGuards.CatchStallDropM)));
        Check("catch stall: stopped in the strips' stroke counts (the heavy ship the old backstop was for)", !Never(t => Stall(s[6], t, pins: 0.36, vz: 0.01)));
        Check("catch stall: never while sinking at the plan's end rate", Never(t => Stall(s[7], t, vz: -0.3, pins: hang - 0.3 * t)));
        Check("catch stall: creeping down 0.04 m/s (under CatchStallMoveM in CatchStallForS) is stopped", !Never(t => Stall(s[8], t, vz: -0.04, pins: hang - 0.04 * t)));
        Check("catch stall: never sinking 0.06 m/s (more than CatchStallMoveM in CatchStallForS)", Never(t => Stall(s[9], t, vz: -0.06, pins: hang - 0.06 * t)));
        Check("catch stall: never sinking 0.19 m/s, under the speed sieve but moving", Never(t => Stall(s[10], t, vz: -0.19, pins: hang - 0.19 * t)));
        Check("catch stall: never picking its sink back up, 0.05 m/s growing at 0.25 m/s^2 (13:24 after its plan's end)",
            Never(t => Stall(s[11], t, vz: -System.Math.Min(0.05 + 0.25 * t, 0.19), pins: hang - 0.05 * t - 0.125 * t * t)));
        Check("catch stall: a slow climb under CatchStallMoveM in CatchStallForS (a floor thrust just over the weight) is stopped",
            !Never(t => Stall(s[12], t, vz: 0.03, pins: strip + 0.05 + 0.03 * t)));
        {
            // Sinking 0.2 m/s for 0.5 s (0.1 m), then still: the clock runs from where the pins came within CatchStallMoveM of their stop (0.25 s), not the first slow step.
            StallClock d = new();
            double cutT = double.NaN;
            for (int i = 0; i <= 40 && double.IsNaN(cutT); i++)
            {
                double t = i * 0.05;
                double pins = hang - 0.2 * System.Math.Min(t, 0.5);
                if (Stall(d, t, vz: t < 0.5 ? -0.19 : 0.0, pins: pins))
                    cutT = t;
            }
            Check("catch stall: a ship that sinks 0.1 m and then stops is cut about CatchStallForS after it stopped",
                double.IsFinite(cutT) && cutT >= 0.5 - GuidanceModeGuards.CatchStallMoveM / 0.2 + forS - 0.06 && cutT <= 0.5 + forS + 0.06, FormattableString.Invariant($"cut at {cutT:F2} s"));
        }
        Check("catch stall: never on a NaN height (no fitting measured)", Never(t => Stall(s[13], t, pins: double.NaN)));
        Check("catch stall: never without the strips' height", Never(t => Stall(s[14], t, stripTop: double.NaN)));
        StallClock sa = new(), st = new(), sn = new();
        Check("catch stall: held, not cut, more than CatchStallOffAxisM off the axis (13:36 hung 2.5 m off)",
            Never(t => Stall(s[15], t, off: 2.5)) && State(sa, 1.0, off: GuidanceModeGuards.CatchStallOffAxisM + 0.01) == GuidanceModeGuards.CatchStall.OffAxis);
        Check("catch stall: CatchStallOffAxisM off the axis counts", !Never(t => Stall(s[16], t, off: GuidanceModeGuards.CatchStallOffAxisM)));
        Check("catch stall: held, not cut, twisted more than CatchStallTwistDeg off the line",
            Never(t => Stall(s[17], t, twist: 12.0)) && State(st, 1.0, twist: GuidanceModeGuards.CatchStallTwistDeg + 0.1) == GuidanceModeGuards.CatchStall.Twisted);
        Check("catch stall: CatchStallTwistDeg off the line counts", !Never(t => Stall(s[18], t, twist: GuidanceModeGuards.CatchStallTwistDeg)));
        Check("catch stall: a NaN twist or distance is not cut", Never(t => Stall(s[19], t, twist: double.NaN)) && State(sn, 1.0, off: double.NaN) == GuidanceModeGuards.CatchStall.OffAxis);

        // THE FOUR CATCHES' ENDS. Rows: t, the pins over the rails (m), vz (m/s), the pins off the axis (m), their twist off the rails (deg), the engine lit.
        // 13:24 stayed lit at its floor 0.1 m over the strips from 74185.90 (its plan's end) until the drop rule cut it at 74186.98, and the tower held it 0.11 s
        // later. It was not stalled: its sink grew from 0.05 to 0.27 m/s, and the tower's replay puts its starboard strip under its pin only from 74186.66
        // (KSASTARBASE_REPLAY, "stbd strip: first over it -0.45 s"). The rule must not cut it, and above all not before 74186.66.
        // The other three were cut by the drop rule on the step they reached their plan's end: the rule must not cut them before that.
        double[][] f1 = [
                [74188.210, 0.639, -0.359, 0.409, 10.76, 1], [74188.236, 0.630, -0.350, 0.409, 10.57, 1], [74188.262, 0.622, -0.346, 0.409, 10.38, 1], [74188.289, 0.613, -0.342, 0.409, 10.18, 1],
                [74188.315, 0.605, -0.340, 0.409, 10.00, 1], [74188.341, 0.596, -0.337, 0.409, 9.80, 1], [74188.367, 0.588, -0.336, 0.409, 9.62, 1], [74188.393, 0.580, -0.335, 0.409, 9.42, 1],
                [74188.419, 0.571, -0.342, 0.408, 9.24, 1], [74188.445, 0.562, -0.346, 0.408, 9.05, 1], [74188.471, 0.554, -0.342, 0.408, 8.86, 1], [74188.497, 0.545, -0.333, 0.407, 8.68, 1],
                [74188.524, 0.537, -0.313, 0.407, 8.48, 1], [74188.550, 0.529, -0.309, 0.406, 8.30, 1], [74188.575, 0.521, -0.318, 0.406, 8.13, 1], [74188.602, 0.513, -0.323, 0.405, 7.94, 1],
                [74188.628, 0.504, -0.322, 0.404, 7.76, 1], [74188.654, 0.496, -0.312, 0.403, 7.58, 1], [74188.680, 0.489, -0.311, 0.402, 7.41, 1], [74188.706, 0.480, -0.318, 0.400, 7.23, 1],
                [74188.732, 0.472, -0.320, 0.399, 7.05, 1], [74188.759, 0.549, -0.318, 0.396, 6.87, 1], [74188.786, 0.541, -0.307, 0.394, 6.69, 1], [74188.811, 0.533, -0.308, 0.393, 6.53, 1],
                [74188.838, 0.525, -0.314, 0.391, 6.35, 1], [74188.864, 0.517, -0.315, 0.389, 6.17, 1], [74188.891, 0.509, -0.309, 0.387, 6.00, 1], [74188.916, 0.501, -0.302, 0.384, 5.83, 1],
                [74188.942, 0.493, -0.301, 0.382, 5.65, 1], [74188.969, 0.485, -0.304, 0.379, 5.48, 1], [74188.995, 0.477, -0.305, 0.376, 5.30, 1], [74189.022, 0.469, -0.303, 0.374, 5.11, 1],
                [74189.048, 0.462, -0.301, 0.371, 4.94, 1], [74189.074, 0.454, -0.306, 0.367, 4.76, 1], [74189.101, 0.446, -0.311, 0.364, 4.57, 1], [74189.127, 0.438, -0.310, 0.361, 4.40, 1],
                [74189.154, 0.430, -0.306, 0.357, 4.21, 1], [74189.180, 0.422, -0.302, 0.354, 4.03, 1], [74189.207, 0.414, -0.309, 0.350, 3.85, 1], [74189.234, 0.406, -0.313, 0.346, 3.67, 1],
                [74189.261, 0.398, -0.310, 0.342, 3.49, 1], [74189.288, 0.390, -0.306, 0.338, 3.31, 1], [74189.314, 0.382, -0.302, 0.334, 3.14, 1], [74189.341, 0.374, -0.309, 0.330, 2.97, 1],
                [74189.367, 0.366, -0.316, 0.325, 2.80, 1], [74189.394, 0.357, -0.320, 0.321, 2.64, 1], [74189.422, 0.348, -0.324, 0.316, 2.47, 1], [74189.447, 0.340, -0.322, 0.312, 2.31, 1],
                [74189.474, 0.332, -0.305, 0.307, 2.16, 1], [74189.501, 0.324, -0.284, 0.302, 2.02, 1], [74189.529, 0.317, -0.258, 0.298, 1.90, 1], [74189.557, 0.311, -0.223, 0.294, 1.81, 1],
                [74189.585, 0.305, -0.183, 0.291, 1.75, 1], [74189.613, 0.301, -0.142, 0.288, 1.70, 1], [74189.641, 0.298, -0.103, 0.286, 1.65, 1], [74189.669, 0.296, -0.071, 0.284, 1.61, 0],
                [74189.696, 0.290, -0.288, 0.282, 1.57, 0], [74189.724, 0.278, -0.472, 0.281, 1.53, 0],
            ];
        double[][] f2 = [
                [74185.766, 0.537, -0.777, 0.290, 6.18, 1], [74185.792, 0.522, -0.567, 0.279, 5.95, 1], [74185.819, 0.513, -0.381, 0.268, 5.73, 1], [74185.845, 0.507, -0.225, 0.258, 5.51, 1],
                [74185.872, 0.505, -0.108, 0.247, 5.29, 1], [74185.897, 0.504, -0.051, 0.237, 5.09, 1], [74185.924, 0.504, -0.057, 0.226, 4.87, 1], [74185.958, 0.503, -0.064, 0.212, 4.62, 1],
                [74185.964, 0.503, -0.065, 0.210, 4.58, 1], [74185.988, 0.502, -0.070, 0.201, 4.40, 1], [74186.015, 0.501, -0.077, 0.190, 4.21, 1], [74186.040, 0.499, -0.083, 0.181, 4.04, 1],
                [74186.067, 0.497, -0.090, 0.171, 3.86, 1], [74186.094, 0.495, -0.098, 0.161, 3.69, 1], [74186.121, 0.493, -0.106, 0.151, 3.52, 1], [74186.146, 0.491, -0.114, 0.142, 3.38, 1],
                [74186.173, 0.488, -0.123, 0.133, 3.23, 1], [74186.199, 0.485, -0.132, 0.125, 3.09, 1], [74186.226, 0.481, -0.141, 0.117, 2.95, 1], [74186.252, 0.478, -0.150, 0.110, 2.83, 1],
                [74186.277, 0.474, -0.159, 0.104, 2.71, 1], [74186.304, 0.470, -0.167, 0.097, 2.60, 1], [74186.331, 0.465, -0.176, 0.092, 2.49, 1], [74186.357, 0.461, -0.184, 0.088, 2.39, 1],
                [74186.383, 0.456, -0.191, 0.084, 2.29, 1], [74186.408, 0.451, -0.198, 0.082, 2.21, 1], [74186.435, 0.446, -0.204, 0.080, 2.12, 1], [74186.461, 0.441, -0.210, 0.080, 2.04, 1],
                [74186.488, 0.435, -0.216, 0.080, 1.96, 1], [74186.513, 0.429, -0.221, 0.081, 1.89, 1], [74186.540, 0.423, -0.226, 0.083, 1.82, 1], [74186.566, 0.418, -0.230, 0.086, 1.76, 1],
                [74186.592, 0.411, -0.234, 0.089, 1.69, 1], [74186.619, 0.405, -0.237, 0.092, 1.63, 1], [74186.643, 0.399, -0.240, 0.096, 1.58, 1], [74186.669, 0.393, -0.243, 0.100, 1.52, 1],
                [74186.695, 0.387, -0.246, 0.105, 1.47, 1], [74186.722, 0.380, -0.249, 0.109, 1.41, 1], [74186.748, 0.374, -0.252, 0.114, 1.36, 1], [74186.776, 0.367, -0.254, 0.118, 1.30, 1],
                [74186.800, 0.360, -0.256, 0.123, 1.26, 1], [74186.826, 0.354, -0.259, 0.127, 1.21, 1], [74186.852, 0.347, -0.261, 0.132, 1.16, 1], [74186.878, 0.340, -0.264, 0.136, 1.11, 1],
                [74186.904, 0.333, -0.266, 0.141, 1.06, 1], [74186.930, 0.326, -0.268, 0.145, 1.00, 1], [74186.957, 0.319, -0.271, 0.149, 0.95, 1], [74186.983, 0.312, -0.273, 0.153, 0.90, 0],
                [74187.008, 0.300, -0.510, 0.157, 0.85, 0], [74187.034, 0.282, -0.749, 0.161, 0.80, 0], [74187.060, 0.258, -0.986, 0.166, 0.76, 0], [74187.087, 0.227, -1.200, 0.169, 0.72, 0],
                [74187.113, 0.196, -1.238, 0.170, 0.70, 0],
            ];
        double[][] f3 = [
                [74186.903, 0.770, -1.719, 0.375, 11.83, 1], [74186.929, 0.733, -1.578, 0.369, 11.63, 1], [74186.954, 0.698, -1.439, 0.362, 11.44, 1], [74186.979, 0.667, -1.298, 0.356, 11.24, 1],
                [74187.003, 0.641, -1.158, 0.351, 11.07, 1], [74187.028, 0.617, -0.999, 0.345, 10.87, 1], [74187.054, 0.597, -0.831, 0.340, 10.68, 1], [74187.081, 0.580, -0.704, 0.335, 10.49, 1],
                [74187.105, 0.567, -0.599, 0.330, 10.31, 1], [74187.130, 0.556, -0.501, 0.325, 10.12, 1], [74187.156, 0.547, -0.415, 0.321, 9.93, 1], [74187.182, 0.539, -0.347, 0.316, 9.74, 1],
                [74187.208, 0.534, -0.297, 0.312, 9.55, 1], [74187.233, 0.528, -0.285, 0.308, 9.36, 1], [74187.259, 0.522, -0.286, 0.305, 9.17, 1], [74187.286, 0.517, -0.287, 0.301, 8.98, 1],
                [74187.312, 0.511, -0.286, 0.298, 8.79, 1], [74187.338, 0.505, -0.282, 0.295, 8.60, 1], [74187.364, 0.499, -0.289, 0.292, 8.41, 1], [74187.389, 0.493, -0.294, 0.289, 8.22, 1],
                [74187.416, 0.486, -0.299, 0.287, 8.03, 1], [74187.440, 0.480, -0.301, 0.285, 7.84, 1], [74187.467, 0.473, -0.298, 0.283, 7.65, 1], [74187.493, 0.466, -0.295, 0.281, 7.45, 1],
                [74187.519, 0.459, -0.297, 0.279, 7.26, 1], [74187.545, 0.452, -0.298, 0.277, 7.06, 1], [74187.570, 0.446, -0.297, 0.276, 6.88, 1], [74187.596, 0.439, -0.296, 0.274, 6.69, 1],
                [74187.621, 0.432, -0.295, 0.273, 6.50, 1], [74187.647, 0.425, -0.297, 0.271, 6.30, 1], [74187.672, 0.418, -0.303, 0.270, 6.12, 1], [74187.699, 0.410, -0.309, 0.268, 5.93, 1],
                [74187.724, 0.403, -0.309, 0.267, 5.74, 1], [74187.750, 0.395, -0.306, 0.265, 5.55, 1], [74187.775, 0.388, -0.304, 0.264, 5.37, 1], [74187.801, 0.380, -0.310, 0.262, 5.18, 1],
                [74187.827, 0.372, -0.315, 0.261, 4.99, 1], [74187.853, 0.364, -0.314, 0.259, 4.80, 1], [74187.879, 0.356, -0.313, 0.257, 4.62, 1], [74187.904, 0.445, -0.318, 0.255, 4.44, 1],
                [74187.929, 0.437, -0.326, 0.253, 4.26, 1], [74187.956, 0.428, -0.329, 0.251, 4.07, 1], [74187.982, 0.420, -0.325, 0.249, 3.89, 1], [74188.007, 0.412, -0.327, 0.247, 3.71, 1],
                [74188.033, 0.403, -0.334, 0.244, 3.53, 1], [74188.059, 0.395, -0.323, 0.241, 3.34, 1], [74188.086, 0.386, -0.323, 0.238, 3.16, 1], [74188.114, 0.377, -0.329, 0.235, 2.97, 1],
                [74188.139, 0.369, -0.329, 0.232, 2.81, 1], [74188.168, 0.360, -0.316, 0.228, 2.63, 1], [74188.195, 0.352, -0.290, 0.225, 2.49, 1], [74188.222, 0.345, -0.252, 0.222, 2.37, 1],
                [74188.248, 0.339, -0.209, 0.219, 2.29, 1], [74188.274, 0.334, -0.167, 0.217, 2.23, 1], [74188.302, 0.331, -0.125, 0.216, 2.17, 1], [74188.329, 0.328, -0.087, 0.215, 2.12, 0],
                [74188.356, 0.321, -0.298, 0.214, 2.07, 0], [74188.383, 0.310, -0.463, 0.213, 2.04, 0],
            ];
        double[][] f4 = [
                [74196.203, 0.594, -0.326, 0.325, 5.78, 1], [74196.229, 0.680, -0.323, 0.313, 5.76, 1], [74196.255, 0.671, -0.325, 0.303, 5.74, 1], [74196.280, 0.663, -0.328, 0.293, 5.72, 1],
                [74196.306, 0.654, -0.329, 0.283, 5.71, 1], [74196.333, 0.646, -0.329, 0.272, 5.70, 1], [74196.359, 0.637, -0.324, 0.262, 5.69, 1], [74196.393, 0.626, -0.320, 0.250, 5.69, 1],
                [74196.399, 0.624, -0.318, 0.248, 5.69, 1], [74196.422, 0.617, -0.313, 0.241, 5.69, 1], [74196.448, 0.609, -0.305, 0.232, 5.69, 1], [74196.475, 0.601, -0.298, 0.224, 5.69, 1],
                [74196.500, 0.594, -0.294, 0.217, 5.70, 1], [74196.527, 0.586, -0.295, 0.210, 5.71, 1], [74196.555, 0.578, -0.295, 0.203, 5.71, 1], [74196.580, 0.570, -0.295, 0.197, 5.72, 1],
                [74196.606, 0.562, -0.297, 0.191, 5.73, 1], [74196.631, 0.555, -0.299, 0.186, 5.75, 1], [74196.658, 0.547, -0.302, 0.180, 5.76, 1], [74196.684, 0.539, -0.304, 0.176, 5.77, 1],
                [74196.711, 0.531, -0.306, 0.171, 5.79, 1], [74196.737, 0.523, -0.307, 0.167, 5.80, 1], [74196.763, 0.515, -0.309, 0.164, 5.81, 1], [74196.789, 0.506, -0.309, 0.161, 5.82, 1],
                [74196.816, 0.498, -0.307, 0.159, 5.84, 1], [74196.843, 0.490, -0.306, 0.157, 5.85, 1], [74196.867, 0.482, -0.305, 0.156, 5.86, 1], [74196.894, 0.474, -0.304, 0.155, 5.87, 1],
                [74196.920, 0.466, -0.303, 0.155, 5.87, 1], [74196.946, 0.458, -0.304, 0.155, 5.88, 1], [74196.973, 0.450, -0.304, 0.155, 5.88, 1], [74196.999, 0.442, -0.304, 0.156, 5.88, 1],
                [74197.025, 0.434, -0.302, 0.158, 5.88, 1], [74197.051, 0.426, -0.301, 0.159, 5.87, 1], [74197.078, 0.417, -0.301, 0.161, 5.86, 1], [74197.103, 0.410, -0.300, 0.163, 5.85, 1],
                [74197.130, 0.401, -0.297, 0.166, 5.84, 1], [74197.157, 0.393, -0.294, 0.169, 5.81, 1], [74197.183, 0.386, -0.289, 0.172, 5.79, 1], [74197.210, 0.378, -0.284, 0.176, 5.76, 1],
                [74197.234, 0.461, -0.282, 0.177, 5.73, 1], [74197.261, 0.453, -0.271, 0.181, 5.68, 1], [74197.288, 0.446, -0.252, 0.183, 5.64, 1], [74197.314, 0.440, -0.228, 0.185, 5.58, 1],
                [74197.341, 0.434, -0.203, 0.187, 5.53, 1], [74197.366, 0.430, -0.178, 0.189, 5.47, 1], [74197.393, 0.425, -0.150, 0.190, 5.41, 1], [74197.419, 0.422, -0.124, 0.191, 5.35, 1],
                [74197.445, 0.419, -0.102, 0.193, 5.28, 1], [74197.471, 0.417, -0.085, 0.194, 5.22, 0], [74197.498, 0.410, -0.316, 0.195, 5.15, 0], [74197.525, 0.397, -0.511, 0.197, 5.08, 0],
                [74197.551, 0.380, -0.668, 0.199, 5.01, 0], [74197.578, 0.360, -0.804, 0.202, 4.94, 0], [74197.603, 0.337, -0.913, 0.205, 4.87, 0], [74197.630, 0.311, -1.006, 0.209, 4.80, 0],
                [74197.656, 0.284, -1.077, 0.214, 4.72, 0], [74197.683, 0.255, -1.061, 0.218, 4.67, 0],
            ];
        static (double T, double Pins, double Vz) Replay(double[][] rows)
        {
            double since = double.NaN, from = double.NaN;
            foreach (double[] r in rows)
                if (GuidanceModeGuards.ShouldCutStalledOnCatch(true, false, false, r[5] > 0.5, r[2], r[1], strip, r[3], r[4], r[0], ref since, ref from))
                    return (r[0], r[1], r[2]);
            return (double.NaN, double.NaN, double.NaN);
        }
        const double stbdOverItsStrip = 74186.66;
        (double t2, _, _) = Replay(f2);
        Check("catch stall, 13:24 as flown: never cut (it was picking its sink back up; the drop rule cut it at 74186.98, after its starboard strip came under its pin)",
            double.IsNaN(t2), FormattableString.Invariant($"cut at {t2:F2}"));
        // 13:24 had it hung at its plan's end instead: the pins held at 0.504 m over the rails, as logged there, lit, from 74185.897 on.
        double[][] f2Hang = new double[80][];
        for (int i = 0; i < f2Hang.Length; i++)
            f2Hang[i] = [74185.897 + 0.026 * i, 0.504, 0.0, 0.24, 5.0, 1];
        (double th, double ph, double vh) = Replay(f2Hang);
        // The fall from the cut to the strips' top, as the strips meet it, and when it gets there.
        double meet = Math.Sqrt(vh * vh + 2.0 * 9.81 * Math.Max(ph - strip, 0.0));
        double fallS = (meet - Math.Abs(vh)) / 9.81;
        Check("catch stall, 13:24 had it hung at its plan's end: cut, and only once its starboard strip was under its pin (74186.66)",
            double.IsFinite(th) && th >= stbdOverItsStrip && th + fallS >= stbdOverItsStrip,
            FormattableString.Invariant($"cut at {th:F2}, the pins on the strips at {th + fallS:F2}, pins {ph:F2} m over the rails"));
        Check("catch stall, 13:24 had it hung: the fall meets the strips at 3 m/s at most", double.IsFinite(meet) && meet <= 3.0,
            FormattableString.Invariant($"{meet:F2} m/s from {ph - strip:F2} m over the strips"));
        Check("catch stall, 13:20 as flown: never cut (it reached its plan's end sinking, and the drop rule cut it there)", double.IsNaN(Replay(f1).T));
        Check("catch stall, 13:28 as flown: never cut", double.IsNaN(Replay(f3).T));
        Check("catch stall, 13:36 as flown: never cut", double.IsNaN(Replay(f4).T));
        // 13:24's hang 2.5 m off the axis instead, as 13:36 crawled across: held by the off-axis gate.
        double[][] f2Off = System.Array.ConvertAll(f2Hang, r => new[] { r[0], r[1], r[2], r[3] + 2.5, r[4], r[5] });
        Check("catch stall, 13:24 hung 2.5 m off the axis: not cut", double.IsNaN(Replay(f2Off).T));
    }
}
