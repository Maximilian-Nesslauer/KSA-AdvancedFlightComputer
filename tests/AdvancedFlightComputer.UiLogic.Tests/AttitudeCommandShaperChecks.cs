using AdvancedFlightComputer.Features.Guidance;
using Brutal.Numerics;

// The ascent command's tracker (AttitudeCommandShaper): the rate ramps in and out within the acceleration limit, at the start and at the end of a turn, never past the rate cap, never overshooting a still target, and it sits on a target that moves smoothly within the limits.
internal static partial class Program
{
    private const double ShaperDeg = Math.PI / 180.0;

    private static void AttitudeCommandShaperRules()
    {
        ShaperFirstAndEmpty();
        ShaperStillTarget(dt: 0.02, "at 50 Hz");
        ShaperStillTarget(dt: 1.0, "at 1 s steps (warp)");
        ShaperReleaseOntoMovingPlan();
        ShaperTargetStops();
        ShaperGravityTurnRamp();
        ShaperSmoothTargetFollowed();
        ShaperOpposedTarget();
        ShaperClosingRateKnee();
        ShaperReleaseOnTestVehicle1();
    }

    // TEST VEHICLE 1'S PITCH-OVER, offline (2026-12-07): the plan's tilt off the pad's zenith node by node, (plan seconds, deg), from --ascent-replay of the game's own problem (HarnessConvexAscent.json) - with node 0 alone pinned straight up, and with the plan pinned straight up through the 31.7 m pad clearance on the re-spaced mesh (AscentCase.PadClearanceNodes; node 2 at 33.9 m). The flight reads the plan by air speed, about 0.9 s of plan time behind a craft that lifted off from rest, so its pad hold lets go at about plan time 1.6 s whichever plan it flies.
    private static readonly (double T, double Deg)[] Tv1Unpinned = [(0.0, 0.0), (0.90, 1.799), (1.80, 3.215), (2.70, 4.345), (3.60, 5.267), (4.50, 6.036), (5.40, 6.694), (6.30, 7.268), (7.20, 7.778), (8.10, 8.244), (8.99, 8.682)];
    private static readonly (double T, double Deg)[] Tv1Pinned = [(0.0, 0.0), (0.83, 0.0), (1.65, 0.0), (2.55, 1.888), (3.45, 3.388), (4.36, 4.583), (5.26, 5.528), (6.16, 6.271), (7.06, 6.873), (7.96, 7.391), (8.87, 7.866)];

    private static void ShaperReleaseOnTestVehicle1()
    {
        var was = ShaperFlyPlan(Tv1Unpinned, 1.6);
        var now = ShaperFlyPlan(Tv1Pinned, 1.6);
        Console.WriteLine($"  shaper on Test Vehicle 1's plan let go at 1.6 s: node 0 pinned - {was.LagDeg:F2} deg behind at release, {was.WorstLagDeg:F2} deg at worst, peak {was.PeakRateDegS:F2} deg/s, accel {was.PeakAccelDegS2:F2} deg/s2; "
            + $"clearance pinned - {now.LagDeg:F2} deg at release, {now.WorstLagDeg:F2} deg at worst, peak {now.PeakRateDegS:F2} deg/s (the plan's own {now.PlanPeakRateDegS:F2}), accel {now.PeakAccelDegS2:F2} deg/s2");
        Check("shaper: the clearance-pinned plan is straight up where the pad hold lets go", now.LagDeg < 0.01, $"{now.LagDeg:F3} deg");
        Check("shaper: and it falls less far behind the plan's own turn than it did behind the turned plan", now.WorstLagDeg < was.WorstLagDeg, $"{now.WorstLagDeg:F2} against {was.WorstLagDeg:F2} deg");
        Check("shaper: the pitch-over stays within the acceleration limit", now.PeakAccelDegS2 <= 1.0 + 1e-9, $"{now.PeakAccelDegS2:F3} deg/s2");
    }

    // The shaper at 50 Hz, 1 deg/s2 and 5 deg/s, held straight up until plan time releaseT, then following the plan's tilt (linear between its nodes, as the flight's slerp is) with its own rate fed forward. Peak rate and acceleration from the release on, and how far it fell behind.
    private static (double LagDeg, double WorstLagDeg, double PeakRateDegS, double PeakAccelDegS2, double PlanPeakRateDegS) ShaperFlyPlan((double T, double Deg)[] plan, double releaseT)
    {
        const double accel = 1.0, cap = 5.0, dt = 0.02;
        (double deg, double rate) At(double t)
        {
            for (int i = 0; i + 1 < plan.Length; i++)
                if (t <= plan[i + 1].T)
                {
                    double r = (plan[i + 1].Deg - plan[i].Deg) / (plan[i + 1].T - plan[i].T);
                    return (plan[i].Deg + r * (t - plan[i].T), r);
                }
            return (plan[^1].Deg, 0.0);
        }
        var c = new AttitudeCommandShaper.Command(ShaperPitched(0.0), default);
        double3 lastRate = c.Rate;
        double lag = At(releaseT).deg, worstLag = 0.0, peakRate = 0.0, peakAccel = 0.0, planPeak = 0.0;
        for (double t = releaseT; t < plan[^1].T; t += dt)
        {
            (double deg, double rate) = At(t + dt);
            c = AttitudeCommandShaper.Step(c, ShaperPitched(deg), ShaperPitchRate(rate), cap * ShaperDeg, accel * ShaperDeg, dt);
            worstLag = Math.Max(worstLag, deg - ShaperPitchDeg(c.Dir));
            peakRate = Math.Max(peakRate, c.Rate.Length() / ShaperDeg);
            peakAccel = Math.Max(peakAccel, (c.Rate - lastRate).Length() / dt / ShaperDeg);
            planPeak = Math.Max(planPeak, rate);
            lastRate = c.Rate;
        }
        return (lag, worstLag, peakRate, peakAccel, planPeak);
    }

    // A direction pitched down from up = Z toward X by the given angle, deg.
    private static double3 ShaperPitched(double deg) => new(Math.Sin(deg * ShaperDeg), 0.0, Math.Cos(deg * ShaperDeg));

    // The rate of a direction pitching down from Z toward X: about +Y.
    private static double3 ShaperPitchRate(double degS) => new(0.0, degS * ShaperDeg, 0.0);

    private static double ShaperAngleDeg(double3 a, double3 b)
        => Math.Atan2(double3.Cross(a, b).Length(), double3.Dot(a, b)) / ShaperDeg;

    // Signed pitch of a direction in the X-Z plane, deg from Z toward X.
    private static double ShaperPitchDeg(double3 d) => Math.Atan2(d.X, d.Z) / ShaperDeg;

    private static void ShaperFirstAndEmpty()
    {
        var none = new AttitudeCommandShaper.Command(default, default);
        AttitudeCommandShaper.Command first = AttitudeCommandShaper.Step(none, ShaperPitched(10.0) * 3.0, ShaperPitchRate(1.0), 5.0 * ShaperDeg, 1.0 * ShaperDeg, 0.02);
        Check("shaper: the first command starts on the wanted direction, normalised, at its rate",
            ShaperAngleDeg(first.Dir, ShaperPitched(10.0)) < 1e-9 && Math.Abs(first.Dir.Length() - 1.0) < 1e-12
            && Math.Abs(first.Rate.Y / ShaperDeg - 1.0) < 1e-9, $"{ShaperAngleDeg(first.Dir, ShaperPitched(10.0)):E2} deg");
        AttitudeCommandShaper.Command nothing = AttitudeCommandShaper.Step(first, default, ShaperPitchRate(1.0), 5.0 * ShaperDeg, 1.0 * ShaperDeg, 0.02);
        Check("shaper: nothing wanted gives nothing back, at no rate", !nothing.Valid && nothing.Rate.Length() == 0.0);
        AttitudeCommandShaper.Command held = AttitudeCommandShaper.Step(first, ShaperPitched(30.0), default, 5.0 * ShaperDeg, 1.0 * ShaperDeg, 0.0);
        Check("shaper: a zero-length step moves nothing", ShaperAngleDeg(held.Dir, first.Dir) < 1e-12);
    }

    // From rest, straight up, to a still target 20 deg over: the rate ramps up and back down at no more than the limit, stays under the cap, never passes the target, and settles on it.
    private static void ShaperStillTarget(double dt, string how)
    {
        const double accel = 1.0, cap = 5.0, targetDeg = 20.0;
        var c = new AttitudeCommandShaper.Command(ShaperPitched(0.0), default);
        double worstAccel = 0.0, peakRate = 0.0, furthest = 0.0;
        double3 lastRate = c.Rate;
        for (int i = 0, steps = (int)Math.Round(40.0 / dt); i < steps; i++)
        {
            double t = i * dt;
            c = AttitudeCommandShaper.Step(c, ShaperPitched(targetDeg), default, cap * ShaperDeg, accel * ShaperDeg, dt);
            worstAccel = Math.Max(worstAccel, (c.Rate - lastRate).Length() / dt / ShaperDeg);
            peakRate = Math.Max(peakRate, c.Rate.Length() / ShaperDeg);
            furthest = Math.Max(furthest, ShaperPitchDeg(c.Dir));
            lastRate = c.Rate;
        }
        Check($"shaper {how}: a still target is reached within the acceleration limit, start and end", worstAccel <= accel + 1e-9, $"{worstAccel:F4} deg/s2");
        Check($"shaper {how}: the rate stays under the cap", peakRate <= cap + 1e-9, $"{peakRate:F3} deg/s");
        Check($"shaper {how}: a still target is not overshot", furthest <= targetDeg + 0.01, $"{furthest:F4} deg");
        Check($"shaper {how}: a still target is settled on, at rest",
            ShaperAngleDeg(c.Dir, ShaperPitched(targetDeg)) < 0.01 && c.Rate.Length() / ShaperDeg < 0.01,
            $"{ShaperAngleDeg(c.Dir, ShaperPitched(targetDeg)):F4} deg off at {c.Rate.Length() / ShaperDeg:F4} deg/s");
        Check($"shaper {how}: the turn uses the room it has (at least 4 deg/s for a 20 deg turn at 1 deg/s2, sqrt(a theta) = 4.5)", peakRate >= 4.0 - 1e-6, $"{peakRate:F2} deg/s");
    }

    // The pad hold let go with the plan already 6 deg over and pitching at 2 deg/s: the command ramps in at the limit, catches the plan without overshooting it by more than a little, and then sits on it at the plan's rate.
    private static void ShaperReleaseOntoMovingPlan()
    {
        const double accel = 1.0, cap = 5.0, dt = 0.02, planRate = 2.0, ahead = 6.0;
        var c = new AttitudeCommandShaper.Command(ShaperPitched(0.0), default);
        double worstAccel = 0.0, worstLead = 0.0, caughtAt = double.NaN;
        double3 lastRate = c.Rate;
        for (int i = 0, steps = (int)Math.Round(30.0 / dt); i < steps; i++)
        {
            double t = i * dt;
            double planDeg = ahead + planRate * (t + dt);
            c = AttitudeCommandShaper.Step(c, ShaperPitched(planDeg), ShaperPitchRate(planRate), cap * ShaperDeg, accel * ShaperDeg, dt);
            worstAccel = Math.Max(worstAccel, (c.Rate - lastRate).Length() / dt / ShaperDeg);
            double behind = planDeg - ShaperPitchDeg(c.Dir);
            worstLead = Math.Max(worstLead, -behind);
            if (double.IsNaN(caughtAt) && Math.Abs(behind) < 0.05 && Math.Abs(c.Rate.Y / ShaperDeg - planRate) < 0.05)
                caughtAt = t;
            lastRate = c.Rate;
        }
        double finalBehind = ahead + planRate * 30.0 - ShaperPitchDeg(c.Dir);
        Check("shaper: let go behind a moving plan, the rate ramps in within the acceleration limit", worstAccel <= accel + 1e-9, $"{worstAccel:F4} deg/s2");
        Check("shaper: the plan is caught within 10 s", caughtAt < 10.0, $"at {caughtAt:F2} s");
        Check("shaper: catching the plan does not run past it by more than 0.1 deg", worstLead < 0.1, $"{worstLead:F3} deg");
        Check("shaper: on the plan, the command sits on it at its rate",
            Math.Abs(finalBehind) < 0.01 && Math.Abs(c.Rate.Y / ShaperDeg - planRate) < 0.01, $"{finalBehind:F4} deg behind, {c.Rate.Y / ShaperDeg:F4} deg/s");
    }

    // The end of a pitch-over: a target turning at 1.5 deg/s stops dead. The rate comes down within the limit; the command runs past by no more than the stop the limit allows (v^2 / 2a) and comes back to rest on it.
    private static void ShaperTargetStops()
    {
        const double accel = 1.0, cap = 5.0, dt = 0.02, rate = 1.5;
        var c = new AttitudeCommandShaper.Command(ShaperPitched(0.0), ShaperPitchRate(rate));
        double worstAccel = 0.0, worstPast = 0.0;
        double3 lastRate = c.Rate;
        const double stopAt = 10.0, stopDeg = rate * stopAt;
        for (int i = 0, steps = (int)Math.Round(30.0 / dt); i < steps; i++)
        {
            double t = i * dt;
            double tt = t + dt;
            bool moving = tt < stopAt;
            double targetDeg = moving ? rate * tt : stopDeg;
            c = AttitudeCommandShaper.Step(c, ShaperPitched(targetDeg), moving ? ShaperPitchRate(rate) : default, cap * ShaperDeg, accel * ShaperDeg, dt);
            worstAccel = Math.Max(worstAccel, (c.Rate - lastRate).Length() / dt / ShaperDeg);
            if (!moving)
                worstPast = Math.Max(worstPast, ShaperPitchDeg(c.Dir) - stopDeg);
            lastRate = c.Rate;
        }
        double stopRoom = rate * rate / (2.0 * accel);
        Check("shaper: a turn that stops is braked within the acceleration limit", worstAccel <= accel + 1e-9, $"{worstAccel:F4} deg/s2");
        Check("shaper: the stop runs past by no more than the braking allows", worstPast <= stopRoom + 0.05, $"{worstPast:F3} deg against {stopRoom:F3}");
        Check("shaper: and comes back to rest on the target",
            Math.Abs(ShaperPitchDeg(c.Dir) - stopDeg) < 0.01 && c.Rate.Length() / ShaperDeg < 0.01, $"{ShaperPitchDeg(c.Dir) - stopDeg:F4} deg, {c.Rate.Length() / ShaperDeg:F4} deg/s");
    }

    // The gravity turn's ramp, 1 deg/s from vertical with no ramp-in of its own: the command's rate builds over a second, and the lag that leaves is made up.
    private static void ShaperGravityTurnRamp()
    {
        const double accel = 1.0, cap = 5.0, dt = 0.02, rate = 1.0;
        var c = new AttitudeCommandShaper.Command(ShaperPitched(0.0), default);
        double worstAccel = 0.0, worstLag = 0.0;
        double3 lastRate = c.Rate;
        for (int i = 0, steps = (int)Math.Round(20.0 / dt); i < steps; i++)
        {
            double t = i * dt;
            double targetDeg = rate * (t + dt);
            c = AttitudeCommandShaper.Step(c, ShaperPitched(targetDeg), ShaperPitchRate(rate), cap * ShaperDeg, accel * ShaperDeg, dt);
            worstAccel = Math.Max(worstAccel, (c.Rate - lastRate).Length() / dt / ShaperDeg);
            worstLag = Math.Max(worstLag, targetDeg - ShaperPitchDeg(c.Dir));
            lastRate = c.Rate;
        }
        Check("shaper: the gravity turn's ramp starts within the acceleration limit", worstAccel <= accel + 1e-9, $"{worstAccel:F4} deg/s2");
        Check("shaper: the ramp's start costs under a degree of lag", worstLag < 1.0, $"{worstLag:F3} deg");
        Check("shaper: and the ramp is then flown exactly", Math.Abs(rate * 20.0 - ShaperPitchDeg(c.Dir)) < 0.01 && Math.Abs(c.Rate.Y / ShaperDeg - rate) < 0.01,
            $"{rate * 20.0 - ShaperPitchDeg(c.Dir):F4} deg behind");
    }

    // A target that moves smoothly within the limits - the convex blend's smoothstep over 10 deg and 15 s, peaking near 1 deg/s and 0.27 deg/s2 - is flown as it is: the feed-forward carries the command.
    private static void ShaperSmoothTargetFollowed()
    {
        const double accel = 1.0, cap = 5.0, dt = 0.02, turnDeg = 10.0, span = 15.0;
        static double Smooth(double x) { x = Math.Clamp(x, 0.0, 1.0); return x * x * (3.0 - 2.0 * x); }
        static double SmoothRate(double x) => x <= 0.0 || x >= 1.0 ? 0.0 : 6.0 * x * (1.0 - x);
        var c = new AttitudeCommandShaper.Command(ShaperPitched(0.0), default);
        double worstOff = 0.0;
        for (int i = 0, steps = (int)Math.Round(20.0 / dt); i < steps; i++)
        {
            double t = i * dt;
            double x = (t + dt) / span;
            c = AttitudeCommandShaper.Step(c, ShaperPitched(turnDeg * Smooth(x)), ShaperPitchRate(turnDeg / span * SmoothRate(x)), cap * ShaperDeg, accel * ShaperDeg, dt);
            worstOff = Math.Max(worstOff, Math.Abs(turnDeg * Smooth(x) - ShaperPitchDeg(c.Dir)));
        }
        Check("shaper: a smooth turn within the limits is flown within 0.01 deg", worstOff < 0.01, $"{worstOff:F4} deg");
    }

    private static void ShaperOpposedTarget()
    {
        var c = new AttitudeCommandShaper.Command(new double3(0, 0, 1), default);
        for (int i = 0; i < 5; i++)
            c = AttitudeCommandShaper.Step(c, new double3(0, 0, -1), default, 5.0 * ShaperDeg, 1.0 * ShaperDeg, 0.1);
        Check("shaper: an exactly opposed target turns the command, with finite numbers",
            double.IsFinite(c.Dir.X) && double.IsFinite(c.Dir.Z) && c.Dir.Z < 1.0 && c.Rate.Length() > 0.0, $"z {c.Dir.Z:F6}");
    }

    private static void ShaperClosingRateKnee()
    {
        double a = 1.0 * ShaperDeg, k = AttitudeCommandShaper.CaptureGainPerS, knee = a / (k * k);
        double below = AttitudeCommandShaper.ClosingRate(knee * (1.0 - 1e-9), a, 0.0);
        double above = AttitudeCommandShaper.ClosingRate(knee * (1.0 + 1e-9), a, 0.0);
        Check("shaper: the closing rate joins the square-root law without a step", Math.Abs(above - below) < 1e-9 * Math.Max(1.0, below), $"{below:E6} / {above:E6}");
        Check("shaper: the closing rate never takes more than the error in one step",
            AttitudeCommandShaper.ClosingRate(10.0 * ShaperDeg, a, 1.0) <= 10.0 * ShaperDeg + 1e-15
            && AttitudeCommandShaper.ClosingRate(0.01 * ShaperDeg, a, 1.0) <= 0.01 * ShaperDeg + 1e-15);
        Check("shaper: far off it closes at sqrt(2 a theta) less half the knee",
            Math.Abs(AttitudeCommandShaper.ClosingRate(20.0 * ShaperDeg, a, 0.0) - Math.Sqrt(2.0 * a * (20.0 * ShaperDeg - 0.5 * knee))) < 1e-12);
    }
}
