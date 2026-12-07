namespace AdvancedFlightComputer.Features.Guidance;

using Brutal.Numerics;

/// <summary>
/// THE COMMANDED DIRECTION AS A RATE- AND ACCELERATION-LIMITED TRACKER of the direction the guidance wants, for the ascent (GuidanceWindow.UpdatePhase). Pure maths, so the offline checks run it.
///
/// WHY. The ascent's command used to slew toward what it wanted at up to 5 deg/s (the old SlewToward guard), and publish that slew's rate as the attitude controller's feed-forward. A slew limit caps the RATE but not how fast the rate changes: at the end of the pad hold the plan's attitude was already some degrees off vertical, so the command went from 0 to 5 deg/s in one frame, and back to the plan's rate in another when it caught up. The attitude controller flies the feed-forward rate directly, so each of those steps asked the craft for the whole rate change at once - a pitch-over that snaps on and snaps off, worst on a high-TWR craft, which has the gimbal authority to actually do it (the user, 2026-12-07: "sudden pitch over at pitch over altitude, especially with high TWR vehicles").
///
/// THE LAW, every step (ArduPilot's input shaping has the same shape):
///  - the error: the rotation that takes the command onto the wanted direction, angle theta about the unit axis e;
///  - the rate wanted: the wanted direction's own rate (the feed-forward: the plan's, the turn's or UPFG's law's turning rate), plus a closing rate along e of k theta near the target and sqrt(2 a (theta - a / 2k^2)) past theta = a / k^2 - the fastest it can still stop from, relative to the moving target, at the acceleration limit a, joined to the linear part without a kink. Never more than theta / dt, so a long step cannot overshoot; the whole rate held to the rate limit;
///  - the rate flown: the last rate moved toward that by at most a dt, whatever the direction of the change - so the rate RAMPS in and ramps back out, at the beginning of a turn and at its end alike;
///  - the direction: turned by the mean of the last and the new rate over the step (exact for a constant acceleration), and that new rate published with it, so the attitude controller's feed-forward is the rate the command really turns at.
/// Where the wanted direction moves smoothly within the limits, the command sits on it: the feed-forward carries it and the closing rate is zero. Only steps (a hold let go, a hand-over, a stage list changing shape) are shaped.
/// </summary>
internal static class AttitudeCommandShaper
{
    /// <summary>The closing gain near the target, 1/s: an error under a / k^2 dies away with a time constant of 1/k. One second: tight enough to sit on a moving plan, loose enough that the square-root law, not this, shapes any turn of more than a degree.</summary>
    internal const double CaptureGainPerS = 1.0;

    /// <summary>The command: a unit direction and the rate it turns at, rad/s, perpendicular to it (a rate along the direction would only roll it).</summary>
    internal readonly record struct Command(double3 Dir, double3 Rate)
    {
        public bool Valid => Dir.Length() > 0.5;
    }

    /// <summary>
    /// One step of <paramref name="dt"/> s toward <paramref name="want"/>, which turns at <paramref name="wantRate"/> (rad/s, CCI), the rate held to <paramref name="maxRate"/> (rad/s) and its change to <paramref name="maxAccel"/> (rad/s^2). A command with no direction yet (the first of a flight) starts on the wanted direction at its rate, as the slew did: there is nothing to be continuous with. Nothing wanted (a zero direction) gives nothing back.
    /// </summary>
    internal static Command Step(in Command last, double3 want, double3 wantRate, double maxRate, double maxAccel, double dt)
    {
        if (!(want.Length() > 0.5))
            return new Command(want, default);
        want = double3.Normalize(want);
        if (!last.Valid)
            return new Command(want, Perpendicular(wantRate, want));
        double3 dir = double3.Normalize(last.Dir);
        if (!(dt > 0.0))
            return new Command(dir, Perpendicular(last.Rate, dir));

        double3 rate = Perpendicular(last.Rate, dir);
        double3 desired = Perpendicular(wantRate, dir);
        // The wanted direction is where the target is at the END of this step, the command where it was at the start, and the feed-forward already carries the command the target's own way over the step. So the error to close is against the target as it was at the start - the wanted direction turned back by its own rate over dt. Measured against the end instead, the command would sit one step AHEAD of a moving target (a frame of the plan's rate, 0.04 deg at 2 deg/s and 50 Hz) and never on it.
        double3 ownRate = Perpendicular(wantRate, want);
        double3 wantThen = ownRate.Length() * dt > 1e-15 ? double3.Normalize(Rotate(want, double3.Normalize(ownRate), -ownRate.Length() * dt)) : want;
        double3 cross = double3.Cross(dir, wantThen);
        double theta = Math.Atan2(cross.Length(), double3.Dot(dir, wantThen));
        if (theta > 1e-12)
        {
            // Exactly opposed has no axis between them: any perpendicular one turns it.
            double3 axis = cross.Length() > 1e-12 ? double3.Normalize(cross) : AnyPerpendicular(dir);
            double closingNow = double3.Dot(rate - desired, axis);
            desired += axis * ClosingRate(theta, maxAccel, dt, closingNow);
        }
        if (double.IsFinite(maxRate) && maxRate > 0.0 && desired.Length() > maxRate)
            desired = desired * (maxRate / desired.Length());

        double3 change = desired - rate;
        double most = double.IsFinite(maxAccel) && maxAccel > 0.0 ? maxAccel * dt : double.PositiveInfinity;
        if (change.Length() > most)
            change = change * (most / change.Length());
        double3 next = rate + change;

        double3 mean = 0.5 * (rate + next);
        double turn = mean.Length() * dt;
        double3 moved = turn > 1e-15 ? Rotate(dir, double3.Normalize(mean), turn) : dir;
        moved = double3.Normalize(moved);
        return new Command(moved, Perpendicular(next, moved));
    }

    /// <summary>
    /// How fast the command may close an error of <paramref name="theta"/> rad on its target, rad/s: k theta near it, the square-root stop law past theta = a / k^2, and never more than the whole error in one step. With no acceleration limit, the linear law alone.
    /// A LONG STEP (time warp: a second or more a frame) also travels while it gets up to that rate - the mean of <paramref name="closingNow"/>, the closing rate the command has now, and the new one, over dt - so the continuous law alone would leave too little room to stop and run past a still target by degrees. The rate is also held to the most w that still leaves w^2 / 2a to stop in after that travel: theta - (closingNow + w) dt / 2 >= w^2 / 2a. Braking at the limit from there keeps that true step after step (the trapezoid travel of a linear rate is exactly w^2 / 2a), so nothing is overshot at any step length. At 50 Hz it barely differs from the continuous law.
    /// </summary>
    internal static double ClosingRate(double theta, double maxAccel, double dt, double closingNow = 0.0)
    {
        if (!(theta > 0.0))
            return 0.0;
        double k = CaptureGainPerS;
        double v;
        if (!(maxAccel > 0.0) || !double.IsFinite(maxAccel))
            v = k * theta;
        else
        {
            double knee = maxAccel / (k * k);
            v = theta <= knee ? k * theta : Math.Sqrt(2.0 * maxAccel * (theta - 0.5 * knee));
            if (dt > 0.0)
            {
                double half = 0.5 * maxAccel * dt;
                double room = Math.Max(0.0, 2.0 * maxAccel * (theta - 0.5 * closingNow * dt));
                v = Math.Min(v, -half + Math.Sqrt(half * half + room));
            }
        }
        return dt > 0.0 ? Math.Max(0.0, Math.Min(v, theta / dt)) : v;
    }

    /// <summary>The part of <paramref name="v"/> across the unit direction <paramref name="dir"/>.</summary>
    internal static double3 Perpendicular(double3 v, double3 dir) => v - double3.Dot(v, dir) * dir;

    /// <summary>Rodrigues: <paramref name="v"/> turned by <paramref name="angle"/> rad, right-handed, about the unit <paramref name="axis"/>.</summary>
    internal static double3 Rotate(double3 v, double3 axis, double angle)
    {
        (double s, double c) = Math.SinCos(angle);
        return v * c + double3.Cross(axis, v) * s + axis * (double3.Dot(axis, v) * (1.0 - c));
    }

    private static double3 AnyPerpendicular(double3 dir)
    {
        double3 other = Math.Abs(dir.Z) < 0.9 ? new double3(0, 0, 1) : new double3(1, 0, 0);
        return double3.Normalize(double3.Cross(dir, other));
    }
}
