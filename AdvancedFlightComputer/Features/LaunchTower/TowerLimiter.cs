namespace AdvancedFlightComputer.Features.LaunchTower;

/// <summary>
/// The motion of one tower's actuators, by index into <see cref="TowerSpec.Actuators"/>: where each is, how fast it
/// moves, and where it was told to go. <see cref="WaitingFor"/> names the actuator whose interlock holds an actuator
/// short of its command, or is -1, so the page can say what it waits for.
/// </summary>
internal sealed class TowerMotion
{
    public readonly double[] Current;
    public readonly double[] Velocity;
    public readonly double[] Command;
    public readonly int[] WaitingFor;

    public TowerMotion(int count)
    {
        Current = new double[count];
        Velocity = new double[count];
        Command = new double[count];
        WaitingFor = new int[count];
        Array.Fill(WaitingFor, -1);
    }

    public int Count => Current.Length;

    public bool Moving
    {
        get
        {
            foreach (double v in Velocity)
                if (v != 0.0)
                    return true;
            return false;
        }
    }
}

/// <summary>
/// Moves a tower's actuators toward their commands. Each actuator keeps to its rate and its acceleration, brakes on
/// the curve that stops it at its target, and lands on the target without overshoot. Interlocks narrow the range an
/// actuator may move in from the others' latest values, one actuator after another, so two actuators can never cross
/// into a forbidden pair in the same step. A guard counts as clear, and a blocked actuator as out of its band, only
/// when it can also stop there, so a rule that starts to apply never needs a sudden stop; the range is still a hard
/// bound as a last resort. Pure: no game types.
/// </summary>
internal static class TowerLimiter
{
    /// <summary>The smallest change worth a new pose: 1 mm, or 0.01 deg.</summary>
    public const double QuantumM = 0.001;
    public const double QuantumDeg = 0.01;

    /// <summary>The longest step the limiter takes at once, s. Time warp holds the tower instead (<see cref="Hold"/>), so this only guards against a stalled frame.</summary>
    public const double MaxStepS = 1.0;

    // Stops are planned at this share of the acceleration, and may use all of it, so a frame a little longer than the one a stop was planned for still lands within the acceleration.
    private const double PlanAccel = 0.75;

    public static double Quantum(ActuatorSpec actuator) => actuator.Kind == ActuatorKind.Translate ? QuantumM : QuantumDeg;

    /// <summary>Whether a subpart posed at <paramref name="applied"/> should be posed again for <paramref name="current"/>: after a move of one quantum, or when it comes to rest anywhere else.</summary>
    public static bool ShouldPose(ActuatorSpec actuator, double applied, double current, double velocity)
        => Math.Abs(current - applied) >= Quantum(actuator) || (velocity == 0.0 && current != applied);

    /// <summary>Sets one command, inside the actuator's range. Returns whether the command changed.</summary>
    public static bool SetCommand(TowerSpec spec, TowerMotion motion, int index, double value)
    {
        if ((uint)index >= (uint)spec.Actuators.Length || !double.IsFinite(value))
            return false;
        double clamped = spec.Actuators[index].Clamp(value);
        bool changed = motion.Command[index] != clamped;
        motion.Command[index] = clamped;
        return changed;
    }

    /// <summary>Sets the commands that <paramref name="preset"/> names and leaves the others as they are. The interlocks sequence the moves.</summary>
    public static void ApplyPreset(TowerSpec spec, TowerMotion motion, PresetSpec preset)
    {
        foreach ((int actuator, double value) in preset.Values)
            SetCommand(spec, motion, actuator, value);
    }

    /// <summary>STOP: every actuator stays where it is now.</summary>
    public static void Stop(TowerMotion motion)
    {
        Array.Copy(motion.Current, motion.Command, motion.Count);
        Array.Clear(motion.Velocity);
    }

    /// <summary>Time warp: nothing moves, and the commands are kept for when the warp ends.</summary>
    public static void Hold(TowerMotion motion) => Array.Clear(motion.Velocity);

    /// <summary>
    /// Moves every actuator by one step of <paramref name="dt"/> seconds of sim time, in declaration order, and
    /// gives whether any moved. <paramref name="held"/> is the time warp hold. <paramref name="nearContact"/> caps
    /// each speed at its contactRate where one is declared.
    /// </summary>
    public static bool Step(TowerSpec spec, TowerMotion motion, double dt, bool held = false, bool nearContact = false)
    {
        if (held)
        {
            Hold(motion);
            return false;
        }
        if (!double.IsFinite(dt) || dt <= 0.0)
            return false;
        dt = Math.Min(dt, MaxStepS);
        bool moved = false;
        for (int i = 0; i < spec.Actuators.Length; i++)
        {
            ActuatorSpec a = spec.Actuators[i];
            (double lo, double hi, int loBy, int hiBy) = Allowed(spec, motion, i, dt);
            double command = motion.Command[i];
            double target = Math.Clamp(command, lo, hi);
            motion.WaitingFor[i] = target > command + 1e-12 ? loBy : target < command - 1e-12 ? hiBy : -1;

            double x = motion.Current[i];
            double rate = a.RateLimit(nearContact);
            double v = Math.Clamp(motion.Velocity[i], -rate, rate);
            double err = target - x;
            double accelStep = a.Accel * dt;
            double next, xNext;
            if (Math.Abs(err) <= 1e-12)
            {
                // On the target. A planned stop arrives with at most one step of speed, which this step takes away.
                next = 0.0;
                xNext = target;
            }
            else
            {
                double sign = Math.Sign(err), distance = Math.Abs(err);
                double toward = v * sign;
                double speed = Math.Min(Math.Min(rate, BrakingSpeed(distance, a.Accel * PlanAccel, dt)), toward + accelStep);
                speed = Math.Max(speed, toward - accelStep);
                next = sign * speed;
                xNext = x + next * dt;
                if (speed * dt >= distance - 1e-12)
                {
                    // Lands this step. A planned stop lands at no more than one step of speed. A command closer than the braking distance, given while moving toward it, ends in a sudden stop on it rather than a pass and a return: a tower arm must not go beyond where it was sent.
                    xNext = target;
                    next = distance / dt <= accelStep + 1e-12 ? sign * distance / dt : 0.0;
                }
            }
            if (xNext < lo || xNext > hi)
            {
                xNext = Math.Clamp(xNext, lo, hi);
                next = 0.0;
            }
            if (xNext != x)
                moved = true;
            motion.Current[i] = xNext;
            motion.Velocity[i] = next;
        }
        return moved;
    }

    /// <summary>
    /// The largest speed for the coming step, toward a target <paramref name="distance"/> away, from which later
    /// steps of <paramref name="dt"/> can still stop exactly on it while losing at most accel * dt of speed per step.
    /// Each step moves speed * dt. With m further braking steps the speed v gives a distance of dt ((m + 1) v - a m (m + 1) / 2),
    /// a = accel * dt, for v between m a and (m + 1) a, which this solves for v. As dt goes to zero it is the
    /// braking curve sqrt(2 accel distance).
    /// </summary>
    public static double BrakingSpeed(double distance, double accel, double dt)
    {
        double a = accel * dt;
        double units = distance / (a * dt);
        double m = units <= 1.0 ? 0.0 : Math.Max(0.0, Math.Ceiling((Math.Sqrt(1.0 + 8.0 * units) - 3.0) / 2.0));
        while (m > 0.0 && m * (m + 1.0) / 2.0 >= units)
            m--;
        while ((m + 1.0) * (m + 2.0) / 2.0 < units)
            m++;
        return distance / (dt * (m + 1.0)) + a * m / 2.0;
    }

    /// <summary>
    /// The range actuator <paramref name="index"/> may move in this step, given the others' latest values, and the
    /// actuators whose interlocks set its low and high ends (-1 for its own range).
    /// </summary>
    public static (double Lo, double Hi, int LoBy, int HiBy) Allowed(TowerSpec spec, TowerMotion motion, int index, double dt)
    {
        ActuatorSpec a = spec.Actuators[index];
        double lo = a.Min, hi = a.Max;
        int loBy = -1, hiBy = -1;
        double x = motion.Current[index];
        foreach (InterlockSpec rule in spec.Interlocks)
        {
            if (rule.Blocks == index && !GuardStaysClear(spec, motion, rule, dt))
            {
                // Held on the side of the band it is on. Inside the band (only from a broken state) the rule leaves it free, and the guard is the one held.
                if (x <= rule.From && rule.From < hi)
                {
                    hi = rule.From;
                    hiBy = rule.Guard;
                }
                else if (x >= rule.To && rule.To > lo)
                {
                    lo = rule.To;
                    loBy = rule.Guard;
                }
            }
            if (rule.Guard == index && BlockedInBand(spec, motion, rule, dt))
            {
                // May always move toward clear, and never further from it than it is now or than the clear end.
                double g = motion.Current[index];
                if (rule.ClearBelow)
                {
                    double bound = Math.Max(rule.ClearAt, g);
                    if (bound < hi)
                    {
                        hi = bound;
                        hiBy = rule.Blocks;
                    }
                }
                else
                {
                    double bound = Math.Min(rule.ClearAt, g);
                    if (bound > lo)
                    {
                        lo = bound;
                        loBy = rule.Blocks;
                    }
                }
            }
        }
        return (lo, hi, loBy, hiBy);
    }

    /// <summary>Whether the guard of <paramref name="rule"/> is clear and would still be clear where it stops if it braked now.</summary>
    public static bool GuardStaysClear(TowerSpec spec, TowerMotion motion, InterlockSpec rule, double dt)
    {
        (double near, double far) = Reach(spec.Actuators[rule.Guard], motion.Current[rule.Guard], motion.Velocity[rule.Guard], dt);
        return rule.GuardClear(near) && rule.GuardClear(far);
    }

    /// <summary>Whether the blocked actuator of <paramref name="rule"/> is in its band, or would be in it before it could stop.</summary>
    public static bool BlockedInBand(TowerSpec spec, TowerMotion motion, InterlockSpec rule, double dt)
    {
        (double near, double far) = Reach(spec.Actuators[rule.Blocks], motion.Current[rule.Blocks], motion.Velocity[rule.Blocks], dt);
        double low = Math.Min(near, far), high = Math.Max(near, far);
        return high > rule.From && low < rule.To;
    }

    // Where an actuator is and where it would stop if it braked now, as Step plans a stop, with one step of margin for the steps of the stop.
    private static (double Now, double Stop) Reach(ActuatorSpec a, double x, double v, double dt)
    {
        if (v == 0.0)
            return (x, x);
        double margin = double.IsFinite(dt) && dt > 0.0 ? Math.Abs(v) * Math.Min(dt, MaxStepS) : 0.0;
        double stop = x + Math.Sign(v) * (v * v / (2.0 * a.Accel * PlanAccel) + margin);
        return (x, Math.Clamp(stop, a.Min, a.Max));
    }

    /// <summary>
    /// Puts saved values back: each inside its range, at rest, with its command equal to its value, so a load starts
    /// nothing. A saved pair that breaks an interlock (the guard not clear while the blocked actuator is in its band)
    /// moves the guard to its clear end and keeps the blocked actuator where it is. A missing or bad value is 0, the
    /// rest pose. Returns whether any value was changed from what was saved.
    /// </summary>
    public static bool Restore(TowerSpec spec, TowerMotion motion, IReadOnlyList<double> saved)
    {
        bool changed = false;
        for (int i = 0; i < spec.Actuators.Length; i++)
        {
            double value = i < saved.Count ? saved[i] : double.NaN;
            double clamped = spec.Actuators[i].Clamp(value);
            if (clamped != value)
                changed = true;
            motion.Current[i] = clamped;
        }
        foreach (InterlockSpec rule in spec.Interlocks)
        {
            if (rule.GuardClear(motion.Current[rule.Guard]) || !rule.InBand(motion.Current[rule.Blocks]))
                continue;
            ActuatorSpec guard = spec.Actuators[rule.Guard];
            motion.Current[rule.Guard] = rule.ClearBelow ? guard.Min : guard.Max;
            changed = true;
        }
        Array.Copy(motion.Current, motion.Command, motion.Count);
        Array.Clear(motion.Velocity);
        Array.Fill(motion.WaitingFor, -1);
        return changed;
    }
}
