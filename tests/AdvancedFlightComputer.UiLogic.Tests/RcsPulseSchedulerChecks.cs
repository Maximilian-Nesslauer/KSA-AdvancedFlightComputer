using AdvancedFlightComputer.Features.RcsTorque;

// THE RCS'S PULSES IN SIM TIME (RcsPulseScheduler, run by KsaRcsTorqueControl on the vehicle worker at every run of the game's flight computer). The game runs the flight
// computer at each frame's start and then on a grid of 1 / MaxFlightComputerRate (0.1 s) measured from that start (PhysicsBubble.FullPhysicsStepUntil), so the runs fall
// where the frame's span puts them. These replay that schedule (the 2026-11-29 warp model, sched.py) for frames of 0.017 to 0.33 s of game time, steady and jittered:
// a duty must deliver its share of the time, an impulse must be fired whole, and the phase plane must hold a band on the same propellant at any frame span.
internal static partial class Program
{
    private static readonly double[] FrameSpans = [0.017, 0.05, 0.089, 0.11, 0.133, 0.167, 0.22, 0.33];

    /// <summary>The game's runs of the flight computer in a frame of <paramref name="spanS"/>: its start, then every <paramref name="gridS"/> before its end.</summary>
    private static IEnumerable<double> FlightComputerRuns(double spanS, double gridS)
    {
        for (int j = 0; j * gridS < spanS - 1e-12; j++)
            yield return j * gridS;
    }

    /// <summary>Frames of about <paramref name="spanS"/>: steady, or jittered within 0.6-1.4 of it (seeded), never more than twice the last (Universe.GetJobSimStep).</summary>
    private static List<double> Frames(double spanS, double totalS, bool jitter, int seed)
    {
        var random = new Random(seed);
        var frames = new List<double>();
        double t = 0.0, last = spanS;
        while (t < totalS)
        {
            double d = jitter ? spanS * (0.6 + 0.8 * random.NextDouble()) : spanS;
            d = Math.Min(d, 2.0 * last);
            frames.Add(d);
            last = d;
            t += d;
        }
        return frames;
    }

    /// <summary>A duty held over the frames, through the scheduler as the worker runs it: the on-time delivered over the on-time asked.</summary>
    private static double DutyDelivered(IReadOnlyList<double> frames, double duty, double minPulseS, double gridS = 0.1)
    {
        double[] end = [double.NegativeInfinity], onTotal = [0.0], owed = [0.0], inForce = [0.0];
        double last = double.NaN, start = 0.0;
        foreach (double d in frames)
        {
            foreach (double intra in FlightComputerRuns(d, gridS))
            {
                double now = start + intra;
                RcsPulseScheduler.Elapse(last, now, end, 1, 1, onTotal, 0, inForce, owed);
                last = now;
                RcsPulseScheduler.PlanDuty(now, RcsPulseScheduler.NextRunInS(intra, d, gridS), [duty], [minPulseS], end, owed, inForce, 0.1);
            }
            start += d;
        }
        double delivered = onTotal[0] + RcsPulseScheduler.OnBetween(end[0], last, start);
        return delivered / (duty * start);
    }

    /// <summary>
    /// One axis held by the phase plane against a steady disturbance, or killing a drift, through the scheduler as the worker runs it (FireAxis), integrated at 1 ms with
    /// the pulses cut exactly where they end (Rocket.ApplyCommand). Returns the impulse the jets gave over the impulse the job needed, the largest angle off after the
    /// first <paramref name="settleS"/>, and the rate at the end (rad, rad/s).
    /// </summary>
    private static (double Spent, double MaxAngle, double EndRate) PhasePlaneHold(IReadOnlyList<double> frames, double disturbanceNm, double rate0, double settleS)
    {
        const double inertia = 1.0e5, torque = 2000.0, minPulse = 0.04, grid = 0.1, dt = 0.001;
        double minImpulse = torque * minPulse;
        double band = 1.0 * Math.PI / 180.0;
        var axis = new PhasePlaneRcs.Axis(torque / inertia, minImpulse / inertia, 0.0, band, 5.0 * Math.PI / 180.0, grid, band / 20.0);
        double[] plusEnd = [double.NegativeInfinity, double.NegativeInfinity], minusEnd = [double.NegativeInfinity, double.NegativeInfinity];
        double[] axisTorque = [torque, -torque], plusDuty = [1.0, 0.0], minusDuty = [0.0, 1.0], minPulses = [minPulse, minPulse];
        bool[] flying = new bool[2];
        PhasePlaneRcs.State state = PhasePlaneRcs.State.Inside;
        double angle = 0.0, rate = rate0, t = 0.0, spent = 0.0, maxAngle = 0.0;
        foreach (double d in frames)
        {
            var runs = FlightComputerRuns(d, grid).ToList();
            for (int r = 0; r < runs.Count; r++)
            {
                double now = t + runs[r];
                for (int i = 0; i < 2; i++)
                    flying[i] = plusEnd[i] > now + 1e-9 || minusEnd[i] > now + 1e-9;
                double dw = PhasePlaneRcs.Step(axis with { StepS = grid }, angle, rate, ref state, out double raw);
                RcsPulseScheduler.FireAxis(now, dw, raw, inertia, minImpulse, axisTorque, plusDuty, torque, minusDuty, torque, minPulses, flying, plusEnd, minusEnd);
                double until = t + (r + 1 < runs.Count ? runs[r + 1] : d);
                for (double s = now; s < until - 1e-12; s += dt)
                {
                    double e = Math.Min(dt, until - s);
                    double impulse = 0.0;
                    for (int i = 0; i < 2; i++)
                    {
                        double on = RcsPulseScheduler.OnBetween(plusEnd[i], s, s + e) + RcsPulseScheduler.OnBetween(minusEnd[i], s, s + e);
                        impulse += axisTorque[i] * on;
                        spent += Math.Abs(axisTorque[i]) * on;
                    }
                    // The craft's error: the jets' impulse turns it against the disturbance.
                    rate += (impulse + disturbanceNm * e) / inertia;
                    angle += rate * e;
                    if (s > settleS)
                        maxAngle = Math.Max(maxAngle, Math.Abs(angle));
                }
            }
            t += d;
        }
        double needed = disturbanceNm != 0.0 ? Math.Abs(disturbanceNm) * t : inertia * Math.Abs(rate0);
        return (spent / needed, maxAngle, rate);
    }

    private static void RcsPulseSchedulerChecks()
    {
        // THE NEXT RUN: the grid from the frame's start, or the frame's end.
        Check("pulses: the next run is the next grid point", Math.Abs(RcsPulseScheduler.NextRunInS(0.0, 0.25, 0.1) - 0.1) < 1e-12
            && Math.Abs(RcsPulseScheduler.NextRunInS(0.1, 0.25, 0.1) - 0.1) < 1e-12);
        Check("pulses: the last run of a frame plans to the frame's end, where the next frame starts with a run", Math.Abs(RcsPulseScheduler.NextRunInS(0.2, 0.25, 0.1) - 0.05) < 1e-12);
        Check("pulses: a frame shorter than the grid plans to its end", Math.Abs(RcsPulseScheduler.NextRunInS(0.0, 0.017, 0.1) - 0.017) < 1e-12);

        // A DUTY delivers its share of the time at any frame span, steady or jittered: delivered / asked within 1 %.
        foreach (double span in FrameSpans)
            foreach (bool jitter in new[] { false, true })
                foreach (double duty in new[] { 0.03, 0.3, 0.75, 1.0 })
                {
                    double got = DutyDelivered(Frames(span, 300.0, jitter, 7), duty, 0.04);
                    Check(FormattableString.Invariant($"pulses: a duty of {duty:F2} at {span:F3} s frames{(jitter ? " (jittered)" : "")} delivers its share"), Math.Abs(got - 1.0) <= 0.01,
                        FormattableString.Invariant($"delivered / asked {got:F3}"));
                }

        // AN IMPULSE is fired whole as one pulse, whatever the frame: a request at a run, then the runs after it see it in flight and leave it.
        foreach (double span in FrameSpans)
            foreach (double share in new[] { 1.0, 2.5, 17.0 })
            {
                const double torque = 2000.0, inertia = 1.0e5, minPulse = 0.04;
                double minImpulse = torque * minPulse, ask = share * minImpulse;
                double[] plusEnd = [double.NegativeInfinity], minusEnd = [double.NegativeInfinity], onTotal = [0.0];
                double delivered = 0.0, last = double.NaN, start = 0.0;
                bool asked = false;
                foreach (double d in Frames(span, 3.0, false, 1))
                {
                    foreach (double intra in FlightComputerRuns(d, 0.1))
                    {
                        double now = start + intra;
                        if (double.IsFinite(last))
                            delivered += torque * RcsPulseScheduler.OnBetween(plusEnd[0], last, now);
                        last = now;
                        double want = asked ? Math.Max(ask - delivered, 0.0) : ask;
                        asked = true;
                        bool flying = plusEnd[0] > now + 1e-9;
                        if (want > 0.0)
                            RcsPulseScheduler.FireAxis(now, want / inertia, want / inertia, inertia, minImpulse, [torque], [1.0], torque, [1.0], torque, [minPulse], [flying], plusEnd, minusEnd);
                    }
                    start += d;
                }
                delivered += torque * RcsPulseScheduler.OnBetween(plusEnd[0], last, start);
                Check(FormattableString.Invariant($"pulses: an impulse of {share:F1} smallest pulses at {span:F3} s frames is fired whole"), Math.Abs(delivered / ask - 1.0) <= 0.01,
                    FormattableString.Invariant($"delivered / asked {delivered / ask:F3}"));
            }
        // A THRUSTER IN TWO AXES' SETS: the game rewrites its one pulse at every run and the worker writes the sum of its rows' time left, so the rows fire one after the
        // other. Both axes' impulses must fire whole (the thruster on for both pulses' time), and what the worker credits must be what fired.
        foreach (double span in FrameSpans)
            foreach (double each in new[] { 0.05, 0.3 })
            {
                (double fired, double credited) = SharedThruster(Frames(span, 3.0, false, 1), each);
                Check(FormattableString.Invariant($"pulses: a thruster in two axes' sets, {each:F2} s each at {span:F3} s frames, fires both and is credited what fired"),
                    Math.Abs(fired / (2.0 * each) - 1.0) <= 0.01 && Math.Abs(credited - fired) <= 1e-9,
                    FormattableString.Invariant($"fired / asked {fired / (2.0 * each):F3}, credited {credited:F4} s against fired {fired:F4} s"));
            }
        Check("pulses: a pulse under a thruster's shortest rounds to the nearer of none and the shortest",
            RoundsTo(0.6) == 0.04 && RoundsTo(0.4) == 0.0 && RoundsTo(1.3) == 0.052);

        // THE PHASE PLANE holds its band on the same propellant at any frame span: against a steady 50 N m (2.5 % of a jet) the jets give 1.0-1.3 of the disturbance's
        // impulse, within a fifth from the fastest frame to the slowest, and the error stays inside two degrees; a 1 deg/s drift is killed on 0.95-1.3 of its momentum.
        var spent = new List<double>();
        foreach (double span in FrameSpans)
            foreach (bool jitter in new[] { false, true })
            {
                (double s, double maxAngle, _) = PhasePlaneHold(Frames(span, 240.0, jitter, 3), 50.0, 0.0, 60.0);
                spent.Add(s);
                Check(FormattableString.Invariant($"phase plane: at {span:F3} s frames{(jitter ? " (jittered)" : "")} the band holds on its disturbance's impulse"),
                    s >= 0.99 && s <= 1.3 && maxAngle < 2.0 * Math.PI / 180.0,
                    FormattableString.Invariant($"spent / needed {s:F3}, largest error {maxAngle * 180 / Math.PI:F2} deg"));
                (double k, _, double endRate) = PhasePlaneHold(Frames(span, 60.0, jitter, 5), 0.0, 1.0 * Math.PI / 180.0, 1e9);
                Check(FormattableString.Invariant($"phase plane: at {span:F3} s frames{(jitter ? " (jittered)" : "")} a 1 deg/s drift is killed on its momentum"),
                    k >= 0.95 && k <= 1.3 && Math.Abs(endRate) < 0.1 * Math.PI / 180.0,
                    FormattableString.Invariant($"spent / needed {k:F3}, rate at the end {endRate * 180 / Math.PI:F3} deg/s"));
            }
        Console.WriteLine("  RCS pulses by frame span (steady, jittered): duty 0.30 delivered / asked; phase plane against 50 N m, spent / needed:");
        for (int f = 0; f < FrameSpans.Length; f++)
            Console.WriteLine(FormattableString.Invariant(
                $"    {FrameSpans[f]:F3} s: duty {DutyDelivered(Frames(FrameSpans[f], 300.0, false, 7), 0.3, 0.04):F3}, {DutyDelivered(Frames(FrameSpans[f], 300.0, true, 7), 0.3, 0.04):F3}; phase plane {spent[2 * f]:F3}, {spent[2 * f + 1]:F3}"));
        Check("phase plane: the propellant does not depend on the frame span", spent.Max() / spent.Min() <= 1.2,
            FormattableString.Invariant($"spent / needed {spent.Min():F3} to {spent.Max():F3}"));
    }

    /// <summary>
    /// One thruster in two axes' jet sets (rows 0 and 1), each axis asking it for <paramref name="eachS"/> of on-time at the first run and keeping what is in flight after
    /// (FireAxis with what its own row still has to give). The game's side: at each run the thruster's pulse is rewritten to the sum of its rows' time left, and fires
    /// until the next run or its end. The on-time it fired, and the on-time the worker credited (Elapse to the last run, FiredBetween after).
    /// </summary>
    private static (double Fired, double Credited) SharedThruster(IReadOnlyList<double> frames, double eachS)
    {
        const double torque = 2000.0, inertia = 1.0e5, minPulse = 0.04, grid = 0.1;
        double minImpulse = torque * minPulse;
        // Rows: axis 0 plus, axis 0 minus, axis 1 plus, axis 1 minus; one thruster.
        double[] ends = [double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity];
        double[] onTotal = [0.0], owed = [0.0], inForce = [0.0];
        double fired = 0.0, last = double.NaN, start = 0.0, physicalEnd = double.NegativeInfinity;
        bool first = true;
        foreach (double d in frames)
        {
            foreach (double intra in FlightComputerRuns(d, grid))
            {
                double now = start + intra;
                if (double.IsFinite(last))
                    fired += RcsPulseScheduler.OnBetween(physicalEnd, last, now);
                RcsPulseScheduler.Elapse(last, now, ends, 4, 1, onTotal, -1, inForce, owed);
                last = now;
                bool flying = ends.Any(x => x > now + 1e-9);
                for (int a = 0; a < 2; a++)
                {
                    double want = first ? torque * eachS : torque * Math.Max(ends[2 * a] - now, 0.0);
                    if (want > 0.0)
                        RcsPulseScheduler.FireAxis(now, want / inertia, want / inertia, inertia, minImpulse, [torque], [1.0], torque, [1.0], torque, [minPulse], [flying],
                            ends.AsSpan(2 * a, 1), ends.AsSpan(2 * a + 1, 1));
                }
                first = false;
                // The game: the thruster's one pulse, rewritten to the sum of its rows' time left.
                double left = 0.0;
                foreach (double x in ends)
                    left += Math.Max(x - now, 0.0);
                physicalEnd = now + left;
            }
            start += d;
        }
        fired += RcsPulseScheduler.OnBetween(physicalEnd, last, start);
        double credited = onTotal[0] + RcsPulseScheduler.FiredBetween(ends, 4, 1, 0, last, start);
        return (fired, credited);
    }

    /// <summary>The on-time SizeSet gives a thruster not yet firing asked for <paramref name="share"/> of its 0.04 s shortest pulse.</summary>
    private static double RoundsTo(double share)
    {
        double[] end = [0.0];
        RcsPulseScheduler.SizeSet(0.0, share * 0.04 * 2000.0, 2000.0, [1.0], [0.04], [false], end);
        return Math.Round(end[0], 6);
    }
}
