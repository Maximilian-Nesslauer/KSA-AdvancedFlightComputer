namespace AdvancedFlightComputer.Features.RcsTorque;

/// <summary>
/// THE RCS'S PULSES IN SIM TIME, over plain numbers so they can be checked offline (UiLogic's RcsPulseSchedulerChecks). The vehicle worker runs these at every run of the
/// game's flight computer (KsaRcsTorqueControl.OnComputeControl): at each frame's start and then on a grid of 1 / MaxFlightComputerRate measured from that start
/// (PhysicsBubble.FullPhysicsStepUntil), so the runs fall at times the frame's span decides, not every 0.1 s.
///
/// WHY. The pulses were planned on a fixed 0.1 s period that only started at a flight-computer run 0.1 s after the last start. The grid restarts at every frame, so a frame
/// of D s held a whole number of periods, not D / 0.1 of them: a duty held through 0.05-0.1 s frames came out at 0.56-0.9 of itself, and the phase plane's impulses,
/// spread over a warped frame, at 0.6-0.9 (2026-11-29 warp investigation).
///
/// HOW.
///  - Each thruster's pulse is an end time, in seconds on the worker's own clock. A run first credits what fired since the last one (Elapse), then plans to the next.
///  - A DUTY is a sigma-delta in sim time: the on-time owed (the duty's share of the time passed, less what fired) plus the duty's share of the time to the next run is
///    fired from now, once it reaches the thruster's shortest pulse (or the thruster is already firing). What a run mispredicts is owed, or over-paid, at the next.
///  - An IMPULSE is fired as one pulse sized to it, as the stock flight computer's phase plane fires (FlightComputer.SelectJetsToFire): its jets' on-times are its size
///    over their set's torque, shared by their duties, and a pulse under a thruster's shortest rounds to the nearer of none and the shortest. A pulse already in flight is
///    kept while it is within half the axis's smallest impulse of what is still wanted, and is otherwise sized again from now (AxisImpulse).
/// </summary>
internal static class RcsPulseScheduler
{
    /// <summary>
    /// The time from <paramref name="intraS"/> (s since the frame's start) to the flight computer's next run, s: the next point of the grid of <paramref name="gridS"/>
    /// measured from the frame's start, or the frame's end (<paramref name="spanS"/>), where the next frame starts with a run, whichever is first.
    /// </summary>
    internal static double NextRunInS(double intraS, double spanS, double gridS)
    {
        if (!(gridS > 0.0) || !double.IsFinite(gridS))
            gridS = 0.1;
        if (!double.IsFinite(intraS) || intraS < 0.0)
            intraS = 0.0;
        double next = Math.Floor((intraS + gridS) / gridS) * gridS;
        if (next <= intraS + 1e-9)
            next += gridS;
        if (spanS > 0.0 && double.IsFinite(spanS) && next > spanS)
            next = spanS;
        double h = next - intraS;
        return h > 1e-6 ? h : gridS;
    }

    /// <summary>The on-time a pulse ending at <paramref name="endS"/> gives between <paramref name="fromS"/> and <paramref name="toS"/>, s.</summary>
    internal static double OnBetween(double endS, double fromS, double toS)
        => toS > fromS ? Math.Clamp(endS - fromS, 0.0, toS - fromS) : 0.0;

    /// <summary>
    /// The on-time thruster <paramref name="i"/> gave between the run at <paramref name="lastS"/> and <paramref name="nowS"/>, s. It has ONE pulse: the game's flight
    /// computer rewrites every thruster's pulse at every run (ThrusterControllerState.CommandPulseTime, zero when it fires nothing), and the worker writes after it the
    /// sum of the thruster's rows' time left (KsaRcsTorqueControl.OnComputeControl), so a thruster in two axes' jet sets fires their pulses one after the other, not at once:
    /// what it gave is the time passed, or that sum, whichever is less.
    /// </summary>
    internal static double FiredBetween(ReadOnlySpan<double> ends, int sets, int count, int i, double lastS, double nowS)
    {
        if (!double.IsFinite(lastS) || !(nowS > lastS))
            return 0.0;
        double queued = 0.0;
        for (int k = 0; k < sets; k++)
            queued += Math.Max(ends[k * count + i] - lastS, 0.0);
        return Math.Min(nowS - lastS, queued);
    }

    /// <summary>
    /// A run at <paramref name="nowS"/>, the last at <paramref name="lastS"/> (NaN: none): each thruster's on-time since then (FiredBetween, its rows queued on its one
    /// pulse) into <paramref name="onTotal"/>, taken from its rows (<paramref name="ends"/>, <paramref name="sets"/> rows of <paramref name="count"/>) in proportion to
    /// what each had left, each row's unfired rest carried on from now (its end moved to now + the rest); and on the duty row (<paramref name="dutyRow"/>, -1 for none)
    /// the duty's share of the time passed, less what that row fired, into <paramref name="owed"/>. A thruster on one row only keeps its end as it was.
    /// </summary>
    internal static void Elapse(double lastS, double nowS, Span<double> ends, int sets, int count, Span<double> onTotal,
                                int dutyRow, ReadOnlySpan<double> dutyInForce, Span<double> owed)
    {
        if (!double.IsFinite(lastS) || !(nowS > lastS))
            return;
        double e = nowS - lastS;
        for (int i = 0; i < count; i++)
        {
            double queued = 0.0;
            for (int k = 0; k < sets; k++)
                queued += Math.Max(ends[k * count + i] - lastS, 0.0);
            double fired = Math.Min(e, queued);
            // The share of each row's time left that fired.
            double share = queued > 0.0 ? fired / queued : 0.0;
            for (int k = 0; k < sets; k++)
            {
                ref double end = ref ends[k * count + i];
                double left = Math.Max(end - lastS, 0.0);
                double row = left * share;
                if (left > 0.0)
                    end = nowS + (left - row);
                if (k == dutyRow && dutyInForce.Length > i && owed.Length > i && dutyInForce[i] > 0.0)
                    owed[i] += dutyInForce[i] * e - row;
            }
            onTotal[i] += fired;
        }
    }

    /// <summary>
    /// A DUTY's pulses from <paramref name="nowS"/> to the next run, <paramref name="horizonS"/> away (see the class): each thruster's end time on its row
    /// (<paramref name="end"/>), its owed on-time carried in <paramref name="owed"/> (held within <paramref name="carryCapS"/> or its shortest pulse, whichever is
    /// longer, either way), and the duty now in force into <paramref name="dutyInForce"/>. A duty of nothing ends its pulse and clears what it owed. The count of
    /// thrusters firing.
    /// </summary>
    internal static int PlanDuty(double nowS, double horizonS, ReadOnlySpan<double> duty, ReadOnlySpan<double> minPulseS,
                                 Span<double> end, Span<double> owed, Span<double> dutyInForce, double carryCapS)
    {
        int firing = 0;
        double h = horizonS > 0.0 && double.IsFinite(horizonS) ? horizonS : 0.0;
        for (int i = 0; i < end.Length; i++)
        {
            double d = i < duty.Length && double.IsFinite(duty[i]) ? Math.Clamp(duty[i], 0.0, 1.0) : 0.0;
            if (d <= 0.0)
            {
                owed[i] = 0.0;
                end[i] = Math.Min(end[i], nowS);
                dutyInForce[i] = 0.0;
                continue;
            }
            double min = i < minPulseS.Length && minPulseS[i] > 0.0 ? minPulseS[i] : 0.0;
            double cap = Math.Max(carryCapS, min);
            owed[i] = Math.Clamp(owed[i], -cap, cap);
            double want = owed[i] + d * h;
            bool flying = end[i] > nowS + 1e-9;
            if (want > 1e-9 && (flying || want >= min))
            {
                end[i] = nowS + want;
                firing++;
            }
            else
                end[i] = Math.Min(end[i], nowS);
            dutyInForce[i] = d;
        }
        return firing;
    }

    /// <summary>
    /// The impulse to fire afresh about an axis, N m s, or NaN to leave what is in flight as it is: firing, <paramref name="wantNms"/> still wanted (the rate change to
    /// the target line times the inertia, its size) against <paramref name="inFlightNms"/> its own jets still have to give; a pulse in flight within half
    /// <paramref name="minImpulseNms"/> of it is left alone. A fresh pulse (nothing in flight) is never under <paramref name="floorNms"/>, the phase plane's rate bit.
    /// Not firing: 0, everything in flight on the axis ended.
    /// </summary>
    internal static double AxisImpulse(bool firing, double wantNms, double inFlightNms, double minImpulseNms, double floorNms)
    {
        if (!firing)
            return 0.0;
        double want = Math.Abs(wantNms);
        double flying = Math.Max(inFlightNms, 0.0);
        double tol = 0.5 * (minImpulseNms > 0.0 && double.IsFinite(minImpulseNms) ? minImpulseNms : 0.0);
        if (flying > 0.0)
            return Math.Abs(want - flying) <= tol ? double.NaN : want;
        return Math.Max(want, Math.Max(floorNms, 0.0));
    }

    /// <summary>
    /// ONE AXIS of the phase plane at a run (the worker's RunPhasePlane, and offline the same): <paramref name="dw"/> the rate change the phase plane asks (0: it coasts,
    /// every pulse on the axis ends), <paramref name="raw"/> the same unfloored. The way it asks has its jet set (duties, torque about the axis), the other way's pulses end;
    /// the impulse still wanted, I |raw|, is held against what the set has in flight (each thruster's torque about the axis, <paramref name="axisTorque"/>, times its time
    /// left), and fired afresh as one pulse on the set where AxisImpulse says so. True when the axis fires.
    /// </summary>
    internal static bool FireAxis(double nowS, double dw, double raw, double inertia, double minImpulseNms, ReadOnlySpan<double> axisTorque,
                                  ReadOnlySpan<double> plusDuty, double plusTorqueNm, ReadOnlySpan<double> minusDuty, double minusTorqueNm,
                                  ReadOnlySpan<double> minPulseS, ReadOnlySpan<bool> flying, Span<double> plusEnd, Span<double> minusEnd)
    {
        if (dw == 0.0 || !(inertia > 0.0) || !double.IsFinite(dw))
        {
            EndAll(plusEnd, nowS);
            EndAll(minusEnd, nowS);
            return false;
        }
        bool plus = dw > 0.0;
        EndAll(plus ? minusEnd : plusEnd, nowS);
        double setTorque = plus ? plusTorqueNm : minusTorqueNm;
        if (!(setTorque > 0.0))
            return false;
        Span<double> end = plus ? plusEnd : minusEnd;
        double sign = plus ? 1.0 : -1.0;
        double inFlight = 0.0;
        for (int i = 0; i < end.Length && i < axisTorque.Length; i++)
            inFlight += sign * axisTorque[i] * Math.Max(end[i] - nowS, 0.0);
        double fresh = AxisImpulse(true, inertia * raw, inFlight, double.IsFinite(minImpulseNms) ? minImpulseNms : 0.0, inertia * Math.Abs(dw));
        if (!double.IsNaN(fresh))
            SizeSet(nowS, fresh, setTorque, plus ? plusDuty : minusDuty, minPulseS, flying, end);
        return true;
    }

    private static void EndAll(Span<double> end, double nowS)
    {
        for (int i = 0; i < end.Length; i++)
            end[i] = Math.Min(end[i], nowS);
    }

    /// <summary>
    /// One jet set's pulses for <paramref name="impulseNms"/> from <paramref name="nowS"/>: each thruster's on-time is its <paramref name="duty"/> in the set times the
    /// impulse over the set's torque <paramref name="setTorqueNm"/>, into its end time (<paramref name="end"/>). A thruster not already firing (<paramref name="flying"/>)
    /// whose on-time is under its shortest pulse fires the nearer of none and its shortest. The on-time of the set's longest pulse, s.
    /// </summary>
    internal static double SizeSet(double nowS, double impulseNms, double setTorqueNm, ReadOnlySpan<double> duty, ReadOnlySpan<double> minPulseS,
                                   ReadOnlySpan<bool> flying, Span<double> end)
    {
        double longest = 0.0;
        double t = setTorqueNm > 0.0 && impulseNms > 0.0 && double.IsFinite(impulseNms) ? impulseNms / setTorqueNm : 0.0;
        for (int i = 0; i < end.Length; i++)
        {
            double on = i < duty.Length && duty[i] > 0.0 ? duty[i] * t : 0.0;
            double min = i < minPulseS.Length && minPulseS[i] > 0.0 ? minPulseS[i] : 0.0;
            bool already = i < flying.Length && flying[i];
            if (on > 0.0 && !already && on < min)
                on = on >= 0.5 * min ? min : 0.0;
            end[i] = nowS + on;
            longest = Math.Max(longest, on);
        }
        return longest;
    }
}
