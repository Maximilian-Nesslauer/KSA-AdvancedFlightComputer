namespace AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// A CATCH'S TORQUE LIMIT (2026-11-30, the user's): a catch's plan may use only a share of the craft's turning torque, so the flip it plans is one the
/// craft can follow with the attitude feedback's help. Catches only (Ksa6DofSetup.TryBuild with a corridor layout): ground landings, boosters and landers plan as before.
///  WHY (the 12:15 and 12:17 catches). With the landing's 20 % torque margin (PlanTorqueShare 0.8) the plans flipped at the 40 % throttle floor at up to 20-23 deg/s,
///  about 11 deg/s^2 - the gimbal's whole authority at floor thrust (about 1 MN x sin 15 deg x ~20 m on 2.5e7 kg m^2, ~12 deg/s^2). The flown flip lagged its plan
///  by 1-4 deg (12:17) to 10-16 deg (12:15), about 0.2-0.7 s at those rates: the feedback's 20 % had too little to take a lag out while the plan used the rest.
///  THE RULE. (1) The plan's torque share - the gimbal cone in torque, the gimbals' roll, the RCS and the fins - is at most TorqueShare (0.6), so the feedback has 40 %,
///  twice the landing's and two thirds of what the plan itself uses (it had a quarter); the plan's angular acceleration at floor thrust falls to about 8 deg/s^2.
///  (2) The gimbal's slew limit (GimbalSlewPerS) is always on: in full deflections a second of the cone, it scales with the cone, so the plan slews at the same
///  0.6 of the hardware's degrees a second. No turn-rate cap of its own (the user's, 2026-11-30: limit the torque, not the turning): the rate limit stays
///  SixDofRateMaxDegS, as for a landing. A smaller torque costs a longer flip, so the plan lights earlier; the feasibility-first ignition search finds that ignition.
/// </summary>
public static class CatchTurnAuthority
{
    /// <summary>The largest share of the craft's turning torque a catch's plan may use; the attitude feedback keeps the rest.</summary>
    public const double TorqueShare = 0.6;

    /// <summary>A catch's plan torque share: the landing's <paramref name="share"/>, never over TorqueShare.</summary>
    public static double PlanTorqueShare(double share) => Math.Min(double.IsFinite(share) ? share : TorqueShare, TorqueShare);
}
