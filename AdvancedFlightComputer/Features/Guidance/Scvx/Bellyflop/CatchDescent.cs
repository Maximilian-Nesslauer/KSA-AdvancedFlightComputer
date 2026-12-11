namespace AdvancedFlightComputer.Guidance.Scvx.Bellyflop;

/// <summary>
/// HOW BELLYFLOP COMES DOWN ON A CATCH: overhead early, then straight down, and only then the nose round to the catch's line.
///  WHY (2026-12-10, two flights of the payload ship to OLIT-1, 17:47 caught and 20:30 waved off). The nose was turned to the catch's line, about 70 deg off the approach,
///  from the take-over on, with 300 m and more still to close along the approach. Pitch, about 1.5 % of the drag sideways per degree, then worked only across it, and what
///  was left to bank, about 0.23 % per degree and half of that again with the flaps that hold it, which the belly table leaves out. Every plan landed 0 m off and fell
///  short, until at about 6 km the plan swung the nose back, overshot the aim by 50-80 m and turned round. The approach cone, 15 deg and 300 m from 12 km, let it: the
///  ship sat 235-325 m out, inside it.
///  WHICH WAY ALONG THE LINE, and what the bearing does as the nose turns: CatchFallRules.NoseHeading, BearingHeld.
/// </summary>
public static class CatchDescent
{
    /// <summary>The approach cone for a catch (BellyflopConfig.ApproachCone*): over the aim by the cone's top, not somewhere within 300 m of it. Soft, as the landing's: a craft outside it is brought in as it can be.</summary>
    public const double ConeDeg = 1.0, ConeFloorM = 25.0, ConeTopM = 16_000.0;

    /// <summary>Overhead, so the nose may turn: this near the aim over the ground, m, and no faster than this over it, m/s. What is left after the turn is the weak bank's to take out.</summary>
    public const double OverheadM = 25.0, OverheadMs = 2.0;

    /// <summary>The nose turns from this height above the site whatever is left to close, m. A craft taken over lower turns at once.</summary>
    public const double TurnByHeightM = 5_000.0;

    /// <summary>
    /// And from the turn's own time plus this long before touchdown guidance's standby starts (TOUCHDOWN FROM), s: what the turn takes to start and settle.
    /// The turn's own time is its angle, up to 180 deg, at TurnRateShare of the yaw rate.
    /// </summary>
    public const double TurnSettleS = 12.0;

    /// <summary>The share of the yaw rate a turn is counted at: the plans price each node's change (RateWeight) and spread a turn out, its last 30 deg most.</summary>
    public const double TurnRateShare = 0.6;

    /// <summary>The settings for a craft aimed at a catch.</summary>
    public static BellyflopConfig Apply(BellyflopConfig cfg)
    {
        cfg.ApproachConeDeg = ConeDeg;
        cfg.ApproachConeFloorM = ConeFloorM;
        cfg.ApproachConeTopM = ConeTopM;
        return cfg;
    }

    /// <summary>
    /// Whether the nose turns to the catch's line now: overhead, or at the latest by TurnByHeightM or the turn's time and TurnSettleS before the standby. The caller latches it, so the nose does not turn back.
    /// </summary>
    /// <param name="x">The craft from the aim point, site frame: position, then velocity (the planner's state).</param>
    /// <param name="secondsLeft">To the end of bellyflop's plan, s; NaN for none.</param>
    /// <param name="standbyS">How long before that end touchdown guidance's standby starts, s.</param>
    /// <param name="turnDeg">How far the nose has to turn, deg.</param>
    /// <param name="rateDegS">How fast bellyflop's plans turn it, deg/s.</param>
    public static bool NoseTurnDue(ReadOnlySpan<double> x, double secondsLeft, double standbyS, double turnDeg, double rateDegS)
    {
        if (x[2] <= TurnByHeightM || secondsLeft <= standbyS + TurnSettleS + Math.Abs(turnDeg) / (TurnRateShare * Math.Max(rateDegS, 0.1)))
            return true;
        return x[2] <= ConeTopM
            && x[0] * x[0] + x[1] * x[1] <= OverheadM * OverheadM
            && x[3] * x[3] + x[4] * x[4] <= OverheadMs * OverheadMs;
    }
}
