namespace AdvancedFlightComputer.Features.LandingSites;

/// <summary>
/// BELLYFLOP AIMS WHERE TOUCHDOWN LIGHTS (BELLYFLOP FOLLOWS TOUCHDOWN): once touchdown guidance's standby has a plan, a ground landing's bellyflop moves its aim
/// point toward where that plan lights the engines, so the two plans agree on where the flip starts. A catch's too, kept on the tower's side
/// (<see cref="KeepTowerSide"/>). Game-free, so the offline checks run it.
///  The aim is held as bellyflop's offset (CatchApproachRules.BellyflopAimOffset: THE AIM POINT IS THE SITE LESS THE OFFSET). Each step compares the standby plan's
///  ignition point with where bellyflop's own plan has the craft at that moment; the gap is what touchdown wants that bellyflop is not giving it, and the aim moves
///  to close it: smoothed over <see cref="SmoothS"/>, at most <see cref="MaxRateMs"/> over the ground, never more than <see cref="MaxOffsetM"/> from the site.
///  At a fixed point bellyflop's path passes through the place touchdown lights, whatever the reason touchdown wants it there (the flip's throw, the approach, the
///  coast's glide). Where the two models disagree about the coast for good, the aim walks no further than the cap, and touchdown still plans from wherever the craft is.
///  WHY (2026-12-11). Bellyflop aimed BELLYFLOP AIM SHORT (50 m) short of the pad along its approach, a constant; touchdown planned its coast and burn from wherever
///  that left the craft and had no say in it. The payload ship's 21:15 landing lit at 317 m and put its flip in the last 3 s.
/// </summary>
public static class HandoverAimRules
{
    /// <summary>The farthest the aim moves from the site, m.</summary>
    public const double MaxOffsetM = 100.0;

    /// <summary>Time constant the aim closes the gap with, s.</summary>
    public const double SmoothS = 4.0;

    /// <summary>The fastest the aim point moves over the ground, m/s.</summary>
    public const double MaxRateMs = 4.0;

    /// <summary>Within this of the standby plan's ignition the aim is held, s: bellyflop is handing over, and an aim that moves then only unsettles the fall.</summary>
    public const double FreezeBeforeIgnitionS = 8.0;

    /// <summary>
    /// A catch's aim stays at least this far out on the tower's side of the catch point, m, along the line from the aim to the catch point (CatchApproachRules.TowardCatch):
    /// touchdown moves it in or out and sideways, never over to the open side (the user, 2026-12-11: the fall 50 m out on the tower's side, facing the tower).
    /// </summary>
    public const double CatchTowerSideMinM = 20.0;

    /// <summary>A standby plan older than this does not move the aim, s.</summary>
    public const double PlanStaleS = 3.0;

    /// <summary>
    /// The offset after one step of <paramref name="dt"/> s, from the offset now (<paramref name="offX"/>, <paramref name="offY"/>) and the gap
    /// (<paramref name="gapX"/>, <paramref name="gapY"/>): the standby plan's ignition point less bellyflop's place at that time, site frame, m. The aim point is the
    /// site less the offset, so the aim moving by the gap is the offset moving by minus it. Anything not finite, or no time, leaves the offset as it is.
    /// </summary>
    public static (double X, double Y) Step(double offX, double offY, double gapX, double gapY, double dt)
    {
        if (!(dt > 0.0) || !double.IsFinite(offX) || !double.IsFinite(offY) || !double.IsFinite(gapX) || !double.IsFinite(gapY))
            return (offX, offY);
        double share = 1.0 - Math.Exp(-dt / SmoothS);
        double sx = -share * gapX, sy = -share * gapY;
        double step = Math.Sqrt(sx * sx + sy * sy), most = MaxRateMs * dt;
        if (step > most)
        {
            sx *= most / step;
            sy *= most / step;
        }
        double nx = offX + sx, ny = offY + sy;
        double r = Math.Sqrt(nx * nx + ny * ny);
        if (r > MaxOffsetM)
        {
            nx *= MaxOffsetM / r;
            ny *= MaxOffsetM / r;
        }
        return (nx, ny);
    }

    /// <summary>
    /// The offset kept on a catch's tower side: its part along <paramref name="towardX"/>, <paramref name="towardY"/> (unit, from the aim to the catch point) raised to
    /// <paramref name="minAlongM"/> where it falls short, the part across it left as it is. The aim point is the site less the offset, so a positive part along is the tower's side.
    /// </summary>
    public static (double X, double Y) KeepTowerSide(double offX, double offY, double towardX, double towardY, double minAlongM)
    {
        if (!double.IsFinite(towardX) || !double.IsFinite(towardY))
            return (offX, offY);
        double along = offX * towardX + offY * towardY;
        if (along >= minAlongM)
            return (offX, offY);
        return (offX + (minAlongM - along) * towardX, offY + (minAlongM - along) * towardY);
    }

    /// <summary>
    /// True when a standby plan may move the aim: fresh (solved within <see cref="PlanStaleS"/>) and its ignition still more than
    /// <see cref="FreezeBeforeIgnitionS"/> away.
    /// </summary>
    public static bool PlanMovesAim(double planAgeS, double toIgnitionS)
        => planAgeS >= 0.0 && planAgeS <= PlanStaleS && toIgnitionS > FreezeBeforeIgnitionS;
}
