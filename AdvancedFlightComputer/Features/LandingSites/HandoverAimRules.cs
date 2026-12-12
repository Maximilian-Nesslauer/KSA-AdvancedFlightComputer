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

    /// <summary>
    /// The fastest the aim point moves over the ground, m/s. 2 since 2026-12-12 (was 4): see <see cref="GapSmoothS"/>.
    /// </summary>
    public const double MaxRateMs = 2.0;

    /// <summary>
    /// Time constant of the gap's own low-pass, s (<see cref="FilterGap"/>): the aim follows where touchdown lights on the whole, not each plan.
    /// WHY (2026-12-12). The standby's coast can glide tens of metres either way for almost the same fuel, so where it lights is barely pinned down and jumps from
    /// one plan to the next: the 12:32 catch's gaps ran -52, +94, +76, -67 m in 15 s, the 12:37 one's +69, +21, -11, +46, +29, +17 m. The aim chased each at
    /// 4 m/s (-50, -33, -48, -33, -13, 0 m); bellyflop, a slow mover, drove the ship to -86 m at 660 m after the swing back to -48 and handed it over 82 m out on the
    /// tower's side, where no plan got past the tower hat.
    /// </summary>
    public const double GapSmoothS = 6.0;

    /// <summary>A smoothed gap shorter than this moves the aim not at all, and a longer one by its part past it, m: touchdown's coast makes up this much itself.</summary>
    public const double DeadbandM = 15.0;

    /// <summary>
    /// Within this of the standby plan's ignition the aim is held, s: bellyflop is handing over, and an aim that moves then only unsettles the fall.
    /// 15 since 2026-12-12 (was 8): the 12:37 catch's aim moved 48 m between 17 and 10 s before ignition, later than bellyflop could carry the ship.
    /// </summary>
    public const double FreezeBeforeIgnitionS = 15.0;

    /// <summary>
    /// A catch's aim stays at least this far out on the tower's side of the catch point, m, along the line from the aim to the catch point (CatchApproachRules.TowardCatch):
    /// touchdown moves it in or out and sideways, never over to the open side (the user, 2026-12-11: the fall 50 m out on the tower's side, facing the tower).
    /// 0 since 2026-12-12 (the user; was 20): the 100 m hat's leaning face reaches to about 5 m short of the catch axis at 123 m, so an upright hull clears it
    /// only on the axis or past it from about 150 m down to 80 m. Held 20 m out, the 11:36-11:47 catches lit 16-21 m on the tower side and had to move about
    /// 22 m sideways at floor thrust before 150 m: 10 m/s toward the open side, 27-34 m past the axis, a hard turn back and a crawl at about a hover.
    /// </summary>
    public const double CatchTowerSideMinM = 0.0;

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
        // The dead band: only the gap's part past DeadbandM moves the aim.
        double gap = Math.Sqrt(gapX * gapX + gapY * gapY);
        if (gap <= DeadbandM)
            return (offX, offY);
        gapX *= (gap - DeadbandM) / gap;
        gapY *= (gap - DeadbandM) / gap;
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
    /// The smoothed gap after <paramref name="dt"/> s, from the smoothed gap now (<paramref name="fx"/>, <paramref name="fy"/>; not finite: none yet, taken as zero, so
    /// the first plan moves the aim no more than any other) and this plan's gap, clipped to <see cref="MaxOffsetM"/>: a first-order low-pass over <see cref="GapSmoothS"/>.
    /// A gap not finite, or no time, leaves it as it is.
    /// </summary>
    public static (double X, double Y) FilterGap(double fx, double fy, double gapX, double gapY, double dt)
    {
        if (!double.IsFinite(fx) || !double.IsFinite(fy))
            (fx, fy) = (0.0, 0.0);
        if (!(dt > 0.0) || !double.IsFinite(gapX) || !double.IsFinite(gapY))
            return (fx, fy);
        double gap = Math.Sqrt(gapX * gapX + gapY * gapY);
        if (gap > MaxOffsetM)
        {
            gapX *= MaxOffsetM / gap;
            gapY *= MaxOffsetM / gap;
        }
        double share = 1.0 - Math.Exp(-dt / GapSmoothS);
        return (fx + share * (gapX - fx), fy + share * (gapY - fy));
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
