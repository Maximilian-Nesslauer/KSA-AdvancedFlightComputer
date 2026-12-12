namespace AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// THE LIT END BOUND (AFC_X_LIT_END_BOUND, S12, an experiment, 2026-12-12): once the engine is lit, a ONE-SIDED bound on where the burn may end, in place of S4's pin
/// (AFC_X_LIT_FIXED_TIME). Game-free, so the offline checks run it (--end-bound); Ksa6DofGuidance applies it.
///  THE ANCHOR is an absolute sim time: the end of the plan that was flying when the engine lit (the standby's or the search's plan, sized on the catch's 1 - r
///  ceiling), not the first plan solved lit on the 0.90 ceiling. Only a plan that planned that ignition (a coast before it) is an anchor: a craft whose engine lit
///  at its plan's first command (a ground landing engaged in its burn, a wave-off's climb, a burn entry guidance lit) has none, and the bound stays off.
///  The latest end allowed at t is anchor + slip + rate * (t - anchoredAt) (<see cref="AllowedEndAt"/>), so the slip may grow slowly from the anchoring (the first
///  lit re-solve, a step or two after the ignition) and a real disturbance can buy time. The burn's upper bound is that end less now and the coast, never over the
///  bound the setup built and never under the lower bound plus <see cref="MinSpanS"/> (<see cref="SigmaMax"/>). A re-solve may always end sooner: no pin, and the
///  anchor never ratchets down to a shorter plan's end.
///  It holds only while more than LateSigmaS of the allowed burn is left (<see cref="Holds"/>); the last of it flies free.
///  LET GO, AND RE-ANCHORED ON THE NEXT PLAN PUBLISHED, when:
///   - the landing target moves (<see cref="TargetMoved(double, double, double, double, double)"/>: the site itself across the ground, LAND AT, a divert, a catch
///     point that moved, or the end within the site frame, a cradle's re-centre): the new target's first plan's end is the new anchor;
///   - <see cref="RefusalsToReanchor"/> bounded re-solves are refused in a row, or the flight restarts the solve (the circuit breaker, drift): the next re-solve is
///     free, and the plan it publishes re-anchors the bound (<see cref="RefusalAnchor"/>: never so that the end allowed then comes earlier).
///  WHY (2026-12-11 night, fixed-end-audit.md verdict). Stopping the lit end's growth saved about 18 % of the catch burn's propellant (S4 and EndGrowthCapS=1), but S4
///  latched the end of the first, unconverged 0.90-ceiling plan, spent the catch-up reserve on it, and its only way out (two pinned refusals) never fired; the cap
///  was anchored on a ratchet from the hand-over and lost a flight when the ignition moved later.
/// </summary>
public static class LitEndBound
{
    /// <summary>The landing target moving more than this across the ground, m, is a new target: the bound re-anchors on its first plan.</summary>
    public const double TargetMoveM = 1.0;

    /// <summary>Bounded re-solves refused in a row that re-anchor the bound on the published plan.</summary>
    public const int RefusalsToReanchor = 2;

    /// <summary>The least the burn's upper bound sits over its lower bound, s, as NO LATER TOUCHDOWN keeps it (Ksa6DofGuidance.KeepEndNoLater).</summary>
    public const double MinSpanS = 1e-3;

    /// <summary>
    /// The latest end allowed at <paramref name="simNow"/>, sim time: <paramref name="anchorAt"/> plus <paramref name="slipS"/> plus <paramref name="slipRate"/> s
    /// for each second since <paramref name="anchoredAt"/> (none before it). Negative or not finite slips count as zero; NaN for an anchor that is not finite.
    /// </summary>
    public static double AllowedEndAt(double anchorAt, double anchoredAt, double slipS, double slipRate, double simNow)
    {
        if (!double.IsFinite(anchorAt))
            return double.NaN;
        double slip = double.IsFinite(slipS) && slipS > 0.0 ? slipS : 0.0;
        double rate = double.IsFinite(slipRate) && slipRate > 0.0 ? slipRate : 0.0;
        double since = double.IsFinite(anchoredAt) && double.IsFinite(simNow) ? Math.Max(simNow - anchoredAt, 0.0) : 0.0;
        return anchorAt + slip + rate * since;
    }

    /// <summary>Whether the bound holds at <paramref name="simNow"/> with <paramref name="coast"/> s still to coast: more than <paramref name="lateS"/> of the allowed burn left.</summary>
    public static bool Holds(double allowedEndAt, double simNow, double coast, double lateS)
        => double.IsFinite(allowedEndAt) && double.IsFinite(simNow) && allowedEndAt - simNow - Math.Max(coast, 0.0) > lateS;

    /// <summary>
    /// The burn's upper bound, s: <paramref name="sigmaMax"/> (the setup's, or NO LATER TOUCHDOWN's under it) lowered to end by <paramref name="allowedEndAt"/>, and
    /// never under <paramref name="sigmaMin"/> + <see cref="MinSpanS"/>. <paramref name="sigmaMax"/> as it is for an end that is not finite.
    /// </summary>
    public static double SigmaMax(double sigmaMax, double sigmaMin, double allowedEndAt, double simNow, double coast)
    {
        if (!double.IsFinite(allowedEndAt) || !double.IsFinite(simNow))
            return sigmaMax;
        double most = allowedEndAt - simNow - Math.Max(coast, 0.0);
        return Math.Max(Math.Min(sigmaMax, most), sigmaMin + MinSpanS);
    }

    /// <summary>
    /// The anchor after the bound was let go for <see cref="RefusalsToReanchor"/> bounded re-solves refused in a row or a restart, sim time, its slip counted from
    /// now: the end of the plan the free re-solve published, <paramref name="publishedEndAt"/>, but never so low that the end allowed now under the old anchor
    /// (<paramref name="allowedEndAt"/>) comes earlier: refusals say the bound may be too tight, never that it is too loose. The free plan buys what it asked for
    /// (its end) plus <paramref name="slipS"/>.
    /// </summary>
    public static double RefusalAnchor(double publishedEndAt, double allowedEndAt, double slipS)
    {
        double slip = double.IsFinite(slipS) && slipS > 0.0 ? slipS : 0.0;
        if (!double.IsFinite(publishedEndAt))
            return allowedEndAt - slip;
        return double.IsFinite(allowedEndAt) ? Math.Max(publishedEndAt, allowedEndAt - slip) : publishedEndAt;
    }

    /// <summary>Whether the landing target at (<paramref name="x"/>, <paramref name="y"/>) has moved off the anchor's (<paramref name="anchorX"/>, <paramref name="anchorY"/>), site frame, m, by more than <see cref="TargetMoveM"/>. False where either is not finite.</summary>
    public static bool TargetMoved(double anchorX, double anchorY, double x, double y) => TargetMoved(0.0, anchorX, anchorY, x, y);

    /// <summary>
    /// How far the landing target has moved off the anchor's, m: the larger of the site's own move across the ground (<paramref name="siteMovedM"/>) and the end's
    /// move within the site frame (from (<paramref name="anchorX"/>, <paramref name="anchorY"/>) to (<paramref name="x"/>, <paramref name="y"/>)). Parts not finite
    /// count as no move.
    ///  BOTH, because a retarget moves the frame, not the end in it (2026-12-12 S12 review, A): LAND AT, TARGETS SET, a divert and a catch point that moved all set
    ///  the site, the frame is built from it every step, and every touchdown end stays at (0, 0) in it; only a cradle's re-centre moves the end within the frame.
    /// </summary>
    public static double TargetMovedM(double siteMovedM, double anchorX, double anchorY, double x, double y)
    {
        double site = double.IsFinite(siteMovedM) ? Math.Abs(siteMovedM) : 0.0;
        if (!double.IsFinite(anchorX) || !double.IsFinite(anchorY) || !double.IsFinite(x) || !double.IsFinite(y))
            return site;
        double dx = x - anchorX, dy = y - anchorY;
        return Math.Max(site, Math.Sqrt(dx * dx + dy * dy));
    }

    /// <summary>Whether the landing target has moved more than <see cref="TargetMoveM"/> off the anchor's (<see cref="TargetMovedM"/>): a new target.</summary>
    public static bool TargetMoved(double siteMovedM, double anchorX, double anchorY, double x, double y)
        => TargetMovedM(siteMovedM, anchorX, anchorY, x, y) > TargetMoveM;
}
