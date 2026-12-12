using System;

namespace AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// LIT AGGRESSION (2026-12-12): once the engine is lit, a price on every second of burn, so a re-solve stretches the end only when the stretch earns more than it
/// costs. Game-free, so the offline checks run it (--lit-aggression); Ksa6DofGuidance applies it at each solve's entry (ApplyLitShare).
///  THE UNIT is one second of hovering: the share of the mass a craft burns holding its own weight for a second, Alpha * g (Alpha = 1 / (Isp g0)), the same unit the
///  objective's fuel term counts in (Scvx6DofSolver.Fuel, the share of the start mass burned). Aggression 1 makes a stretched second cost a second of hover on top of
///  the propellant it burns; 0 leaves the objective as it was. In those units the knob means the same on any craft, any body and any engine, with nothing tuned.
///  ONLY LIT: before ignition the same price would push the ignition later and fight the catch's ignition search, which sizes the ignition on its own ceiling.
///  WHY (2026-12-11 night, MORNING-REPORT.md). Lit re-solves moved the end later by 2-9 s a burn (about 1.2 t), the burn time being free; a one-sided bound on the end
///  held it (LitEndBound) but as an on/off pin whose stiffness was set by its slip. This is the continuous form: the flown points were free (7.2 t, ~4 m/s through
///  the arms), a 0.5 s slip (6.7 t) and no slip (5.9 t, ~9.5 m/s, braking at 0.88-0.94 of full thrust).
/// </summary>
public static class LitTimePrice
{
    /// <summary>The aggression's range: 0 (the objective as built) to 1 (a stretched second priced a second of hover).</summary>
    public const double Max = 1.0;

    /// <summary>One second of hover in the objective's fuel units (the share of the mass burned): <paramref name="alpha"/> (kg/s per N) times |g|, m/s^2; 0 when either is not usable.</summary>
    public static double HoverSecond(double alpha, double gravity)
        => double.IsFinite(alpha) && alpha > 0.0 && double.IsFinite(gravity) && gravity > 0.0 ? alpha * gravity : 0.0;

    /// <summary>
    /// The burn time's price for a solve (Scvx6DofConfig.TimeWeight): <paramref name="built"/>, what the setup set, plus, once <paramref name="lit"/>, the
    /// <paramref name="aggression"/> (clamped to [0, Max], NaN as 0) times a second of hover.
    /// </summary>
    public static double TimeWeight(double built, bool lit, double aggression, double alpha, double gravity)
    {
        double b = double.IsFinite(built) && built > 0.0 ? built : 0.0;
        if (!lit || !double.IsFinite(aggression) || aggression <= 0.0)
            return b;
        return b + Math.Min(aggression, Max) * HoverSecond(alpha, gravity);
    }
}
