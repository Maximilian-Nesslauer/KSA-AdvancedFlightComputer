using System;

namespace AdvancedFlightComputer.Features.Guidance;

/// <summary>
/// WHEN A BOOSTER HANDED OVER AT SEPARATION MAY LIGHT ITS ENGINE, with the stage it left still near: only when, lit now, it cannot reach that stage.
///  WHY (2026-12-06). The booster coasted until the gap had opened BoostbackClearanceM (30 m), then lit for the settle and the lit flip at its lowest throttle. A Super Heavy at 40 % on 33 Raptors (about 32 MN on 500-800 t, 40-60 m/s2)
///  still pointing at the ship, which pulls away at about 11 m/s2 on six, closed 30 m in a second or two and drove into the ship's engines. A 30 m gap says nothing about a booster that out-accelerates the stage it left four times over.
///  THE RULE. Lit at litAccel (its thrust at the throttle it would light at, over its mass), the thrust axis angle off the line to the stage and turning away at turnRadS, the opening between the two goes
///  x(t) = gap + v t + 1/2 aS t^2 - a [(cos th0 - cos(th0 + w t)) / w^2 - t sin th0 / w], with aS the stage's own opening acceleration (measured while the booster coasts). It may light when x stays above marginM until the
///  thrust has turned a half turn from the stage (past a quarter turn it pushes the booster away, and the opening speed recovers). turnRadS is an assumed rate, slow on purpose: a booster that turns faster only gains room.
///  A thrust already a quarter turn or more off the stage only pushes the booster away, so it lights once the gap is above the margin. Beyond ReleaseGapM it always may.
/// Game-independent, so the console checks run it without KSA (Boostback's ApplyBoostbackActuation is the adapter).
/// </summary>
internal static class BoosterKeepClear
{
    /// <summary>The rate the thrust axis is assumed to turn away from the stage, deg/s: a heavy booster turned on its RCS and fins, slower than any lit flip.</summary>
    internal const double AssumedTurnDegS = 5.0;

    /// <summary>The gap, m, past which a booster always may light: no throttle it has closes it within any turn.</summary>
    internal const double ReleaseGapM = 5000.0;

    /// <summary>The samples of the opening over the turn.</summary>
    internal const int Samples = 96;

    /// <summary>The least opening, m, over the turn from now until the thrust points a half turn from the stage, lit now. NaN for an input that is not a number.</summary>
    internal static double LeastGapLit(double gapM, double openingMs, double litAccelMs2, double stageAccelMs2, double angleRad, double turnRadS)
    {
        if (!double.IsFinite(gapM) || !double.IsFinite(openingMs) || !double.IsFinite(litAccelMs2) || !double.IsFinite(angleRad) || !(turnRadS > 0.0))
            return double.NaN;
        double aS = double.IsFinite(stageAccelMs2) ? stageAccelMs2 : 0.0;
        double a = Math.Max(litAccelMs2, 0.0);
        double th0 = Math.Clamp(angleRad, 0.0, Math.PI);
        double tEnd = (Math.PI - th0) / turnRadS;
        double c0 = Math.Cos(th0), s0 = Math.Sin(th0), w = turnRadS;
        double least = gapM;
        for (int i = 1; i <= Samples; i++)
        {
            double t = tEnd * i / Samples;
            double x = gapM + openingMs * t + 0.5 * aS * t * t - a * ((c0 - Math.Cos(th0 + w * t)) / (w * w) - t * s0 / w);
            least = Math.Min(least, x);
        }
        return least;
    }

    /// <summary>The booster may light now: the least opening over its turn stays above marginM, or it is past ReleaseGapM.</summary>
    internal static bool MayLight(double gapM, double openingMs, double litAccelMs2, double stageAccelMs2, double angleRad, double marginM, double turnRadS = AssumedTurnDegS * Math.PI / 180.0)
    {
        if (gapM >= ReleaseGapM)
            return true;
        double least = LeastGapLit(gapM, openingMs, litAccelMs2, stageAccelMs2, angleRad, turnRadS);
        return double.IsFinite(least) && least >= marginM;
    }
}
