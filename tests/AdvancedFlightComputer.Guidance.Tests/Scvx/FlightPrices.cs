using System.Globalization;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// THE PROPELLANT PRICE AND THE PLAN-CHANGE PRICE AS FLIGHT SETS THEM (Ksa6DofSetup.TryBuild, 2026-11-29), for the checks that mirror a flight's problem: the fuel
/// weight from the engine's Isp (Scvx6DofConfig.FuelWeightFor), and on a plan with a coast the plan-change price on the
/// ignition (Scvx6DofConfig.IgnitionChangeWeightFor) at the problem's own metre of miss.
/// Knobs, for the A/B: --fuel-weight w (a fixed weight; 1 is the pricing before 2026-11-29), --fuel-price p (per m/s of burn, in place of
/// Scvx6DofConfig.PropellantPricePerMs), --ign-change-m m (the plan-change price as metres of miss for a move of the whole time to go; 0 for none).
/// </summary>
internal static class FlightPrices
{
    private static string? Text(string name)
    {
        string[] args = Environment.GetCommandLineArgs();
        int at = Array.IndexOf(args, name);
        return at >= 0 && at + 1 < args.Length ? args[at + 1] : null;
    }

    private static double Arg(string name, double fallback)
        => Text(name) is { } t ? double.Parse(t, CultureInfo.InvariantCulture) : fallback;

    /// <summary>The fuel weight flight gives an engine of <paramref name="ispS"/> s, or the --fuel-weight / --fuel-price knob's.</summary>
    public static double FuelWeight(double ispS)
    {
        if (Text("--fuel-weight") != null)
            return Arg("--fuel-weight", 1.0);
        double price = Arg("--fuel-price", Scvx6DofConfig.PropellantPricePerMs);
        return Scvx6DofConfig.FuelWeightFor(ispS) * price / Scvx6DofConfig.PropellantPricePerMs;
    }

    /// <summary>The plan-change price flight gives a plan priced <paramref name="missPerM"/> a metre of miss, or the --ign-change-m knob's.</summary>
    public static double IgnitionChangeWeight(double missPerM)
        => Scvx6DofConfig.IgnitionChangeWeightFor(missPerM, Arg("--ign-change-m", Scvx6DofConfig.IgnitionChangeMissM));

    /// <summary>
    /// Flight's two prices on <paramref name="cfg"/>, built for an engine of <paramref name="ispS"/> s: the fuel weight, and the plan-change price on a plan with a
    /// coast. (A check that sizes the coast's rate price as Ksa6DofSetup does scales it by <see cref="FuelWeight"/> itself: it is fixed at the build.) <paramref name="asFlownBefore"/>: the pricing before
    /// 2026-11-29 (a weight of 1, no plan-change price), as a replay of an older flight flew it. Before the solver is built.
    /// </summary>
    public static Scvx6DofConfig Apply(Scvx6DofConfig cfg, double ispS, bool asFlownBefore = false)
    {
        double w = asFlownBefore ? 1.0 : FuelWeight(ispS);
        cfg.FuelWeight = w;
        cfg.IgnitionChangeWeight = !asFlownBefore && cfg.HasCoast ? IgnitionChangeWeight(cfg.TerminalMissWeight / cfg.TerminalMissPriceScale) : 0.0;
        return cfg;
    }

    /// <summary>The line each check prints of the prices it ran.</summary>
    public static string Describe(double ispS)
        => string.Create(CultureInfo.InvariantCulture,
            $"propellant: fuel weight {FuelWeight(ispS):G4} at Isp {ispS:F0} s ({FuelWeight(ispS) / (ispS * 9.80665):G3} a m/s of burn); plan change: {Arg("--ign-change-m", Scvx6DofConfig.IgnitionChangeMissM):G3} m of miss for a move of the whole time to ignition");
}
