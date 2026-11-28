namespace AdvancedFlightComputer.Features.Ui.Logic;

/// <summary>
/// LandingSiteFile.cs is linked here for its TOML line reading, which the catch point parser (CatchPointFile.cs, --catch-replay) shares; its reach helper asks the
/// LAND page's rule, which lives in the UI's logic with the rest of that page. No solver check asks it, so this stands in for it rather than linking the UI's logic.
/// </summary>
internal static class FormRules
{
    public static bool SiteOutOfReach(double siteM, double impactS, double surfaceSpeedMs)
        => throw new NotSupportedException("The LAND page's reach rule is not part of the solver checks.");
}
