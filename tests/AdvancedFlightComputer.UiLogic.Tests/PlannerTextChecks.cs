using AdvancedFlightComputer.Features.Ui.Logic;

internal static partial class Program
{
    private static void PlannerTextRules()
    {
        Check("the strip starts with the plan", PlannerText.Page(0, "") == "PLAN");
        Check("events and legs take turns in the strip", PlannerText.Page(1, "Earth") == "E1 EARTH" && PlannerText.Page(2, "") == "LEG 1" && PlannerText.Page(3, "Mars") == "E2 MARS", PlannerText.Page(3, "Mars"));
        Check("a solar time has hours and minutes", PlannerText.Hour(9.5) == "09:30" && PlannerText.Hour(23.9999) == "00:00", PlannerText.Hour(23.9999));
        Check("a capture of a craft is a rendezvous", PlannerText.Goal("CAPTURE", craft: true) == "RENDEZVOUS" && PlannerText.Goal("CAPTURE", craft: false) == "CAPTURE");
        Check("a change shows its sign", PlannerText.Signed(3.0, "F0", " m/s") == "+3 m/s" && PlannerText.Signed(-3.0, "F0", " m/s") == "-3 m/s");
        Check("far distances are in AU", PlannerText.Far(149597870.7) == "1.000 AU" && PlannerText.Far(1000.0) == "1000 km", PlannerText.Far(149597870.7));
        Check("a short stay names the days it needs", PlannerText.StayShort("BRAKING", 12.2).EndsWith("SET MIN STAY 13 D.", StringComparison.Ordinal), PlannerText.StayShort("BRAKING", 12.2));
        Check("each planner choice has a card", PlannerText.Views.Length == PlannerText.ViewCards.Length && PlannerText.Sequences.Length == PlannerText.SequenceCards.Length && PlannerText.Aims.Length == PlannerText.AimCards.Length
            && PlannerText.LiftOffs.Length == PlannerText.LiftOffCards.Length && PlannerText.Lights.Length == PlannerText.LightCards.Length);
    }
}
