using AdvancedFlightComputer.Features.Ui.Logic;

internal static partial class Program
{
    private static void RouteTextRules()
    {
        const double Day = 86400.0;
        Check("a route without a flyby is direct", RouteText.Via([]) == "DIRECT");
        Check("two short names stand whole", RouteText.Via(["Venus", "Earth"]) == "Venus Earth", RouteText.Via(["Venus", "Earth"]));
        Check("many names are cut to their first letters", RouteText.Via(["Venus", "Earth", "Io", "Jupiter"]) == "Ven-Ear-Io-Jup", RouteText.Via(["Venus", "Earth", "Io", "Jupiter"]));
        Check("a departure ahead counts down", RouteText.When(3.0 * Day) == "IN 3d");
        Check("a departure behind says so", RouteText.When(-1.0) == RouteText.Departed);
        Check("no time has no text", RouteText.When(double.NaN).Length == 0);
        string[] row = RouteText.Row(["Venus"], Day, 100.0 * Day, 4321.4, RouteState.Refined);
        Check("a row has one cell per head", row.Length == RouteText.Heads.Length && row[0] == "Venus *" && row[2] == "100d" && row[3] == "4321 m/s", string.Join('|', row));
        Check("the strip names a flyby by its body", RouteText.Step(RouteStep.Flyby, "Venus") == "VENUS" && RouteText.Step(RouteStep.Burn, "Venus") == "BURN");
        Check("every event has a head", Enum.GetValues<RouteStep>().All(k => RouteText.Head(k, "Venus").Length > 0 && RouteText.Step(k, "Venus").Length > 0));
        Check("a part of a burn shows its sign", RouteText.Signed(12.34) == "+12.3 m/s" && RouteText.Signed(-3.0) == "-3.0 m/s" && RouteText.Signed(-0.01) == "0.0 m/s", RouteText.Signed(-0.01));
        Check("progress names the bodies between the ends", RouteText.Searching(0.42, ["Earth", "Venus", "Jupiter"], double.PositiveInfinity) == "SEARCHING 42 %  Venus", RouteText.Searching(0.42, ["Earth", "Venus", "Jupiter"], double.PositiveInfinity));
        Check("progress shows the best once there is one", RouteText.RefiningNow(2, 8, 2.0, 5000.0) == "REFINING 2 OF 8  100 %  BEST 5000 m/s", RouteText.RefiningNow(2, 8, 2.0, 5000.0));
        Check("the route being refined is marked", RouteText.Row([], Day, Day, 1.0, RouteState.Refining)[0] == "DIRECT ..." && RouteText.Row([], Day, Day, 1.0, RouteState.Found)[0] == "DIRECT");
        Check("each choice has a card", RouteText.Arrivals.Length == RouteText.ArrivalCards.Length
            && RouteText.Orders.Length == RouteText.OrderCards.Length && RouteText.Arrivals.Length == Enum.GetValues<RouteArrival>().Length);
    }
}
