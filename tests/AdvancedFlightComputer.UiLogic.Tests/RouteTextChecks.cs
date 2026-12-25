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
        string[] row = RouteText.Row(["Venus"], Day, 100.0 * Day, 4321.4, refined: true);
        Check("a row has one cell per head", row.Length == RouteText.Heads.Length && row[0] == "Venus *" && row[2] == "100d" && row[3] == "4321 m/s", string.Join('|', row));
        Check("a flyby without a burn shows none", RouteText.Flyby(Day, 250e3, 0.2) == "IN 1d  ALT 250.0 km", RouteText.Flyby(Day, 250e3, 0.2));
        Check("a flyby with a burn shows it", RouteText.Flyby(Day, 250e3, 12.0).EndsWith("DV 12 m/s", StringComparison.Ordinal));
        Check("an arrival without capture shows the speed", RouteText.Arrive(Day, 0.0, 900.0, capture: false).EndsWith("SPEED 900 m/s", StringComparison.Ordinal));
        Check("progress names the bodies between the ends", RouteText.Running(false, 0.42, ["Earth", "Venus", "Jupiter"], double.PositiveInfinity) == "SEARCHING 42 %  Venus", RouteText.Running(false, 0.42, ["Earth", "Venus", "Jupiter"], double.PositiveInfinity));
        Check("progress shows the best once there is one", RouteText.Running(true, 2.0, [], 5000.0) == "REFINING 100 %  BEST 5000 m/s");
        Check("each choice has a card", RouteText.Views.Length == RouteText.ViewCards.Length && RouteText.Arrivals.Length == RouteText.ArrivalCards.Length
            && RouteText.Orders.Length == RouteText.OrderCards.Length && RouteText.Arrivals.Length == Enum.GetValues<RouteArrival>().Length);
    }
}
