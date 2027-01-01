using AdvancedFlightComputer.Features.Ui.Logic;

internal static partial class Program
{
    private static void PlannerTextRules()
    {
        var one = StageLayout.Place(new[] { 100f, 60f, 100f }, 400f, 50f, 4f, centred: true);
        Check("stages that fit take one row as wide as they are", one.Width == 260f && one.Height == 50f && one.At[2] == (160f, 0f), $"{one.Width} x {one.Height}");
        var two = StageLayout.Place(new[] { 100f, 60f, 100f }, 200f, 50f, 4f, centred: true);
        Check("stages without room wrap, and a short row is centred", two.Width == 160f && two.Height == 104f && two.At[2] == (30f, 54f), $"{two.Width} x {two.Height}, {two.At[2]}");
        Check("a menu without stages takes no room", StageLayout.Place(Array.Empty<float>(), 200f, 50f, 4f, centred: true) is { Width: 0f, Height: 0f });
        Check("the strip starts with the plan", PlannerText.Page(0, "") == "PLAN");
        Check("events and legs take turns in the strip", PlannerText.Page(1, "Earth") == "E1 EARTH" && PlannerText.Page(2, "") == "LEG 1" && PlannerText.Page(3, "Mars") == "E2 MARS", PlannerText.Page(3, "Mars"));
        Check("a solar time has hours and minutes", PlannerText.Hour(9.5) == "09:30" && PlannerText.Hour(23.9999) == "00:00", PlannerText.Hour(23.9999));
        Check("the event bar says how: by air, and by an orbit before a landing", PlannerText.Kind("ORBIT", air: true, viaOrbit: false) == "ORBIT BY AIR" && PlannerText.Kind("LAND", air: false, viaOrbit: true) == "LAND VIA ORBIT" && PlannerText.Kind("LAND", air: true, viaOrbit: false) == "LAND" && PlannerText.Kind("FLYBY", air: false, viaOrbit: false) == "FLYBY");
        Check("a change shows its sign", PlannerText.Signed(3.0, "F0", " m/s") == "+3 m/s" && PlannerText.Signed(-3.0, "F0", " m/s") == "-3 m/s");
        Check("a broken limit gives the value and the limit", PlannerText.OffLimit("PE ALT", 212.5, 300.0, "km") == "PE ALT 212.5 KM. LIMIT 300." && PlannerText.OffDate("ARRIVE", 3.24) == "ARRIVE 3.2 D AFTER THE LIMIT."
            && PlannerText.OffDate("DEPART", -2.0) == "DEPART 2 D BEFORE THE LIMIT.", PlannerText.OffLimit("PE ALT", 212.5, 300.0, "km"));
        Check("a moon in the way has its name and how long before the event", PlannerText.OtherMoon("Rhea", 12.34) == "ENTERS SOI OF RHEA 12.3 D BEFORE THIS EVENT. MOVE DATES OR ADD THE MOON.", PlannerText.OtherMoon("Rhea", 12.34));
        Check("far distances are in AU", PlannerText.Far(149597870.7) == "1.000 AU" && PlannerText.Far(1000.0) == "1000 km", PlannerText.Far(149597870.7));
        Check("burns on legs give their count and cost", PlannerText.Burns(2, 312.4) == "2, 312 m/s" && PlannerText.Burns(0, 0.0) == "", PlannerText.Burns(2, 312.4));
        Check("the entry angles have cards, and a window its unit", PlannerText.EntryAngles.Length == PlannerText.EntryAngleCards.Length && PlannerText.Window(4.65, 5.35) is "4.7 - 5.4 deg" or "4.6 - 5.3 deg" or "4.7 - 5.3 deg" or "4.6 - 5.4 deg");
        Check("a burn has a name and a verb", PlannerText.BurnVerb("DeepSpace") == "CREATE DEEP SPACE BURN" && PlannerText.BurnName("Capture", "Mars") == "CAPTURE AT MARS" && PlannerText.BurnName("Correction", "Mars") == "CORRECTION TO MARS");
        Check("a burn beside a craft says what it matches", PlannerText.BurnName("Match", "Station") == "MATCH VELOCITY WITH STATION" && PlannerText.BurnVerb("Match") == "CREATE MATCH VELOCITY");
        string[] shown = new[] { "NotFlown", "Flown", "Changed", "Other", "OtherCraft" }.Select(state => PlannerText.Shown(state, state == "OtherCraft" ? "Beta" : "Alpha", false)).ToArray();
        Check("each state of the plan on the page has words of its own", shown.Distinct().Count() == shown.Length && shown[0] == "NOT FLOWN" && shown[1] == "FLOWN BY ALPHA" && shown[4] == "FLOWN BY BETA", string.Join(" | ", shown));
        Check("only a plan flown as it is says flown first", shown.Count(t => t.StartsWith("FLOWN BY", StringComparison.Ordinal)) == 2 && PlannerText.Shown("Flown", "Alpha", true) == "FLOWN BY ALPHA. COMPLETE");
        Check("an event behind the craft says why it stays", PlannerText.EventFlown(2) == "E2 IS FLOWN. NOT CHANGED.");
        Check("the page says which plan the craft flies", PlannerText.Flies(true, 2, 3) == "HELD PLAN, LEG 2/3" && PlannerText.Flies(false, 1, 1) == "PLAN SHOWN, LEG 1/1");
        Check("a plan solved again says what changed", PlannerText.Rest(-61.4, 12.34) == "-61 m/s, END +12.3 d" && PlannerText.Rest(-61.4, -0.01) == "-61 m/s, END +0 d" && PlannerText.Rest(null, -3.0) == "NO WAY ON BEFORE, END -3.0 d", PlannerText.Rest(-61.4, 12.34));
        Check("a short stay names the days it needs", PlannerText.StayShort("BRAKING", 12.2).EndsWith("SET MIN STAY 13 D.", StringComparison.Ordinal), PlannerText.StayShort("BRAKING", 12.2));
        Check("a limit has its price and a tip", PlannerText.Price(339.7) == "+340 m/s" && PlannerText.Price(0.2) == "0 m/s" && PlannerText.LimitTip("Lan").Length > 0);
        Check("a trim is named at its body", PlannerText.BurnName("Trim", "Mars") == "ORBIT TRIM AT MARS", PlannerText.BurnName("Trim", "Mars"));
        Check("a burn is over its plan only when it costs clearly more", PlannerText.Missed(4600.0, 4000.0) && !PlannerText.Missed(4300.0, 4000.0) && !PlannerText.Missed(90.0, 10.0) && !PlannerText.Missed(500.0, 0.0));
        Check("a missed departure names the way on", PlannerText.MissedDeparture(500.0, true).EndsWith("RE-SOLVE.", StringComparison.Ordinal) && PlannerText.MissedDeparture(500.0, false).EndsWith("PLAN FROM CRAFT.", StringComparison.Ordinal));
        Check("a later burn over its plan names the burn, and the way on only where there is one", PlannerText.OverPlan("DeepSpace", 336.0, true) == "DEEP SPACE BURN OVER PLAN. PLANNED 336 M/S. USE PLAN FROM CRAFT." && PlannerText.OverPlan("Flyby", 850.0, false) == "FLYBY BURN OVER PLAN. PLANNED 850 M/S.",
            PlannerText.OverPlan("DeepSpace", 336.0, true));
        Check("notes name what went with an edit", PlannerText.ArriveDropped("", new[] { "E3 IO" }) == "ARRIVE DROPPED: E3 IO" && PlannerText.ArriveDropped("X", Array.Empty<string>()) == "X" && PlannerText.AlsoDeleted("MARS", new[] { "EARTH" }) == "MARS DELETED, WITH EARTH" && PlannerText.AlsoDeleted("MARS", Array.Empty<string>()) == "");
        Check("an arrival says how late it is", PlannerText.Arrival("X", 3600.0) == "X" && PlannerText.Arrival("X", 864000.0).EndsWith(" LATE", StringComparison.Ordinal) && PlannerText.Arrival("X", -864000.0).EndsWith(" EARLY", StringComparison.Ordinal), PlannerText.Arrival("X", 864000.0));
        Check("a wait says how long to warp", PlannerText.Wait("COAST", "IN 3 d") == "COAST. WARP, IN 3 d" && PlannerText.Wait("COAST", "NOW") == "COAST");
        Check("an earlier departure says how much sooner and what it adds", PlannerText.Sooner(792.6, -120.2, 285.4) == "DEPART 793 d SOONER, ARRIVE 120 d SOONER, +285 m/s", PlannerText.Sooner(792.6, -120.2, 285.4));
        Check("an earlier departure that arrives later says so", PlannerText.Sooner(348.0, 654.0, 62.0) == "DEPART 348 d SOONER, ARRIVE 654 d LATER, +62 m/s", PlannerText.Sooner(348.0, 654.0, 62.0));
        Check("a warning about the air comes before the assumed craft", PlannerText.AirStatus("THIN WINDOW", true) == "THIN WINDOW" && PlannerText.AirStatus("", true) == PlannerText.AssumedWord && PlannerText.AirStatus("", false) == "GO");
        Check("a plan without a window for the air says so", PlannerText.NoEntry.StartsWith("NO ENTRY WINDOW", StringComparison.Ordinal) && PlannerText.NoEntryClashing.StartsWith("NO ENTRY WINDOW", StringComparison.Ordinal));
        Check("drag passes say why they are off before a moon", PlannerText.NoDrag("TITAN").Contains("TITAN") && PlannerText.DragOff("SATURN", "TITAN") == "DRAG PASSES OFF AT SATURN: THEY SAVE NOTHING BEFORE TITAN");
        Check("heating has its limit beside it", PlannerText.Heat(1473.4) == "1473 kW/m2" && PlannerText.HeatHigh(1473.4, 440.0) == "HEATING 1473 KW/M2, MAX 440.", PlannerText.HeatHigh(1473.4, 440.0));
        Check("a saving names the event, or the moon and the event after it", PlannerText.AirAt("E2 SATURN", "Saturn", "") == "E2 SATURN" && PlannerText.AirAt("E3 TITAN", "Titan", "E3") == "TITAN BEFORE E3", PlannerText.AirAt("E3 TITAN", "Titan", "E3"));
        Check("a moon with air is not said to have none where a landing can't go straight in", PlannerText.NoDirectLanding("Titan", fromOrbit: true, air: true) == "TITAN TURNS TOO SLOWLY TO PICK THE SITE BY THE ARRIVAL TIME."
            && PlannerText.NoDirectLanding("Moon", fromOrbit: true, air: false) == "NO AIR TO SLOW DOWN IN AT MOON." && PlannerText.NoDirectLanding("Mars", fromOrbit: false, air: true) == "", PlannerText.NoDirectLanding("Titan", fromOrbit: true, air: true));
        string[] words = { "OUT OF REACH", "ENTRY V HIGH", "OUT OF PLANE", "LATE LAUNCH", "THIN WINDOW", "INC MISSED", "HEAT HIGH", "BALLISTIC", "OFF LIMIT", PlannerText.AssumedWord };
        double[] waits = { -5.0, 0.0, 59.0, 3599.0, 86399.0, 9.0 * 86400.0 + 82800.0, 8888.0 * 86400.0 + 82800.0 };
        PlannerText.StageRoom room = PlannerText.EventRoom("FLYBY");
        Check("a box of the stage bar has room for every time and word, so its width stays", words.All(w => (w + "  " + Fmt.DvWhole(8888.0)).Length <= room.Status.Length)
            && waits.All(t => ("FLYBY  " + RouteText.When(t)).Length <= room.Detail.Length && Fmt.Time(Math.Abs(t)).Length <= PlannerText.LegRoom.Detail.Length)
            && ("BURN " + Fmt.DvWhole(8888.0)).Length <= PlannerText.LegRoom.Status.Length && Fmt.DvWhole(88888.0).Length <= PlannerText.PlanRoom.Status.Length);
        Check("each planner choice has a card", PlannerText.Views.Length == PlannerText.ViewCards.Length && PlannerText.Sequences.Length == PlannerText.SequenceCards.Length && PlannerText.Aims.Length == PlannerText.AimCards.Length
            && PlannerText.LiftOffs.Length == PlannerText.LiftOffCards.Length && PlannerText.Lights.Length == PlannerText.LightCards.Length);
    }
}
