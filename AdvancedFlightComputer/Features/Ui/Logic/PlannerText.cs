namespace AdvancedFlightComputer.Features.Ui.Logic;

/// <summary>The words of the MISSION view of TRANSFER, as pure rules so they can be tested.</summary>
internal static class PlannerText
{
    public static readonly string[] Views = { "DIRECT", "MISSION" };
    public static readonly string[] ViewCards = { "One transfer burn, from the porkchop.", "A sequence of events: flybys, captures, landings, rendezvous. The burns are created one at a time." };
    public static readonly string[] Sequences = { "SEQUENCE", "SEARCH" };
    public static readonly string[] SequenceCards = { "Events picked by hand.", "Searches the order of flybys to one destination. A click on a route puts it in the plan." };

    /// <summary>In the order of EventKind of the planner engine, which this layer does not see.</summary>
    public static readonly string[] Kinds = { "FLYBY", "ORBIT", "LAND", "RENDEZVOUS", "SOI ENTRY", "SOI EXIT" };
    /// <summary>How the craft crosses the sphere of influence of a planet to a moon or from one.</summary>
    public static readonly string[] Vias = { "BEST", "DIRECT", "ORBIT" };
    public static readonly string[] ViaCards =
    {
        "The cheaper of DIRECT and ORBIT.",
        "Straight to the next event. No burn here.",
        "A burn into an orbit here first. The solver picks its apoapsis and plane.",
    };
    public static readonly string[] LandVias = { "DIRECT", "ORBIT" };
    public static readonly string[] LandViaCards = { "Straight into the air from the approach.", "A burn into an orbit first, then a deorbit burn on a pass over the site." };

    /// <summary>Why a landing can't go straight in, or empty. A body can have air and still turn too slowly to pick the site by the arrival time, as every moon does.</summary>
    public static string NoDirectLanding(string body, bool fromOrbit, bool air)
        => !fromOrbit ? "" : air ? body.ToUpperInvariant() + " TURNS TOO SLOWLY TO PICK THE SITE BY THE ARRIVAL TIME." : "NO AIR TO SLOW DOWN IN AT " + body.ToUpperInvariant() + ".";
    public static readonly string[] Aps = { "SOLVED", "SET" };
    public static readonly string[] ApCards = { "The solver picks the apoapsis and the plane for the way on.", "The orbit as entered." };
    public static readonly string[] OffOn = { "OFF", "ON" };
    public static readonly string[] DragCards = { "The orbit stays as it is after the arrival.", "Passes through the air lower the orbit to FINAL AP." };
    public const string AssistTip = "A pass of a moon on the way in takes speed off, so the capture burn is smaller. It goes through the air of a moon that has some.";
    public const string None = "NONE";
    public static readonly string[] AssistHeads = { "ASSIST", "TOTAL DV", "SAVES" };
    public const string AssistTableTip = "The whole plan with each moon passed before the orbit. A pick puts it in the plan.";
    public static readonly string[] PlaceVerbs = { "BEFORE ORBIT", "AFTER ORBIT", "NO ORBIT" };
    public static readonly string[] PlaceTips =
    {
        "A pass of the moon slows the craft first, and the orbit about the planet comes after it.",
        "The orbit about the planet first, then on to the moon.",
        "On to the moon. The craft stops at the planet only where that is cheaper.",
    };
    public const string Turns = "MAX TURNS";
    public const string TurnsTip = "Full turns allowed on the way. More take longer, and can cost less. AUTO: 8 about a planet, 0 about the star, or 1 next to a stop at an inner planet.";

    /// <summary>The kind of an event with how it is done, for the event bar.</summary>
    public static string Kind(string kind, bool air, bool viaOrbit) => kind switch
    {
        "LAND" when viaOrbit => "LAND VIA ORBIT",
        "FLYBY" or "ORBIT" when air => kind + " BY AIR",
        _ => kind,
    };
    public static readonly string[] Aims = { "DV", "TIME" };
    public static readonly string[] AimCards = { "Lowest DV. About a planet, a day still counts 0.3 m/s, so the shorter of two equal ways wins.", "Each day costs 4 m/s about the star, and 20 m/s about a planet." };
    public static readonly string[] Starts = { "ORBIT", "SITE" };
    public static readonly string[] LiftOffs = { "NOW", "TIME", "BEST" };
    public static readonly string[] LiftOffCards = { "Lift-off in 5 minutes. The departure follows it.", "Lift-off at the time below. The departure follows it.", "The lift-off with the lowest loss in the day before the departure." };
    public static readonly string[] Lights = { "OFF", "PREFER", "REQUIRE" };
    public static readonly string[] LightCards = { "No limit.", "Pays up to the DV below for light at the site.", "Only landings inside the limits." };
    public static readonly string[] SensitivityHeads = { "TIME TO GO", "1000 KM AIM", "1 H ARRIVAL" };
    public static readonly string[] LiftOffHeads = { "LIFT-OFF", "AZ", "INC", "LOSS" };
    public static readonly string[] PassHeads = { "AFTER", "INC", "LST", "SUN EL", "DV" };
    public static readonly string[] LaterHeads = { "AFTER", "OFFSET", "LST", "SUN EL" };
    public static readonly string[] RdvHeads = { "AFTER", "AP", "DV" };
    public static readonly string[] TradeHeads = { "OPTION", "DV", "LST" };

    public const string Custom = "CUSTOM";
    public const string OpenMap = "OPEN ON MAP";
    public const string OpenMapTip = "Plans over the map of the game. Closing the planner puts the camera and the game UI back.";
    /// <param name="key">The shortcut, or nothing when the game has it.</param>
    public static string OpenMapCard(string key) => key.Length > 0 ? $"{OpenMapTip} {key} opens and closes it." : OpenMapTip;
    public const string AddEvent = "+ EVENT";

    /// <summary>The longest texts a box of the stage bar is made for, so that it keeps its width while the clock runs and the words change.</summary>
    public readonly record struct StageRoom(string Mark, string Detail, string Status);
    public static readonly StageRoom PlanRoom = new(Refining, "", "88888 m/s");
    public static readonly StageRoom LegRoom = new("", "8888d 23h", "BURN 8888 m/s");
    /// <param name="kind">What happens there, which only an edit changes.</param>
    public static StageRoom EventRoom(string kind) => new("LIMIT", kind + "  IN 8888d 23h", AssumedWord + "  8888 m/s");
    public const string SolveVerb = "RE-SOLVE";
    public const string SolveTip = "Reads the craft and the bodies again, moves the window on to now, and solves from the dates and burns of the plan.";
    public const string Empty = "INSERT EVENT ADDS THE FIRST DESTINATION.";
    public const string PlanOnly = "NO CRAFT IN ORBIT AT THE START: PLAN ONLY";
    public const string TrimLater = "TRIM EXPECTED AFTER THIS BURN";
    public const string TakeShown = "FLY THIS PLAN";
    public const string TakeShownTip = "The craft drops the plan it flies and takes the solution shown.";
    public const string TakeChanges = "FLY CHANGES";
    public const string TakeChangesTip = "The craft goes on with the plan as it is on the page, from where it is now. What is behind it stays as it was flown.";
    public const string ShowFlown = "SHOW";
    public const string ShowFlownTip = "Brings the plan that the craft flies back to the page, with its events, limits and solution. UNDO brings this one back.";
    public const string NoEvents = "EVENTS NOT IN THIS SAVE";
    public const string DeleteBurn = "BURN PLANNED. DELETE IT FIRST.";
    public const string MovedOn = "CRAFT HAS MOVED ON. SOLVING AGAIN.";
    public const string CopyPlan = "RE-SOLVE MAKES A PLAN OF ITS OWN FOR THIS CRAFT.";
    public const string FlownKept = "PLAN IS FLOWN. KEPT AS IT IS.";
    public const string RestSolving = "SOLVING THE REST OF THE PLAN AGAIN";
    public const string RestKept = "NO CHEAPER WAY FROM HERE. PLAN KEPT.";
    public const string RestWaits = "PLAN KEPT. THE REST CAN BE SOLVED AGAIN ONCE THE CRAFT IS ABOUT THE STAR.";
    public const string RestClose = "PLAN KEPT. NEXT EVENT TOO CLOSE TO SOLVE THE REST AGAIN, OR ORBIT NOT CLOSED.";
    public const string RestChanged = "PLAN CHANGED";

    /// <summary>What solving the rest of a flown plan again changed.</summary>
    /// <param name="dv">The delta-v still to burn, m/s, or null when the plan before had no way on.</param>
    /// <param name="days">The date of the last event.</param>
    public static string Rest(double? dv, double days)
        => (dv is { } less ? Signed(less, "F0", " m/s") : "NO WAY ON BEFORE") + ", END " + (System.Math.Abs(days) < 0.05 ? "+0 d" : Signed(days, "F1", " d"));

    public static string DepartureOff(double dv) => "DEPARTURE BURN OFF. REST OF IT: " + Fmt.DvWhole(dv).ToUpperInvariant() + ". SEE TRANSFER > PLAN";
    public const string FlownUnread = "SOLUTION OF THE FLOWN PLAN CANNOT BE READ";

    /// <summary>What the plan on the page is, by the name of the state in the planner engine, which this layer does not see.</summary>
    /// <param name="by">The craft that flies the plan on the page, or that flies another one.</param>
    public static string Shown(string state, string by, bool complete) => state switch
    {
        "Flown" or "OtherCraft" => "FLOWN BY " + by.ToUpperInvariant() + (complete ? ". COMPLETE" : ""),
        "Changed" => "CHANGED. " + by.ToUpperInvariant() + " FLIES IT WITHOUT THE CHANGES",
        "Other" => "NOT FLOWN. " + by.ToUpperInvariant() + " FLIES ANOTHER PLAN",
        _ => "NOT FLOWN",
    };

    public static string EventFlown(int number) => "E" + number.ToString(Fmt.Inv) + " IS FLOWN. NOT CHANGED.";
    public const string FromCraft = "PLAN FROM CRAFT";
    public const string FromCraftTip = "Starts the plan at the orbit the craft is in now, with the events still ahead. UNDO brings the plan back.";
    public const string AssumedWord = "ASSUMED CRAFT";
    public const string AssumedNote = "L/D, DRAG AREA AND LOAD ARE ASSUMED. MEASURE FIRST.";
    public const string MapClick = "CLICK BODY IN MAP: ADD";
    public const string GroundClick = "CLICK GROUND IN MAP: MOVE SITE";
    public const string SiteVerb = "SET LANDING SITE";
    public const string SiteTip = "Sets the site of the plan on LAND, and opens the way to land there.";
    public const string MoreThanOne = "MORE THAN ONE LIMIT HAS TO GO";
    public const string Working = "...";
    public const string RaiseWindow = "OR RAISE WINDOW ON PLAN: IT ENDS BEFORE AN ARRIVE MIN.";

    public static string StartsElsewhere(string start, string craft) => "PLAN STARTS AT " + start.ToUpperInvariant() + ". CRAFT IS AT " + craft.ToUpperInvariant() + ".";

    /// <summary>The burn costs clearly more than the plan has for it, m/s.</summary>
    public static bool Missed(double dv, double planned) => planned > 0.0 && dv > 1.1 * planned && dv > planned + 100.0;

    /// <summary>Without an active engine the stock computer turns the craft by its control part, which can face the other way.</summary>
    public const string StageFirst = "NO ENGINE ACTIVE. STAGE BEFORE THE TURN TO THE BURN.";

    /// <param name="first">The craft is where the plan starts. Later on RE-SOLVE plans another mission.</param>
    public static string MissedDeparture(double planned, bool first) => "DEPARTURE MISSED. PLANNED " + Fmt.DvWhole(planned).ToUpperInvariant() + (first ? ". RE-SOLVE." : ". USE PLAN FROM CRAFT.");

    /// <summary>The same for a burn after the departure.</summary>
    /// <param name="elsewhere">The craft is where PLAN FROM CRAFT is offered.</param>
    public static string OverPlan(string kind, double planned, bool elsewhere) => BurnWord(kind) + " OVER PLAN. PLANNED " + Fmt.DvWhole(planned).ToUpperInvariant() + (elsewhere ? ". USE PLAN FROM CRAFT." : ".");

    public const string OtherOrbit = "PLAN LEAVES FROM ANOTHER ORBIT THAN THIS CRAFT IS IN. RE-SOLVE.";
    public const string FreeOrbit = "PLAN LEAVES FROM A FREE ORBIT, FAR FROM THE ONE OF THIS CRAFT. SET ORBIT TO CRAFT.";

    /// <summary>The events that lost their limit on the arrival when two of them changed places.</summary>
    public static string ArriveDropped(string note, System.Collections.Generic.IReadOnlyCollection<string> events)
        => events.Count == 0 ? note : note + (note.Length > 0 ? ". " : "") + "ARRIVE DROPPED: " + string.Join(", ", events);

    /// <summary>What goes with a deleted event, or empty.</summary>
    public static string AlsoDeleted(string name, System.Collections.Generic.IReadOnlyCollection<string> others)
        => others.Count == 0 ? "" : name + " DELETED, WITH " + string.Join(", ", others);

    /// <summary>An arrival with how far it is off the date of the plan, s.</summary>
    public static string Arrival(string when, double lateS) => System.Math.Abs(lateS) < 21600.0 ? when : when + ", " + Fmt.Time(System.Math.Abs(lateS)) + (lateS > 0.0 ? " LATE" : " EARLY");

    public static string Wait(string why, string when) => when.StartsWith("IN ", System.StringComparison.Ordinal) ? why + ". WARP, " + when : why;
    public const string DropHeld = "DROP";
    public const string DropHeldTip = "The craft flies no plan any more. Burns already in the flight plan stay.";
    public const string BurnTip = "Adds this one burn to the flight plan. The next one is worked out after it has flown, from the orbit it leaves.";
    public const string LegBurns = "BURNS ON LEGS";
    public const string LongBurn = "LONG DEPARTURE BURN";
    public const string Earlier = "EARLIER";
    public const string EarlierTip = "The cheapest plan that departs in the first half of the wait. A slower flight can still arrive later. A click ends WINDOW there. UNDO brings the plan back.";
    public const string WindowCut = "WINDOW ENDS AFTER THE EARLIER DEPARTURE";
    /// <param name="days">How much sooner it departs.</param>
    /// <param name="arrives">How much later it is at the last stop, days.</param>
    public static string Sooner(double days, double arrives, double dv)
        => string.Create(Fmt.Inv, $"DEPART {days:F0} d SOONER, ARRIVE {System.Math.Abs(arrives):F0} d {(arrives > 0.0 ? "LATER" : "SOONER")}, ") + Signed(dv, "F0", " m/s");
    public const string AirWorking = "WORKING OUT WHAT AIR SAVES";
    public static string NoDrag(string moon) => $"PASSES SAVE NOTHING BEFORE {moon}. SET AP FIRST.";
    public static string DragOff(string body, string moon) => $"DRAG PASSES OFF AT {body}: THEY SAVE NOTHING BEFORE {moon}";
    public const string Refining = "REFINING";
    public const string RefineNote = "REFINING: LOOKING FOR BURNS ON THE LEGS";
    public const string RouteNote = "ROUTE IN PLAN. DATES HELD, EXCEPT AT THE PLANET OF A MOON. WINDOW SET AROUND THEM.";
    public static readonly string[] Planes = { "CRAFT", "FREE" };
    public static readonly string[] PlaneCards = { "Leaves from the orbit the craft is in. A turn to the plane of the transfer is in the DV.", "Leaves from a round parking orbit in the plane that costs least. For a craft that is not there yet." };
    public static string Needed(string moon) => "STAYS IN THE PLAN FOR " + moon.ToUpperInvariant() + ". DELETE THAT EVENT TO REMOVE BOTH.";
    public const string MoreTip = "LAN, TOUR PE ALT, V INF, DV.";
    public const string Clashing = "LIMITS NOT HELD. LOOKING FOR THE CLASH";
    public const string Nearest = "LIMITS NOT HELD. NEAREST PLAN SHOWN.";
    /// <summary>In their place when the plan breaks no limit but the entry window of the craft.</summary>
    public const string NoEntryClashing = "NO ENTRY WINDOW. LOOKING FOR WHAT IS IN THE WAY";
    public const string NoEntry = "NO ENTRY WINDOW. NEAREST PLAN SHOWN.";
    /// <summary>The same when only a moon in the way is wrong with the plan.</summary>
    public const string MoonInTheWay = "MOON IN THE WAY";
    public const string NearestMoonInTheWay = "MOON IN THE WAY. NEAREST PLAN SHOWN.";
    public const string NoBurns = "LIMITS NOT HELD";
    public static readonly string[] ClashHeads = { "LIMIT", "WITHOUT IT", "TOTAL DV" };
    public const string ClashTip = "No plan was found that holds these together. Each row has the value and the total DV with that limit off.";
    public static readonly string[] ReasonHeads = { "QUANTITY", "VALUE", "STATE", "LIMIT COSTS" };
    public const string ReasonTip = "FREE: the solver picked it. AT MIN, AT MAX: the limit holds it. LIMIT COSTS: the DV saved with the limit off.";

    /// <summary>The word for a state of LimitState of the planner engine.</summary>
    public static string Limit<T>(T state) where T : struct, System.Enum => state.ToString().ToUpperInvariant();

    /// <summary>What a limit is on, by its name in LimitOn of the planner engine.</summary>
    public static string LimitTip(string on) => on switch
    {
        "Time" => "Free: the solver picks the date.",
        "Stay" => "Time between the arrival and the departure. With drag passes it counts from the end of them.",
        "Pe" => "Altitude of the closest pass. Free: above the lowest safe altitude.",
        "Inc" => "Inclination of the orbit or the pass. Free: the lowest one, or the one the next leg needs.",
        "Lan" => "Longitude of the ascending node, body equator. FROM to TO runs up through 360.",
        "TourPe" => "The periapsis raised to before the transfer to a moon.",
        "Speed" => "Arrival speed far from the body.",
        "Burn" => "All burns at this event.",
        _ => "",
    };

    public static string Price(double dvMs) => System.Math.Abs(dvMs) < 1.0 ? "0 m/s" : Signed(dvMs, "F0", " m/s");
    public const string PorkchopEstimate = "ESTIMATE. THE MOON IS NOT IN THE PRICE.";
    public const string PorkchopHint = "CLICK: HOLD DEPARTURE AND ARRIVAL";
    public const string MapHint = "CLICK EVENT: OPEN. CLICK BODY: ADD. DRAG: ROTATE. WHEEL: ZOOM";
    /// <summary>A correction this large, m/s, is dearer than most new plans.</summary>
    public const double LargeCorrection = 500.0;
    public const string CorrectionLarge = "FAR OFF PLAN. A NEW PLAN FROM CRAFT CAN COST LESS.";
    public const string GlobeHint = "DRAG: ROTATE. WHEEL: ZOOM";
    public const string SiteHint = "CLICK GLOBE: MOVE SITE. DRAG: ROTATE. WHEEL: ZOOM";
    public const string LiftOffPassed = "LIFT-OFF PASSED. NEXT ONE TAKEN.";
    public const string DepartPassed = "DEPARTURE PASSED. NEXT ONE TAKEN.";
    public const string InOrbit = "IN ORBIT. PLAN LEAVES FROM CRAFT.";
    public const string StillOnSite = "CRAFT IS IN ORBIT. PLAN STARTS ON THE GROUND.";
    public const string UseOrbit = "USE CRAFT ORBIT";
    public const string UseOrbitTip = "Starts the plan in the orbit the craft is in now. Limits and dates stay.";
    public const string OtherSite = "CRAFT IS NOT AT THIS SITE. SET SITE TO CURRENT POSITION.";
    public const string NotOnGround = "CRAFT IS NOT ON THE GROUND";
    public const string LaunchFirst = "START SITE PLANS THE LAUNCH OF THIS CRAFT.";
    public const string IncTip = "The inclination to launch into. Any one in INC RANGE holds the departure direction, and its lift-off comes by twice a turn of the body. E1 says INC MISSED when none comes in time for the departure. Off: the cheapest lift-off.";
    public const string LaunchLate = "NO LIFT-OFF IN TIME FOR THE DEPARTURE. RELEASE OR MOVE THE DATE.";
    public const string LaunchOffPlane = "LIFT-OFF IS OUT OF THE TARGET PLANE. PICK ONE FROM THE LIST.";
    public const string Climbing = "NOT IN ORBIT. PLAN GOES ON FROM THE ORBIT REACHED.";
    public const string BurnMade = "BURN CREATED";

    public static string IncRange(double least, double most) => least.ToString("F1", Fmt.Inv) + " TO " + most.ToString("F1", Fmt.Inv) + " deg";
    /// <summary>The page button's status for a lift-off.</summary>
    public static string LaunchFact(string when, double inc, double lan) => when + ", INC " + inc.ToString("F1", Fmt.Inv) + ", LAN " + lan.ToString("F1", Fmt.Inv);
    /// <summary>The craft gets to the place of the burn at another time than the plan leaves.</summary>
    public static string OtherPass(string planned) => "PLAN LEAVES " + planned + ". THIS IS THE CLOSEST BURN THE CRAFT CAN MAKE.";
    public static string ShortBy(double dv) => Fmt.DvWhole(dv).ToUpperInvariant() + " SHORT FOR THIS BURN";
    public const string NoLiftOff = "NO LIFT-OFF INSIDE AZ LIMITS";
    public const string OutOfPlane = "SITE NOT UNDER TARGET PLANE. PICK A LIFT-OFF BELOW.";

    /// <summary>Which plan the next burn belongs to.</summary>
    public static string Flies(bool held, int leg, int legs) => (held ? "HELD PLAN" : "PLAN SHOWN") + ", LEG " + leg.ToString(Fmt.Inv) + "/" + legs.ToString(Fmt.Inv);

    /// <summary>The word for a kind of burn, by the name of the kind in the planner engine, which this layer does not see.</summary>
    public static string BurnWord(string kind) => kind switch
    {
        "Departure" => "DEPARTURE",
        "DeepSpace" => "DEEP SPACE BURN",
        "Correction" => "CORRECTION",
        "Capture" => "CAPTURE",
        "Flyby" => "FLYBY BURN",
        "PassTrim" => "PE TRIM",
        "PassRaise" => "PE RAISE",
        "Trim" => "ORBIT TRIM",
        "Phasing" => "PHASING BURN",
        "Match" => "MATCH VELOCITY",
        _ => "BURN",
    };

    public static string BurnVerb(string kind) => "CREATE " + BurnWord(kind);

    public static string BurnName(string kind, string target) => BurnWord(kind) + (kind is "Capture" or "PassTrim" or "PassRaise" or "Trim" ? " AT " : kind == "Match" ? " WITH " : " TO ") + target.ToUpperInvariant();

    /// <param name="via">The craft comes back to the body it leaves, and this is where it goes after that.</param>
    public static string BurnName(string kind, string target, string via) => via.Length == 0 ? BurnName(kind, target) : BurnName(kind, via) + " VIA " + target.ToUpperInvariant();

    /// <summary>The page names in the strip: the plan, then events and the legs between them.</summary>
    public static string Page(int page, string body) => page == 0 ? "PLAN" : page % 2 == 1 ? "E" + (page / 2 + 1).ToString(Fmt.Inv) + " " + body.ToUpperInvariant() : "LEG " + (page / 2).ToString(Fmt.Inv);

    /// <summary>How many legs hold a burn, and what those burns cost, or empty.</summary>
    public static string Burns(int count, double dvMs) => count == 0 ? "" : count.ToString(Fmt.Inv) + ", " + Fmt.DvWhole(dvMs);

    public static string Hour(double hours)
    {
        int minutes = (int)System.Math.Round(hours * 60.0) % 1440;
        return (minutes / 60).ToString("00", Fmt.Inv) + ":" + (minutes % 60).ToString("00", Fmt.Inv);
    }

    public static string Signed(double value, string format, string unit) => (value >= 0.0 ? "+" : "") + value.ToString(format, Fmt.Inv) + unit;

    public static string SpeedKm(double kmPerS) => kmPerS.ToString("F3", Fmt.Inv) + " km/s";

    /// <summary>The label of the craft where only the body it is at has a place on the screen.</summary>
    public static string CraftAt(string craft, string body) => body.Length > 0 ? craft + " AT " + body : craft;

    public static string OnLeg(int leg, int legs, double share) => string.Create(Fmt.Inv, $"LEG {leg} OF {legs}  {Math.Clamp(share * 100.0, 0.0, 100.0):F0} %");

    /// <summary>A distance in km, or in AU when it is one between planets.</summary>
    public static string Far(double km) => km >= 1.5e7 ? (km / 149597870.7).ToString("F3", Fmt.Inv) + " AU" : Fmt.Km(km);

    public static string LowInc(double leastDeg) => "INC UNDER THE DECLINATION OF V INF. LOWEST INC " + Fmt.Deg(leastDeg).ToUpperInvariant() + ".";

    public static string OffLimit(string what, double value, double limit, string unit)
        => string.Create(Fmt.Inv, $"{what} {value:0.##} {unit.ToUpperInvariant()}. LIMIT {limit:0.##}.");

    /// <param name="days">How long before the event the craft comes into the sphere of influence.</param>
    public static string OtherMoon(string moon, double days) => string.Create(Fmt.Inv, $"ENTERS SOI OF {moon.ToUpperInvariant()} {days:0.#} D BEFORE THIS EVENT. MOVE DATES OR ADD THE MOON.");

    public static string OffDate(string what, double days) => string.Create(Fmt.Inv, $"{what} {System.Math.Abs(days):0.#} D {(days > 0.0 ? "AFTER" : "BEFORE")} THE LIMIT.");

    public static string NoPass(double fromH, double toH) => string.Create(Fmt.Inv, $"NO PASS OVER THE SITE {fromH:F0}-{toH:F0} H AFTER CAPTURE. RAISE NO LATER OR LOWER AP.");

    public static string Missed(double km) => string.Create(Fmt.Inv, $"SITE MISSED BY {km:F0} KM. RAISE MAX FPA OR THE LATEST ARRIVAL.");

    public static string OutOfReach(double neededFpa, double maxFpa)
        => neededFpa > 0.0 ? string.Create(Fmt.Inv, $"LATITUDE OUT OF REACH. NEEDS FPA {neededFpa:F1} DEG, MAX {maxFpa:F1}.") : "LATITUDE OUT OF REACH AT ANY FPA.";

    public const string AeroPassVerb = "SET AEROPASS";
    public const string AeroPassTip = "Sets AEROPASS on LAND with the exit and the plane of the plan, and opens LAND > ENTRY/BRAKING.";
    public static readonly string[] FlybysBy = { "GRAVITY", "AIR" };
    public static readonly string[] PassCards =
    {
        "Passes above the air. A burn at the periapsis does what the turn does not.",
        "Passes through the air, which takes speed off. AEROPASS on LAND flies it. The periapsis comes from the lift and the load limit of the craft.",
    };
    public static readonly string[] OrbitsBy = { "ENGINE", "AIR" };
    public static readonly string[] OrbitCards =
    {
        "A burn at the periapsis.",
        "One pass through the air takes the craft to the apoapsis, and a burn there lifts the periapsis. AEROPASS on LAND flies it. The periapsis comes from the lift and the load limit of the craft.",
    };
    public static readonly string[] EntryAngles = { "FROM CRAFT", "SET" };
    public static readonly string[] EntryAngleCards =
    {
        "The entry angles that the lift and the load limit of the craft allow at the arrival speed.",
        "The entry angles typed below, whatever the craft bears.",
    };
    public const string Measure = "MEASURE";
    public const string Measuring = "MEASURING";
    public const string MeasureTip = "Sweeps the craft belly first, as entry guidance does, and takes its L/D, its drag area, its mass now, and the limits for load and heating set on LAND.";

    public static string Window(double low, double high, string unit = "deg") => low.ToString("F1", Fmt.Inv) + " - " + high.ToString("F1", Fmt.Inv) + " " + unit;

    public static string NoWindow(double speed, double load) => string.Create(Fmt.Inv, $"NO ENTRY AT {speed:F1} KM/S INTO THIS ORBIT: ENOUGH DRAG TO STAY IN THE AIR EXCEEDS {load:F1} G.");

    public const string MaxHeatTip = "Entry guidance holds it where it can. A pass with more gets a warning. 0: no limit.";

    public static string Heat(double kWm2) => kWm2.ToString("F0", Fmt.Inv) + " kW/m2";

    public static string HeatHigh(double kWm2, double most) => string.Create(Fmt.Inv, $"HEATING {kWm2:F0} KW/M2, MAX {most:F0}.");

    public const string AirSaves = "AIR SAVES";
    public static readonly string[] AirHeads = { "BY AIR", "TOTAL DV", "SAVES", "STATUS" };
    public const string AirTip = "The whole plan with a pass through the air there. A pick puts it in the plan.";

    /// <summary>The status of a plan with air put in: a warning about the pass counts more than numbers that are assumed.</summary>
    public static string AirStatus(string warning, bool assumed) => warning.Length > 0 ? warning : assumed ? AssumedWord : "GO";

    /// <summary>Where air would save: at an event itself, or at a moon passed before it.</summary>
    /// <param name="before">The event it goes before, as E3, or empty.</param>
    public static string AirAt(string page, string body, string before) => before.Length > 0 ? body.ToUpperInvariant() + " BEFORE " + before : page;

    public static string NoAirWay(double arrives, double leaves, double load) => string.Create(Fmt.Inv, $"NO AIR PASS FROM {arrives:F1} TO {leaves:F1} KM/S V INF WITHIN {load:F1} G.");

    public static string TooFast(double speed, double most) => string.Create(Fmt.Inv, $"ENTRY SPEED {speed:F2} KM/S, MAX {most:F1}.");

    public static string Dark(double lst, double sunEl) => "LST " + Hour(lst) + ", SUN EL " + Signed(sunEl, "F0", " DEG") + ". OUTSIDE THE LIMITS.";

    public static string StayShort(string what, double days) => string.Create(Fmt.Inv, $"{what} EXCEEDS THE STAY. SET MIN STAY {System.Math.Ceiling(days):F0} D.");

    public static string TurnShort(double ms) => string.Create(Fmt.Inv, $"TURN SHORT AT MIN PE. {ms:F0} M/S TO CLOSE.");
}
