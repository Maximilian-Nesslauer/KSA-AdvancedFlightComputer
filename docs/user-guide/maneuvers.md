# Maneuvers and transfers

## Maneuver quick-tools

The **MANEUVER** page provides single-burn orbit tools:

- **Circularize** - circularize at apoapsis or periapsis.
- **Set Periapsis / Set Apoapsis** - raise or lower one apse with a single burn at the opposite apse.
- **Match Inclination** - plane-change burn at AN or DN to match a target orbit's plane. The target defaults to the craft's current target; **SET AS CRAFT TARGET** in **GNC** updates the craft's target to the selected one.
- **Set Inclination** - plane-change burn at AN or DN to reach an absolute inclination angle. Select **Equatorial** (parent body's equator, matching `Orbit.Inclination`, where KSA CCI +Z is the spin axis) or **Ecliptic** (system plane, KSA CCE +Z). The row starts on **Equatorial**. For Earth the two differ by about 23.4 deg.

When multiple craft are loaded, a **CRAFT** row at the top lets you plan maneuvers for another craft without switching control.

The page defaults to **Circularize**, or **Set Apoapsis** if the orbit is already circular. Target fields start on a rounded value that differs from the current orbit and refresh when the flight state, body or burn plan changes. After **CREATE BURN**, the page shows the created burn with **FLY BURN** and **DELETE BURN** in the footer, plus **NEXT TOOL** to plan another burn on the post-burn orbit. Inside **PARAMETERS**, the **FLIGHT PLAN** link opens the stock flight plan table on **TUNE > DIAG > FLIGHT PLAN**.

When an action finishes, the console head suggests one next step with a link (such as **CIRCULARIZE** after ascent, the next pass after a multi-pass burn, or **MANEUVER** after a burn). The console never switches pages by itself.

### Orbit right-click shortcuts

Right-click the controlled craft's orbit and open **Advanced Flight Computer** to pick a quick-tool. **At Periapsis** offers **AFC: Set Apoapsis...**, and **At Apoapsis** offers **AFC: Set Periapsis...**. These shortcuts open **MANEUVER** with that tool selected; they do not place a burn at the clicked point. The stock Transfer Planner keeps its own plan types, including its own **Circularize**.

### Chaining burns

Quick-tools can plan a single burn after the last planned burn that changes the trajectory (for example, raise apoapsis first, then use **Set Periapsis** on the resulting orbit). The preview and created node use the post-burn trajectory. Multi-pass cannot start on a pending burn's trajectory, and shortcuts wait until an active multi-pass execution completes.

## Transfers

The **TRANSFER** page computes body-to-body transfer windows on an AFC porkchop plot and draws the selected transfer in the map:

- Pick a **DESTINATION** (and **CRAFT** when multiple craft are loaded) and click **SOLVE** (or **RE-SOLVE** after changing settings).
- Click anywhere on the porkchop plot to inspect a departure, or use **SELECT** (**MIN DV** / **MIN ARRIVAL**) and **MOVE PICK** (`^ v < >`) to step across the grid.
- Open the **SEARCH** fold to set **MIN FLIGHT TIME**, **MAX FLIGHT TIME** and **SET AS CRAFT TARGET**.
- With **Require Signal** on, the page says when the craft has no direct signal at the destination, or only for part of each orbit there. The check covers only the direct link to the ground stations of the home body, so relays and control points do not count. The range it names is the one needed at the nearest distance between the two bodies.
- If probe battery power will run out before the departure burn or during the coast, AFC warns on **TRANSFER** (and in the **MORE** drawer).

## Mission planner

**MISSION > OPEN ON MAP**, **AFC menu > MISSION MAP** or **Alt+M** opens the planner over the full-screen map with the game UI hidden and its orbit lines on. It works without a craft too. Esc, the close button of the **MISSION** window, the map key, **F4** or **Alt+M** again leaves it and brings the UI back. **Alt+M** does nothing while a game action is bound to it, while you type in a text field, in the editor or with the Esc menu open.

- **Stages** stand at the top of the screen, and the open one has its inputs in the window at the right. Opening a stage moves the camera to its body. Drag with the right mouse button to turn the view and use the wheel to zoom.
- **PLAN and legs** are drawn about the real star or planet: bodies where they are now, rings where the craft meets them, arrows for the v-infinity in and out. Each leg has its own colour, the same on the map, in the pictures and on its button at the top. A diamond marks a deep-space burn. Click a ring to open its event, a diamond to open its leg, or on PLAN a body to add an event there.
- **Events** show the trajectory about the body with its burns, their delta-v, time, altitude, latitude and longitude, the v-infinity with its asymptote and the b-plane with **T**, **R** and the aim point **B**. The b-plane is of the arrival, or of the departure where there is no arrival. T lies in the equator of the body and R points south. On a landing, click the ground to move the site.
- The trajectory turns with the ground of the body, so places on the surface are right. The game's sunlight is that of now: the dashed ring is the day-night line at the event.
- The text at the corners about the body has the times, v-infinity, delta-v and b-plane values of the open stage.

**PLAN > MISSION** on **TRANSFER** plans a whole mission as a sequence of events. It finds the dates and the delta-v, and creates the burns one at a time.

- The menu at the top has a button for **PLAN**, each event (**E1**, **E2**, ...) with its date, status and delta-v, and each leg between them. A click opens its page. **+ EVENT** opens the insert form.
- **DEPART FROM** on **PLAN** sets the first body: any planet, moon or small body. It is the body your craft orbits at first, or the home body without a craft. From another body the plan starts in a low orbit, **ON BOARD** and **MARGIN** go, and **SET LAUNCH** is off. A plan stays when you switch craft or lose the one you had.
- **SEQUENCE** under the insert form lists the events and legs with the same look as the menu at the top. A click opens one.
- **INSERT EVENT** on **PLAN** adds a body and what to do there: **FLYBY**, **ORBIT**, **LAND** or **RENDEZVOUS** with a craft. **EVENT** is the result. The rows under it say how: **BY** gravity, engine or air, and **VIA** direct or orbit. What a body does not allow stays on the row in grey, with the reason. A click on a body in the map adds it too.
- **Moons work like planets.** A plan can start at a moon, go from moon to moon, meet a craft at a moon and go on. The flights between moons have dates to pick, a **PORKCHOP**, burns on the way and limits, as those between planets.
- **SOI ENTRY** and **SOI EXIT** are the events at a planet that the craft only crosses on the way to a moon or from one. AFC inserts them. **VIA > DIRECT** flies straight on without a burn there. **VIA > ORBIT** burns into an orbit first, and the solver picks its apoapsis and plane. **VIA > BEST** takes the cheaper of the two. Change **EVENT** to **ORBIT** to stop at the planet. **AP > SET** there uses the orbit you enter.
- **ASSIST** on an **ORBIT** about a planet puts a moon before it. The pass of the moon takes speed off, so the capture burn gets smaller or goes away. It goes through the air of a moon that has some, such as Titan. The table **ASSIST** on the same page has the delta-v of the whole plan with each moon, and what it saves.
- When you click a moon and the plan has an orbit about its planet, the page asks where it goes. **BEFORE ORBIT** makes it the assist. **AFTER ORBIT** goes on to it from the orbit. **NO ORBIT** goes to the moon and stops at the planet only where that is cheaper.
- **MAX TURNS** on the page of a leg between two bodies about the same centre limits the full turns on the way. **AUTO** allows 8 about a planet and none about the star. Next to a stop at one of the inner planets it allows one, because the craft can wait for its next transfer on the way. A way with turns has to save 1 m/s for each day it takes longer.
- A leg after a capture counts from the capture. Its time and its line on the map have the orbits before the transfer burn too.
- Every edit solves again in the background. Then **REFINING** looks for a cheaper plan with up to one burn on the way of each leg, and puts it in place when it saves delta-v. Held dates and limits stay. The same events and limits give the same plan, whichever clicks led there. After **RE-SOLVE** the planner moves the dates and burns of the plan it had to fit, and replaces them only with something cheaper. The burns show in the list on **PLAN** and on the page of their leg, with their date, delta-v and direction. **UNDO** takes the last edit back. **RE-SOLVE** also reads your craft and the bodies again and moves the window on to now.
- **EARLIER** on **PLAN** shows when leaving sooner costs little more: how many days sooner it departs, whether it arrives sooner or later, and the delta-v it adds. A slower flight can arrive later than the plan shown. It shows dots while the search runs. A click ends **WINDOW** there and gives that plan. **UNDO** brings the other one back.
- **LONG DEPARTURE BURN** is what the departure adds because your craft needs minutes for it. **TOTAL DV** leaves it out, **MARGIN** counts it.
- **EARLIEST DEPARTURE** and **WINDOW** limit the departure, and **MINIMISE** picks delta-v or time. On **E1** the **PORKCHOP** picture shows the delta-v by departure and arrival, and a click holds both dates. **RELEASE DATES** on **PLAN** frees them. With a moon that slows the craft in the plan, the picture is an estimate.
- **Limits** on an event: each row, such as **ARRIVE**, **STAY**, **PE ALT**, **INC** or **LAN**, is **FREE**, **SET** to a value, or held with **MIN**, **MAX** or **RANGE**. The planner picks the free ones. A new limit starts at the value of the plan. Each row says what decided its value, and **LIMIT COSTS** what you would save without the limit. The plan keeps every limit or does not count.
- **LIMITS NOT HELD** means that the planner found no plan inside all of them. It shows the nearest one greyed out, without burns, and a table of the limits that clash. Each row has the value and the total delta-v with that limit off.
- The first event starts from your orbit, or from the ground under you. **START > SITE** is for a craft that is still to launch. **SITE > CURRENT POSITION** is where it stands. The page lists lift-off times with azimuth, inclination and loss, all of them ahead of you and in time for the departure burn. **INC** asks for one inclination. **INC RANGE** is what the site can launch into for this departure: from its latitude up. **INC MISSED** on **E1** means that no lift-off into it comes in time for the departure.
- **SET LAUNCH** sends the lift-off you picked to **LAUNCH**: the time, **INC**, **LAN** and the parking altitude, and the target craft when the plan starts with a rendezvous. **LAUNCH** there arms for that time, also weeks ahead. **CLEAR** drops it. A save keeps it, but not armed, so press **LAUNCH** again after a load. When the lift-off or the departure has passed, **LAUNCH** refuses until you press **SET LAUNCH** again.
- **After the launch** the plan starts from the orbit your craft is in, and solves again. When it does not, **NEXT BURN** has **USE CRAFT ORBIT**.
- **Dates that pass**: a plan that you do not fly yet moves on with the clock, and a line says which date it took off.
- A landing takes a site from the list or a latitude and longitude, or a click on the globe. **LIGHT AT THE SITE** limits the solar time and the sun elevation. **VIA > ORBIT** also takes the hours after capture in which the orbit has to pass over the site. **OTHER WAYS** compares the plan with direct and orbital landings, with and without light.
- A capture also shows the rest of the pass as a faint dashed line: the way in from the sphere of influence, and where the craft goes without the capture burn.
- **NEXT BURN** on **PLAN** shows the next burn from the orbit your craft is on: what it is for, when, its delta-v, and the miss before and after it. **CREATE** in the footer puts that one burn in the flight plan. After you fly it, the planner works out the next. A correction waits until a small cutoff error no longer spoils it, and is left out when the miss is small enough. The plan you fly stays held while you try others, and a save keeps it with its events and limits. **PLAN FLOWN > DROP** drops it.
- **PLAN CHANGED**: after each burn, once your craft is about the Sun, the planner looks for a cheaper way through the events that are left. It keeps their order and your limits. If there is one that is clearly cheaper, it takes the place of the plan, and this line shows the change in delta-v and in the date of the last event. With **MINIMISE > TIME** the end does not get later. It happens with the page closed too, but not while a burn is in the flight plan, so delete a burn that was cut short. It also waits while the page has changes of yours, and at very high warp. **RE-SOLVE** looks again. No burn is made until you press **CREATE**.
- **PLAN SHOWN** says which plan is on the page: the one your craft flies, that plan with changes it does not fly, another plan, or the plan of another craft. **FLOWN PLAN > SHOW** brings the flown one back.
- **FLY CHANGES** gives your changes to the craft. On the way, the planner solves only the stops that are left, from where the craft is. The events behind it stay, and so does the next stop. **FIRST BURN** is what the change costs at once. When a change cannot be flown, the page says why. A burn already planned has to be deleted first.
- **A burn you created keeps its place in the orbit.** Small thruster firings shift the orbit over a long wait, so AFC moves the burn along with it until 30 seconds before ignition. It does so after a load too. A burn you change yourself is left alone.
- **PLAN FROM CRAFT** starts the plan at the orbit your craft is in now, with the events still ahead. It shows when your craft is elsewhere than the plan starts, also about the Sun. For the plan it flies, it shows only when that plan is in trouble. **UNDO** brings the old plan back.
- **NO ENGINE ACTIVE** means that no engine with propellant is on. Stage before the craft turns to the burn. Until then the stock flight computer points the control part along the burn, and on some craft that part faces away from the engine thrust.
- **DEPARTURE MISSED** means that the departure now costs clearly more than planned. **RE-SOLVE** finds a new one while the craft is where the plan starts. Later on use **PLAN FROM CRAFT**.
- **OVER PLAN** says the same of a deep space burn, a flyby burn or a capture: it now costs over 10 % and over 100 m/s more than planned. A deep space burn on the way from an orbit to a moon of the same planet is not compared, because it shares its cost with the departure. **PLAN FROM CRAFT** plans the rest again from where your craft is. It is there while the craft is on a closed orbit.
- **ORBIT TRIM** is a small burn after a capture that puts the orbit where the plan has it.
- **ENTRY** on a landing, or on an event **BY > AIR**, has the craft: **L/D**, **MASS / DRAG AREA**, **MAX LOAD** and **MAX HEATING**. **MEASURE** reads them from your craft. The planner aims into the window of entry angles that this craft can fly, and says so when there is none. **ANGLE > SET** uses angles you type. **ASSUMED CRAFT** on an event means that these numbers are not from your craft yet.
- **SET LANDING SITE** in the footer hands the site of the plan to **LAND**.
- **BY** on an **ORBIT** at a body with air picks what stops the craft. **ENGINE** burns at the periapsis. **AIR** goes through the air once and comes out at **AP ALT**, and a small burn there lifts the periapsis. **DRAG PASSES > ON** then lowers the orbit to **FINAL AP** by more passes, after either of them. When the pass by air is next, **SET AEROPASS** in the footer sets it up on **LAND**. Then engage **LAND > ENTRY/BRAKING**. The planner creates the burns between the passes, and at the end the one that lifts the periapsis out of the air. A return from a moon captures by engine only.
- **AIR SAVES** lists where a pass through air would make the plan cheaper: on an **ORBIT** or a **FLYBY** without air, and at a moon such as Titan passed first. It shows up a little after the solution, on **PLAN** and on the page of the event. Until then the page says **WORKING OUT WHAT AIR SAVES**. A click puts the pass in the plan. Until then the plan stays by engine. In flight it lists only stops that are still ahead, and only while the page has changes.
- **A moon with an atmosphere**, such as Titan, can also capture the craft by air: **ORBIT** at the moon with **BY > AIR**. It works with every **VIA** at the planet. By air the straight way can be much cheaper, because the arrival speed costs little.
- **BY** on a **FLYBY** at a body with air picks **GRAVITY** or **AIR**. **AIR** takes speed off, for example at Titan on the way into an orbit about Saturn, and needs **L/D**, **MASS / DRAG AREA** and **MAX LOAD** as above. **MAX HEATING** only warns. When the pass is next, **SET AEROPASS** hands its exit to **LAND**. Then engage **LAND > ENTRY/BRAKING**. Not flown in the game yet.
- **ORBIT** on **E1** says which orbit the plan leaves from. **CRAFT** is the one your craft is in, and the turn to the plane of the transfer is in the delta-v. **FREE** is a round parking orbit in the plane that costs least, to compare with. It needs no craft there. When the departure costs your craft far more than that, **CREATE** refuses it until you set **CRAFT**. To launch, pick **START > SITE**.
- **BURN CREATED** in **NEXT BURN** means that the burn is in the flight plan of your craft. The page then shows that burn, with its time, until you fly or delete it. When your craft gets to the departure point at another time than the plan leaves, a line says so.
- **A departure burn that ends early**, as when a solid stage burns out, leaves the rest of the burn. The planner offers it at once, or at the next periapsis when the craft is still bound. Far out, a correction does the rest. An alert tells you once, also when the page is closed.
- **FAR OFF PLAN** shows with a correction of more than 500 m/s. Compare it with a new plan from your craft before you fly it.
- **Phobos and Deimos** are listed under Mars, but are met like a craft, because their gravity cannot hold one. **MATCH VELOCITY** is the burn beside them. The last kilometres are yours to fly.
- **A flyby of a moon** also works on the way into an orbit about its planet, or out to another planet. By gravity alone it saves little, and mostly when you ask for a high periapsis at the planet.
- The word on the button of an event says whether the plan works there. [When an event shows a warning](#when-an-event-shows-a-warning) explains the ones about the air and about your limits.
- **The departure in the pictures** is the burn your craft makes: the created one, or the one on **NEXT BURN**, at its place in your orbit. After a **PHASING BURN** the planned departure stays in the picture. Orbits stay with the stars, as on the map of the game. A landing or launch site turns with the ground, so it comes under the drawn orbit only at the date of the event.
- **Your craft** is the white arrowhead with its name, pointing along its velocity. Zoomed out, it stands above its body and points down at it. Off the screen, it is at the edge and points toward the craft. The picture of an event shows it only while it is at that body.
- In a picture, a drag turns the view, the wheel zooms, and a middle click resets it.

The planner treats spheres of influence as points, so expect corrections. The delta-v does not include the launch, or the final descent of a landing with an atmosphere.

[Transfer planning](../dev/transfer-planning.md) explains how the planner finds dates, burns and the way to a moon.

### When an event shows a warning

| Word | Meaning | What to do |
| --- | --- | --- |
| **NO WINDOW** | A capture by air at a speed at which your craft has no safe entry angle. It would leave the air again or go over **MAX LOAD**. | **PLAN** says **NO ENTRY WINDOW** when nothing else is in the way. Do not fly this plan. Use **MEASURE** first, so that the numbers are those of your craft. Then give the planner more dates: a longer **WINDOW**, and no held dates or tight limits. Raise **MAX LOAD** if the craft can take it, or use **BY > ENGINE**. |
| **THIN WINDOW** | There is a safe entry, but less than 4 km of periapsis between too high and too low. | It can work, but a small error spoils it. Fly every correction the planner offers, or widen the window with the same steps. |
| **HEAT HIGH** | **PEAK HEATING** of the pass is over **MAX HEATING**, which is the limit that entry guidance tries to hold. The plan is still flyable: the game does not heat craft yet. | Nothing, if you accept it. Less heating needs a slower arrival, a lighter craft for its drag area, or more lift. **MAX HEATING** at 0 turns the warning off. |
| **OFF LIMIT** | The plan does not hold a limit you set on this event. | Open the event. It names the limit and the value in the plan. See the list below. |

The planner already looks for a slower arrival when there is no window. **NO WINDOW** therefore means that it found none, or none worth it, inside your dates. A **LAND** event without a window says **ENTRY V HIGH** instead.

What to do about **OFF LIMIT** depends on the limit:

- **ARRIVE**, **STAY** and others: the table of clashing limits shows which one to loosen, and what that saves. **MORE THAN ONE LIMIT HAS TO GO** means that no single one is enough.
- **INC**: the arrival cannot reach this inclination, and the plan shown uses the nearest one. Pick one in reach or other dates.
- **ENTERS SOI OF** a moon: the way to this event goes through the sphere of influence of a moon that is not in the plan there, which would throw the craft off. The planner looks for a way around it first. Move the dates, or insert a flyby of that moon.
- **PE ALT** or **AP ALT** at a small moon: its sphere of influence ends below the orbit you asked for, and the planner lowers the orbit. Ask for a lower one.
- **BRAKING EXCEEDS THE STAY**: the drag passes take longer than the craft stays. **STAY** counts from the end of the passes. Raise the least **STAY** to the number shown, or lower **PASSES**.

### Routes past other bodies

**MODE > SEARCH** on the **PLAN** page searches routes that fly past other bodies on the way, for example Earth to Jupiter by way of Venus. The search itself creates no burn.

- Pick a **DESTINATION** and click **SOLVE**. The list shows the bodies on the way, the departure, the flight time and the delta-v of up to eight routes, cheapest first. A click on a row shows the route: it takes the place of the events of the plan, on the map and in the menu at the top, with its dates held. The arrival at the planet of a moon is not held, because it has to move by some days to meet the moon. **RELEASE DATES** in **MODE > SEQUENCE** frees them, and **UNDO** there brings back the plan from before the routes.
- The route starts at **DEPART FROM**. Destinations are planets, moons, small bodies and craft. A moon or craft at another planet is searched as a route to its planet, and a start at a moon as one from its planet. The search and the list count the delta-v as far as a moon at the destination, as an estimate, and leave out a start at a moon or the way to a craft at another planet. The plan adds the moon and its delta-v. The estimate for a moon counts a capture by engine. For one by air, click the route and then change the event at the moon.
- Between two moons of one planet the route flies past its other moons. To a moon of the body you start at, a search needs your craft in orbit there. Without one, insert the event by hand.
- **ARRIVAL** sets the end: **FLYBY** (no burn), **ELLIPSE** (capture into a long ellipse) or **LOW ORBIT**.
- **ORDER** tries every order of bodies up to **MAX FLYBYS**, or only the one you pick with **FIXED**.
- **EARLIEST DEPARTURE**, **LATEST DEPARTURE** and **MAX LEG TIME** limit the dates. **TIME COST** says how much delta-v a day less of flight is worth.
- **OFF ORBIT PLANE** on **E1** is the angle between your orbit and the departure direction. Over 1 degree the departure costs more than the plan says.
- After the search, AFC refines every route with up to one deep-space burn on each leg, the cheapest first, and sorts the list again after each. Three dots mark the route being refined and an asterisk a refined one. **CANCEL** stops it, and **REFINE** goes on with the rest.
- The plan takes over a cheaper form of the route when the refinement finds one, unless you have edited it since. The planner starts from the burns of the route and may shift them, and it may also burn at a flyby, so its delta-v differs a little. The plan ends in the same orbit that the search priced. **ARRIVAL** sets the orbit at the destination, also when that is a moon.
- The search runs in the background, and **CANCEL** stops it. More flybys and longer windows take longer.

The delta-v assumes that your orbit already points the right way, and it treats spheres of influence as points. Use a route as the plan, and aim each burn with the porkchop, a maneuver node and corrections.

[Route search: which bodies](../dev/transfer-planning.md#route-search-which-bodies) explains the search and its refinement.

## Flyby targeting

The stock planner aims every transfer at the target body's center, so a well-timed Hohmann arrives as an impact and requires a separate correction burn. Tick **TARGET FLYBY PERIAPSIS** on **TRANSFER** to aim the departure burn directly at a chosen flyby periapsis, then click **CREATE FLYBY DEPARTURE**.

- **Periapsis reference:** Choose **Surface** (altitude above mean radius), **Center** (distance from body center) or **Atmosphere** (altitude above the atmosphere boundary, shown only for atmospheric bodies). Requests below the safe floor are refused.
- **FLYBY SIDE:** Pick which side of the target to pass in the target's orbital frame: **Inner** (toward parent), **Outer** (away from parent), **North** or **South**. Because the aim offset must stay perpendicular to the approach, any side aligned with the approach is greyed out.
- **Scope:** Works for moon flybys and interplanetary targets, as a single burn or split with multi-pass.
- **Readout and preview:** Shows approach speed, impact parameter, departure delta-v beside the impact-aimed value, and the propagated periapsis. The plot sidebar sketches the flyby from above the target, and **SHOW IN WORLD** draws the retargeted trajectory in the world. For multi-pass departures, the readout reflects the scheduled departure and final preview trajectory. If propagation cannot confirm a periapsis, it reports **No prediction** and the reason.
- **Finite-burn refinement:** The preview shows the exact burn **CREATE** will place, refined for finite burn duration. **CREATE** refuses an unarmed or unsolved flyby and states why.
- **Course correction:** After a moon flyby departure created by **CREATE**, AFC monitors the burn, checks the resulting periapsis on the flight plan, and adds up to two small correction burns if periapsis is off by more than 10 percent (at least 10 km). Those corrections stay in Manual for you to fly with **FLY BURN**, cancelling the miss that stock AUTO introduces on long burns at high simulation speeds.

**Limitations:**

- Automatic course correction applies only to single-burn flybys of a moon of the craft's parent body, and a save load ends tracking. For interplanetary flybys or multi-pass departures, trim the periapsis manually.

## Multi-pass burns

Any quick-tool on **MANEUVER** and any transfer on **TRANSFER** can be split into multiple burns across successive orbits. Firing in shorter bursts near periapsis reduces finite-burn steering losses and preserves the Oberth effect, especially for low-TWR craft (ion engines, small kick stages, nuclear tugs).

**Maneuvers that can be split:**

- Hohmann transfers
- Set Periapsis / Set Apoapsis
- Match Inclination / Set Inclination
- Circularize at apoapsis / periapsis

**How to use:**

1. Configure a tool on **MANEUVER** or a solved transfer on **TRANSFER**. The **PER PASS** option lives in the **GNC** fold.
2. Set the **PASSES** slider (`2-10`). The burn bars under the plot show each pass and the stage that pays for it.
3. Click **CREATE n PASSES**. AFC places the first pass burn in the burn plan.
4. Click **FLY BURN** (or enable **Auto** on the stock BURN gauge). Each pass executes automatically (main engine or RCS) and schedules the next pass on completion.
5. Watch progress in the console head and stop early with **STOP PASSES**.

With [automatic staging](burns-and-staging.md#automatic-staging) armed and [automatic burn removal](burns-and-staging.md#automatic-burn-removal) enabled, a multi-pass departure runs hands-free from first ignition to final escape.

**Limitations:**

- Same-parent transfers (such as LEO to Luna) shift the final burn forward by a few parking periods to fit the schedule; the shift is shown under **PASSES** on **TRANSFER**.
- Changing the flyby side or altitude updates the selected departure even during thrust.
- High-energy departures from small SOIs (such as low Mars orbit to Saturn) may auto-clamp to fewer passes so intermediate orbits do not escape the SOI.
- If a pass runs out of propellant, it pauses in Manual so you can stage or refuel; if nothing aboard can thrust, execution cancels with an alert.
- A multi-pass transfer needs a near-circular parking orbit (eccentricity at most 0.05).
- After a load, a saved multi-pass run whose burn is missing, or was edited out of tolerance, is cancelled with a warning.

## Hyperbolic targets

The stock Transfer Planner filters out bodies with eccentricity `>= 1`. AFC patches the time-of-flight and alignment math so both the stock planner and the **TRANSFER** page can target interstellar comets (`Oumuamua`, `2I/Borisov`, `3I/ATLAS`), and assigns them the mass and sphere of influence the planner requires.
