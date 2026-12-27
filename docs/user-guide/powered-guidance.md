# Powered guidance

[![Watch the PoweredGuidance demo](../guidance/reference-material/images/twin_boosters.png)](https://youtu.be/hSUcV6tx3oY)

Closed-loop guidance that flies ascent, booster return, entry and powered landing automatically. Originally developed by cairn5 as [PoweredGuidance](https://github.com/cairn5/PoweredGuidance); see [Credits](about.md#credits).

Use the **LAUNCH** and **LAND** pages of the [AFC console](console.md). The page footer commits the active mode, and the head stop acts on whichever mode is running. Toggle **GUIDANCE ENABLED** in the **AFC** top-bar menu or on **TUNE > PREFERENCES** to disable or enable guidance globally.

## Ascent

**LAUNCH** flies either **UPFG** (the Space Shuttle's ascent guidance) or **convex ascent** to a target periapsis, apoapsis, inclination and LAN. You can optionally hold the argument of periapsis (otherwise insertion happens where delta-v cost is lowest), set a launch window, set a g-limit and reserve propellant for a returning booster.

- **Target rendezvous:** Launching to a target craft flies a co-elliptic chase orbit below it.
- **Plane and window checks:** **LAUNCH** refuses an inclination the launch site cannot reach (and names the nearest reachable inclination) and refuses a target-plane launch outside its window (and reports the next window time).
- **Attitude and fins (`LAUNCH > GNC`):** **AFC ATTITUDE CONTROL** (on by default) lets AFC steer ascent with gimbals first and RCS for the remainder against aerodynamic moments; switching it off hands attitude steering to the stock flight computer. **STEER WITH FINS** (off by default) lets AFC include aerodynamic control surfaces during ascent.
- **Staging and fairings:** Staging runs through [automatic staging](burns-and-staging.md#automatic-staging), including independent payload fairing release.

## Launch to a moon

**THEN** on **LAUNCH** picks what follows the ascent: *Stay in orbit*, a flyby of a moon or an orbit of a moon (every moon of the launch body is listed), with **PERIAPSIS AT MOON** below it (`100 km` by default).

- With a moon picked and no **TARGET**, AFC sets the launch plane for the moon and arms **LAUNCH** for its window: the moon's own plane when the launch site passes under it, or the plane just above the site's latitude that reaches the moon soonest.
- After ascent, AFC plans the injection burn from the parking orbit, verifies the flown orbit and plans up to two small mid-course corrections (a `0.1 m/s` injection error can move moon periapsis by more than `100 km`). For a moon orbit, AFC then plans the capture burn at periapsis (circular, or elliptical if delta-v is limited).
- Stock **AUTO** flies each burn and AFC warps to each one for the focused craft. If stock's low-battery warning interrupts an AFC warp during a moon chain or deorbit, AFC offers to resume warp.
- Planning a manual burn, editing or deleting a chain burn, turning **AUTO** off, switching **THEN** back to *Stay in orbit*, starting another controller or disabling guidance stops the chain and leaves unexecuted burns planned with **AUTO** off.
- A parking orbit far out of the moon's plane is refused with the plane angle and delta-v cost.

## Booster return and boostback

A stage that separates with a command pod can fly back to a landing site after separation:

- Under **LAUNCH > BOOSTER RETURN**, assign each returnable stage either a named landing site (**RETURN TO**) or **OPTIMAL RETURN** (places a downrange drone-ship target during the climb solve and freezes it at lift-off). AFC sizes the booster fuel reserve from the solved climb.
- **LAND > BOOSTBACK** flies a separated booster back toward its target site with a settling burn, flip, boostback burn and entry attitude guided by an atmospheric impact predictor.
- The boostback glide hands over automatically to **RETRO BURN** (the 3-DOF glide and landing burn), which then hands the final seconds of the burn to **TOUCHDOWN** (6-DOF).

## Landing and deorbit

**LAND** provides six ways down in mission order, all sharing the selected landing site and showing a clickable path strip for each step's settings (see [Landing sites for mod authors](landing-sites.md) to add custom pads or barges):

- **DEORBIT** flies the full chain from orbit. On atmospheric bodies, **DEORBIT** plans an entry burn to **ENTRY PERIAPSIS** (timed for the site when **AIM AT SITE** is enabled, using a Lambert transfer when within 25 % extra delta-v) and hands over to **ORBITAL ENTRY** at burn end. On airless bodies, **DEORBIT** flies the deorbit burn, braking descent and **TOUCHDOWN** (6-DOF) to contact.
- **ENTRY/BRAKING** starts **ORBITAL ENTRY** in air (belly-first energy-domain guidance with heating, dynamic-pressure and load limits; fixed `55 deg` AoA by default, or Mach-scheduled pitch trim with **TRIM AoA** enabled) or the braking burn on airless bodies without a deorbit burn first.
- **GLIDE** selects how a craft with usable landing engines finishes an atmospheric descent: **FLIP LANDING** (default after orbital entry: bellyflop 3-DOF terminal descent handing over to **TOUCHDOWN** for the powered flip and landing burn) or **RETRO BURN** (default on **LAND NOW**: engine-first 3-DOF glide and landing burn handing over to **TOUCHDOWN**). Craft without usable landing engines (or whose engines are dry) arm fitted parachutes at handover, or hold entry attitude if none are fitted.
- **LAND NOW** starts landing from the current state, using **TOUCHDOWN** directly or **RETRO BURN** / **FLIP LANDING** first when falling through an atmosphere.
- **Touchdown guidance (6-DOF)** models vehicle rotation, handling high-inertia boosters, atmospheric descents, bellyflop flips and RCS-only craft (no gimbal required). Its plan ends where the lowest point of the craft meets the ground, so craft that cannot hover still touch down softly. Craft without engine roll torque land upright at whatever heading and roll rate they arrive with.
- **PILOT (`AFC MANUAL INTERVENTION`):** On the gauge strip above the stock Autopilot Settings panel, selecting **AFC MANUAL INTERVENTION** flies pitch, yaw and roll keys as turn-rate commands (`30%`, `50%` or `80%` of measured authority) with attitude hold on release, stopping any active AFC mode or stock **AUTO** burn (keeping a burning engine lit under manual control). Select **STOCK** to return the keys to the stock flight computer. Each stretch of hand flying is logged to `navbox-logs/<time>-hand-flying.csv`.
- **No cut on a gust:** A craft that can hover and is flying a live touchdown plan is not cut for a brief climb; it throttles instead.
- **G-FOLD fallback:** If touchdown guidance has no plan in the air for `6 s`, G-FOLD (a point-mass solver) takes over automatically if the craft qualifies (airless body, throttling liquid engines and a gimbal). AFC refuses before the deorbit burn if neither solver can fly the craft and states why.
- **Landing legs (`LAND > LEGS`):** Deploys landing legs when time to touchdown on the active plan's clock equals leg deploy time plus **BUFFER** (`1.0 s` default).
- **Gimbal-only burn steering:** With **STEER BURN WITH GIMBAL** enabled (default, under **LAND > DEORBIT > GNC**), a landing burn on gimballed engines with pitch/yaw authority switches RCS off during the burn so the gimbal steers alone, then restores RCS when the engine shuts off or the mode ends.
- **Post-touchdown attitude:** After touchdown, attitude remains in **MANUAL** so RCS does not push the landed craft.

## Orbital entry and the flip landing

**ORBITAL ENTRY** flies a belly-first entry from orbit (or from any point in the air) to a hand-over low in the atmosphere. With **FLIP AFTER ENTRY** (the default), **BELLYFLOP** then flies the belly-first fall towards the site and touchdown guidance flips the craft under power and lands it. The head shows the entry's phase (`SWEEP`, `ENTRY`, `HOLD`, `BELLYFLOP`) and its status line, and under bellyflop the time to the ground. Click a step of the **LAND** path to see its settings.

- **The aimed entry burn:** With **AIM AT SITE** on (default), **DEORBIT** times its burn so the site sits **AIM IN CORRIDOR** (`0.5`, the middle) of the entry's corridor when the craft reaches the air. It searches the next **AIM HORIZON** (`24 h`) for the first pass near enough the site for this craft to turn out, with **AIM CROSSRANGE MARGIN** (`1.1`) to spare: the most it can cover banking one way all the way, worked out for each pass (the planet's turn helps one side and costs the other) and checks one entry plan from the predicted start before it commits. Where a Lambert burn to the entry point costs at most 25 % (at least `10 m/s`) more, it takes that instead, which can also trim crossrange. Off, the burn goes at the next chance.
- **The entry's limits:** The plan stays inside **MAX DYNAMIC PRESSURE** (`16 kPa`), **MAX LOAD** (`2.5 g`) and **MAX HEATING** (`440 kW/m²`, the Space Shuttle's, estimated with Sutton-Graves at **NOSE RADIUS** `1 m`), each as an altitude the plan stays above, with the least heat load. Set a limit to `0` to switch it off. KSA does not heat craft yet, so the heating limit only shapes the path. The limits are soft: a craft that cannot loft to a limit flies as near it as it can, and the site wins over the heating limit.
- **What the entry can reach:** **LEAST HEATING** shows the lowest peak heating this craft can fly from where it is; a **MAX HEATING** below it is marked `OVER THE LIMIT` on that row. When the site lies outside the corridor, the bug on **ENTRY TRAJ** is past the `HIGH ENERGY` line (closer than the most drag can stop at) or the `LOW ENERGY` line (further than the craft can glide).
- **Attitude:** The entry flies **ENTRY AoA** (`55 deg` from nose first) throughout. **TRIM AoA** (off by default) flies the pitch-trim angle at each Mach from the belly-first aero sweep instead, between **TRIM AoA MIN** (`40 deg`) and **TRIM AoA MAX** (`70 deg`). **BELLY AXIS** picks the side that faces the air (`0`, the craft's own belly, +Z). AFC's own attitude controller flies the flaps and, with **ENTRY RCS** on, the RCS, which holds an axis inside **RCS DEAD BAND** (`4 deg`) so the flaps do the steady work.
- **Hand-over:** The entry's plan ends at **HAND-OVER MACH** (`5`) and **HAND-OVER ALTITUDE** (`38 km`). Bellyflop solves in the background from **BELLYFLOP FROM MACH** (`10`) and takes over at its first plan that reaches the site; until one comes, the entry holds its attitude at the hand-over. With **RETRO BURN** instead, the entry aims its hand-over **RETRO AIM SHORT** (`30 km`, an estimate) short of the site and the craft turns engine first for the retro burn. A craft with no engine to land on (no throttleable engine with propellant: solid motors such as a launch escape tower do not count) arms its parachutes at the hand-over, or holds its attitude (**HOLD > YOU FLY**) if it has none.
- **Bellyflop:** Falls belly first onto a point **BELLYFLOP AIM SHORT** (`50 m`) short of the site, the ground the flip and landing burn cover. For a tower catch that point is on the tower's side, whatever direction the craft comes from: it falls there with its nose toward the catch and flips over the tower. It steers with pitch (**BELLYFLOP PITCH UP** `55 deg`, **BELLYFLOP PITCH DOWN** `20 deg`) and bank (**BELLYFLOP BANK** `45 deg`, never more than the flaps can hold), re-solving every **BELLYFLOP RE-SOLVE** (`1 s`). It steers mostly by turning its lift with yaw rather than holding bank, holds its roll first, and over its last 30 s levels out, so the craft comes to the flip wings level and falls the last of the way belly flat onto its aim.
- **The flip and landing burn:** From **TOUCHDOWN FROM** (`45 s`) before bellyflop's plan reaches the ground, touchdown guidance solves on standby. It takes the craft a second before its plan turns 15 deg from the attitude bellyflop flies, and at the latest 5 s before its ignition. The landing engines chosen on **LAND** are switched on first. Touchdown guidance waits for the craft's flap tables before it plans.
- **BELLYFLOP DIRECT:** Engaging **ORBITAL ENTRY** already past the hand-over (for example from a save in the low air) skips the entry and starts at bellyflop, which takes the craft at its first plan. The craft holds the attitude it has until then.
- **Fast arrivals:** An arrival from a moon or another planet is faster than an orbit, and would skip out of the air again. **ORBITAL ENTRY** then points the lift down to hold the craft in the air until it is slower than an orbit, and goes on as usual from there. The status shows **FAST ENTRY** with the highest load ahead and the range to go. It works only between two entry angles, so aim with the [mission planner](maneuvers.md#mission-planner). **TOO SHALLOW** means that the craft skips out, and **TOO STEEP** that it does not pull out. This part has not flown in the game yet.
- **AEROPASS:** Tick it under **ENTRY/BRAKING** to go through the air and out again, to the apoapsis in **EXIT AP**, instead of to a site. From an arrival this captures in one pass. From an orbit it is one drag pass. Raise the periapsis at the apoapsis afterwards, because it is still in the air. **SET AEROPASS** in the mission planner can also ask for a pass that goes on to another body. The row then shows **V INF OUT** instead of **EXIT AP**. The switch goes off after the pass. Not flown in the game yet.
- **ENTRY TRAJ:** The **ORBITAL ENTRY** picture is a Shuttle-style entry display: range to go against speed between the `HIGH ENERGY` and `LOW ENERGY` lines, which run down to the site, the bug with its trailers, and the drag error in the guidance box. A roll reversal flashes in white on the plot. While the entry flies it also opens in a window of its own; **POP OUT** brings the window back after you close it.
- **Logs:** Each entry writes `<run>-orbital-entry.csv` (a row every 0.5 s) and `<run>-orbital-entry-plans.csv` (every published plan) to `navbox-logs` beside entry guidance's files.

### Aero data

Orbital entry, bellyflop, the retro burn and touchdown guidance fly on aero tables that AFC measures from the craft's own mesh: an **aero sweep**. A craft has one sweep, shared by every mode, covering engine first, nose first and belly first.

- A sweep runs in two passes. A coarse pass gives a usable table first, and a fine pass replaces it a little later. The control surfaces are swept last. A mode that starts on the coarse table moves to the fine one on its own. It flies without its fins or flaps until the surfaces are done.
- While a sweep runs, an amber band under the stock altitude counter shows where it is, with the console closed too:
  - `GENERATING AERO DATA: READY IN ~x (ESTIMATE)`: the craft has no table yet.
  - `REFINING AERO DATA ~x (COARSE TABLES IN USE)`: the fine pass is running.
  - `SWEEPING CONTROL SURFACES ~x (NOT FLOWN YET)`: the surfaces are being swept.
  - `LOADING AERO DATA`: a saved sweep is being read back.
  
  The estimate is the sweep's own work, counted before it starts, at the pace it is measured to run. A sweep of a shape the craft no longer has, such as the stack's after staging, drops out of the band.
- When the craft is swept, each craft the next two staging rows will make is swept too, ahead of time, at low priority: the pieces they drop, and the craft left behind (whichever side keeps the vehicle). Only pieces with a control module are swept, so interstages and fairings are skipped. A booster finds its body tables waiting after separation. If it has fins or flaps, it is swept ahead on the finer mesh KSAero gives a finned craft, so its tables match its own, and it sweeps itself again behind them to get its surfaces.
- The convex ascent's SOLVE plans on the coarse table as soon as it is there, so you can launch without waiting for the refinement; the fine table, when it arrives, is what the flight controls on.
- A finished sweep is kept in memory for the session and saved to disk in `afc-aero-tables` (in the game's documents folder, beside the saves), one gzipped file per craft. The same craft with the same mesh, control surfaces, body and belly side loads it instead of sweeping again, in this game session or a later one. Burning fuel does not start a new sweep: the moments are moved to the new centre of mass. Cached sweeps are cleared when the star system changes, a damaged file is ignored and the craft swept again, and files saved by builds before the store's version 2 (#332) are swept again once.
- **TUNE > DIAG > AERO SWEEPS** lists each sweep job, its state and where its tables came from (swept, cached or disk).

### Belly-flop balance in the editor

The vehicle editor shows a **BELLY-FLOP BALANCE** window: where the centre of pressure sits against the centre of mass when the craft falls belly first, so you can balance it before it flies. For angles of attack from 30 to 90 deg, at Mach 5 or 1.5, it gives the pitch moment coefficient, the centre of pressure from the centre of mass, L/D, and how far the centre of mass must move (towards the nose or the tail) to trim there with the flaps at rest. The belly is the craft's +Z by default; -Z, -Y and +Y can be picked.

## Landing engines

Choose which engines fire for landing without changing launch or boostback staging. Open **LANDING ENGINES** on **LAND** or on a booster row under **LAUNCH > BOOSTER RETURN**:

- **Aft engine map:** Shows an aft-view diagram of the craft's engines (`LANDS`, `STAYS OFF`, `NO GIMBAL`, `IN THE CHOICE`, plus live `SWITCHED ON`, `FIRING`, `NO PROPELLANT`). Click any engine dot to toggle it directly (custom selections appear as `CUSTOM N`).
- **Automatic suggestions:** A table lists **AS STAGED** alongside symmetric engine subsets with engine count (`N`), `HOVER` TWR, `BRAKE` TWR, a verdict (`OK`, `NO HOVER`, `WEAK`, `TOO WEAK`, `OFF AXIS`) and a `BEST` marker. Click any row to select it immediately.
- **Manual flight and staging:** During manual flight on **LAND**, click **APPLY NOW** to switch on the chosen landing engines immediately (stock engine switch and throttle still control firing). For a returning booster, AFC activates the selected landing engines during the glide, verifies propellant and uses them for entry and touchdown.
- **PARK IDLE ENGINES:** Tilts the nozzles of unlit engines outward away from lit engines during a landing burn (visual only; lit engines steer normally).

## Hover

**LAND > HOVER** holds a controlled terminal hover and descends to touchdown. Hover refuses craft whose thrust at minimum throttle exceeds weight (`TWRmin > 1`), because such craft climb whenever lit; G-FOLD and touchdown guidance fly those craft directly to touchdown instead of handing over to hover.

Use the console nudge buttons to shift the hover aim. Numpad nudges are off by default because KSA uses numpad digits for HUD layouts; enable **NUMPAD NUDGES THE HOVER** on **TUNE > PREFERENCES** to nudge with the numpad while hovering regardless of the active console page.

## Touchdown guidance's last metres

Touchdown guidance's settings are on **TUNE > LANDING > TOUCHDOWN**. The ones that shape the end of a landing:

- **Landing funnel (LIMITS):** The plan comes down inside a funnel over the site, as well as the **GLIDE SLOPE** cone: at most **FUNNEL AT CRAFT LENGTH** (`20 deg` from vertical) below the craft's length, **FUNNEL AT 300 M** (`30 deg`) at 300 m and **FUNNEL AT 1000 M** (`60 deg`) at 1000 m. It shapes the approach rather than refusing a plan: a craft handed over wide of it comes in along it. Set **FUNNEL AT CRAFT LENGTH** to `0` to switch it off.
- **LAST SECONDS SMOOTH (LIMITS, `0.3`):** Prices tilt and pitch and yaw rate over the last 3 s of the burn, so the craft arrives already upright and still instead of squaring up at the last moment. `0` switches it off.
- **The end of the plan:** The plan aims to end upright, with no pitch or yaw rate, at `0.3 m/s` of sink, on the site. Each of these is priced rather than forced, so a plan that cannot meet one exactly still lands. It also keeps a sideways speed, turn rate and tilt at the end that would not tip the craft over its narrowest stance, keeps sinking at least `0.5 m/s` until the last metre, plans its turns at up to `40 deg/s`, and does not let its ignition slip more than `0.2 s` later than it promised.
- **CUT SUPERVISOR (on):** A watchdog over the last metres, beside the plan. With the legs within **CUT HEIGHT** (`2 m`) of the ground, it cuts the engine once the craft has failed by **CUT SHORTFALL** (`0.3 m`, less lower down) to sink at its target (**CUT SINK**, but never more than `0.24 m/s`), so a craft that stalls just above the ground drops the rest. When the plan ends with the legs within `0.1 m` of the ground, it cuts at once. **CUT WATCH HEIGHT** (`5 m`) is where it starts watching. After a cut the engine stays off. The game log says why it cut and how fast the drop lands. The legs' height is taken at the attitude flown, so a tilted craft's lowest leg counts.
- **After bellyflop or a glide:** Touchdown guidance takes the craft a second before its standby plan turns 15 deg away from the attitude flown (or 5 s before its ignition at the latest).

## Control, aborts and saved settings

- **Limits:** Guidance plans respect both the configured g-limit and KSA's structural load throttle limit.
- **Control and takeovers:** Guidance claims a craft only when you click a page commit button and releases it on abort, manual attitude takeover or arming a stock Auto burn. A commit that would take a craft from another running guidance mode asks first.
- **Aborts:** Aborting during powered descent, terminal hover or an entry landing burn leaves the engine throttle as-is so the craft does not drop. All other aborts (including aborting entry guidance during the unpowered glide) cut the engine.
- **Time warp during solves:** AFC holds simulation speed at 1x while solving a launch plan or planning a deorbit burn, then restores your previous speed unless entering a burn, armed launch or coast to a planned burn.
- **Countdown and diagnostics:** A green `SEPARATION T-` band appears under the altitude counter before stage separation even with the console closed. Detailed solver telemetry lives under **TUNE > DIAG** (`ASCENT`, `BOOSTBACK`, `AERO`, `ATMOSPHERE`, `G-FOLD`, `LOG`, `FLIGHT PLAN`).
- **Saved settings:** Per-craft settings on **LAUNCH**, **LAND** and **TUNE** (target orbit, ascent method, **THEN**, landing site, legs, **PLAN ON MAP** and non-default tuning values) are saved with the game save in `afc-craft-settings.toml` and restored on load (even after renaming the craft), without auto-starting any mode. LAN is not saved because it starts over the launch site. Global UI preferences (**SHOW IN MAP**, **SHOW IN WORLD**, console layout) are saved in `ui.toml`.

The native solvers `clarabel_c.dll` and `scs.dll` ship with the mod. See the [guidance developer documentation](../guidance/README.md) for the solver architecture and mathematics.
