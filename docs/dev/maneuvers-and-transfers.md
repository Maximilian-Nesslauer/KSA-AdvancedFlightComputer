# Maneuvers, transfers and burn planning

AFC extends KSA's stock orbital planning with seven subsystems under `AdvancedFlightComputer/Features/`: quick-tools (`ManeuverTools`), multi-pass burn splitting (`MultiPass`), flyby B-plane targeting (`Flyby`), porkchop transfers and moon course corrections (`Transfer`), lunar launch-window geometry (`MissionPlanner`), hyperbolic comet support (`HyperbolicTargets`), and pre-burn turn-warp / pointing diagnostics (`Burns`).

## Quick-tool solvers (`ManeuverTools`)

`OrbitManeuvers` computes impulsive maneuvers returning `ManeuverResult(DvCci, DvVlf, BurnTime)` and refines them for finite burn duration via `FiniteBurns.Refine`:

- **Apse and circularization tools:** `ComputeSetPeriapsis` / `ComputeSetApoapsis` apply vis-viva at the opposite apse on bound orbits; `ComputeCircularize` delegates to `OrbitalTransfers.DvCciToCircularize` for `Eccentricity >= 0.001`.
- **Plane changes:** `ComputeMatchInclination` and `ComputeSetInclination` apply a speed-preserving quaternion rotation (`QuaternionEx.AngleAxis`) at AN/DN (`relInc >= 0.001 rad`).
- **Burn chaining (`PlanningBasis.For`):** anchors new single burns onto the post-burn conic of `BurnPlan.FindFinalNontrivialBurn()`, clamping `Earliest` to `max(finalBurn.ImpulseTime, patch.ConicStartTime)`.
- **Orbit right-click integration (`Patch_BurnContextMenu_Launcher`):** a Harmony transpiler on `BurnContextMenu.Draw()` injects the AFC launcher inline and into the `"At Periapsis"` / `"At Apoapsis"` submenus.

## Multi-pass burn splitting (`MultiPass`)

`Splitter` splits any maneuver (`MaxPasses = 10`, `EqualDv` or `EqualBurnTime`) across `SequenceDrain` (multi-stage Tsiolkovsky propellant accounting) without exceeding available propellant.
Steering loss for a constant-inertial-attitude burn spanning orbital fraction $r$ is estimated by the Robbins sinc formula:

$$
\text{loss}(r) = 1 - \frac{\sin(\pi r)}{\pi r} \in [0, 1].
$$

### Forward-chain vs. Hohmann K-schedule

- **Apse and plane-change intents (`MultiPassForwardChainPlanner`):** iteratively solves each pass via `PassStepFactory`, refines finite burn duration, propagates a detached `FlightPlan` (8 patches, order 8), aborts on escape/encounter/impact, and advances `earliestTime = max(burnTime + 1 s, burnPatch.ConicStartTime)`.
- **Transfers (`HohmannMultiPassPlanner`):**
  1. **Real K-schedule (`BuildRealKSchedule`):** computes intermediate orbital period ratios $K_k = T_k / T_{\text{park}}$ from cumulative periapsis speed, clamped below the SOI ceiling $a_{\max} = (r_p + 0.95\,R_{\text{SOI}}) / 2$.
  2. **Integer-period phasing (`BuildSchedule`, `AdjustLastPeriod`):** rounds $\sum K_k$ to an integer number of parking periods so the final departure lands on the target window $T_{\text{final}}$, absorbing rounding into $K_{\text{priors}-1}$ while enforcing $K_0 > 1.01$, strict monotonicity $K_k > K_{k-1}$, and typed `PassPlanFailure` diagnostics (`FuelShort`, `SoiCeiling`, `ParabolicVp`, `TimeBudget`, `KFloor`, `NonMonotonicK`).
  3. **Departure shifting (`PrepareShiftedInput`):** for same-parent transfers where $T_{\text{final}}$ is too close (`< now + kTotal * T_park + 30 s`), shifts departure forward by integer parking periods and scans `64` Lambert flight times for a clean minimum-delta-v window.
  4. **Out-of-plane allocation (`AllocateAbsoluteThetaSchedule`):** allocates absolute plane-rotation shares across passes with zero radial delta-v on prior passes to preserve periapsis direction.
- **Execution (`PassCompletionPatch`, `MultiPassRegistry`):** ticked in `SharedVehicleHooks.TickVehicles` and notified on `FlightComputer.RaisePendingAlerts`. Re-engages Auto on subsequent passes, handles post-load burn reconciliation (`MaxAwaitingMaterializationTicks = 4`; a run whose burn is still missing or out of tolerance after `MaxReconcileAfterLoadTicks = 5` is cancelled with a warning), cancels cleanly on external delete or zero usable propellant, and persists active runs atomically in `<LocalMods>/AdvancedFlightComputer/multipass.toml`.

## Flyby targeting and moon course corrections (`Flyby` and `Transfer`)

### Closed-form B-plane and patched-conic refinement (`FlybyTargeting`)

For a target periapsis radius $r_p$ (`Surface`, `Center`, or `Atmosphere`) and approach speed $v_{\text{SOI}}$, the B-plane impact parameter is:

$$
v_p^2 = v_{\text{SOI}}^2 - \frac{2\mu_{\text{target}}}{r_{\text{SOI}}} + \frac{2\mu_{\text{target}}}{r_p},
\qquad
b = \frac{r_p\,v_p}{v_{\text{SOI}}}.
$$

`SolveOffsetTransfer` seeds from a center-aimed `SuperiorLambert` transfer, runs `3` fixed-point iterations updating closest approach time, $v_{\text{SOI}}$, and aim point $\mathbf r_{\text{aim}} = \mathbf r_{\text{target}} + b\,\hat{\mathbf d}_{\text{side}}$ (`Inner`, `Outer`, `North`, `South`, rejecting sides with alignment `< 0.15`), and then runs up to `4` `PeriapsisCorrections` against `PatchedPeriapsis` (60-step SOI entry bisection) to remove the ~6 % patched-conic hand-off bias.
`HohmannFlybyUI.BuildPreview` propagates the finite burn and blocks `CREATE` if predicted periapsis drops below `MinFlybyRadius`.

### Porkchop sessions and moon course corrections (`Transfer`)

- **Porkchop grid (`TransferSession`, `PorkchopScores`):** evaluates a `292 x 292` Lambert grid in parallel without propagating full trajectories, flagging analytical `DepartureImpact` via `PassesPeriapsisBelow`.
- **Moon injection (`MoonInjectionPlanner`):** coarse Lambert scan (`1.5` rev, `144 x 24`) -> fine refinement of top `6` candidates (`16 x 16`, rejecting `> 1.25 * HohmannDv`) -> secant periapsis aim (`max(2 km, 3 % alt)`).
- **Mid-course corrections (`CourseCorrector`, `FlybyCourse`):** after a moon flyby departure completes and settles (`30 s` / `30` steps), checks whether periapsis is within `max(10 km, 10 % alt)`. If an encounter exists, `TryNudge` computes a central-difference gradient (`0.05 m/s` step) of hyperbolic impact parameter $b = r_p\sqrt{(e+1)/(e-1)}$ in VLF axes plus up to `6` secant steps (capped at `250 m/s`, `>= 3600 s` flight time); otherwise falls back to `TryAim`. `FlybyCourse` schedules up to `2` Manual correction nodes across candidate leads (`1800 s`, 25/50/75 %, late trims 87.5/93.75/96.875 %).

## Mission planner (`Planner`)

The MISSION view of TRANSFER plans a sequence of events with patched conics, and creates its burns one at a time.

[Transfer planning](transfer-planning.md) explains the method in full: the model, the date grid, the evolution and the moons.

- **Game-free part (`Features/Planner/Engine`):** a `PlanEvent` has a `Means` (gravity, engine or air) and an `Outcome` (start, pass on, orbit, ground or craft). The choices on the page are presets of these, made by `PlanEdit.Make`. `PlanEdit` keeps a sequence flyable after every edit. `PlanSolver` works coasts about the star through a date grid, a best-first pass from the last event to the first, and a downhill polish. `PlanTour` runs a beam search for coasts about one planet. `PlanCosts` prices arrivals, landings and rendezvous, `PlanLaunch` finds lift-offs, and `PlanScene` builds the lines of the pictures. Units are km, km/s and days.
- **Deep-space burns (`PlanRefine`):** a leg about the star leaves with a kick on top of its Lambert velocity, coasts for a share of the leg, and burns onto a second Lambert arc. Differential evolution varies the free dates, the shares and the kicks on up to four threads of low priority, starting at the best departures of the grid. A burn that saves under 5 m/s goes out. A leg with a burn stays above half the distance of its lower end. `PlannerSession` runs it after each plain solve and keeps the cheaper plan.
- **Moons (`MoonCost`, `PlanTour`):** at the arrival at a planet with a moon next, `MoonPath` says how the craft goes on. The searches about the star read what the moon costs from a table over the arrival speed and its angle to the plane of the moon. After them, `PlanTour` solves the real transfer with the apoapsis and the roll of the capture plane free, or `Phase` moves a straight arrival until the moon is there. **BEST** solves both ways and refines the cheaper. The capture at the moon can be by engine or by air. `RoutesView` hands the same estimate to the route search. `PlanJoin` fits moons that are passed on the way in or out.
- **Re-solves (`PlanNear`):** an edit solves from nothing, so the same plan comes out whichever clicks led there. **RE-SOLVE**, a picked route or row of **AIR SAVES**, and a change of a plan in flight also start from the dates and burns that are known. `PlanSolver` moves them downhill under the new limits and keeps them unless the grid or the evolution finds a cheaper plan. A plan with other legs about the star starts from the grid alone.
- **Game part (`PlannerFrame`, `PlannerSession`):** the main thread reads the bodies into a `PlanSystem` in the CCE frame of the star. A body more than `1e-4` of its distance from its ellipse at two later times is left out, with a log line. One worker solves at a time, 350 ms after the last edit. The craft is optional: `PlannerSession.StartsAtCraft` says whether the plan starts where it is, and only then do its propellant and launch hand-off count.
- **Map (`PlannerMap`, `PlannerMapOverlay`, `PlannerReadouts`, `AfcConsole.Map`):** the same pages over the map of the game. `PlannerMap` owns the switch and the camera, and skips the stock UI pass and the map grid with its own patches, because `Program.DrawUI` off would also end AFC's draw hook. `MapShortcut` is `Alt+M`: it polls ImGui, and steps back when the text of any game binding names both `M` and Alt (`KeyText`), because the format of that text is not known. The log lists the bindings with an `M` once. The overlay draws the `PlanScene` about the real body. The orbits, asymptotes and b-planes of an event stay with the stars, like the orbit lines of the game. Only a `Ground` line or mark (site, ground track, entry ring) turns with the ground, so before the event a site is not yet under the orbit that will reach it. `PlannerBurns.Drawn` hands the pictures the departure of the craft as a `CraftBurn`: the created burn with the cutoff state of the game, or else `Next` on the orbit that the search read. Without either, `PlanLeave.Place` puts the burn where the plan prices it. A burn before the departure is drawn on top of the planned way out. `CraftSpot` places the craft on a map. What the text at the corners and at the marks says is decided only in `PlannerReadouts`. `PlanPass` holds the hyperbolas and their b-planes, checked against a separate integrator.
- **Burns (`PlanFlight`, `PlanNext`, `PlannerBurns`):** the plan as it is flown, and the next burn from the state of the craft. One burn is in the flight plan at a time. `PlanRest` solves what is left of a plan after an edit in flight, `PlanAgain` solves it again after each burn about the star and `PlannerAgain` runs that in the game, and `KeptSolution` keeps the solution in the save.
- **Air (`EntryWindow`, `Aerocapture`, `PlanAir`, `PlannerEntry`):** passes through the air that go on to another body, the angles a craft can enter at, the periapsis of a capture by air and the price of a missing or thin window, and the sweep that measures the craft.
- **Limits of the events (`PlanCheck`, `PlanStatus`):** a table of `PlanQuantity` reads each solved plan again and compares it with what the events ask. A plan that breaks an active limit (`PlanLimits`) is not accepted, and `PlanClash` finds which limits clash and what each one costs. `PlanStatus` turns the result into the word in the event bar, such as **OFF LIMIT**.
- **Pages (`PlannerView`, `PlannerPicture`):** `MODE > SEARCH` shows the route search below, and `PlannerView.ShowRoute` turns the route picked into events with held dates. A refined form replaces it while the plan is still the one the route made. `StageMenu` draws the menu at the top and the list on PLAN.
- **Checks (`tests/AdvancedFlightComputer.Planner.Tests`):** `mockup.json` holds the results of the solver this was ported from. The checks compare against it and fly each leg with a separate integrator. Random plans go through `PlanCheck`, and a broken limit without a known reason fails. Set `PLANNER_SVG` to a folder to write every picture as an SVG.
- **Limits:** planets of one star, their moons, and craft around any of these. Sphere of influence effects, launch and final descent are not modelled.

## Flyby routes (`Routes`)

The route search of the mission planner searches routes past other bodies with the Yarnball engine in `third_party/yarnball`, a Rust library behind a C interface.

See [Route search: which bodies](transfer-planning.md#route-search-which-bodies) for the method.
The search creates no burn. The mission plan does, once a route is in it.

- **Search:** dynamic programming over a date grid for every flyby sequence, single-revolution Lambert legs, powered flybys. For a moon of another planet, a table of prices takes the place of the capture burn (`ArrivalPrice`). `RouteDefaults` sizes the launch window, the longest leg and the grid step from the two orbital periods, so a moon system gets hours where a planet system gets months.
- **Refinement:** one deep-space burn per leg and unpowered flybys, improved by differential evolution on several threads (`RouteJob.Refine`). `RouteSession` refines every listed route after a search, the best first, and sorts the list by score after each.
- **Game-free part (`Features/Routes/Engine`):** `YarnballNative` mirrors `yarnball.h` in SI units, `RouteSystem` and `RouteRefiner` own the native objects, and `RouteJob` runs them on threads of low priority with progress and cancel. A native handle is a checked id, and no Rust panic crosses the interface.
- **Game part (`RouteFrame`, `RouteSession`):** `RouteFrame.Find` picks the two ends and the centre. Two bodies about one centre are the ends themselves. An end at another planet's moon stands for its planet. To a moon of the start body the route starts at the craft itself. States are read at one moment in the centre's CCI frame on the main thread. The positions of every body are then compared with the game's at two later times, and a difference over `1e-4` of the orbit radius refuses the search.
- **Launch hand-off (`DepartureAim`, `RouteLaunch`):** the departure excess velocity, turned into the CCI frame of the launch body, fixes the least-inclination planes that hold it and pass over the site. `GuidanceWindow.SetRouteLaunch` keeps the direction in `VehicleAutopilotState.RouteLaunch`, and the launch window step turns it into the same `AscentPlaneTarget` that a launch to a moon uses. A picked target or moon, the departure time or the end of the ascent drops it.
- **Limits:** a sphere of influence is a point, so a route is a starting guess for a flown trajectory, and a coarse one for moons with large spheres. The departure burn assumes that the parking orbit's periapsis points the right way. Legs have at most one revolution. Unbound orbits are left out.

`tests/AdvancedFlightComputer.Routes.Tests` compares results with the engine's own, and flies each leg with an independent integrator.

## Lunar launch geometry (`MissionPlanner`)

`LunarTransferGeometry.TryNodesForInclination` solves $\hat{\mathbf n}(i, \Omega)\cdot\hat{\mathbf u} = 0$ ($A\sin\Omega + B\cos\Omega = C$) in closed form for the two orbital planes of inclination $i \ge \lvert\delta(\hat{\mathbf u})\rvert$ containing the moon arrival unit vector $\hat{\mathbf u}$.
`LunarLaunchPlanner` pairs this with `GuidanceWindow.TryLaunchWindow` (`InsertionAfterIgnitionS = 600 s`): `InPlane` targets the moon's own plane when $\lvert\text{siteLat}\rvert \le \text{MoonMaxDeclinationDeg}$; `SoonestArrival` steps forward up to `2` moon periods (200 steps) and bisects (`24` steps, `1 s` tolerance) until the parking coast holds at least one full parking orbit.

## Hyperbolic targets (`HyperbolicTargets`)

`Content/HyperbolicBodies.xml` supplies mass and SOI for interstellar comets (`Oumuamua`, `2I/Borisov`, `3I/ATLAS`).
Six Harmony patches (`HyperbolicTargets.ApplyPatches`) adapt stock's bound-orbit assumptions (`Orbit.IsBound() == false`):

1. `Patch_PopulateWithPlanets`: appends same-frame unbound targets with valid SOI.
2. `Patch_HohmannFlight`: substitutes `Periapsis` for `SemiMajorAxis` (which is `NaN` on hyperbolas).
3. `Patch_SetTransferInfo` (finalizer): catches `ArgumentException` from subtracting `NaN` period and sets `Min/MaxTransferTimeOfFlight = Hohmann * [0.3, 4.0]`.
4. `Patch_AlignmentTime`: places ideal departure at `max(TimeAtPeriapsis - HohmannToF, startTime)`.
5. `Patch_TryFindIntercept`: skips stock's +/-5 % delta-v sweep and measures closest approach via 2-pass sampling (`86400 s` coarse, `60 s` fine).
6. `Patch_FindClosestApproaches`: skips encounter searches against unbound second bodies on finite patches to avoid `NaN` period faults.

## Turn-warp and pointing diagnostics (`Burns`)

- **`TurnWarp`:** warps uncapped to `AlignmentStartTime - 30 s` (`WarpLeadSeconds`) whenever the turn is more than `90 s` away (`30 + 60`) and stock AUTO is armed. `TurnWarp.Guard()` cancels only its own warp (`Universe.AutoWarpTime == owned.End`) if the target changes or alignment drifts within `15 s`.
- **`BurnPointing` and `BurnTurnRules`:** models stock's RCS switching-line dead zone (`RestingStallEdge = 0.5 * deadband + max(rateBit^2 / authority, 10 * rateBit)`) and caches `ComputeTvcTrackSettleDuration` to classify pre-burn cautions in priority order: `RcsOff` -> `NoRcs` -> `CannotTurn` -> `StallBand` (`>= 5 deg`) -> `ShortBurn`.

## Code map

| File | Main type or method | Role |
| --- | --- | --- |
| [OrbitManeuvers.cs](../../AdvancedFlightComputer/Features/ManeuverTools/OrbitManeuvers.cs) | `ComputeSetPeriapsis`, `ComputeCircularize`, `ComputeSetInclination` | Impulsive quick-tool solvers and finite-burn refinement |
| [HohmannMultiPassPlanner.cs](../../AdvancedFlightComputer/Features/MultiPass/HohmannMultiPassPlanner.cs) | `BuildRealKSchedule`, `BuildSchedule`, `PrepareShiftedInput` | K-schedule phasing, SOI clamping, departure shifting |
| [MultiPassForwardChainPlanner.cs](../../AdvancedFlightComputer/Features/MultiPass/MultiPassForwardChainPlanner.cs) | `Plan` | Detached flight-plan forward chaining for apse/plane splits |
| [FlybyTargeting.cs](../../AdvancedFlightComputer/Features/Flyby/FlybyTargeting.cs) | `ImpactParameterForPeriapsis`, `SolveOffsetTransfer` | B-plane targeting and patched-conic periapsis refinement |
| [MoonInjectionPlanner.cs](../../AdvancedFlightComputer/Features/Transfer/MoonInjectionPlanner.cs) | `TryPlan`, `TryPlanCorrection` | Lunar Lambert grid search and VLF impact-parameter nudging |
| [RouteFrame.cs](../../AdvancedFlightComputer/Features/Routes/RouteFrame.cs) | `RouteFrame.Find`, `Read` | Bodies of the game as input of the route search |
| [CourseCorrector.cs](../../AdvancedFlightComputer/Features/Transfer/CourseCorrector.cs) | `CourseCorrector`, `FlybyCourse` | Post-departure settle check and automatic correction scheduling |
| [LunarLaunchPlanner.cs](../../AdvancedFlightComputer/Features/MissionPlanner/LunarLaunchPlanner.cs) | `LunarTransferGeometry`, `LunarLaunchPlanner` | Closed-form launch-plane nodes and soonest-arrival bisection |
| [HyperbolicTargets.cs](../../AdvancedFlightComputer/Features/HyperbolicTargets/HyperbolicTargets.cs) | `ApplyPatches` | Six Harmony patches enabling unbound comet transfers |
| [TurnWarp.cs](../../AdvancedFlightComputer/Features/Burns/TurnWarp.cs) | `TurnWarp`, `BurnPointing` | Pre-turn warp ownership and RCS/TVC pointing diagnostics |
