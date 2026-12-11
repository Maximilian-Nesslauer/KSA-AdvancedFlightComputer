# Tower catch

A tower catch brings a returning ship down onto the arms of a launch tower instead of onto the ground.
AFC flies the ship. The tower's own plugin, KSAStarbase in the KSAStarship mod, flies the arms.
Neither commands the other.
They share three things: the catch's geometry, declared in a catch file; AFC's published touchdown plan, which the tower reads as a forecast; and a short contact report, Held or WaveOff, that the tower sends back.

The design rule is that **a catch is a ground landing at chopstick height**.
The ship's plan ends with its catch pins on the rail top, as a landing's ends with its legs on the pad.
A catch adds as few rules as it can to that landing, mainly keep-outs that keep the hull off the tower.

![A catch: the ship lit and coming down between the tower's chopsticks](../reference-material/images/chopstick_catch.webp)

!!! info "On `main`; flight records from 2026-11-29"
    The AFC side of the catch is on `main`: PR #346 (merged 2026-11-30) and PR #348 (merged 2026-12-01).
    The tower side is KSAStarship's (KSAStarbase) and cannot be checked from this repository. [The tower](tower.md) page has not been re-checked since 2026-11-29.
    The flight records and figures in this section are from the 2026-11-29 flights and are kept as **as flown** history.
    Code is cited as `File.cs:line` in the 2026-11-29 trees, as evidence for a claim. Those line numbers drift; material added since cites names only.
    Each page marks what has changed since as **Since 2026-11-29**. Most of it was checked offline and in the harness; few of these changes have been flown in the game.

## Pages

| Page | What it covers |
| --- | --- |
| [Approach](approach.md) | Bellyflop and its catch yaw reference, the hand-over to touchdown guidance on a committed ignition, the ignition search, the catch probe (off by default), the coast and the flip about the pin axis, the thrust reserve and turning authority, the landing burn's catch corridor and its hull-point keep-outs, and where the plan ends. |
| [The last metres](contact.md) | What happens after the plan: the post-plan rules that cut the engine, the floor thrust-to-weight near 1, the stall cut, the arms' gate on every post-plan cut, the wave-off's budget, a lost plan, Held, Cradled and WaveOff, relights and the wave-off. |
| [The tower](tower.md) | KSAStarship's side, as of 2026-11-29: the tower's states, its ready pose, the arms' drive and governor, the closing schedule, the sprung strips, the pads, the stall contact, seating, clamping and aborts. It has an interactive model of the tower logic. |

## Words used on these pages

**Pins** or **fitting.** The parts of the ship that rest on the rails. On the Starship they are on its wing line (the span), about 14 m above the centre of mass.

**Catch point.** This has two meanings, and they differ by 3 m.

- To **AFC** and the catch file (`mod/AfcCatchPoints.toml`), the catch point is the **rail top**: where the underside of the pins is meant to arrive.
- To the **tower**, the catch point is `offsetBelowPinsM` = **3.0 m below the pins' underside** (`Core/CatchSpec.cs:157-158`, `mod/KSAStarbaseTowers.toml:230`). The tower's `Dz` is that point's height above the rail top. A seated ship reads $D_z = -3.0$ m. Pins on the strip tops read $D_z = -2.6$ m.

These pages give heights as **pins above the rail top** where they can, since that is the same for both.

**Site frame.** AFC's catch frame has the catch point at the origin and $z$ up. On the OLIT-1 tower $+x$ is the open side (east), the tower stands at about $x = -32$ m, and the rails run north to south.

**Plan-flown** means the SCvx touchdown plan commands it.
**Rule-flown** means one of the rules that run after the plan, or instead of it, commands it.
SCvx never flies a rule-flown phase. In the logs the boundary is the line "TOUCHDOWN AT PLAN END WITHOUT CONTACT … FLYING TO CONTACT", or an engine cut by a rule.

## The sequence

The chart is the sequence on `main`; the table below it marks what was different as flown on 2026-11-29.

```mermaid
flowchart TD
    E([Entry glide]) --> B[Bellyflop<br/>belly-first glide, pins turned onto the catch line,<br/>aimed 50 m out on the tower's side, nose toward the catch]
    B -->|45 s before its ground| S[Touchdown standby<br/>solves, flies nothing;<br/>ignition search about once a second]
    S -->|hand-over rules,<br/>on a committed ignition| C[Touchdown coast<br/>ignition locked by the search,<br/>nozzle to the burn's deflection]
    C --> F[Flip about the pin axis<br/>landing burn in the catch corridor:<br/>thrust reserve, 60 % torque,<br/>keep-outs at four hull points]
    F -->|plan end: pins on the rail top,<br/>0.3 m/s sink| R[Post-plan rules<br/>arrival, drop, stall cut,<br/>behind the arms' gate]
    R -->|pins off the arms| W[One re-solve to the axis,<br/>then wave-off]
    F -.->|strips met 0.4 m above the plan end| K
    R -->|engine cut| K[Sprung strips arrest the fall]
    K -->|both strips bearing, 3 readings| H[Held: AFC cuts and ends the landing]
    H --> T[Tower: SEATED, CLAMP, HOLD]
```

| Phase | Who flies the ship | What ends it | Tower at the same time (as flown, 2026-11-29) |
| --- | --- | --- | --- |
| Bellyflop glide | Bellyflop's planner (3-DOF, belly first). For a catch, its yaw prices pull the pin line onto the catch line. It aims BELLYFLOP AIM SHORT, 50 m, out on the [tower's side](approach.md#the-towers-side-whatever-the-approach-2026-12-11) with the nose toward the catch (0 m as flown). | Hand-over to touchdown guidance | ARM: the carriage goes to CATCH-READY (−13 m), then ARMED drives the arms to the 8.6 m standoff. |
| Touchdown standby | Still bellyflop. Touchdown guidance solves from 45 s before bellyflop's ground in a tightened corridor and writes nothing. Since 2026-11-29 the ignition search runs on its own worker about once a second. | The hand-over rules: ignition − 5 s, the turn-away, the corridor margin, or bellyflop's ground − 12 s. As flown, a catch's plan rules waited until 25 s before bellyflop's ground; since 2026-11-29 they wait for a **committed ignition**. | ARMED, waiting. The arms do not chase a hull that is not near the arms' band. |
| Coast and flip | **Plan-flown.** As flown, the catch probe could swap the plan for a lower, harder-braking one. Since 2026-11-29 the **ignition search** locks the latest physical ignition and puts its plan in, and in the last 3 s of coast the nozzle goes to the burn's deflection. The flip turns about the pin line. | Ignition | ARMED. Each arm holds itself open where the hull, or its flaps, will come past. |
| Landing burn | **Plan-flown**, inside the catch corridor: a funnel, keep-out boxes and a mass floor, with a twist price. Since 2026-11-29: a **thrust reserve** (0.90 of the lit thrust once lit), at most **60 % of the torque**, keep-outs at **four hull points**, and a late tilt price. | The plan's end, with the pins on the rail top | TRACK from pins about 19 m: the arms follow a 1:4 closing line. CLOSE at pins about 2 m. The snug starts at pins 1.4 m. |
| Strip stroke (0.40 m) | **Still plan-flown at first.** The plan ends at the rail top, so the pins meet the strip tops 0.4 m before its end. The plan does not model the strips. | A post-plan rule fires, or Held arrives | The strips push the ship as a spring and damper force. |
| After the plan | **Rule-flown**: the arrival rule, then the drop rule (cut when a fall ends below 3 m/s), the stall cut, or the no-plan law. Since 2026-11-29 every post-plan cut waits behind **the arms' gate** (pins within 0.8 m and 8°); outside it, one re-solve toward the axis, then a wave-off. | Engine cut | The strips arrest the fall. |
| Held | Nobody: AFC cuts the engine (if still lit), lets go of the steering and ends the landing. | — | CONTACT after 3 readings, then SEATED, CLAMP at 100 kN, and HOLD. |

## How it flew on 2026-11-29

- **Four catches, 13:20 to 13:36,** all held. In every one the engine was cut by AFC's post-plan **drop rule**. AFC logged the touchdown 0.08 to 0.24 s after the cut. The logs have no Held column; the tower replays put Held within 0.03 s of that touchdown (0.11 s at 13:24). None of these four ended on Held from a lit engine. One (13:36) crawled for 9.4 s at the plan's 0.5 m/s descent floor, 2.3 to 2.5 m off the axis by AFC's reckoning (2.5 to 2.8 m by the tower's), before the drop. That crawl was plan-flown.
- **15:01 was lost.** Accepted plans carried small sideways velocity defects all in one direction, and nothing fed the sideways error back, so the ship drifted from 2.5 to 6.7 m off the axis across the arms. AFC's plan-end arrival rule and drop rule then cut the engine 7.3 m off the axis, over no strip. The single relight gave no thrust, and the ship fell 5.8 m to a 16 g stop. What it struck is inferred: most likely a forward flap on the starboard arm. See [The last metres](contact.md#the-defect-gate-and-the-lost-catch).
- **15:09:** bellyflop handed over at 1793 m on a 55 s standby burn; the probe found no better plan, and the 55 s burn lit at 1537 m (`CatchApproachRules.cs:85-87`). The sources used here do not say how it ended.
- **15:11 was caught.** Bellyflop handed over at 1559 m, 33 s before its ground, on a swung standby plan; the probe found a plan lit 25.5 s later (`CatchApproachRules.cs:85-87`, `:108-109`). By the user's account the arms sat ARMED until the pins were 19 m up, went to CLOSE at pins 1.9 m and snugged at 1.4 m, and the engine was cut on **Held**, 3 s after the arms first moved. That account was not re-checked in the logs for these pages.

The analyses behind these numbers are in the AFC repository's `reports/` folder and the session notes they cite. They are not on this site.

## Since 2026-11-29

!!! info "Since 2026-11-29: on `main`, checked offline and in the harness"
    The user's direction after the 2026-11-29 flights: the ship should drop straight into place and the arms should swing in from the sides, rather than the ship flipping high, hovering over narrow arms and creeping down. The work since then is in the `[Unreleased]` section of the [changelog](../CHANGELOG.md). Details are on each page.

    **AFC, on `main`:**

    - **Hand-over on a committed ignition**, in place of the 25 s floor and the swing test ([Approach](approach.md#committed-ignition)).
    - **The feasibility-first ignition search** finds the latest ignition whose plan is physical, locks it both ways and puts its plan in ([Approach](approach.md#the-ignition-search)). It replaces, for a catch, the probe, NO LATER IGNITION, NO LATER TOUCHDOWN and NO LIGHT ON A POOR PLAN. The coast now takes the burn's bias.
    - **A thrust reserve** before ignition and **60 % of the torque** ([Approach](approach.md#thrust-reserve-and-turning-authority)).
    - **Keep-outs at four hull points**, each grown by the hull's own reach there plus 1 m, with no cap ([Approach](approach.md#keep-out-boxes)).
    - The funnel as the file declares it (0.8 m in the test fixture), a soft late tilt price, and no final braking cap.
    - BELLYFLOP AIM SHORT 50 m, on the tower's side for a catch.
    - **Cradled**: AFC latches where the fitting is and moves its plan's end there ([The last metres](contact.md#since-2026-11-29)).
    - **The arms' gate on every post-plan cut**, the wave-off's budget, and no ground hover after a lost plan ([The last metres](contact.md#the-arms-gate-on-every-post-plan-cut)).

    **Not built:** a terminal defect gate.

    **Flown:** the changelog records in-game catches on 2026-11-30 (11:27, 12:01, 12:15, 12:17, and 12:38 to 16:07) that led to the thrust reserve, the turning-authority limit, the nozzle at ignition, the cold-seeded later search steps and the per-point hull reach. The final forms of those changes were checked offline and in the harness, not flown.

    **Tower (KSAStarship; as described on 2026-11-29, not re-checked here):** no TRACK state. The arms wait wide in ARMED (12 m standoff) and each closes on **time to go**, not on height. The first pad touch re-centres the catch on the hull, the far arm closes at once, and the tower reports a new kind, **Cradled**. A reach hold keeps both arms open when either cannot reach the hull, with aborts off too. A strip pushes only with its pin clearly over the rail. See [The tower](tower.md#round-two).

## Code map

| Side | Files (AFC on `main`; the tower as of 2026-11-29) | Role |
| --- | --- | --- |
| AFC | `Features/LandingSites/CatchPointFile.cs` | reads the catch file (`[[catch]]`, `[[fitting]]`) |
| AFC | `Features/LandingSites/CatchAimRules.cs`, `CatchApproachRules.cs` | the plan-end height and heading, the twist price, the braking cap (not flown) and the late tilt price, the fitting's place; bellyflop's aim and yaw reference, the hand-over and its committed ignition (`CatchIgnitionCommit`), the wave-off |
| AFC | `Features/LandingSites/IgnitionSearchRules.cs` | the ignition search's cadence, budget, earliest candidate, answer and commitment |
| AFC | `Features/Guidance/Modes/Bellyflop.cs`, `CatchApproach.cs`, `CatchAim.cs`, `CatchProbe.cs` | the catch through bellyflop, the hand-over, the wave-off and its budget, the probe (only with `AFC_X_FFI=0`) and the aim's life |
| AFC | `Features/Guidance/Modes/CatchIgnitionSearch.cs`, `Guidance/Scvx/SixDof/IgnitionSearch.cs` | the ignition search: its worker, lock and log; its steps and its judge |
| AFC | `Features/Guidance/Modes/SixDof.cs`, `Ui/Logic/GuidanceModeGuards.cs` | the post-plan rules, the catch stall cut, the arms' gate (`CatchPinsState`, `CatchHoldsPostPlanCut`, `CatchOffArmsAction`), the wave-off's budget and the live plan's wave-offs, a lost plan |
| AFC | `Features/Guidance/Scvx/SixDof/CatchCorridor.cs`, `Scvx6DofSubproblemScs.cs`, `Guidance/Adapters/Scvx/SixDof/Ksa6DofSetup.cs` | the corridor's rows and prices in the touchdown problem, the hull-point keep-outs (`HullPointBoxes`, `PointRadii`) |
| AFC | `Features/Guidance/Scvx/SixDof/CatchThrustReserve.cs`, `CatchTurnAuthority.cs` | the thrust reserve and the torque share |
| AFC | `Features/Guidance/Scvx/SixDof/Scvx6DofSolver.cs` | the coast following the burn's model (`CoastFollowsDyn`) |
| AFC | `Features/Guidance/Scvx/Bellyflop/BellyflopConfig.cs`, `BellyflopPlanner.cs` | bellyflop's planner, with the yaw reference |
| AFC | `tests/fixtures/ksastarship/AfcCatchPoints.toml` | the test fixture's copy of KSAStarship's catch file (0.8 m funnel, arm boxes at 20.2°) |
| Tower | `src/KSAStarbase/Core/CatchCore.cs`, `CatchMachine.cs` | the catch's states and each arm's target |
| Tower | `Core/ArmPlant.cs`, `ArmController.cs`, `CatchGeometry.cs` | the arm's drive, governor and geometry |
| Tower | `Core/CatchStrips.cs`, `CatchPads.cs`, `ClampLoop.cs`, `CatchContact.cs` | the strips, the pads' spring, the clamp, the contact gate |
| Tower | `Game/CatchController.cs`, `StripForcePatch.cs`, `AfcBridge.cs`, `CatchContactSensor.cs` | the game side: posing, the force patch, the report to AFC, the solver contacts |
| Tower | `mod/KSAStarbaseTowers.toml`, `mod/AfcCatchPoints.toml` | the declared arms and the catch file AFC reads |
