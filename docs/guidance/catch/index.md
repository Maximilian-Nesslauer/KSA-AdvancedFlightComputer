# Tower catch

A tower catch brings a returning ship down onto the arms of a launch tower instead of onto the ground.
AFC flies the ship. The tower's own plugin, KSAStarbase in the KSAStarship mod, flies the arms.
Neither commands the other.
They share three things: the catch's geometry, declared in a catch file; AFC's published touchdown plan, which the tower reads as a forecast; and a short contact report, Held or WaveOff, that the tower sends back.

The design rule is that **a catch is a ground landing at chopstick height**.
The ship's plan ends with its catch pins on the rail top, as a landing's ends with its legs on the pad.
A catch adds as few rules as it can to that landing, mainly keep-outs that keep the hull off the tower.

![A catch: the ship lit and coming down between the tower's chopsticks](../reference-material/images/chopstick_catch.webp)

!!! warning "Branch code, 2026-11-29"
    This section describes code that is not on `main`.
    The AFC side is on the branch `feature/tower-catch` (uncommitted changes on top of e8a10520).
    The tower side is on KSAStarship's `feature/starbase-catch` (uncommitted changes on top of 05d3453).
    Code is cited as `File.cs:line` in those working trees, as evidence for a claim. The line numbers will drift.
    **Baseline: the working trees before round two, that is, close to the code of the day's last flights (15:01 to 15:11) plus the hand-over guard written after them.** Round two is being built into both working trees now (since about 16:20 that day) and has not been flown. Each page says what it changes under **Round two**: what is already in the working tree, unflown and with values that may still change, and what is only planned.

## Pages

| Page | What it covers |
| --- | --- |
| [Approach](approach.md) | Bellyflop and its catch yaw reference, the hand-over to touchdown guidance and its guard, the catch probe, the flip about the pin axis, the landing burn's catch corridor, and where the plan ends. |
| [The last metres](contact.md) | What happens after the plan: the post-plan rules that cut the engine, the floor thrust-to-weight near 1, the stall cut and its gates, Held and WaveOff, relights and the wave-off. |
| [The tower](tower.md) | The tower's states, its ready pose, the arms' drive and governor, the closing schedule, the sprung strips, the pads, the stall contact, seating, clamping and aborts. It has an interactive model of the tower logic. |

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

```mermaid
flowchart TD
    E([Entry glide]) --> B[Bellyflop<br/>belly-first glide, pins turned onto the catch line]
    B -->|45 s before its ground| S[Touchdown standby<br/>solves, flies nothing]
    S -->|hand-over rules,<br/>no earlier than 25 s before bellyflop's ground| C[Touchdown coast<br/>catch probe]
    C --> F[Flip about the pin axis<br/>landing burn in the catch corridor]
    F -->|plan end: pins on the rail top,<br/>0.3 m/s sink| R[Post-plan rules<br/>arrival, drop, stall cut]
    F -.->|strips met 0.4 m above the plan end| K
    R -->|engine cut| K[Sprung strips arrest the fall]
    K -->|both strips bearing, 3 readings| H[Held: AFC cuts and ends the landing]
    H --> T[Tower: SEATED, CLAMP, HOLD]
```

| Phase | Who flies the ship | What ends it | Tower at the same time |
| --- | --- | --- | --- |
| Bellyflop glide | Bellyflop's planner (3-DOF, belly first). For a catch, its yaw prices pull the pin line onto the catch line. | Hand-over to touchdown guidance | ARM: the carriage goes to CATCH-READY (−13 m), then ARMED drives the arms to the 8.6 m standoff. |
| Touchdown standby | Still bellyflop. Touchdown guidance solves from 45 s before bellyflop's ground in a tightened corridor and writes nothing. | The hand-over rules: ignition − 5 s, the turn-away, the corridor margin, or bellyflop's ground − 12 s. A catch's plan rules wait until 25 s before bellyflop's ground. | ARMED, waiting. The arms do not chase a hull that is not near the arms' band. |
| Coast and flip | **Plan-flown.** The catch probe may swap the plan for a lower, harder-braking one. The flip turns about the pin line. | Ignition | ARMED. Each arm holds itself open where the hull, or its flaps, will come past. |
| Landing burn | **Plan-flown**, inside the catch corridor: a funnel, keep-out boxes and a mass floor, with a twist price. | The plan's end, with the pins on the rail top | TRACK from pins about 19 m: the arms follow a 1:4 closing line. CLOSE at pins about 2 m. The snug starts at pins 1.4 m. |
| Strip stroke (0.40 m) | **Still plan-flown at first.** The plan ends at the rail top, so the pins meet the strip tops 0.4 m before its end. The plan does not model the strips. | A post-plan rule fires, or Held arrives | The strips push the ship as a spring and damper force. |
| After the plan | **Rule-flown**: the arrival rule, then the drop rule (cut when a fall ends below 3 m/s), the stall cut, or the no-plan law. | Engine cut | The strips arrest the fall. |
| Held | Nobody: AFC cuts the engine (if still lit), lets go of the steering and ends the landing. | — | CONTACT after 3 readings, then SEATED, CLAMP at 100 kN, and HOLD. |

## How it flew on 2026-11-29

- **Four catches, 13:20 to 13:36,** all held. In every one the engine was cut by AFC's post-plan **drop rule**. AFC logged the touchdown 0.08 to 0.24 s after the cut. The logs have no Held column; the tower replays put Held within 0.03 s of that touchdown (0.11 s at 13:24). None of these four ended on Held from a lit engine. One (13:36) crawled for 9.4 s at the plan's 0.5 m/s descent floor, 2.3 to 2.5 m off the axis by AFC's reckoning (2.5 to 2.8 m by the tower's), before the drop. That crawl was plan-flown.
- **15:01 was lost.** Accepted plans carried small sideways velocity defects all in one direction, and nothing fed the sideways error back, so the ship drifted from 2.5 to 6.7 m off the axis across the arms. AFC's plan-end arrival rule and drop rule then cut the engine 7.3 m off the axis, over no strip. The single relight gave no thrust, and the ship fell 5.8 m to a 16 g stop. What it struck is inferred: most likely a forward flap on the starboard arm. See [The last metres](contact.md#the-defect-gate-and-the-lost-catch).
- **15:09:** bellyflop handed over at 1793 m on a 55 s standby burn; the probe found no better plan, and the 55 s burn lit at 1537 m (`CatchApproachRules.cs:85-87`). The sources used here do not say how it ended.
- **15:11 was caught.** Bellyflop handed over at 1559 m, 33 s before its ground, on a swung standby plan; the probe found a plan lit 25.5 s later (`CatchApproachRules.cs:85-87`, `:108-109`). By the user's account the arms sat ARMED until the pins were 19 m up, went to CLOSE at pins 1.9 m and snugged at 1.4 m, and the engine was cut on **Held**, 3 s after the arms first moved. That account was not re-checked in the logs for these pages.

The analyses behind these numbers are in the AFC repository's `reports/` folder and the session notes they cite. They are not on this site.

## Round two

!!! info "Round two: partly in the working trees, not flown (2026-11-29 afternoon)"
    The user's direction after the day's flights: the ship should drop straight into place and the arms should swing in from the sides, rather than the ship flipping high, hovering over narrow arms and creeping down.
    Round two was being written into both working trees while these pages were written. Details are on each page.

    **In the working tree, unflown (values may change):**

    - **Tower:** no TRACK state. The arms wait wide in ARMED (12 m standoff) and each closes on **time to go**, not on height. The first pad touch re-centres the catch on the hull, the far arm closes at once, and the tower reports a new kind, **Cradled**. A reach hold keeps both arms open when either cannot reach the hull, with aborts off too. A strip pushes only with its pin clearly over the rail.
    - **AFC approach:** the catch file's funnel is 3 m and the capture shrink is no longer applied; a soft late tilt price over the last 30 m; the final braking cap is no longer flown. Offline this flips at about 125 m and arrives at about 13 m/s at pins 10 m and 8 m/s at pins 5 m, so the arms' schedule must meet a faster arrival.
    - **AFC, Cradled:** AFC takes the new kind, latches its centre of mass's $x, y$ on the first report, moves its plan end there and keeps descending.

    **Planned, not yet in the tree:** a terminal defect gate that refuses sideways defects all in one direction, and a catch gate on the post-plan arrival rule and the drop rule, so that no rule cuts the engine far off the axis.

    The hand-over guard (25 s earliest, swung plans wait until 4 s before ignition) is part of the baseline: it was written after the 15:01 to 15:11 flights, before round two, and has not been flown either.

## Code map

| Side | Files (branch working trees) | Role |
| --- | --- | --- |
| AFC | `Features/LandingSites/CatchPointFile.cs` | reads the catch file (`[[catch]]`, `[[fitting]]`) |
| AFC | `Features/LandingSites/CatchAimRules.cs`, `CatchApproachRules.cs` | the plan-end height and heading, the twist price, the braking cap (no longer flown in round two) and the late tilt price; bellyflop's aim and yaw reference, the hand-over, the wave-off |
| AFC | `Features/Guidance/Modes/Bellyflop.cs`, `CatchApproach.cs`, `CatchAim.cs`, `CatchProbe.cs` | the catch through bellyflop, the hand-over, the probe and the aim's life |
| AFC | `Features/Guidance/Modes/SixDof.cs`, `Ui/Logic/GuidanceModeGuards.cs` | the post-plan rules and the catch stall cut |
| AFC | `Features/Guidance/Scvx/SixDof/CatchCorridor.cs`, `Scvx6DofSubproblemScs.cs`, `Guidance/Adapters/Scvx/SixDof/Ksa6DofSetup.cs` | the corridor's rows and prices in the touchdown problem |
| AFC | `Features/Guidance/Scvx/Bellyflop/BellyflopConfig.cs`, `BellyflopPlanner.cs` | bellyflop's planner, with the yaw reference |
| Tower | `src/KSAStarbase/Core/CatchCore.cs`, `CatchMachine.cs` | the catch's states and each arm's target |
| Tower | `Core/ArmPlant.cs`, `ArmController.cs`, `CatchGeometry.cs` | the arm's drive, governor and geometry |
| Tower | `Core/CatchStrips.cs`, `CatchPads.cs`, `ClampLoop.cs`, `CatchContact.cs` | the strips, the pads' spring, the clamp, the contact gate |
| Tower | `Game/CatchController.cs`, `StripForcePatch.cs`, `AfcBridge.cs`, `CatchContactSensor.cs` | the game side: posing, the force patch, the report to AFC, the solver contacts |
| Tower | `mod/KSAStarbaseTowers.toml`, `mod/AfcCatchPoints.toml` | the declared arms and the catch file AFC reads |
