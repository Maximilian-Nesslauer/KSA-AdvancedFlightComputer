# The last metres of a catch

This page covers a catch from the moment the pins reach the sprung strips until the landing ends.
It keeps two things apart:

- what the **plan flies**: the SCvx touchdown plan, which ends with the pins on the rail top and knows nothing of the strips;
- what the **post-plan rules fly**: the rules in `SixDof.cs` that take over at the plan's end, or replace it, and that cut the engine.

In the four catches held from 13:20 to 13:36 on 2026-11-29, the engine was cut by a post-plan rule, the drop rule, every time. Neither the plan nor the tower's Held cut it. In the 15:11 catch, by the user's account (not re-checked in the logs here), the engine was cut on Held.

!!! info "On `main`; flight records from 2026-11-29"
    The AFC side of the catch is on `main`: PR #346 (merged 2026-11-30) and PR #348 (merged 2026-12-01). The tower side is KSAStarship's and is not checked from this repository.
    The flight records and figures on this page are from the 2026-11-29 flights and are kept as **as flown** history.
    Code is cited as `File.cs:line` in the 2026-11-29 trees, AFC's relative to `AdvancedFlightComputer/Features/` and the tower's to `src/KSAStarbase/`. Those line numbers drift; material added since cites names only.
    Sections marked **Since 2026-11-29** describe code merged after those flights. Most of it was checked offline and in the harness, and few of these changes have been flown in the game.

## Heights that matter

Every height here is the **pins above the rail top**, $h_\text{pins} = z - $ `VehicleHeightM`. That is how the post-plan rules measure it.

| $h_\text{pins}$ | What happens there |
| --- | --- |
| 1.0 m | the plan-end arrival rule may fire from here down (`SixDofArrivedM`) |
| 0.85 m | top of the catch stall cut's band: 0.40 m of strip plus 0.45 m |
| 0.459 m | the drop rule cuts a ship at rest from here down: $\sqrt{2g\cdot 0.459} = 3$ m/s |
| **0.40 m** | **strip tops**: first contact |
| about −0.02 m | the strips' spring rest point, $S/0.95$ below the strip top |
| **0** | **rail top: the plan's end**, sinking 0.3 m/s |

So the pins meet the strips 0.4 m before the plan's end, while the plan still flies. The plan does not slow for them, and does not know they push.

## Floor thrust-to-weight near 1

The Starship lands on one engine at the 0.40 throttle floor, about 894 kN (`Guidance/Modes/SixDof.cs:1213-1216`, `VehicleAutopilotState.cs:963`). Its thrust-to-weight at that floor, $\tau$, was 0.98 to 1.02 on every catch logged that day. Most of the end of a catch follows from this.

**It cannot sink faster while lit.** Upright at the floor the vertical acceleration is $g(\tau - 1)$: −0.2 m/s² at $\tau = 0.98$, +0.2 m/s² at 1.02. The only way to shed thrust is to lean, $\cos\theta = 1/\tau$: 11.4° at 1.02, 17.8° at 1.05. The twist and tilt prices make that dear. So a late plan either flies the 0.5 m/s descent floor at floor thrust, or leans on virtual control.

**The tracker has nothing in hand.** A flying catch plans on the engines' own floor, without the standby's margin (`SixDof.cs:1220`). The thrust tracker corrects along the thrust axis only (`Guidance/Adapters/Scvx/SixDof/Tracker6Dof.cs:9-19`). At the floor it cannot take thrust off.

**It routes the rules.** With $\tau$ above `SixDofHoverMaxMinTwr` = 0.9 the craft counts as unable to hover (`SixDof.cs:1316`). Then the climb cut fires at $v_z \ge 0$ even under a live plan, the post-plan path is the drop rule rather than the sink to contact, and the craft is never handed to terminal hover. A catch with $\tau \le 0.9$ takes the other branches. Since 2026-11-29 no catch is handed to terminal hover at any $\tau$ ([Lost plan](#lost-plan-near-the-catch)).

**The strips cannot be loaded statically while lit.** The strips' spring is $k = 0.95\,W/S$ with $S = 0.40$ m (see [the tower](tower.md#the-sprung-strips)). Lit at the floor, the static compression is

$$
x = \frac{S(1-\tau)}{0.95},
$$

8.4 mm at $\tau = 0.98$ and **zero at $\tau \ge 1$**: the ship floats on the strip tops. The total static strip force is $W(1-\tau)$, about 2 % of the weight. The tower's Caught test needs *each* strip at 5 % of the weight, 10 % in all, which needs $\tau \le 0.9$.
So for this ship Caught can only come during the arrest. Per side the strip pushes its spring's share plus the damper's,

$$
\frac{F_\text{side}}{W} = \frac{0.475\,x}{S} + \frac{\omega\,u\,r}{g} \ge 0.05,\qquad r = \min(1, x/0.05\ \text{m}),\ \omega = 4.83\ \text{rad/s}.
$$

The damper alone needs $u\,r \ge 0.10$ m/s. With both terms, at a 0.3 m/s arrival a strip reaches 5 % of the weight at about **1.2 cm** of compression ($1.19x + 2.95x \ge 0.05$, $x$ in metres), and only while the damper still has speed to work on. Both pins must arrive together for both strips to reach it at once. A tilt along the pin line separates them by about **0.167 m per degree**: the pin centres are 9.57 m apart (`pinReachM` 4.936 less `pinSphereR` 0.15, each side of the axis; `Core/CatchSpec.cs:182`). At pins 0.1 m over the strips the 13:20, 13:24 and 13:28 ships still had 1.8°, 0.1° and 1.6° of axis tilt (all four had 4° to 6° at pins 1 m), and only the part along the pin line separates the pins: up to about 0.3 m, against a stroke of 0.40 m.
This fits what the tower replays showed: in 13:20, 13:28 and 13:36 one strip bore alone for 0.25 to 0.43 s at 12 to 35 % of the weight with the engine lit, AFC's drop rule cut the engine, and AFC logged the touchdown 0.08 to 0.24 s after the cut (the replays put Held within 0.03 s of it, 0.11 s at 13:24). The compression figures are worked from the strip formulas, not separately flown.

**Sideways authority at the floor** is only the lean: $g\tau\sin\theta$, about 0.17 m/s² per degree. The pads' capped push of 15 kN on about 100 t is 0.15 m/s², worth under a degree of lean.

## The order of the rules each step

In `Step6DofCore` (`SixDof.cs`), as flown:

1. A pending wave-off during the sink to contact leaves the sink and solves again for the divert (`:1720-1732`).
2. Once flying to contact, `StepSixDofToContact` runs and returns (`:1734-1737`). Nothing below runs again, the climb cut included.
3. `NoPlanNearGround` (`:1377-1436`), in order: the catch stall cut, the climb cut, the plan-end arrival rule, and a lost plan handed to hover.
4. The touchdown and Held block (`:1838-1865`).
5. The cut supervisor, after all modes (`Guidance/Modes/CutSupervisorStep.cs`).

**Since 2026-11-29**, the same order with the catch's new rules in it (`SixDof.cs`, by name):

1. A pending wave-off during the sink to contact, as before.
2. Flying to contact, `StepSixDofToContact`: the catch stall cut, then [the arms' gate](#the-arms-gate-on-every-post-plan-cut) (`CatchOffTheArms`), then the sink to contact or the drop rule, the no-plan law and the relight. The gate comes before every rule there that can cut the engine.
3. `NoPlanNearGround`, in order:
    1. a catch flying its plan: [the live plan's wave-offs](#the-live-plans-wave-offs) (`CatchMissWithoutBudget`);
    2. the catch stall cut;
    3. a re-solve toward the axis under way or being flown: waved off when [the budget](#the-wave-offs-budget) is spent, otherwise no post-plan rule runs until its plan's end;
    4. the climb cut, held by the arms' gate;
    5. the plan-end arrival rule, held by the arms' gate;
    6. a lost plan: for a catch `CatchLostPlan`, never terminal hover; for a ground landing, terminal hover as before.
4. The touchdown and Held block, as before.
5. In a cold solve with no plan in the burn, a catch is waved off on `CatchNoPlanWaveOff` ([Lost plan](#lost-plan-near-the-catch)).
6. The cut supervisor, after all modes, as before.

## The post-plan rules

All of these are **rule-flown**.

### Climb cut

After the ship has once sunk faster than 1 m/s, with the engine lit and no contact (`Ui/Logic/GuidanceModeGuards.cs:29-37`):

- $\tau > 0.9$: cut at $v_z \ge 0$, **at any height, even under a live plan**;
- $\tau \le 0.9$: cut only with no live plan and $v_z > 0.1$ m/s;
- never during a wave-off's climb.

The engine goes off, flying to contact starts, and one relight is allowed. For a catch this is what would cut a lit ship that the strips have stopped and begun to push back up. It is not checked again once flying to contact. On the day's flights $v_z$ never reached 0 before the arrival rule fired.
**Since 2026-11-29**, for a catch it is held by [the arms' gate](#the-arms-gate-on-every-post-plan-cut). This came from a harness run (2026-11-29 20:50, p4): the plan ended 0.4 m short with the pins 4.3 m across the arms, the climb cut took the engine off at 0.03 m/s up, and the ship fell past the arms.

### Plan-end arrival rule

It fires with a published plan, after the descent, with no contact and no climb, when the centre of mass is within **1.0 m** above the plan end and one of: the plan has run out, the ship is at or below the end, or $\lvert v_z\rvert \le 0.1$ m/s (`SixDof.cs:1298-1300`, `:1404-1417`). It logs "TOUCHDOWN AT PLAN END WITHOUT CONTACT … FLYING TO CONTACT".

In the 13:20 to 13:36 catches it fired with the pins 0.4 to 0.6 m over the rail top (0 to 0.2 m over the strip tops), sinking 0.05 to 0.09 m/s. That slow arrival came mostly from the floor thrust being about the weight; in 13:24 no strip had pressed yet, and in the other three one strip had begun to bear.
**As flown, it tested height only.** There was no catch gate and no sideways test. At 15:01 it fired with the pins 7.3 m off the axis, 50 ms after the stall cut had refused to cut there for being off the axis. **Since 2026-11-29** it is held by [the arms' gate](#the-arms-gate-on-every-post-plan-cut).

### Drop rule ($\tau > 0.9$)

Flying to contact, the engine is cut while the fall would end slowly enough (`SixDof.cs:1456`, `:1548-1560`):

$$
\sqrt{v^2 + 2g\,h_\text{pins}} \le 3\ \text{m/s}\quad(\texttt{SixDofSafeDropMs}).
$$

At rest that is pins ≤ 0.459 m, 6 cm above the strip tops; at 0.3 m/s sink, 0.454 m.
The 3 m/s is measured to the rail top, the bottom of the stroke. The real meeting with the strips is gentler: from 6 cm above the strip top the pins meet it at about 1.1 m/s. The 0.40 m stroke was chosen so this rule needs no catch exception: a 0.40 m fall is 2.80 m/s.
**As flown, it had no sideways gate either.** A ship far off the axis was cut over empty space. **Since 2026-11-29** it is held by [the arms' gate](#the-arms-gate-on-every-post-plan-cut), as is every rule flying to contact.

### No-plan law: "STOPPED SHORT"

With no plan and the drop not yet safe, the engine demand is (`SixDof.cs:1339-1368`)

$$
T = \frac{m\big(v^2/(2h) + g - b\big)}{\cos\theta},\qquad h = \max(h_\text{pins}, 0.1\ \text{m}),
$$

lit at ≥ 1.0 of minimum thrust and held lit down to 0.9 of it. Zero sink means zero demand, and the engine goes off. Since 2026-11-29 a catch's lit engine is kept lit by this law while a wave-off climbs, while a divert is pending, and while a re-solve toward the axis is solving or being flown; its cut flying to contact is held by [the arms' gate](#the-arms-gate-on-every-post-plan-cut).

- **The hover trap.** With the pins 0.46 to 1.0 m up and nearly stopped, the demand is about the weight, so a lit engine stays lit while $W \ge 0.9\,T_\text{min}$, that is $\tau \le 1.11$. With $\tau < 1$ the ship sinks, slowly gaining speed at $g(1-\tau)$. 13:24 hung for 1.08 s at 41 % throttle, its sink drifting from 0.05 to 0.27 m/s, pins 0.13 to 0.24 m over the strips, before the drop rule cut it.
- **Below the rail top**, $h$ is clamped to 0.1 m, the demand becomes huge and the throttle goes to 100 %. This is the 15:01 "RELIGHT 1 OF 1 … STOPPING ON PAD AT 100 % THROTTLE", 0.36 s after the off-axis cut, when the fall reached about 3.5 m/s.

### Catch stall cut (new)

`StopIfStalledOnCatch` runs every catch step, under the plan and flying to contact, and before the thrust-to-weight split, so it applies at any $\tau$ (`SixDof.cs:1536-1625`; constants and rule `GuidanceModeGuards.cs:39-122`).

It cuts the engine **with no relight** when the ship is aimed at a catch, not Held, not waved off, lit, and all of these hold:

| Test | Value | Why |
| --- | --- | --- |
| pins over the strip top | ≤ 0.45 m (≤ 0.85 m over the rails) | a fall from there meets the strips at ≤ 2.97 m/s |
| vertical speed | $\lvert v_z\rvert < 0.2$ m/s | a sieve: two thirds of the 0.3 m/s end sink, so a plan flying its end is not a stall |
| pins' movement | ≤ 0.05 m over **1.0 s** | an average 0.05 m/s, the tower's own stall speed; leaving the band restarts the clock |
| off the axis | pins ≤ **0.8 m** from the catch vertical | the arms close on a hull 1.5 to 1.8 m off, so a pin this close is over its rail |
| twist | ≤ **8°** off the catch line | a rail overlaps its pin by under 5 cm from 7.6°, and loses it at 10° |

Off the axis or twisted, it does not cut. It logs "STOPPED OVER THE RAILS BUT …, SO NOT CUT" (at most every 2 s), restarts its clock, and leaves the ship to the drop rule and the tower.
Why 1.0 s: at 13:24 the ship was still gaining sink, and its starboard pin came over its strip 0.76 s after the plan's end. A first version, under 0.2 m/s for 0.5 s, would have cut it off one rail.

### Sink to contact ($\tau \le 0.9$)

Hold the sink at 0.3 m/s at or below the plan end, plus 0.5 m/s per metre above it, at most 5 m/s, with a gain of 2/s (`SixDof.cs:1302-1310`, `:1658-1669`). It cuts only when the demand falls below the minimum thrust while rising faster than 0.1 m/s. On a catch the engine throttles down against the strips' push and stays lit through the stroke until Held. **The catch-only floor-thrust hold is gone** on `main`: a catch's flight to contact follows the ground rules, with [the arms' gate](#the-arms-gate-on-every-post-plan-cut) in front of them.

### Lost plan near the catch

**As flown ($\tau \le 0.9$ only):** a plan lost within 100 m of the plan end handed the craft to terminal hover (`SixDof.cs:1296`, `:1421-1434`). Terminal hover measures its height to the terrain under the craft, not to the catch point, and has no catch handling (`Guidance/Modes/TerminalHover.cs:108-115`). In a harness run (2026-11-29, r4 p5) a catch that reached the catch height 38 m off the axis with no plan was handed to it, and it flew the ship down past the tower to the ground.

**Since 2026-11-29 a catch is never handed to terminal hover**, at any $\tau$ (`CatchLostPlan`). With no plan within 100 m of the plan end, not held and not in a wave-off:

- with the engine lit, the pins above the rails, the one [re-solve](#the-arms-gate-on-every-post-plan-cut) not yet used and [paid for](#the-wave-offs-budget): it solves again to the catch's end with the engine held lit, flying the no-plan law until the plan lands ("TOUCHDOWN … : NOT HANDED TO THE HOVER. ENGINE KEPT LIT, SOLVING AGAIN TO THE CATCH");
- otherwise it waves off.

A catch with **no plan in its burn** (touchdown converging, the engine lit or the burn taken over) waves off when any of these holds (`GuidanceModeGuards.CatchNoPlanWaveOff`): the budget is down to the way back; the solve has had its allowance (the larger of 6 s and the last measured solve latency); or the time left to the catch height, $2h/v$ falling at the present sink, is under the way back from the centre of mass's distance off the axis. A first cold solve in the coast before ignition goes on solving.

### Relights

Flying to contact, the engine may relight **once** (`SixDofMaxContactRelights = 1`, `SixDof.cs:1628-1655`). The stall cut and a supervisor cut use the relight up. At 15:01 the one relight produced no thrust, for an unknown reason. A design should not count on a relight in the last metres. Since 2026-11-29 the relight's limit, like every rule flying to contact, runs only past [the arms' gate](#the-arms-gate-on-every-post-plan-cut).

### Attitude after the plan

`HoldPlanEndAttitude` flies the last node's attitude on the gimbals and RCS, or on the RCS alone with the engine off (`SixDof.cs:1478-1509`). **Nothing holds position sideways after the plan.**

## The arms' gate on every post-plan cut

**Since 2026-11-29** (`Ui/Logic/GuidanceModeGuards.cs`: `CatchPinsState`, `CatchHoldsPostPlanCut`, `CatchOffArmsAction`; `SixDof.cs`: `CatchOffTheArms`).

The gate is the stall cut's: the pins **within 0.8 m** of the catch's vertical and **within 8°** of its line (`CatchStallOffAxisM`, `CatchStallTwistDeg`), where a rail is under each pin (`CatchPinsState`). The vertical is the catcher's centre, or where it re-centred on the hull once it reported Cradled. A distance or twist that is not known counts as outside.

**What it holds.** For a catch aim not held by the tower, not in a wave-off, with the engine lit and the pins outside the gate (`CatchHoldsPostPlanCut`), none of these may cut the engine or fly the ship to contact:

- the climb cut;
- the plan-end arrival rule;
- the drop rule;
- the no-plan law's cut;
- the last relight's limit.

**What it does instead** (`CatchOffArmsAction`):

1. **One re-solve toward the axis** (`CatchOffArmsReSolves` = 1), if the pins are above the rails and the re-solve is [paid for](#the-wave-offs-budget). The engine stays lit, touchdown guidance solves again from where the ship is to the catch's end on the axis, and the no-plan law flies the ship meanwhile. No post-plan rule runs while that solve is out or while its first plan is flown. At that plan's end the rules judge the pins again. The log says "CATCH: … WITH THE PINS MORE THAN 0.8 m OFF THE AXIS: NOT CUT. ENGINE KEPT LIT, SOLVING AGAIN TO THE AXIS".
2. **A wave-off** after that: when the pins end outside the gate again, when they are at or below the rails, when the re-solve is not paid for, or when it gives no plan within the solve's allowance.

**Why.** As flown, the arrival rule and the drop rule had no sideways test, and at 15:01 they cut the engine 7.3 m off the axis. A harness run that night (20:50, p4) lost a ship to the climb cut 4.3 m across the arms. The stall cut's own gates had already held its cut in both.

## Guidance's own wave-offs are off

**Since 2026-12-10** (`GuidanceModeGuards.CatchWavesOff`, the user: "disable wave offs, they cause more trouble than good") AFC never gives a catch up by itself. `AFC_CATCH_WAVE_OFF=1` puts back every rule this page describes. With them off:

- **The arms' gate** solves again toward the axis as often as it takes while the pins are above the rails (`CatchOffArmsActionNoWaveOff`). After the first re-solve, pins inside the catcher's reach and not twisted are set down instead. Pins at or under the rails are left to the post-plan rules of a landing.
- **The budget** is not read: no re-solve is refused for it, and a live plan is never dropped for it.
- **A lost plan, or none in the burn,** goes on solving to the catch.
- **No plan before the hand-over:** bellyflop and the retro glide still force the hand-over before the ground, with the cold solve running.
- **Entry guidance's own burn** keeps the catch set and hands over to touchdown guidance as a landing does.

A **WaveOff** asked for from outside still diverts: the catcher's report (the tower's ABORT), a catch point that is gone, a craft that lost its fitting.

The cost: a catch that cannot be made ends at the tower, or runs dry hovering beside it, instead of landing off it.

## The wave-off's budget

**Since 2026-11-29** (`GuidanceModeGuards.CatchWaveOffBudgetS`, `CatchReSolveAffordable`, `CatchWaveOffDue`; `CatchApproach.cs`: `CatchWaveOffBudget`). For a catch whose file declares an open side, so that a late wave-off climbs.

**The budget, s,** is how long the craft can go on hovering, solving or flying back to the axis and still pay for the wave-off it would fly now:

$$
\text{budget} = \frac{m_\text{prop} - \max(0, h_\text{least} - h)\,c_\text{climb} - 1.2\,m_\text{divert}}{\dot m_\text{hold}},
$$

from the same sizing as the late wave-off's climb (`WaveOffClimbCosts`): the propellant, less the climb to the least height (the tail clear of every box) at its cost per metre, less the divert's landing with 20 % on it, over the flow that holds the craft's weight (never under the throttle floor's).

**The way back** to the axis from $d$ off it is $2\sqrt{d/a}$, from rest to rest (`CatchBackToAxisS`), with $a$ the floor thrust's acceleration (never under $g$) at 5° of tilt (`CatchLateralAccelMs2`, `CatchBackTiltDeg`).

- **A re-solve toward the axis starts only while it is paid for** (`CatchReSolveAffordable`): the budget covers the solve's allowance (the larger of 6 s and the last measured solve latency) plus the way back. Otherwise the catch waves off at once, while the climb is still paid for.
- **A try under way** (solving, or flying its plan back) waves off once the budget is down to the way back (`CatchWaveOffDue`).

**Why** (harness, 2026-11-29 night, r4 p4). With the pins 5.3 m off the arms at the plan's end, the re-solve to the axis hung the ship at the floor for 2.5 s and failed. The wave-off it then chose found no propellant for the climb, diverted from 14 m under the catch beside the tower, and ran dry.

### The live plan's wave-offs

A catch still flying its plan, lit and not held, is checked each step in this order (`CatchLivePlanWaveOff`):

1. **Arriving inside the catcher's reach: flown on** (`CatchArrivingInReach`). The pins reach the rails within the plan's time left at their present sink, and are inside the catcher's reach both now and when they get there, on the same prediction the miss rule makes. The reach is the catch file's funnel radius at the rails, or its capture box's half-width where it declares one, whichever is smaller, never under the 0.8 m gate (`CatchReachM`). With the test fixture's 0.8 m funnel the reach is 0.8 m. A wave-off never catches, so neither rule below may take an arrival the arms can still take.
2. **The last line** (`CatchLivePlanWaveOffDue`): the pins outside the 0.8 m gate, the budget down to the way back, and the pins not closing fast enough to reach the gate within the plan's time left on their own motion.
3. **The predicted miss** (`CatchPinsMissPredicted`): the pins will end outside the 0.8 m gate, $d + \dot d\,t - a t^2/2 > 0.8$ m with the turn-round credited, and no re-solve is paid for. Pins inside the gate now predict no miss.

A miss that the budget pays a re-solve for is left to the plan's end, where the arms' gate solves again.

**Why.** In the harness (2026-11-30, profiles 3 and 4) the last line, judged on the 0.8 m gate alone, waved off a ship 1.50 m off and 4.8 m over the rails with 5.2 s of plan left, and it was lost; the base build flew such arrivals on, and the arms took one 1.5 m off.

## Held and WaveOff

The tower reports to AFC through `AdvancedFlightComputer.Api.ExternalContact.Report(vehicle, kind, 0.5 s)`, every frame while it holds, so a report lapses 0.5 s after the tower stops sending (`Game/AfcBridge.cs`). Details of when the tower sends each are on [The tower](tower.md#reports-to-afc).

**Held** counts as touchdown: `HasTouchedDown = HasAnyContact || IsHeld` (`Guidance/Modes/Landing.cs:154`).

- Under the plan: the engine is cut ("HELD"), touchdown is logged, guidance lets go and the aim ends "CAUGHT" (`SixDof.cs:1838-1865`).
- Flying to contact: an immediate cut and end (`SixDof.cs:1521-1534`).
- A Held that lapses afterwards ends the aim "CAUGHT AND LET GO" (`CatchAim.cs:176-187`).

The pins resting on the rail collider are not contact to AFC; only Held is. For the KSAStarship tower Held means CONTACT: both strips bearing at least 5 % of the weight, the rails loaded, or the tower's stall contact, for 3 readings.

**WaveOff** diverts the catch (`CatchAim.cs:188-192`, `CatchApproach.cs:358-456`). With the tower's aborts off, which is the default, WaveOff comes only from ABORT pressed, a lost ship, or a disarm or manual takeover during a capture (TRACK or CLOSE as flown; the tower's round two has no TRACK, and the capture is under way once the arms close). AFC also waves itself off with "NO TOUCHDOWN PLAN" (see [Approach](approach.md#no-plan-at-all)).
**Since 2026-11-29** AFC waves a catch off on its own in more places: [the arms' gate](#the-arms-gate-on-every-post-plan-cut) after its one re-solve, [the wave-off's budget](#the-wave-offs-budget) and the live plan's wave-offs, and a [lost plan](#lost-plan-near-the-catch) or no plan in the burn. A late wave-off cuts nothing on the way: the no-plan law keeps a lit engine lit while it climbs.

### The wave-off (plan-flown legs)

- **Late or early.** Late when touchdown guidance flies the craft and either the engine is lit or the centre of mass is under 80 m above the catch point (`CatchApproachRules.cs:356-357`).
- **Late: climb, then divert.** Climb to a hover point 30 m out on the open side, at max(40 m, the tail clear of every keep-out box plus its margin), clipped to what the propellant pays for with 20 % on it (`CatchApproach.cs:415-440`). The climb's plan ends at rest there; the descent floor and climb-rate limit are off for it, and the climb cut, arrival rule, stall cut and cut supervisor all stand down. It ends within 5 m of the point, when rising past its end, or after 30 s.
- **Divert:** a ground landing at the first candidate clear of the boxes by 5 m: the apron 38 m out on the open side, the declared divert site, the nearest pad within 3 km, or the ground under the catch.
- A ship with $\tau > 0.9$ cuts its engine for the divert and coasts to a relight its plan chooses, which is a relight-dependent hoverslam from 40 to 60 m.

The late wave-off has not been flown to completion. The changelog records a fault found in the harness and not changed on `main` (2026-11-30): a late wave-off's climb ends at its first step, because touchdown guidance is pending, not active, when the climb is next checked, so the divert's rules then take the ship about 70 m over the ground beside the tower. Until the climb flies, a wave-off near the tower is likely to lose the ship.

## The cut supervisor is inert for a catch

The cut supervisor watches the legs' height over the ground or a registered deck (`Guidance/Modes/LandingLegs.cs:135-145`). For a catch it reads the pins' height over the ground under the tower, about 108 m, so it always says "Watching" (`Ui/Logic/CutSupervisor.cs:88-93`). It stands down only for the wave-off climb, and still logs the contact rows. If a catch point were ever registered as a fixed deck it would wake, and could cut a stalled ship within 2 m with no sideways gate.

## How the strips and pads reach AFC's measurements

The tower applies the strips' and pads' pushes as **forces on the ship's body**, through a postfix on the game's derivative function, held for one frame (`Game/StripForcePatch.cs:9-60`). KSA raises no contact for them.

- AFC's aero sweeps never see them (calls with $dt = 0$ are skipped).
- **AFC's acceleration bias does** while the plan flies (`SixDof.cs:888-954`): a first-order filter with a 2 s time constant, clamped to ±5 m/s². A 0.3 W push for 0.3 s moves it by about 0.4 m/s². The next plans are built on gravity less that bias. The likely effect, not checked, is a plan that believes itself even more over-powered at the strips. After the plan the bias is frozen and the post-plan laws use it clamped to ±2.
- The pads (cap 15 kN each) add up to about 0.15 m/s² of sideways bias, and about 0.14 MN·m of torque at a 9 to 10 m lever.
- The tracker sees the strips' deceleration as running slow and takes thrust off where it can; at the floor it cannot.
- Vertical speed carries the strips into the rules: $\lvert v_z\rvert \le 0.1$ fires the arrival rule, $v_z \ge 0$ the climb cut, and the stall band.

The tower's `KSASTARBASE_STRIP_TEST` adds a known 0.1 W upward so a flight can check that AFC measures +0.1 g.

## The defect gate and the lost catch

- **The gate** accepts up to **0.5 m/s of velocity defect per interval** (`Guidance/Adapters/Scvx/SixDof/Ksa6DofGuidance.cs:546`) over the first second, rising to 25 times that at the far end. On a 0.1 to 0.2 s interval, 0.5 m/s is 2.5 to 5 m/s² that no force makes. Virtual control is priced per 0.35 s, but the gate is not.
- **No sideways feedback.** The tracker corrects axial thrust only, and each re-solve restarts from the measured state every ~0.17 s, so the tracking error stays at 0.0 to 0.4 m and the flaw never shows.

At 15:01, every accepted re-solve from 74183 on had its worst defect in $v_y$ at node 0, 0.09 to 0.22 m/s, and intervals 0 to 2 each carried +0.05 to +0.18 m/s toward the axis: a free 0.2 to 2.7 m/s² push. Each plan's first second promised a $\Delta v_y$ of +0.14 to +0.87 m/s; the ship delivered −0.85 to +0.04. It leaned as its plans asked, within 0.05° of attitude until 74191 and within 0.19° until 74193, with the RCS 100 to 180 kN·m short and $\tau$ 0.99 to 1.02. It drifted from 2.4 to 6.7 m across the arms, and its plans' own end moved to $y = -5.16$ m.

| Sim time | What happened | Flown by |
| --- | --- | --- |
| to 74193.40 | the drift | plan |
| 74193.40 | stall cut held: "7.29 m OFF THE AXIS" | rule (refused) |
| 74193.45 | arrival rule fires, drop rule cuts, no sideways gate | rule |
| 74193.81 | relight 1 of 1 at 100 %, no thrust | rule |
| 74194.12 | about 1.3 g knock | — |
| 74194.62 | about 16 g stop after a 5.8 m fall, pins about 5 m below the rail top; a part broke. What it struck is inferred: most likely a forward flap on the starboard arm | — |

The tower tracked and closed on that ship although the far arm could not reach it: as flown, with aborts off, there was no reach test for closing. The tower's round two has a reach hold that works with aborts off ([The tower](tower.md#round-two)). On AFC's side, [the arms' gate](#the-arms-gate-on-every-post-plan-cut) now holds the arrival and drop cuts that dropped it.

## Plan-flown and rule-flown, as flown

| Flight | Plan-flown | Rule-flown |
| --- | --- | --- |
| 13:20, 13:28 | to the arrival rule | the drop rule cut at once; Held 0.08 to 0.11 s later |
| 13:24 | to the arrival rule | the no-plan law held lit 1.08 s ("STOPPED SHORT"), then the drop rule cut |
| 13:36 | a 9.4 s crawl at the descent floor, 2.5 to 2.8 m off the axis | the drop rule cut |
| 15:01 | the drift on accepted defects | the arrival rule, the off-axis drop cut, the dead relight |
| 15:11 | to Held, by the user's account | none: the engine was cut on Held (not re-checked in the logs here) |

## Since 2026-11-29

!!! info "Since 2026-11-29: on `main`, checked offline and in the harness"
    **The plan's approach** (see [Approach](approach.md#since-2026-11-29-status)): the final braking cap is no longer flown, the funnel is as the file declares it without the capture shrink (0.8 m in the test fixture), and there is a soft late tilt price. Offline the 2026-11-29 design arrived at 13.3 m/s at pins 10 m and 8.1 m/s at pins 5 m, every plan ending within 0.07 m and sinking 0.13 to 0.37 m/s, so more of the braking moves into the last 5 m. The ignition search, the thrust reserve, the torque share and the hull-point keep-outs came after that check.

    **Cradled.** A third report kind, `ExternalContact.Cradled` (3), with `KindsKnown` = 3 (the contact book's maximum kind 2 → 3); `SchemaVersion` stays 1. On the first report AFC latches **where the craft's fitting is**, its pins, not its centre of mass (`CatchAimRules.FittingAt`, `CatchAim.CradleAt`). Leaning 4°, a centre-of-mass latch would stand the hull up about 0.9 m off the touching pad. The plan's end then moves there on each re-solve (`Ksa6DofGuidance.TargetHorizontal`), and the craft keeps descending with nothing cut; the tower's Held still ends the landing. The stall cut and the arms' gate measure their 0.8 m from that point. With no cradle the flight sends the axis itself, so a latch does not outlive its aim. Moving the ship 0.4 m in 1 s at 100 t would take about 80 kN, against a pad cap of 15 kN; the catch moves to the ship instead.

    **The arms' gate on every post-plan cut** (the 2026-11-29 plan's "catch gate on the arrival rule and the drop rule", built wider): see [above](#the-arms-gate-on-every-post-plan-cut). One re-solve toward the axis, then a wave-off.

    **The wave-off's budget, the live plan's wave-offs, and no ground hover after a lost plan**: see [The wave-off's budget](#the-wave-offs-budget) and [Lost plan](#lost-plan-near-the-catch).

    **The floor-thrust hold is gone**: a catch's flight to contact follows the ground rules again, behind the arms' gate.

    **Not built:** a **terminal defect gate**. The defect gate still accepts 0.5 m/s per interval (see [Approach](approach.md#what-the-plan-cannot-correct-by-itself)).

    **Tower:** wide arms closing on time to go, a reach hold that keeps the arms open, the first pad touch re-centring on the hull and sending Cradled, and a strip pushing only with its pin clearly over the rail. See [The tower](tower.md#round-two), which has not been re-checked since 2026-11-29.

    **Still open:** the climb cut is not re-checked while flying to contact; Held while lit is a narrow transient; the relight's missing thrust is unexplained; the bias filter learns the strips' push; a late wave-off's climb ends at its first step.

## Not checked

- The strip-transient numbers in [Floor thrust-to-weight near 1](#floor-thrust-to-weight-near-1) are worked from the formulas, not flown separately. The 9.57 m pin-centre span is the declared one; the share of the flown tilt that lay along the pin line was not separated out.
- The 15:11 catch is described from the user's account, not from its logs.
- The bias's effect on the plan floor, the terminal-hover hazard as flown and the wave-off's climb height on this tower are inferred.
- That KSA's `HasAnyContact` leaves out contact with another vehicle is from the strips' design notes, not re-read here.
