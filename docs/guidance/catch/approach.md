# Catch approach

This page follows a catch from the bellyflop glide down to the end of the touchdown plan.
Everything on it is **plan-flown**: by bellyflop's planner, then by the SCvx touchdown plan. The one exception is the [no-plan backstop](#no-plan-at-all): a hand-over it forces while the cold solve has not yet produced a plan is flown by bellyflop's last attitude and engine command, or by the no-plan law, until the first plan arrives (`Guidance/Modes/SixDof.cs`, `FlyLastPlanWhileConverging`). That stretch is rule-flown.
What happens after the plan's end is on [The last metres](contact.md).
The general touchdown problem is on [Touchdown guidance (6-DOF)](../scvx/touchdown.md). This page covers what a catch adds to it.

!!! info "On `main`; flight records from 2026-11-29"
    The AFC side of the catch is on `main`: PR #346 (merged 2026-11-30) and PR #348 (merged 2026-12-01).
    The flight records and figures on this page are from the 2026-11-29 flights and are kept as **as flown** history.
    Code is cited as `File.cs:line`, relative to `AdvancedFlightComputer/Features/`, in the 2026-11-29 tree. Those line numbers drift; material added since cites names only.
    Sections marked **Since 2026-11-29** describe code merged after those flights. Most of it was checked offline and in the harness. Few of these changes have been flown in the game, and this page does not say they have unless it gives the flight.

The catch file used for the 2026-11-29 flights is the one KSAStarship's Bundle wrote for its tower that day (`mod/AfcCatchPoints.toml`): **funnel radius 2 m, a capture box 3 m along and 5 m across, arm keep-out boxes posed at the arms' 8.6 m standoff, no upright window, no speed envelope, overfly 0**.
**Since 2026-11-29:** the KSAStarship catch file in AFC's test fixture (`tests/fixtures/ksastarship/AfcCatchPoints.toml`) has a **0.8 m funnel**, no capture box, no speed envelope, overfly 0, and the arm boxes posed at **20.2°** (display) after KSAStarship's parallel arms, the pad face 12 m from the axis.

## Where the plan ends

Everything below aims at one end state, so it comes first.

- **Height: zero/zero.** The pins' underside ends on the rail top: `ApproachClearanceM = 0` (`LandingSites/CatchAimRules.cs:16`). The centre of mass therefore ends a fitting's height *below* the catch point: `VehicleHeightM` $= -h_\text{fit}$ (`CatchAimRules.VehicleHeightM`). In flight that was about −14 to −15 m for the Starship (14.3 to 15.1 m at 15:01); the offline model's fitting is 12.8 m.
    - It used to end 0.3 m above the rails. The cut there dropped the ship onto rigid pins at about 2.3 m/s, and five of five broke up (07:31).
    - The tower's sprung strips stand **0.40 m above the rails** (`CatchAimRules.cs:152`). So the plan ends 0.40 m into the strips' stroke, and **the plan never models the strips' force** (`Guidance/Modes/SixDof.cs:1841`).
- **Sink 0.3 m/s,** upright, with no body rate: the touchdown end state (`SixDof.cs:1304`).
- **Heading: the pin line along the catch line.** Of the two headings that do this, the one nearest the heading bellyflop's turn ends at (`BellyflopTurnedYaw`), else nearest the present heading. It is chosen once and kept (`Guidance/Modes/CatchAim.cs:317-329`).
- **Ground floor.** The general floor $r_z \ge -1$ m would hold the plan's last node above a catch's end, which is about 14 to 15 m under the site origin in flight. A catch's floor is $\min(-1, h_f - 1)$ m: a metre under the plan's end (`Guidance/Scvx/SixDof/Scvx6DofConfig.cs:61`).

What is hard and what is soft at the end (`Scvx6DofSubproblemScs.cs:743-775`, `Guidance/Adapters/Scvx/SixDof/Ksa6DofSetup.cs:883-890`):

| End term | Kind | Price |
| --- | --- | --- |
| position across | soft | 400 per m |
| height | soft | 8000 per m |
| vertical speed | soft | 2000 per m/s |
| sideways speed | soft | 500 per m/s |
| tilt ($q_x$, $q_y$) | soft | 2000 per degree |
| pitch and yaw rate | soft | 2000 per deg/s |
| heading ($q_w$, $q_z$) and roll rate | **hard** | — |

The hard heading matters. With little roll authority the plan stretches its burn to roll the pins onto the line, because time costs it almost nothing: a tonne of propellant is priced about like 2.5 cm of miss. Offline, ending at the present heading instead (a diagnostic only) cut a 6.3 s hold-and-creep to 0.4 s. Nothing since 2026-11-29 has changed this.

## Bellyflop and its catch yaw reference

### The planner in brief

Bellyflop flies a belly-first craft down onto its site with the engine off. Its planner (`Guidance/Scvx/Bellyflop/BellyflopPlanner.cs`) chooses the airflow's angles on the belly, pitch $\alpha$ and bank $\beta$, and the yaw $\psi$, over a free flight time $\sigma$:

$$
\min\; w_m\lVert\mathbf r_{xy,N}\rVert + w_e\,\overline{\alpha^2} + w_b\,\overline{\beta^2} + w_\psi\,\overline{\lvert\psi - \psi_\text{ref}\rvert} + w_q\,\overline{(\psi-\psi_\text{ref})^2} + w_r\sum\big(\Delta\alpha^2 + \Delta\beta^2 + \Delta\psi^2\big) + \dots
$$

with pitch priced $w_e = 0.01$ and bank $w_b = 0.1$ per deg², ten times pitch (`BellyflopConfig.cs:41-45`): the plan steers by yawing its pitch's lift, as an aeroplane banks, and keeps bank for what yaw cannot do.

subject to the linearised fall, limits on $\alpha$, $\beta$ and $\psi$, and rate limits of 5°/s on all three (`BellyflopConfig.cs:23-26`).
A bar is a mean over the nodes.
The yaw turns the nose about the airflow. Falling belly first, that turns the direction in which pitch makes lift, so yaw steers as an aeroplane's bank does.

The yaw prices (`BellyflopConfig.cs:48-61`):

- an L1 price of 0.05 per degree, falling linearly to a tenth of that as a node's pitch rises from 20° to 25° (`YawGlideScale`, `BellyflopPlanner.cs:390-394`);
- a quadratic price of 0.01 per deg²;
- **LEVEL BY THE END**: 1 per deg² extra on bank and yaw (0.5 on pitch), rising from nothing 30 s before the plan's end to all of it 15 s before, so the craft comes to the flip wings level, nose on its reference and falling vertically.

For a landing $\psi_\text{ref} = 0$: the nose along the bearing to the site.

**As flown**, bellyflop aimed a catch straight down the catch point's vertical. The tower's file had overfly 0 and BELLYFLOP AIM SHORT defaulted to 0 m (`CatchApproachRules.cs:59-62`, `Guidance/Modes/VehicleAutopilotState.cs:1916`). The plan ends at the site's height, the catch point. The overfly's flip-bearing turn only ran with an overfly above 0, so it was idle.

**Since 2026-11-29:** BELLYFLOP AIM SHORT defaults to **50 m** (`OrbitalEntryBellyflopAimUprangeM`), so touchdown guidance takes over a ship drifting back toward its target rather than one still moving past it. A catch whose file declares an open side takes the 50 m along that side's line, not along the bearing, where the short point sat off the arms' centreline by the aim short times the sine of the approach's angle to the arms. A ground landing keeps the bearing.

### The tower's side, whatever the approach (2026-12-11)

**Every catch falls on the tower's side, its nose over the tower toward the catch.** On OLIT-1 that is $x = -50$ m with the nose due east, whichever direction the ship came from. So the flip starts from one state, and passes over the tower.

- **The aim and the nose come from one vector** (`CatchApproachRules.TowardCatch`), from the aim to the catch point, so one cannot be moved without the other. The aim state, the heading, the bearing, the turn and the yaw reference are one set of rules (`CatchFallRules`), which the mode and the offline falls both call.
- **Why this side.** The flip and the burn push the ship 60 to 90 m the way its nose pointed. The catches of 2026-11-30 17:57 to 12-06 19:46 all fell 46 to 58 m out on the tower's side with the nose east, and the push brought them onto the catch. Commit 505b5b7a read that as a sign error and moved the aim to the open side, but left the nose east: the push then went away from the catch, and the hand-over had to come about 120 m higher.
- **The price.** With no ignition the ship comes down on the tower: falling at $x = -50$ m the belly-first hull covers about $x = -73$ to $-22$ m, and the tower stands at $-47$ to $-19$ m.
- **The open side is off**, and the overfly with it (`CatchApproachRules.CatchFromOpenSide`). `AFC_CATCH_OPEN_SIDE=1` puts both back, the nose then pointing back at the tower. A file's `overflyM` is still read; the log says once that it is ignored.
- **A catch that declares no open side** aims along the bearing, as before.

**The turn.** Bellyflop holds its yaw within 90° of its bearing, and the heading over the tower can be up to 180° off the approach. So once the nose turns (below), the bearing comes round with it (`CatchFallRules.BearingHeld`): as far as the nose has come, never back, and never past the heading wanted.

**Why all the way.** The plans price what lies across the bearing at every node and what lies along it only at the end. With the nose round and the bearing left at the approach's, a miss north or south of the tower lay along the bearing and across the nose, where only bank closes it. Each plan put it off and landed 0 m off, at about twice the sideways force the craft's bank has once the flaps hold it. Offline the plain ship came to 600 m up to 28 m off the line; with the bearing brought round, 6 m. The last 30° of a turn take longer this way: one that starts at its latest had 6° left when the standby started.

**Along the line** the aim is priced only at the end, as on a ground landing: the ship comes to 600 m about 8 m nearer the catch than its aim and is back on it at the ground.

**Taken over low.** Within 100 m of the catch point the direction to it is any direction, so the bearing is taken from the nose as flown, held within 75° of the heading wanted (`CatchFallRules.BearingToSite`). Taken over 2350 m up and 3 m out with the nose east, it stays within 3° of east on every bearing; before, it swung up to 180° off with under a minute to go. Between there and about 5 km, coming from the open side, the half turn may not be done in time: the bearing only follows the nose, so the turn is asked for 90° at a time. From 4 km up and 600 m out the nose was 32° off 23 s before the ground, and from 3 km 120°.

**The log** says at the take-over where the fall is aimed and where the nose will point, and says the place from the catch point and how far the nose is off when touchdown guidance starts to plan and when it takes the craft. More than 15° off at the start of that planning, the LAND status warns. Nothing is held back for it.

**Offline** (72 falls: both ships, twelve directions, errors as large as flown): at 600 m, 39 to 44 m out on the tower's side, at most 6 m to either side of the line, the nose within 0.1° of east. When the standby starts the nose is within 2° of east in 71 and 6° off in one. **Flown** once (2026-12-11, the payload ship from orbit): 42 m out, 1 m off the line and the nose on the line at 580 m, and caught.

### Overhead first, then the nose round (2026-12-10)

`CatchDescent` (`Scvx/Bellyflop/CatchDescent.cs`) sets how bellyflop comes down on any catch. A ground landing is unchanged.

- **A strict overhead path.** The approach cone is $\tan 1^\circ\,z + 25$ m from 16 km, in place of $\tan 15^\circ\,z + 300$ m from 12 km. It is still soft: a craft outside it is brought in as it can be.
- **The nose turns once overhead.** Until then the yaw reference below is 0 and the nose stays on the bearing, where pitch closes the approach. It turns to the catch's line within 25 m of the aim at 2 m/s or less over the ground, and at the latest at 5 km, or the turn's own time (at 3°/s) and 12 s before touchdown's standby starts. It does not turn back, unless the catch point moves while the craft is above 5 km. The log says "Bellyflop: the nose turns … deg to the catch's line at…".

**Why.** On the 17:47 and 20:30 payload-ship flights the nose was turned about 70° across the approach from the take-over. That left the closing to bank, at about 0.23 % of the drag per degree against pitch's 1.5 %, and half that again with the flaps that hold the bank, which the planner's belly table leaves out. Every plan landed 0 m off and the craft fell short. It sat 235 to 325 m out, inside the old cone, until the plan swung the nose back at about 6 km, overshot by 50 to 80 m and turned round.

**Offline.** Both falls replayed from 26 km against a model with the flaps: within 25 m of the aim by 8.9 to 11.8 km, about 1 m off at 900 m, the nose on the line, no solve refused. That holds with plans 1.5 s late, a craft that answers half as fast, and a planner that knows the flaps. `--catch-descent` covers the rules. Unflown.

### The catch yaw reference (new)

A Starship's pins lie along its span. With the nose held along the bearing, the pins reached the hand-over 46° off the rails, and the touchdown plan rolled them on only in its last 5 to 8 s, upright, and inside the rails' 17° only in the last metre (10:46 and 10:50). The fix turns them onto the line while the craft is still a glider, as a ground landing comes to its flip already at its landing heading.

**The nose heading that lays the pins on the line.** Let the fitting line have parts $\ell_n$ along the nose and $\ell_s$ along the span (belly × nose), and let the catch line have heading $\psi_c$. Falling belly down, the span points 90° clockwise of the nose, so

$$
\psi_\text{nose} = \psi_c + \operatorname{atan2}(\ell_s, \ell_n) \pmod{\pi},
$$

taking of the two the one nearest a preferred heading: the bearing, or once frozen, the heading already chosen (`CatchAimRules.BellyflopNoseHeading`, `CatchAimRules.cs:98-107`; `CatchApproach.cs:261-263`).
For pins along the span the second term is ±90°: **the nose points across the rails.** On OLIT-1, with rails running north to south, the nose points east or west, whichever is nearer the bearing.

**The yaw reference** is how far that heading is from the bearing, inside the plan's yaw limit:

$$
\psi_\text{ref} = \operatorname{clamp}\big(\operatorname{wrap}(\psi_\text{bearing} - \psi_\text{nose}),\, \pm 90^\circ\big)
$$

(`CatchFallRules.YawRefDeg`, `CatchAimRules.BellyflopYawRef`). It is passed in as `BellyflopConfig.YawRefDeg` (`Guidance/Modes/Bellyflop.cs:157`, `:200`).

**What it changes in the planner** (`BellyflopPlanner.cs`, working-tree diff):

- Every yaw price is on $\psi - \psi_\text{ref}$ instead of $\psi$: the L1 rows become $y_k \ge \lvert\psi_k - \psi_\text{ref}\rvert$, the quadratic adds the linear term $-2\,w_q\,\psi_\text{ref}\,\psi$, and LEVEL BY THE END levels the yaw to the reference.
- A cold start eases the yaw from where it is toward the reference at the yaw rate, not toward 0.
- The yaw *limit* is unchanged, ±90° off the bearing. The reference is clamped inside it.
- With no aimed catch, or no catch line, the reference is 0 and bellyflop is exactly what it was.

**When it freezes.** The nose heading follows the bearing until bellyflop takes the craft, then it is kept (`CatchAim.BellyflopNose`). The log says once: "Bellyflop, the catch: the fall is aimed…". The craft turns there only once it is overhead (above).
AFC also records the heading the craft will have once that turn is done, read off the model body $+x$ axis so the belly-first bank does not enter it (`CatchAimRules.TurnedHeading`, `BodyXHeading`). The touchdown plan's end heading is chosen nearest it, so bellyflop and the plan agree on which of the two pin directions to use, and the flip never needs a half-turn of roll.

**What it costs.** Range along the bearing is now made by a mix of pitch and bank rather than by pitch alone: with the nose 44° off the bearing, pitch lift along the bearing is $\cos 44^\circ \approx 0.72$ of what it was. On 13:20 and 15:01 the plans still missed by millimetres. Offline, the pins came within 5° of the line by 13.5 km.

**As flown.**

- 13:20 to 13:36: the flown yaw less the 44° reference swung −34° to +13° below 6 km (the command tracked the flown yaw within about 2° to 7°), and was within 0 to 3° at the hand-over.
- 15:01: the reference put the nose at 0° (east), 44° off the bearing. The range closed late: 57 m off at 2.54 km and 16 m at 1.97 km, the last entry row before the hand-over at 1773 m. The yaw went 9° → 44° and the pitch +15° → −19° in about 11 s, at up to 3.4°/s, while the standby solved.

**What it does not do.** Nothing makes bellyflop be over the site, or at its catch yaw, by the time the standby starts. A late turn and a late range correction land on top of the standby's solves.

## Standby and hand-over

### The standby

Touchdown guidance starts solving on standby when bellyflop's plan is within **45 s** of its ground (`Bellyflop.cs:399`, `VehicleAutopilotState.cs:1936`). It writes nothing to the craft.

- **Seeds** (`Bellyflop.cs:438-445`). Braking deceleration $\max(0.7\,a_\text{full} - g,\; 0.3(a_\text{full} - g))$. Burn $\max(v/a, \text{min seed}) + 6$ s, the 6 s being the flip. The coast is what falls to it at the present sink.
- **Tightened corridor.** The standby plans with the funnel ×0.8, keep-out boxes +1 m, upright window −0.5° and speed envelope ×0.85 (`Guidance/Scvx/SixDof/CatchCorridor.cs:318`), and on a throttle floor raised by `LandingPlanFloorMargin` (`SixDof.cs:1220`). Once touchdown guidance flies the catch, both relax. The margin rule below reads how much of this slack the standby's plans use up.

### The hand-over rules

A standby plan is usable for the hand-over while it is at most 2.5 s old (`Bellyflop.cs:321`). The hand-over comes at the earliest of (`CatchApproachRules.HandoverDue`, `CatchApproachRules.cs:154-179`):

| Rule | When | Source |
| --- | --- | --- |
| Ignition | the plan's ignition − 5 s (THREE-DOF TAKEOVER BEFORE IGNITION). Since 2026-11-29, for a catch only on a [committed ignition](#committed-ignition) | `VehicleAutopilotState.cs:1162` |
| Impact backstop | bellyflop's ground − 12 s (THREE-DOF TAKEOVER BEFORE IMPACT) | `VehicleAutopilotState.cs:1165` |
| Turn-away | 1 s before the standby plan is 15° off the attitude flown now. Since 2026-11-29, for a catch only on a committed ignition | `SixDofStandby.cs:54-61` |
| Corridor margin (catch) | the corridor's normalised excess ≥ 0.5 on two plans in a row, and 0.25 above the least seen; no earlier than ignition − 10 s | `CatchApproachRules.cs:79`, `:468` |

- **The turn-away** exists because the standby's plans start turning the craft for the flip early, on the air and the flaps, with the Starship's whole-sphere aero. Handed over too late, the flying plan would ask for an attitude bellyflop never flew.
- **The margin rule reads geometry only,** never the mass floor (`CatchApproachRules.MarginReading`). It fires no earlier than 10 s before ignition. Handed over 23 to 27 s before ignition on swinging plans, ships planned 32 to 34 s burns and ran dry (2026-11-29 night).

### Committed ignition

**Since 2026-11-29.** This replaces the [hand-over guard](#the-hand-over-guard-replaced) below: its 25 s floor and its swing test are gone.

For a catch, the two hand-over rules that follow the standby plan, the ignition rule and the turn-away, wait until the plan's ignition is **committed** (`CatchApproachRules.HandoverDue`, `planCommitted`; `Guidance/Modes/Bellyflop.cs`). The corridor margin and bellyflop's ground − 12 s are backstops and are never held. A ground landing is not affected.

What "committed" means depends on the ignition search:

- **With the [ignition search](#the-ignition-search) on (the default):** a search's ignition is locked on the plan (`IgnitionSearchRules.Committed`). A standby that starts again drops the lock, so its new plan is not committed until a search of that plan has locked one. Until then the log says "CATCH HAND-OVER HELD AT … m: … held by ITS IGNITION NOT FOUND BY THE SEARCH YET (n SEARCHES, THE LAST: …); bellyflop flies on", at most once a second.
- **With `AFC_X_FFI=0`:** the standby plans' own history decides (`CatchIgnitionCommit`). Each published plan's ignition time is noted against its plan time over a window of **twice the hand-over lead** (`CommitWindowLeads` = 2, so 10 s at the 5 s lead). The ignition's drift is fitted by least squares. The ignition is committed when:
    - the window is filled;
    - the drift is within **0.5 s/s** of zero by **two uncertainties** (`CommitRateTolerance`, `CommitSigmas`): $\lvert\text{drift}\rvert + 2\sigma \le 0.5$. The uncertainty $\sigma$ is the larger of the fit's standard error and one re-solve spacing over the window;
    - the window is **steady**: the drifts fitted over its older and newer halves differ by no more than 0.5 s/s plus two of their combined uncertainty.

    A committed ignition stays put, so the time to it falls about a second a second. A sliding one moves with the clock. The steady test refuses a window whose average looks committed but is a jump followed by a slide. A plan that the standby catch probe put in also commits the ignition rule, though not the turn-away (`IgnitionCapArmed`). The hold is logged as "… ITS IGNITION NOT COMMITTED: THE TIME TO IT FELL … s A SECOND (+-…) OVER … s OF … PLANS …".

**Why.** At 17:29 to 18:44 on 2026-11-29 the hand-over guard's 25 s floor held six of nine catches to 23 to 25 s before bellyflop's ground on plans that lit about 5 s ahead with 35 to 56 s burns, their ignition sliding along with the clock. Three of the nine crashed (`CatchApproachRules.CommitWindowLeads`).

### The hand-over guard (replaced)

**Replaced since 2026-11-29 by the [committed ignition](#committed-ignition).** This is the guard as written after the 15:01 to 15:11 flights.

On 15:01, 15:09 and 15:11 bellyflop handed the Starship over at 1.56 to 1.79 km, 33 to 37 s before its ground, on standby plans whose burns had grown to 43 to 63 s. The probe then found plans lit 25 to 29 s later, which left touchdown guidance a 26 to 30 s coast from 1.5 to 1.7 km (15:01, see [the probe](#the-catch-probe-off-by-default)). Every good catch that day had been handed over **12 to 21 s** before bellyflop's ground, at 517 to 981 m, on 12 to 18 s burns.

The guard (`CatchApproachRules.cs:81-130`, `Bellyflop.cs:481-506`):

- **Not too early.** The plan's own rules, ignition and turn-away, come no earlier than **25 s** before bellyflop's ground (`CatchPlanHandoverEarliestS`). At the Starship's fall of roughly 50 m/s that is roughly 1.2 km (an estimate, not a measured figure).
- **Not on a swung plan.** A plan has **swung** when its ignition is more than **3 s** from that of the plan published at least **1 s** before it, or when there is no plan that old (`CatchIgnitionAgreeS`, `CatchIgnitionLookbackS`, class `CatchIgnitionSwing`). Settled plans move their ignition about a second a second or less. 15:01's handed-over plan lit 18.6 s earlier than the one a second before.
- A swung plan's ignition rule waits until **4 s before ignition** instead of 5 (`CatchSwungHandoverLeadS`). Not later: the probe needs 3 s of coast, and is dispatched a step or two after the hand-over. The turn-away rule is not held by a swing.
- **Backstops are not held.** The corridor margin and bellyflop's ground − 12 s still hand over whatever the guard says.
- **No whole-plan defect bar.** Plans handed over on good catches were 1.02 to 5.31 times the defect gate over the whole plan. Those far-tail defects are what the probe replaces. A bar would have held them past their ignition.
- While the guard holds a hand-over its plain rules would have made, the log says why, at most once a second: "CATCH HAND-OVER HELD AT … m: … held by ITS IGNITION SWUNG … / … s FROM BELLYFLOP'S GROUND (EARLIEST 25 s); bellyflop flies on".

### No plan at all

If the standby has had no usable plan for 3 s, a backstop acts (`CatchApproachRules.NoPlanBackstop`, `:190-219`):

- from bellyflop's ground − 20 s, only with [guidance's wave-offs on](contact.md#guidances-own-wave-offs-are-off) (off since 2026-12-10), it **waves the catch off** ("NO TOUCHDOWN PLAN"), unless the cold solve's gate is still falling or near, and the standby restarts for a ground landing off the structure;
- from bellyflop's ground − 12 s, with a standby running, it **forces the hand-over** and touchdown guidance flies on with its cold solve.

Before this, standbys that never published flew the ship belly first into the tower at 41 m/s. The wave-off path after a long hold has not been flown.

## The ignition search

**Since 2026-11-29.** The **feasibility-first ignition search** finds, for a catch in its coast, the **latest ignition whose plan is physical**. It runs on the standby and after the hand-over, and it is on by default (`AFC_X_FFI=0` turns it off). Code: `Guidance/Modes/CatchIgnitionSearch.cs`, `Guidance/Scvx/SixDof/IgnitionSearch.cs`, `LandingSites/IgnitionSearchRules.cs`.

**Why.** A catch's fuel-optimal plans light as late as they can. The rules that held them (NO LATER IGNITION, NO LATER TOUCHDOWN, the probe and the ignition hold) let plans through that braked on phantom force. Offline, closed loop on the three 2026-11-29 catch tracks against a truth with the learnt bias, the old rules arrived 0 of 9; the coast fix below with this search arrived 9 of 9 (changelog). This was offline only.

### What counts as physical

Each candidate coast is pinned, solved from the last candidate's plan at the refined price over the whole plan, and judged on physics alone. `IgnitionSearch.Judge` refuses it at the first of these it fails:

1. **Through the warm gate**, and every interval within the gate's tolerances with **no far-end slack** (the whole-plan defect at most 1).
2. **Integrated phantom velocity** within the speed the catcher takes at the end: every interval's velocity defect summed over the plan. The limit is the catch file's speed envelope end speed (`ApproachEnvelope.EndSpeedMs`). A file with no envelope, as KSAStarship's has none, gets twice the gate's 0.5 m/s, that is 1 m/s.
3. **The hull outside every keep-out box**, at most **5 cm** inside (`KeepOutInsideToleranceM`), at the four [hull points](#keep-out-boxes).
4. **Inside the corridor.**
5. **Over the mass floor.**
6. **Ending at the catch:** within the funnel's radius at the catch point and within the end speed above.
7. **Meeting the [thrust reserve](#thrust-reserve-and-turning-authority)**, its thrust and acceleration within their bounds to **1 %** (`ReserveTolerance`). This test is last. When no candidate meets the reserve, the search keeps the **earliest** candidate that passes every other test, not the latest: lighting earlier is the safe side. The log then says "NONE MEETS THE THRUST RESERVE".

### The search

`IgnitionSearch.Run` starts at the plan flown's coast:

- **Physical there:** steps up by **1, 2, 4, 8 s** while the candidates stay physical.
- **Not physical:** steps down by **1, 2, 4, 8, 16 s** until one is.
- **Nothing physical at or below the start:** the steps up are tried too, each **seeded cold** (a ballistic coast, then a burn at the plan's thrust ceiling), and the search goes on up from the first physical one. Before this, every search after the first started at the long burn's coast and stepped only down, and every warm candidate came back infeasible, so the first find (about 500 m up) stood all the way down.
- Then it **halves** between the latest physical coast and the earliest refused one to **0.25 s** (`ToleranceS`).

Each test is **8 SCvx iterations** (`IterationsPerTest`). Each coast is tested once.

### Cadence and time

- A search is dispatched **about once a second** of game time (`PeriodS`; `AFC_X_FFI_PERIOD` sets it), on a **worker of its own** at the lowest thread priority. It never takes the place of a re-solve of the plan flown.
- **Its time is measured.** It expects its tests (5 before any is measured, then a running average) at the measured wall time of an SCvx iteration. Its **wall budget** is twice that, but no more than lands 0.3 s before its answer is too old to put in, at the game's speed (`WallBudgetS`). Past the budget no further candidate is started, and the latest ignition found so far is the answer.
- **The earliest allowed candidate** lights no sooner than the wall budget at the game's speed plus the 1 s ignition lock (`MinCandidateCoastS`), so whatever the search finds can still be locked when it lands. Once the plan flown lights sooner than that, the searches end.

### The lock

A landed answer is put in while the plan flown's worker is idle (`IgnitionSearchRules.Answer`):

- The ignition is **locked in both directions** until the next search moves it (`Ksa6DofGuidance.SetSearchedIgnition`): the re-solves between searches can move it neither earlier nor later.
- The search's plan is **put in as the plan flown every time** (`AdoptPlan`), wherever the plan flown lights. Putting it in only when its ignition had moved more than 0.25 s left the plans in between carrying up to 2.2 m/s of phantom offline. If the search's plan does not fit the guidance flying, the lock alone goes in.
- An answer is **refused**, plan and ignition, and the lock in force stands, when:
    - it was asked before a restart;
    - its plan is over the [thrust ceiling](#the-thrust-reserve) of the guidance flying, which could not re-solve from it;
    - it is over **2.5 s** old, the oldest plan bellyflop's hand-over takes (`HandoverPlanAgeS`);
    - it lights within the 1 s lock by the time it lands, or the plan flown's own ignition lock has engaged.
- **A standby that starts again drops the lock** (`DropIgnitionLock`): its new plan lights where its own seed leads. A flying restart keeps it.

### What it replaces

For a catch, with the search on:

- the [catch probe](#the-catch-probe-off-by-default);
- NO LATER IGNITION (`CoastGrowthCapS` is off for a catch);
- NO LATER TOUCHDOWN (the probe's);
- NO LIGHT ON A POOR PLAN (the ignition hold, `StepCatchIgnitionHold`);
- the probe's commitment shortcut for the hand-over (`IgnitionCapArmed`).

**It is catch-only.** A ground landing with a coast keeps NO LATER IGNITION.

### In the logs

The 6-DOF events log has:

- **"IGNITION SEARCH ON THE STANDBY"** or **"IGNITION SEARCH FLYING"** once per search: the height, the wall time, the SCvx iterations, the budget, the earliest candidate, the plan flown's coast and burn, then every candidate's coast, the height it lights at, its burn, gate, whole-plan defect, phantom, corridor, hull inside a box, reserve, mass over the floor, end miss, and why it failed;
- **"IGNITION LOCKED … s from now"** when an answer goes in, with how far it moved and whether the search's plan was put in;
- **"IGNITION SEARCH ANSWER NOT PUT IN"** when an answer is kept out, with why;
- **"IGNITION LOCK DROPPED"** when a standby starts again;
- **"THRUST CEILINGS"** once per standby, and once more after a flying restart: the plan's ceiling and its search's, which are the same, and what the search's own would have been;
- **"IGNITION SEARCHES END"** when the coast is too short for another.

The game log has the lock when it is first found or moves by more than 0.25 s. `AFC_X_DEFECT_LOG=1` adds every interval's defect to plan.csv.

## The catch probe (off by default)

**Since 2026-11-29 the probe is off by default.** It runs only with `AFC_X_FFI=0`, and then [the ignition search](#the-ignition-search) does not run. On `main` it also runs only on the standby, one seed per dispatch on the standby's worker while bellyflop flies, and never after the hand-over (`TryDispatchStandbyCatchProbe`). The rest of this section is the probe as flown on 2026-11-29, after the hand-over.

**Why.** A catch's corridor admits two physical plan families:

1. lit high, burning about 23 s at the 40 to 46 % floor. This ran the 8.3 t header tank dry 34 to 78 m above the catch;
2. lit lower and braking harder: lit at 335 to 451 m, 12.7 to 17 s burns, 2.2 to 3.5 t over the mass floor.

Warm re-solves slide to the first. The probe picks the second (`Guidance/Modes/CatchProbe.cs:12-23`).

**What it does.** Once touchdown guidance flies a catch in its coast, with at least 3 s to ignition, one re-solve is replaced by cold solves seeded with **8, 10 and 12 s** burns, each with the coast that falls to it at the present sink with the flip held (`CatchProbe.cs:27-62`). Its wall-clock budget is 0.6 of the coast left, less the 1 s ignition lock. While it runs the craft flies the plan it has, with no re-solves.

A probe plan is kept only if all three hold (`CatchProbe.cs:113-155`):

- it is physical over every interval: whole-plan defect ≤ 1 (`Ksa6DofGuidance.cs:1277`);
- it is inside the flown corridor;
- it ends heavier than the plan flown, or the plan flown is itself not physical.

The kept plan is then anchored with **NO LATER TOUCHDOWN 0.5 s** until the engine lights (`CatchProbe.cs:45-50`), so the warm re-solves cannot slide back. As flown, NO LATER IGNITION (0.2 s) was on every coast plan anyway (`Ksa6DofSetup.cs:895-896`).

**Weakness.** It judges propellant and the corridor, not the coast's sideways path. It was designed for hand-overs near 700 m with about 5 s of coast. At 15:01 it left a 30 s coast from 1686 m. The coast plans swung 224 m west, past the tower side (tilt 74° → 119° → 63°), and the ship lit 63 to 68 m west of the catch. That swing was inside the funnel, whose radius at that height (pins about 840 to 870 m over the catch point) is about 440 to 460 m (an estimate from the funnel formula below).

## Coast and flip about the pin axis

The coast is planned with the whole-sphere body aero and the flaps (`Ksa6DofSetup.cs`), with:

- a coast turn price: turning at 0.05 rad/s for the whole coast costs as much as 1 m/s of burn (`Ksa6DofSetup.cs:460-461`);
- the turn-rate limit 40°/s, **with roll excluded on coast plans** (`RateLimitIncludesRoll = !coastPlan`, `Ksa6DofSetup.cs:839`);
- as flown, NO LATER IGNITION 0.2 s. **Since 2026-11-29 a catch has no NO LATER IGNITION while the ignition search is on**; the search's lock holds the ignition instead.

**The coast takes the burn's model (since 2026-11-29).** The coast's engine-off model used to be a copy made when the solver was built, so it never had the learnt acceleration bias that the burn's model gets at each re-solve. Every catch coast planned the ship falling about 0.61 m/s² harder than it did (716 one-second steps over 40 flights), and each re-solve found the ship higher and slower than planned and lit later, 0.2 to 1 s a second. Now the coast takes the burn's gravity, bias, inertia and engine arm at every interval (`Scvx6DofSolver.CoastFollowsDyn`). `AFC_X_COAST_BIAS=0` gives the old copy. This applies to every 6-DOF landing with a coast, not only catches. See [Offset-free bias](../scvx/touchdown.md#offset-free-bias).

**The nozzle at ignition (since 2026-11-29).** In a catch's last **3 s** of coast the gimbals go to the plan's ignition-node deflection, trim included (`Ksa6DofGuidance.IgnitionTorquePerNewton`), where before only an off-centre trim was put on them. The plan lets the burn start with the nozzle already deflected. In the 2026-11-30 12:15 and 12:17 catches the nozzle sat 2.7° the other way at ignition and took 0.65 to 0.75 s at 20°/s to reach the 10° the flip was planned with, so the flip started behind its plan. Catches only.

**Flip geometry.** The nose points across the rails, so the flip pitches the nose up **about the span, which is the pin line**. The pins stay on the catch line through a clean flip.

### The twist price (new)

The plan prices how far the pin line is twisted off the catch line about the vertical, at every node, not only at the end (`Scvx6DofConfig.cs:392-473`, `Scvx6DofSubproblemScs.cs:664-690`). With $\mathbf q_f$ the end attitude and $\mathbf q_k$ the node's,

$$
\tau_k = q_{f,w}\,q_{k,z} - q_{f,z}\,q_{k,w} = \cos\tfrac a2\,\sin\tfrac e2,
$$

where $e$ is the twist about the end's vertical and $a$ the turn about the fitting line.

- $\tau_k$ is **zero for any rotation about a horizontal axis**: the flip about the pins, a flip in another plane, or a lean of the upright ship. A roll about the long axis during the flip does cost.
- It does not hold the flip's plane. At zero price the pin heading can still be 0.4°, 1.8°, 4.1° or 19.5° off the line at 10°, 20°, 30° or 60° of tilt about an axis 45° off the pins (`Scvx6DofConfig.cs:395-400`).

The price is quadratic, $W_k\,(\tau_k / \sin 0.5^\circ)^2$, with $W_k$ **10 per deg²·s on burn nodes and 2.5 on coast nodes** (`CatchAimRules.cs:18-27`, `Ksa6DofSetup.cs:902-904`). The burn and coast durations are priced too, so a longer burn does not buy smaller twists for free.
For scale: 2° held for 10 s costs 400, the price of 1 m of miss; 20° held for 5 s costs 20 000.
From 10 to 50 the price made no difference to how fast a 17° twist came out (about 2 s; roll authority sets that). From 13:24's flip it cost 0.2 t more propellant at 10, 0.6 t at 20 and 1.2 t at 50; above 10 it bought only tenths of a degree.

### Why the flip lights on the tower side

With the nose east, a tilt under 90° glides the ship west and a tilt over 90° glides it east, and the flip's thrust then pushes east. So minimum-fuel plans **light on the tower side (west) and move east toward the open side** while braking: 13:20 lit at $x = -8.3$ m and overshot to $+6.6$ m, 15:01 at −63 m. Long coasts make it worse. This is inferred from the flights and consistent with every one of them.

### As flown

- At the start of the flip (tilt 55° to 67°) the ship rolled about its long axis. The pins pitched 12° to 21°, which became heading error as it came upright.
- The twist peaked at 21° to 41° early in the burn and came back only in the last 1 to 2 s. **The plan asked for this**; the attitude controller tracked it within 0.2°.
- The RCS was 100 to 280 kN·m short of its ask. Touchdown's roll priority on the RCS is 0.3 (`SixDof.cs:2399`), so roll is the first thing given up.
- Flip complete (tilt under 10°) at centre-of-mass heights of 95, 119, 66 and 100 m. Offline with the flown settings: 114 m (150 kN·m of roll RCS) and 119 m (30 kN·m).

## Thrust reserve and turning authority

**Since 2026-11-29.** Catches only; ground landings, boosters and landers plan as before.

### The thrust reserve

A catch's plan may use only part of the lit engines' thrust, so a ship that falls behind its plan has thrust left to catch up (`Guidance/Scvx/SixDof/CatchThrustReserve.cs`). **Before ignition** every burning node's thrust is held, hard, to a share $1 - r$ of the lit group's thrust (`PlanThrustShare`, no slack). The reserve $r$ is sized so that full thrust still stops the ship when the final braking starts $\tau$ late:

$$
\frac{1}{a_n} = \frac{1}{a - g} + \frac{2\tau}{v_b},\qquad r = 1 - \frac{a_n + g}{a},
$$

where $a$ is full-thrust acceleration (thrust over the mass where the final braking starts), $g$ gravity, $a_n$ the net braking at the plan's ceiling, and $v_b$ the speed where the last plan's final braking starts (its last run of burning nodes at 90 % or more of its largest thrust).

- $\tau$ = `LagS` = **1.5 s**.
- $r$ is clamped to **0.10 to 0.45**, and is **0.30** with no plan to read $v_b$ from.
- On the 11:27 catch's numbers ($a$ = 23.5 m/s², $v_b$ = 37 m/s) $r$ = **0.31**.
- **Once the engine is lit**, the share is `LitShare` = **0.90**: the re-solves may plan up to 90 % of the lit group's thrust, and the last 10 % is kept for the feedback. The reserve shapes the ignition only.
- **One ceiling for a plan and its searches** (`BuildCeiling`, since 2026-12-11). A search is built on the ceiling of the guidance its plan is for, not on one sized off the last plan's braking. Sized on its own, it rose to 0.83 on the 2026-12-10 23:55 flight against the standby's 0.70, and no re-solve could start from the plan it put in.
- MAX BURN ACCEL is held to what the lit ceiling gives at the lightest mass the plan reaches, so the user's limit binds when it is lower.

**Why.** The 2026-11-30 11:27 catch had one engine, about 2.4 g, under a soft 3 g limit. Its plan ran the throttle floor through the flip and 100 % for the last 50 m. The ship lagged about 0.5 s and arrived at 25 m at 40 m/s. A first version with $\tau$ = 0.5 s ($r$ = 0.16) still lit low at 12:01; $\tau$ became 1.5 s the same day. Held at $1 - r$ after ignition too, the 12:15 and 12:17 catches never passed about 0.77 throttle and reached the rails at 8 m/s; hence `LitShare`.

### Turning authority

A catch's plan may use at most **0.6** of the craft's turning torque (`CatchTurnAuthority.TorqueShare`): the gimbal cone in torque, the gimbals' roll, the RCS and the fins. A landing's is 0.8. The attitude feedback has the rest.

- **The gimbal's slew limit is always on** for a catch, so the plan slews at the same 0.6 of the hardware's rate.
- **There is no turn-rate cap of its own.** The rate limit stays `SixDofRateMaxDegS`, as for a landing. A 15°/s cap was tried the same day and removed.
- A smaller torque means a longer flip, which lights earlier. The ignition search finds that ignition.

**Why.** In the 12:15 and 12:17 catches the plans flipped at 20 to 23°/s on the gimbal's whole floor-thrust authority, and the flown flip lagged its plan by up to 16°.

## The landing burn: the catch corridor

The touchdown plan carries extra rows for a catch (`Guidance/Scvx/SixDof/CatchCorridor.cs`; rows in `Scvx6DofSubproblemScs.cs:1320-1423`). All are soft, with L1 slacks.

### The funnel

The centre of mass stays within $F(\eta)$ of the catch vertical, from node 1:

$$
\lVert \mathbf r_{xy} - \mathbf r_{f,xy}\rVert \le F(\eta), \qquad
F(\eta) = r_0 + s_0\,\eta + c\,\max(0, \eta - 40)^2 \quad (\eta \le 300\ \text{m}),
$$

then straight on at its slope above 300 m (`CatchCorridor.cs:55-94`). $\eta$ is the pins' height over the catch point. The file declares $r_0 = 2$ m, $s_0 = 0.02$, a neck at 40 m and 90 m of radius at 300 m (`AfcCatchPoints.toml:35-39`); $c$ is what reaches that.

- Each row is the wall's tangent at the reference height: conservative, and exact at the reference.
- Price: $10^5$ per 250 m, **400 per metre per node**, the same as a metre of terminal miss across (`CatchCorridor.cs:23-27`).
- A craft handed over outside it gets the entry allowance $e_0\big((1-s)^2 + s(1-s)^4\big)$, as the glide slope does.

**The capture shrink, as flown** (`CatchCorridor.CaptureChecked`). Where the hull meets the arms, the funnel was narrowed to fit the tower's capture box:

- the band height, where the tail reaches the arms' band top, is about $\eta_\text{band} \approx 37$ m;
- the limit there is $\min(3, 5) - \lvert f\rvert\sin\theta_\text{tilt} - 0.75 = 2.25$ m with no upright window;
- $r_0$ and $s_0$ are scaled by $k = 2.25 / F(\eta_\text{band})$, so that $F(\eta_\text{band}) = 2.25$ m.

Flown, that was about **1.64 m at the catch point and 2.25 m at the band**. The standby's ×0.8 gave about 1.3 and 1.8 m. Above the neck the funnel opens quickly: roughly 8 m at $\eta = 100$ m and 37 m at 200 m (from the formula, not measured).

**Since 2026-11-29 the capture shrink is no longer applied.** `CatchCorridorBuilder.Build` uses the funnel as the file declares it, and `CaptureChecked` is kept only as a measure. The test fixture's file has a **0.8 m** funnel at the catch point (the wave-off gate), with the same slope and flare, about 1.54 m where the hull meets the arms.

### Keep-out boxes

Boxes from the catch file: the tower lattice and crown (5 m margin), the carriage, QD arm and launch mount (3 m), the arms and their roots (1 m), with the arms posed at their standoff: 8.6 m as flown, a 12 m pad face (20.2° display) in the test fixture's file.

**Strict boxes at four hull points (since 2026-11-29).** Each box is kept out at four points along the hull's axis: the **engine base**, the **centre of mass**, the **tank top** (taken halfway from the centre of mass to the nose, since the hull measurement has no tank of its own) and the **nose** (`CatchCorridorBuilder.HullAxisPoints`, `HullPointBoxes`).

- Each point's box grows on its sideways faces by **the hull's own reach at that point plus 1 m** (`HullClearanceM`), and on its top and bottom by 1 m plus that reach's rise at the tilt. A point's reach is the farthest reach of the colliders spanning it to within 1 m along the axis (`CatchCorridorBuilder.PointRadii`, `CatchHull.PointRadiiM`). A point that no collider spans takes the craft's overall radius.
- **There is no cap.** Each point's offset is taken at the reference attitude, so the row is exact at the reference.
- **Fallback:** a box whose hull points would close the catch's vertical (the centre of mass on the vertical, upright, from the plan's end to 300 m above it, puts a point inside the box) keeps the old centre-of-mass-only, capped growth below, and the log says so ("NOT KEPT OUT AT THE HULL POINTS … KEPT THE COM-ONLY GROWTH").
- A plan with any hull point inside a box is refused by the warm gate and by the ignition search.

**Air to stay out of, `[[approachKeepOut]]` (since 2026-12-11).** A box with a `[[keepOut]]`'s keys that is not structure: the block over the tower's top ("tower hat"), which has the ship flip further out and come back in under it.

- It is kept out at the same four hull points, and may be turned to any lean. Its catch-side face can so lean out over the catch.
- The fallback check above looks at the last **40 m** over the plan's end (`ApproachCheckAboveM`), not 300 m: higher up the box may close the catch's vertical.
- A wave-off does not count it (`CatchApproachRules.Structure`). Counted, a late wave-off would climb over it.
- An AFC from before it skips the table.

**Why.** As flown the box kept out the centre of mass alone, so a hull 9 m across and 50 m tall could pass through the tower. A first version grew every point by the craft's farthest reach anywhere, its bounds' corner diagonal with the flaps included (7.1 to 7.5 m), which grew the tower 8.1 to 8.5 m at the engine base. The warm re-solves of the 2026-11-30 12:38 to 16:07 catches were refused through the flip with the engine base 0.06 to 3.5 m inside that box.

**As flown (now the fallback):**

- One face per interval, the one the reference clears best, held for both of the interval's nodes (`CatchCorridor.cs:195-218`).
- Price: $3\times 10^4$ per 250 m, **120 per metre**, under the funnel's. At $10^5$ the solver called the problem unbounded.
- **Grown by the craft:** sideways faces by $R + L_\text{max}\sin(\min(\theta + \beta, 90^\circ)) + $ margin, with $\theta$ the upright window's tilt, or the 120° tilt limit when there is none: on this tower the full $R + L_\text{max} + $ margin, about 36 m. The late tilt price is a soft window and does not shrink this growth (`CatchCorridor.cs:460`). Top and bottom faces by the hull's vertical reach at any tilt up to 120° (`CatchCorridor.cs:346-384`).
- **Capped** where they face the catch vertical: cut back to stay $F(\eta_\text{top}) + 0.25$ m from the axis (`:438-469`). For the arm boxes that is $2.25 + 0.25$, which leaves **a ±2.5 m slot for the centre of mass across the arms** ("THE GAP FOR THE COM IS 2.5 m"), 1.5 m on standby.

Inside the slot the funnel is the tighter wall, so **wider arms change nothing in the plan**: the gap measured 2.51 m for 8.6, 10.5 and 12 m arms. What wider arms buy is room: an 8.6 m pad face leaves a 4.5 m hull 1.85 m beyond the 2.25 m wall, and hull clearance to the arm boxes on the day's hand-overs was 0.12 m.

### Mass floor

The last node's mass must be at least the dry mass plus 1 % of the propellant (`CatchApproach.cs:179`), priced $10^5$ per 25 t, 4000 per tonne, about 10 m of miss. With the floor in place, mass virtual control is priced on 0.5 % of the mass, so the plan cannot meet the floor with propellant that does not exist (`Scvx6DofConfig.cs:516`).

### Families that are off

- **Upright window:** not written to the tower's file (`tools/Bundle/StarbaseCatchCorridor.cs:44`). A hard 3° window with a 0.5 m funnel made late plans carry phantom velocity and slide the ship at the tower.
- **The late tilt price (since 2026-11-29)** takes its place (`CatchAimRules.WithLateTilt`). A catch whose file declares no upright window pays $10^4$ per unit of the half-angle sine per node (about 87 per degree per node) for leaning more than **1°** with its centre of mass under **30 m** above the plan's end, the allowance opening over 20 m above that. It is soft: it does not shrink the boxes' growth, the standby does not tighten it, and the hand-over's margin reading leaves it out (`CatchCorridorSpec.UprightSoft`). A file that declares its own upright window keeps it.
- **Speed envelope:** `approachDecelMs2 = 0`.
- **Overfly:** off with the [open side](#the-towers-side-whatever-the-approach-2026-12-11), and 0 in the tower's file. At 150 m it doubled the burn and ran the tank dry.

## The landing burn: limits every landing has

These are not catch rules, but they shape the end of a catch.

**Descent floor.** Speed down at each node from 1 is at least $\min(0.5, \max(0.3, 0.5h))$ m/s, with $h$ the centre of mass's height over the plan end (`Scvx6DofConfig.cs:607-631`, `Ksa6DofSetup.cs:897-899`). Priced 100 per m/s per node.
The plan may never hover. With a floor thrust-to-weight near 1, a plan held off its end becomes a crawl at exactly 0.5 m/s. At 13:36 this ran 9.4 s from pins 4 m to 0.4 m, at 0.40 to 0.41 throttle, 2.3 to 2.5 m off the axis by AFC's reckoning (2.5 to 2.8 m by the tower's). **That crawl was plan-flown.**

**Glide funnel.** The plain 10° glide cone, plus a progressive funnel of 20° at one craft length (51 m for the Starship), 30° at 300 m and 60° at 1000 m. The narrowing beyond the plain cone costs only 10 per 250 m, so it shapes the plan and is not a wall. Its 20° allows 1.46 m off at 4 m, which is why the logged `glideViolM` rose at 13:36. It did not hold the ship up.

**Last-seconds smoothing.** Over the last 3 s, ramped in, tilt costs 30 per deg²·s and pitch and yaw rate 7.5 per (deg/s)²·s.

### The final braking cap (catch only, as flown)

As flown, thrust acceleration was at most $g + 5$ m/s² on the last nodes covering **4 s of burn** (at least 2 nodes), and never below 1.05 times the floor's acceleration (`CatchAimRules.cs:29-41`, `Ksa6DofSetup.cs:851`). Its slack was priced $10^4$. **Since 2026-11-29 it is no longer flown.** A catch's touchdown plan has no braking limit of its own, as a ground landing has none. The constants are kept for the offline checks (`CatchAimRules.FinalDecelMs2`, `FinalWindowS`).

It forbade the fuel-optimal hard final brake: at most about 20 m/s could come off in the last 4 s, so the plan arrived slower and stretched its end. Offline it was **the largest single lever** on the end of the approach:

| | Cap on (as flown) | Cap off |
| --- | --- | --- |
| pins off the axis at pins 10 / 5 m | 1.4 / 1.5 m | 0.3 / 0.4 m |
| pins 30 m → 1 m | 5.1 s | 2.6 s |
| propellant | — | 0.9 t less |
| hold-and-creep (30 kN·m roll) | 4.7 s | 0 |
| sink at pins 10 / 5 m | 10.2 / 3.4 m/s | 13.2 / 7.8 m/s |

## What the plan cannot correct by itself

- **The defect gate** accepts up to **0.5 m/s of velocity defect per interval** within the first second (`Guidance/Adapters/Scvx/SixDof/Ksa6DofGuidance.cs:546`). On a 0.1 to 0.2 s interval that is 2.5 to 5 m/s² of acceleration no force makes.
- **No sideways feedback.** The tracker between re-solves corrects axial thrust only: "Sideways errors are the re-solves' to correct" (`Guidance/Adapters/Scvx/SixDof/Tracker6Dof.cs:9-14`).
- Each re-solve starts from the measured state, so a plan that leans on a free sideways push never shows a tracking error. At 15:01 every accepted re-solve had 0.09 to 0.22 m/s defects in the same sideways direction at nodes 0 to 2, and the ship drifted from 2.5 to 6.7 m off the axis. Details on [The last metres](contact.md#the-defect-gate-and-the-lost-catch).
- **Still so on `main`.** The gate still accepts 0.5 m/s per interval (`Ksa6DofGuidance.VelocityDefectMs`), and **no terminal defect gate has been built**. Since 2026-11-29 the ignition search refuses a candidate whose integrated phantom velocity exceeds the catcher's end speed, but only for the plans it searches, before ignition. After the plan, the [arms' gate](contact.md#the-arms-gate-on-every-post-plan-cut) keeps a post-plan rule from cutting the engine with the pins off the axis.

## Since 2026-11-29: status

!!! info "Since 2026-11-29: what changed after the flights"
    The design of the 2026-11-29 afternoon (offline experiment c2) and the work after it are on `main`. "As flown" is the code of the 2026-11-29 flights.

    | Area | As flown on 2026-11-29 | Now on `main` |
    | --- | --- | --- |
    | Hand-over | the 25 s floor and the swing test (the guard, written after 15:11) | the [committed ignition](#committed-ignition): a search has found the ignition, or with `AFC_X_FFI=0` a fitted, steady drift |
    | Ignition | warm re-solves under NO LATER IGNITION, the probe after the hand-over | the [ignition search](#the-ignition-search): the latest physical ignition, locked both ways, its plan put in every time; the probe only with `AFC_X_FFI=0`, on the standby |
    | Coast model | a copy without the learnt bias | the burn's gravity, bias, inertia and arm (`CoastFollowsDyn`) |
    | Nozzle at ignition | trim only | the ignition node's deflection in the last 3 s of coast |
    | Thrust | the plan could use all of it | a [reserve](#the-thrust-reserve): $1 - r$ before ignition ($\tau$ = 1.5 s, $r$ 0.10 to 0.45), 0.90 once lit |
    | Torque | 0.8 of it | 0.6, the gimbal slew limit always on, no turn-rate cap of its own |
    | Funnel | 2 m, shrunk to about 1.64 m at the catch point and 2.25 m at the band | as the file declares it, no capture shrink; the test fixture's is 0.8 m |
    | Keep-outs | grown for the CoM, capped; slot 2.5 m; hull clearance to the arm boxes 0.12 m | [four hull points](#keep-out-boxes), each grown by its own reach + 1 m, no cap; the old growth only as a fallback |
    | Arm boxes | posed at 8.6 m | posed at 20.2° (display), the pad face 12 m (test fixture) |
    | Late tilt | none | a soft L1 price over 1° with the CoM under 30 m above the end (`WithLateTilt`) |
    | Final braking cap | $g + 5$ m/s² over 4 s | not flown |
    | BELLYFLOP AIM SHORT | 0 m | 50 m, on the tower's side for a catch that declares its open side |
    | Defect gate | 0.5 m/s per interval | unchanged; no terminal defect gate built |
    | Cradled | — | on the tower's first Cradled report the plan's end latches to where the fitting is (`CatchAimRules.FittingAt`); see [The last metres](contact.md#since-2026-11-29) |
    | After the plan | no sideways gate on any cut | the arms' gate on every post-plan cut; see [The last metres](contact.md#since-2026-11-29) |

    **Offline, the 2026-11-29 afternoon design (c2) against the flown settings,** on the four 13:20 to 13:36 hand-overs: flip complete at 125/124 m (114/119), pins 30 m → 1 m in 2.5 s (5.1), 5.24 t of propellant (6.32), pins 0.3 m off at pins 5 m, no hold-and-creep, every plan ended within 0.07 m sinking 0.13 to 0.37 m/s. Arrival is faster: 13.3 m/s at pins 10 m and 8.1 m/s at pins 5 m, which the arms' time-to-go schedule must meet. Re-solves averaged 71 ms (max 339 ms).

    **Offline, the ignition search with the coast fix,** closed loop on the three 2026-11-29 catch tracks against a truth with the learnt bias at 0 and ±0.3 m/s²: 9 of 9 arrived at 1.4 to 2.8 m/s, 0.4 to 1.8 m off, lit at 205 to 215 m on 11.3 to 13.3 s burns, against 0 of 3 for the old rules. These numbers predate the thrust reserve and the hull-point keep-outs. The changelog has the harness runs.

    **Still open:** the hard end heading's creep, bellyflop's late yaw and range manoeuvre, the flip lighting on the tower side, and a terminal defect gate.

## Code map

| File (AFC, `Features/`) | Role here |
| --- | --- |
| `Guidance/Scvx/Bellyflop/BellyflopConfig.cs`, `BellyflopPlanner.cs` | bellyflop's prices, limits and the yaw reference |
| `Guidance/Modes/Bellyflop.cs` | the standby, the hand-over and its committed ignition, the no-plan backstop |
| `Guidance/Modes/CatchApproach.cs` | bellyflop's aim (BELLYFLOP AIM SHORT on the tower's side) and nose, the catch yaw reference, the corridor's set-up, the wave-off and its budget |
| `LandingSites/CatchAimRules.cs` | zero/zero end, twist price, the late tilt price, the braking cap (not flown), nose heading and yaw reference maths |
| `LandingSites/CatchApproachRules.cs` | the hand-over rules, the committed ignition (`CatchIgnitionCommit`), the aim offset, the no-plan backstop |
| `LandingSites/IgnitionSearchRules.cs` | the ignition search's cadence, budget, earliest candidate, answer and commitment |
| `Guidance/Modes/CatchIgnitionSearch.cs` | the ignition search's dispatch, worker, lock and log |
| `Guidance/Scvx/SixDof/IgnitionSearch.cs` | the search's steps and its judge of a physical plan |
| `Guidance/Modes/CatchProbe.cs` | the catch probe and the ignition hold (only with `AFC_X_FFI=0`) |
| `Guidance/Modes/CatchAim.cs` | the end heading and the aim's life |
| `Guidance/Scvx/SixDof/CatchCorridor.cs` | funnel, capture shrink (a measure only), the hull-point keep-outs and the old growth and cap, mass floor |
| `Guidance/Scvx/SixDof/CatchThrustReserve.cs`, `CatchTurnAuthority.cs` | the thrust reserve and the torque share |
| `Guidance/Scvx/SixDof/Scvx6DofSolver.cs` | the coast following the burn's model (`CoastFollowsDyn`) |
| `Guidance/Scvx/SixDof/Scvx6DofSubproblemScs.cs`, `Scvx6DofConfig.cs` | the rows and prices, twist measure, descent floor, ground floor |
| `Guidance/Adapters/Scvx/SixDof/Ksa6DofSetup.cs` | builds a catch's problem: the reserve, the torque share, no NO LATER IGNITION with the search |
| `Guidance/Adapters/Scvx/SixDof/Ksa6DofGuidance.cs` | the searched ignition's lock, the plan put in, the nozzle at ignition |
