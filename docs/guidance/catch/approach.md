# Catch approach

This page follows a catch from the bellyflop glide down to the end of the touchdown plan.
Everything on it is **plan-flown**: by bellyflop's planner, then by the SCvx touchdown plan. The one exception is the [no-plan backstop](#no-plan-at-all): a hand-over it forces while the cold solve has not yet produced a plan is flown by bellyflop's last attitude and engine command, or by the no-plan law, until the first plan arrives (`Guidance/Modes/SixDof.cs`, `FlyLastPlanWhileConverging`). That stretch is rule-flown.
What happens after the plan's end is on [The last metres](contact.md).
The general touchdown problem is on [Touchdown guidance (6-DOF)](../scvx/touchdown.md). This page covers what a catch adds to it.

!!! warning "Branch code, 2026-11-29"
    AFC `feature/tower-catch`, uncommitted on e8a10520. Code citations are relative to `AdvancedFlightComputer/Features/` in that working tree. The bellyflop catch yaw reference, the twist price and the hand-over guard are all uncommitted.
    **Baseline: the working tree before round two**, as flown on 2026-11-29 (the hand-over guard was written after the last flights and is unflown). Round two is being built into the working tree now. Sections marked **Round two** say what is already in the tree (unflown, values may change) and what is only planned.

The catch file used throughout is the one KSAStarship's Bundle wrote for its tower for the day's flights (`mod/AfcCatchPoints.toml`): **funnel radius 2 m, a capture box 3 m along and 5 m across, arm keep-out boxes posed at the arms' 8.6 m standoff, no upright window, no speed envelope, overfly 0**. Round two's file, now in KSAStarship's working tree, has a 3 m funnel, no capture box, and the arm boxes posed at 16.63° (display), the pad face 12 m from the axis.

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

The hard heading matters. With little roll authority the plan stretches its burn to roll the pins onto the line, because time costs it almost nothing: a tonne of propellant is priced about like 2.5 cm of miss. Offline, ending at the present heading instead (a diagnostic only) cut a 6.3 s hold-and-creep to 0.4 s. Round two does not change this.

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

For a catch, bellyflop aims straight down the catch point's vertical. The tower's file has overfly 0 and BELLYFLOP AIM SHORT defaults to 0 m (`CatchApproachRules.cs:59-62`, `Guidance/Modes/VehicleAutopilotState.cs:1916`). The plan ends at the site's height, the catch point. The overfly's flip-bearing turn only runs with an overfly above 0, so it is idle (`CatchApproach.cs:228-235`).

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

(`CatchAimRules.BellyflopYawRef`, `CatchAimRules.cs:113-118`). It is passed in as `BellyflopConfig.YawRefDeg` (`Guidance/Modes/Bellyflop.cs:157`, `:200`).

**What it changes in the planner** (`BellyflopPlanner.cs`, working-tree diff):

- Every yaw price is on $\psi - \psi_\text{ref}$ instead of $\psi$: the L1 rows become $y_k \ge \lvert\psi_k - \psi_\text{ref}\rvert$, the quadratic adds the linear term $-2\,w_q\,\psi_\text{ref}\,\psi$, and LEVEL BY THE END levels the yaw to the reference.
- A cold start eases the yaw from where it is toward the reference at the yaw rate, not toward 0.
- The yaw *limit* is unchanged, ±90° off the bearing. The reference is clamped inside it.
- With no aimed catch, or no catch line, the reference is 0 and bellyflop is exactly what it was.

**When it freezes.** The nose heading follows the bearing until bellyflop takes the craft, then it is kept (`CatchAim.BellyflopNose`; `CatchApproach.cs:272-277`). The log says once: "Bellyflop: the catch's line is held from here…".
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
| Ignition | the plan's ignition − 5 s (THREE-DOF TAKEOVER BEFORE IGNITION) | `VehicleAutopilotState.cs:1162` |
| Impact backstop | bellyflop's ground − 12 s (THREE-DOF TAKEOVER BEFORE IMPACT) | `VehicleAutopilotState.cs:1165` |
| Turn-away | 1 s before the standby plan is 15° off the attitude flown now | `SixDofStandby.cs:54-61` |
| Corridor margin (catch) | the corridor's normalised excess ≥ 0.5 on two plans in a row, and 0.25 above the least seen; no earlier than ignition − 10 s | `CatchApproachRules.cs:79`, `:468` |

- **The turn-away** exists because the standby's plans start turning the craft for the flip early, on the air and the flaps, with the Starship's whole-sphere aero. Handed over too late, the flying plan would ask for an attitude bellyflop never flew.
- **The margin rule reads geometry only,** never the mass floor (`CatchApproachRules.MarginReading`). It fires no earlier than 10 s before ignition. Handed over 23 to 27 s before ignition on swinging plans, ships planned 32 to 34 s burns and ran dry (2026-11-29 night).

### The hand-over guard (new, catch only)

On 15:01, 15:09 and 15:11 bellyflop handed the Starship over at 1.56 to 1.79 km, 33 to 37 s before its ground, on standby plans whose burns had grown to 43 to 63 s. The probe then found plans lit 25 to 29 s later, which left touchdown guidance a 26 to 30 s coast from 1.5 to 1.7 km (15:01, see [the probe](#the-catch-probe)). Every good catch that day had been handed over **12 to 21 s** before bellyflop's ground, at 517 to 981 m, on 12 to 18 s burns.

The guard (`CatchApproachRules.cs:81-130`, `Bellyflop.cs:481-506`):

- **Not too early.** The plan's own rules, ignition and turn-away, come no earlier than **25 s** before bellyflop's ground (`CatchPlanHandoverEarliestS`). At the Starship's fall of roughly 50 m/s that is roughly 1.2 km (an estimate, not a measured figure).
- **Not on a swung plan.** A plan has **swung** when its ignition is more than **3 s** from that of the plan published at least **1 s** before it, or when there is no plan that old (`CatchIgnitionAgreeS`, `CatchIgnitionLookbackS`, class `CatchIgnitionSwing`). Settled plans move their ignition about a second a second or less. 15:01's handed-over plan lit 18.6 s earlier than the one a second before.
- A swung plan's ignition rule waits until **4 s before ignition** instead of 5 (`CatchSwungHandoverLeadS`). Not later: the probe needs 3 s of coast, and is dispatched a step or two after the hand-over. The turn-away rule is not held by a swing.
- **Backstops are not held.** The corridor margin and bellyflop's ground − 12 s still hand over whatever the guard says.
- **No whole-plan defect bar.** Plans handed over on good catches were 1.02 to 5.31 times the defect gate over the whole plan. Those far-tail defects are what the probe replaces. A bar would have held them past their ignition.
- While the guard holds a hand-over its plain rules would have made, the log says why, at most once a second: "CATCH HAND-OVER HELD AT … m: … held by ITS IGNITION SWUNG … / … s FROM BELLYFLOP'S GROUND (EARLIEST 25 s); bellyflop flies on".

### No plan at all

If the standby has had no usable plan for 3 s, a backstop acts (`CatchApproachRules.NoPlanBackstop`, `:190-219`):

- from bellyflop's ground − 20 s, it **waves the catch off** ("NO TOUCHDOWN PLAN"), unless the cold solve's gate is still falling or near, and the standby restarts for a ground landing off the structure;
- from bellyflop's ground − 12 s, with a standby running, it **forces the hand-over** and touchdown guidance flies on with its cold solve.

Before this, standbys that never published flew the ship belly first into the tower at 41 m/s. The wave-off path after a long hold has not been flown.

## The catch probe

**Why.** A catch's corridor admits two physical plan families:

1. lit high, burning about 23 s at the 40 to 46 % floor. This ran the 8.3 t header tank dry 34 to 78 m above the catch;
2. lit lower and braking harder: lit at 335 to 451 m, 12.7 to 17 s burns, 2.2 to 3.5 t over the mass floor.

Warm re-solves slide to the first. The probe picks the second (`Guidance/Modes/CatchProbe.cs:12-23`).

**What it does.** Once touchdown guidance flies a catch in its coast, with at least 3 s to ignition, one re-solve is replaced by cold solves seeded with **8, 10 and 12 s** burns, each with the coast that falls to it at the present sink with the flip held (`CatchProbe.cs:27-62`). Its wall-clock budget is 0.6 of the coast left, less the 1 s ignition lock. While it runs the craft flies the plan it has, with no re-solves.

A probe plan is kept only if all three hold (`CatchProbe.cs:113-155`):

- it is physical over every interval: whole-plan defect ≤ 1 (`Ksa6DofGuidance.cs:1277`);
- it is inside the flown corridor;
- it ends heavier than the plan flown, or the plan flown is itself not physical.

The kept plan is then anchored with **NO LATER TOUCHDOWN 0.5 s** until the engine lights (`CatchProbe.cs:45-50`), so the warm re-solves cannot slide back. NO LATER IGNITION (0.2 s) is on every coast plan anyway (`Ksa6DofSetup.cs:895-896`).

**Weakness.** It judges propellant and the corridor, not the coast's sideways path. It was designed for hand-overs near 700 m with about 5 s of coast. At 15:01 it left a 30 s coast from 1686 m. The coast plans swung 224 m west, past the tower side (tilt 74° → 119° → 63°), and the ship lit 63 to 68 m west of the catch. That swing was inside the funnel, whose radius at that height (pins about 840 to 870 m over the catch point) is about 440 to 460 m (an estimate from the funnel formula below).

## Coast and flip about the pin axis

The coast is planned with the whole-sphere body aero and the flaps (`Ksa6DofSetup.cs`), with:

- a coast turn price: turning at 0.05 rad/s for the whole coast costs as much as 1 m/s of burn (`Ksa6DofSetup.cs:460-461`);
- the turn-rate limit 40°/s, **with roll excluded on coast plans** (`RateLimitIncludesRoll = !coastPlan`, `Ksa6DofSetup.cs:839`);
- NO LATER IGNITION 0.2 s.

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

**Round two, in the working tree:** the shrink is no longer applied; `Build` uses the funnel as the file declares it, and `CaptureChecked` is kept only as a measure (`CatchCorridor.cs:410`). With the new file's 3 m funnel the plan has 3 m at the catch point.

### Keep-out boxes

Boxes from the catch file: the tower lattice and crown (5 m margin), the carriage, QD arm and launch mount (3 m), the arms and their roots (1 m), with the arms posed at their standoff: 8.6 m as flown, 12 m in round two's file.

- One face per interval, the one the reference clears best, held for both of the interval's nodes (`CatchCorridor.cs:195-218`).
- Price: $3\times 10^4$ per 250 m, **120 per metre**, under the funnel's. At $10^5$ the solver called the problem unbounded.
- **Grown by the craft:** sideways faces by $R + L_\text{max}\sin(\min(\theta + \beta, 90^\circ)) + $ margin, with $\theta$ the upright window's tilt, or the 120° tilt limit when there is none: on this tower the full $R + L_\text{max} + $ margin, about 36 m. Round two's late tilt price is a soft window and does not shrink this growth (`CatchCorridor.cs:460`). Top and bottom faces by the hull's vertical reach at any tilt up to 120° (`CatchCorridor.cs:346-384`).
- **Capped** where they face the catch vertical: cut back to stay $F(\eta_\text{top}) + 0.25$ m from the axis (`:438-469`). For the arm boxes that is $2.25 + 0.25$, which leaves **a ±2.5 m slot for the centre of mass across the arms** ("THE GAP FOR THE COM IS 2.5 m"), 1.5 m on standby.

Inside the slot the funnel is the tighter wall, so **wider arms change nothing in the plan**: the gap measured 2.51 m for 8.6, 10.5 and 12 m arms. What wider arms buy is room: an 8.6 m pad face leaves a 4.5 m hull 1.85 m beyond the 2.25 m wall, and hull clearance to the arm boxes on the day's hand-overs was 0.12 m.

### Mass floor

The last node's mass must be at least the dry mass plus 1 % of the propellant (`CatchApproach.cs:179`), priced $10^5$ per 25 t, 4000 per tonne, about 10 m of miss. With the floor in place, mass virtual control is priced on 0.5 % of the mass, so the plan cannot meet the floor with propellant that does not exist (`Scvx6DofConfig.cs:516`).

### Families that are off

- **Upright window:** not written to the tower's file (`tools/Bundle/StarbaseCatchCorridor.cs:44`). A hard 3° window with a 0.5 m funnel made late plans carry phantom velocity and slide the ship at the tower. Round two adds AFC's own soft late tilt price in its place ([Round two](#round-two)).
- **Speed envelope:** `approachDecelMs2 = 0`.
- **Overfly:** 0. At 150 m it doubled the burn and ran the tank dry.

## The landing burn: limits every landing has

These are not catch rules, but they shape the end of a catch.

**Descent floor.** Speed down at each node from 1 is at least $\min(0.5, \max(0.3, 0.5h))$ m/s, with $h$ the centre of mass's height over the plan end (`Scvx6DofConfig.cs:607-631`, `Ksa6DofSetup.cs:897-899`). Priced 100 per m/s per node.
The plan may never hover. With a floor thrust-to-weight near 1, a plan held off its end becomes a crawl at exactly 0.5 m/s. At 13:36 this ran 9.4 s from pins 4 m to 0.4 m, at 0.40 to 0.41 throttle, 2.3 to 2.5 m off the axis by AFC's reckoning (2.5 to 2.8 m by the tower's). **That crawl was plan-flown.**

**Glide funnel.** The plain 10° glide cone, plus a progressive funnel of 20° at one craft length (51 m for the Starship), 30° at 300 m and 60° at 1000 m. The narrowing beyond the plain cone costs only 10 per 250 m, so it shapes the plan and is not a wall. Its 20° allows 1.46 m off at 4 m, which is why the logged `glideViolM` rose at 13:36. It did not hold the ship up.

**Last-seconds smoothing.** Over the last 3 s, ramped in, tilt costs 30 per deg²·s and pitch and yaw rate 7.5 per (deg/s)²·s.

### The final braking cap (catch only, as flown)

As flown, thrust acceleration was at most $g + 5$ m/s² on the last nodes covering **4 s of burn** (at least 2 nodes), and never below 1.05 times the floor's acceleration (`CatchAimRules.cs:29-41`, `Ksa6DofSetup.cs:851`). Its slack was priced $10^4$. **Round two, in the working tree: it is no longer flown.** A catch's touchdown plan has no braking limit of its own, as a ground landing has none; the constants are kept for the offline checks, and the wiring is gone from `CatchAim.cs` and `SixDof.cs`.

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

## Round two

!!! info "Round two: mostly in the working tree, not flown (design: offline experiment c2)"
    | Area | As flown on 2026-11-29 | Round two | Status |
    | --- | --- | --- | --- |
    | Funnel | 2 m, shrunk to about 1.64 m at the catch point and 2.25 m at the band | **3 m, capture shrink dropped** | in the tree (`CatchCorridor.cs`, KSAStarship `mod/AfcCatchPoints.toml`) |
    | Arm boxes | posed at 8.6 m; slot 2.5 m; hull clearance 0.12 m | posed at **12 m** (16.63° display); same slot; clearance 2.46 m (1.04 m at 10.5 m) | in the tree (the catch file) |
    | Late tilt | none | **soft L1 price above 1°**, with the centre of mass under 30 m over the end, opening over 20 m above that, weight $10^4$ (about 87 per degree per node) (`CatchAimRules.cs:51-66`) | in the tree |
    | Final braking cap | $g + 5$ over 4 s | **off**, as a ground landing (`CatchAimRules.cs:29-35`) | in the tree |
    | Cradled | — | on the tower's first Cradled report AFC latches its centre of mass's $x, y$ (`CatchAim.cs:345-358`) and moves the plan end there (`Ksa6DofGuidance.TargetHorizontal`); see [The last metres](contact.md#round-two) | in the tree |
    | Defect gate | 0.5 m/s per interval | a **terminal gate** that refuses sideways defects all in one direction | planned, not in the tree (`VelocityDefectMs` is still 0.5) |

    Offline on the four 13:20 to 13:36 hand-overs, c2 against the flown settings: flip complete at 125/124 m (114/119), pins 30 m → 1 m in 2.5 s (5.1), 5.24 t of propellant (6.32), pins 0.3 m off at pins 5 m, no hold-and-creep, every plan ended within 0.07 m sinking 0.13 to 0.37 m/s. Arrival is faster: 13.3 m/s at pins 10 m and 8.1 m/s at pins 5 m, which the arms' time-to-go schedule must meet. Re-solves averaged 71 ms (max 339 ms).

    Still open after round two: the hard end heading's creep, the probe's long-coast swing, bellyflop's late yaw and range manoeuvre, and the flip lighting on the tower side.

## Code map

| File (AFC, `Features/`) | Role here |
| --- | --- |
| `Guidance/Scvx/Bellyflop/BellyflopConfig.cs`, `BellyflopPlanner.cs` | bellyflop's prices, limits and the yaw reference |
| `Guidance/Modes/Bellyflop.cs` | the standby, the hand-over and its guard, the no-plan backstop |
| `Guidance/Modes/CatchApproach.cs` | bellyflop's aim, the catch yaw reference, the corridor's set-up, the wave-off |
| `LandingSites/CatchAimRules.cs` | zero/zero end, twist price, braking cap, nose heading and yaw reference maths |
| `LandingSites/CatchApproachRules.cs` | hand-over rules, the guard, the swing test, the no-plan backstop |
| `Guidance/Modes/CatchProbe.cs` | the catch probe |
| `Guidance/Modes/CatchAim.cs` | the end heading and the aim's life |
| `Guidance/Scvx/SixDof/CatchCorridor.cs` | funnel, capture shrink, keep-out growth and cap, mass floor |
| `Guidance/Scvx/SixDof/Scvx6DofSubproblemScs.cs`, `Scvx6DofConfig.cs` | the rows and prices, twist measure, descent floor, ground floor |
| `Guidance/Adapters/Scvx/SixDof/Ksa6DofSetup.cs` | builds a catch's problem |
