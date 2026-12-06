# The tower

The arms belong to the tower, not to AFC.
KSAStarship's plugin, KSAStarbase, runs a catch state machine for each armed tower. It drives the two arms through its own model of their motors, pushes the ship with sprung strips and padded arms as forces, and reports Held or WaveOff to AFC.
AFC's published plan is only a forecast to it: the tower reads where the ship will be, and never commands the ship.

!!! warning "KSAStarship's side, not re-checked since 2026-11-29"
    AFC's side of the catch is on `main` (PRs #346 and #348). This page is KSAStarship's side and cannot be checked from this repository; it has not been re-checked since 2026-11-29.
    KSAStarship `feature/starbase-catch`, uncommitted on 05d3453, as of 2026-11-29. Citations are relative to `src/KSAStarbase/` unless they start with `mod/` or `tools/`. Numbers marked *(calc)* are worked from the declared values and the governor's logic, not read from a log.
    **Baseline: the tower as flown on 2026-11-29, the working tree before round two** (line numbers are those of that tree). Round two has since replaced the arm schedule in the working tree: there is no TRACK state, the standoff is 12 m and the arms close on time to go. It is unflown and still changing; it is summarised under [Round two](#round-two). Everything else on this page (the drive, the strips, the pads, contact, seating, clamping) carries over unless that section says otherwise.

## Frames and the tower's catch point

- **Tower part frame:** $+X$ up, $Y$ along the arms away from the tower, $Z$ across them, port at $+Z$ (`Core/CatchGeometry.cs:3-8`).
- **Catch target:** the ship's axis at $(Y, Z) = (32, 0)$ (`mod/KSAStarbaseTowers.toml:11-13`). The arm hinges are at $Y = 10.5$, $Z = \pm 0.35$, so the ship's station is **21.5 m along each arm**.
- **Arm angle:** the display angle is 60 + the actuator value, in degrees from the tower's $+Y$, opening positive. The range is **−8° to +60°**.
- **The tower's catch point is 3.0 m below the pins' underside** (`offsetBelowPinsM`, `Core/CatchSpec.cs:157-158`). The tower's $D_z$ is that point's height above the rail top (the datum). A seated ship reads $D_z = -3.0$; pins on the strip tops read $-2.6$. AFC's catch point is the rail top itself. This page gives both where it matters.

## Ready pose

ARM does not arm at once. It first drives every actuator of the `CATCH-READY` preset except the two arms: QD arm 0 and **carriage −13 m** (`mod/KSAStarbaseTowers.toml:174-177`, `Game/CatchController.cs:113-116`). The arms' entries in that preset (−35, display 25°) apply only when the preset is pressed by hand.

- The arm hinges ride the carriage, whose pivot is at $X = 120$. At −13 m the **rail top is 107 m** up the tower frame. AFC's catch point is declared on the carriage, so it rides along.
- The carriage moves at 2 m/s and 2 m/s², so 0 → −13 m takes about 7.5 s *(calc)*. The QD interlock blocks the carriage between −34.5 and −9.5 m unless the QD arm is at most 3, which is why the preset sets it to 0.
- The catch arms once the carriage has stopped on its command, no interlock is in the way, time runs at 1×, and no ship is held (`Game/CatchController.cs:494-509`). The carriage is not driven after that.
- The arms are then wherever they were left, often fully open at 60°. Reaching the 8.6 m standoff takes about **6.0 s** *(calc)*.

## The arms' drive

### The plant

Each arm is a rigid body on a hinge with a lagged motor (`Core/ArmPlant.cs:3-11`, `:57-78`):

$$
J\dot\omega = \tau_a - b\,\omega,\qquad \dot\theta = \omega,\qquad \dot\tau_a = \frac{\tau_\text{lim} - \tau_a}{T_a}
$$

| Symbol | Value | Meaning |
| --- | --- | --- |
| $J$ | $7.5\times 10^7$ kg m² | inertia about the hinge |
| $\tau_\text{max}$ | $3.18\times 10^7$ N m | torque limit |
| $b$ | $2\times 10^6$ N m s/rad | viscous loss |
| $T_a$ | 0.05 s | torque lag |
| $\omega_\text{max}$ | 12°/s | catch speed limit (`catchRate`) |

Braking always has the full $\pm\tau_\text{max}$. Motoring torque tapers from full at 6°/s to zero at 12°/s. The stops are inelastic. Peak acceleration is $\tau_\text{max}/J = 24.3$°/s².

The plant is integrated at **240 Hz** (up to 60 substeps a frame), and each arm is posed half a frame ahead, $\theta + \omega\,dt/2$ (`CatchCore.cs:95-102`, `:1347-1370`, `:1453-1468`). The pose is written straight to the actuator, bypassing the tower's manual 6°/s limiter, so **the catch's own plant is the only dynamics the arms have during a catch**.

### The governor

A reference $(\theta_r, \omega_r, \alpha_r)$ is moved toward the target $\theta^*$, which is clamped between the floor and the open stop (`Core/ArmController.cs:77-117`):

$$
\omega_d = \operatorname{clamp}\Big(\omega^* + \operatorname{sign}(e)\min\big(4\lvert e\rvert,\ \sqrt{2\alpha_p\lvert e\rvert}\big),\ \pm 0.85\,\omega_\text{max}\Big),\qquad \alpha_p = 0.95\times 12\ ^\circ/\text{s}^2 .
$$

- Within 1.43° of the target the gain term rules: a first-order approach with a 0.25 s time constant. Further out the arm runs on its braking curve.
- **Speed limit 10.2°/s, 3.83 m/s at the pads.**
- **The floor is a hard lower limit.** The reference may only approach it on a braking curve, $\omega_d \ge \omega_\text{floor} - \sqrt{2\alpha_p(\theta_r - \theta_\text{floor})}$, and is reset onto it if it crosses. The open stop has the same curve.
- Braking is limited to 12°/s². Motoring to half of what the tapered motor gives less the loss: 12.1°/s² from rest, 3.5°/s² at 10.2°/s *(calc)*. So the reference stays within what the plant can follow.

### Tracking and the floor guard

$$
\tau_c = J\alpha_r + b\,\omega_r + K_p(\theta_r - \theta) + K_d(\omega_r - \omega) + I
$$

with $\omega_n = 4$ rad/s and $\zeta = 0.8$: $K_p = 1.2\times 10^9$ N m/rad, $K_d = 4.78\times 10^8$, $K_i = 6\times 10^8$. The integrator is capped at $0.3\,\tau_\text{max}$ and frozen while saturated (`ArmController.cs:120-149`).

A last-resort **floor guard** commands full opening torque if the arm could not stop within 1 cm (at the pad) past the floor, allowing for the torque lag's run-on plus $v^2/(2 \cdot 0.8\,\tau_\text{max}/J)$. Its use is counted and shown as the Guard flag.

### Travel times

From rest, upright centred hull, governor only *(calc)*. `TimeToFloor` and `TimeToPose` simulate this governor in 0.01 s steps, and the tower uses them for its time budget and hold-open.

| Move | Time |
| --- | --- |
| 8.6 m standoff → floor | 1.89 s (peak 10.1°/s) |
| 10.5 m → floor | 2.39 s |
| 12 m → floor | 2.79 s |
| 8.0 m (flap-clear) → floor | 1.73 s |
| 8.6 m standoff ↔ fully open (60°) | 6.0 s |
| 12 m ↔ fully open (60°) | 5.1 s |

## Arm geometry and reach

Each arm has a rail with its inner face 5.55 m from the hinge line, and one pad: a 0.5 m sphere 21.5 m along the arm and **4 m below the rail top**, its face 5.47 m from the hinge line (`Core/CatchGeometry.cs:43-187`, `mod/KSAStarbaseTowers.toml:191-198`). The pad is the only arm surface meant to meet a hull.

`Target(d, ship)` gives the most closed angle at which neither the pad (at its height) nor the rail line (at the arm's top and bottom) comes nearer than $d$ to the hull axis. $d$ is divided by the cosine of the tilt, so a leaning hull keeps its horizontal clearance. It flags **out of reach** past the −8° stop.

| Display angle | Pad face to an upright centred axis *(calc)* |
| --- | --- |
| −3.38° | 4.55 m: the floor, hull radius 4.5 m + 0.05 m gap |
| 7.43° | 8.6 m: the flown standoff |
| 12.6° | 10.5 m |
| 16.63° | 12 m: round two's standoff |

**Lateral reach:** each arm can close to its floor on an upright hull up to about **1.75 m off the axis across the arms** (1.53 to 1.81 m with ±1 m along). Beyond that one arm is at its −8° stop and cannot reach.

## The state machine (as flown)

```mermaid
stateDiagram-v2
    [*] --> STANDBY
    STANDBY --> ARMED: ARM (after CATCH-READY)
    ARMED --> TRACK: axis in the capture box and the closing line active
    TRACK --> ARMED: climbing over 0.5 m/s above Dz 3 m for 0.5 s
    TRACK --> CLOSE: Dz at most -0.95 m (pins about 2 m)
    CLOSE --> TRACK: Dz over 1 m before CONTACT
    CLOSE --> CLOSE: CONTACT latch (3 readings), Held
    CLOSE --> CLAMP: SEATED (0.2 s)
    CLAMP --> HOLD: clamp force settled 1 s
    HOLD --> RELEASE: RELEASE
    HOLD --> CLAMP: CLAMP pressed, unclamped, no alarm
    RELEASE --> STANDBY: arms backed off, rails unloaded
    ARMED --> ABORT: aborts on, unexpected contact or near outside the capture box 0.3 s
    TRACK --> ABORT: ABORT, ship lost, or aborts on
    CLOSE --> ABORT: before CONTACT
    ABORT --> STANDBY: arms open
```

<!-- viz: tower-catch 680 -->

The model above is a simplified teaching model of the tower logic: a ship sinking onto the sprung strips while the arms close, with the state machine's transitions. It is not the tower's code, and its numbers are the declared defaults.

### STANDBY

The arms are not driven. ARM enters ARMED.

### ARMED: wait at the standoff, do not chase

Each arm's target is the **standoff, 8.6 m**: the 4.5 m hull, its 3 m aft flaps, and 1.1 m (`Core/CatchSpec.cs:67-73`). That is AFC's 1 m keep-out margin on the arm boxes posed here, plus 0.1 m for the boxes' fit.

- The standoff is taken about the tower's target, or about the ship once she is near, blended in by a **centre weight** (`CatchCore.cs:577-581`). It is 0 until the hull's base is within a lead of the arms' band, $2 + \min(50, \lvert v_x\rvert\cdot 3\ \text{s})$ m, and rises to 1 as the base reaches it. It is scaled by uprightness: whole at ≤ 10° of tilt, none at ≥ 20°.
- This is the **no-chase rule**. Earlier the arms followed a bellyflopping hull from 400 m up, through 50° to 86° of travel, and then could not close in time.
- The floor in ARMED is the −8° stop until the hull is alongside the arms' band (datum −8.5 to +1 m), then $R$ + gap about the hull, so an arm can never close onto her.

**Hold-open** (`CatchCore.cs:713-760`): an arm opens beyond its standoff, for a ship inside it and within its length, to keep 8.5 m ($R$ + flap reach + 1 m) off the hull:

- for a hull off the capture box, about the hull once it is alongside, and before that about where its catch point will be when it comes alongside, from as long beforehand as the arm needs to open that far;
- about the measured axis itself for **any** hull once it is alongside the arms' band, in the box or not;
- and before that for a hull leaning 10° to 30° that will not have righted itself by the time she arrives, judged on her filtered tilt rate.

ARMED goes to TRACK when the ship's axis at the datum is in the **capture box** (5 m across, 3 m along) and the closing line is active.

### TRACK: the closing line by height

The target is a pad distance from the hull axis that falls with the tower's $D_z$ (`Core/CatchGeometry.cs:192-214`, `CatchSpec.cs:75-91`):

$$
D = \min(D_\text{standoff},\; R + s(D_z)),\qquad
s = \begin{cases} g + k(D_z - g) & D_z \ge g + b/2\\ g + k\,x^2/(2b) & \text{between, a tangent parabola}\\ g & D_z \le g - b/2\end{cases}
$$

with gap $g = 0.05$ m, blend $b = 2$ m and **slope $k = 0.25$** (`closeSlope`).

- The line meets the standoff at $D_z = g + (D_\text{standoff} - R - g)/k = 16.25$ m, which is **pins 19.25 m over the rail top**, as the aft flaps leave the arms' band.
- It asks the pads to close at **a quarter of the sink rate**. The first line, $k = 1$, asked for the ship's own sink rate, 9 to 13 m/s, against the arms' 3.8 m/s at the pads, so they ran metres behind.
- **Feed-forward:** the target's rate comes from the measured velocity; $\omega^*$ is the line's rate 0.1 s ahead along the trusted plan (or an extrapolation), slewed at most 2°/s per frame.
- **The floor** is $R + g$ about the measured hull. From $D_z = 3$ m to 1 m it blends toward the seated pose (axis vertical, pins on the datum), whole in CLOSE. The floor takes the more open of the two, which leaves room for the hull to swing upright about the first pin down. Once the arms snug (below), the floor uses the snug's 0.02 m gap: −3.47° for an upright centred hull, against −3.38° at 0.05 m.

TRACK goes to **CLOSE at $D_z \le -0.95$ m**, pins about 2.05 m over the rail top. **It tests height only.** With aborts off, nothing checks that both arms can reach the hull.

### CLOSE

Each arm's target is the floor plus its closing rate times **0.15 s** (`CloseLeadS`): the arm rides 0.15 s behind a closing floor, so a hull that stops dead costs that margin and not the guard. If $D_z$ rises above 1 m before CONTACT, back to TRACK.

The snug, the cradle and the stall contact all live in CLOSE, below.

### CONTACT, Held

CONTACT is a latch inside CLOSE. It needs **3 whole readings** of contact; a held-over reading from a sliver of a frame does not count (`Core/CatchMachine.cs:213-231`). Contact is any of:

- the rails loaded: both rail flags from the contact sensor, or without the sensor both pins within 3 cm of the datum moving under 0.1 m/s;
- the strips **Caught**: both bearing at least 5 % of the weight;
- the tower's **stall contact** (below).

CONTACT sets NoOpen. From then on nothing opens the arms: an abort becomes HOLD with an alarm. NoOpen also sets the tower's CAUGHT interlock: neither arm may open past its last value and the carriage may not move, whatever takes over.

### SEATED, CLAMP, HOLD, RELEASE

- **SEATED** (→ CLAMP): the rails carry at least 50 % of the weight in all and 15 % each, for 0.2 s. Without the sensor: speed under 0.02 m/s for 0.5 s. The sensor counts as blind if it shows no rail load for 0.5 s while the geometry has the pins resting.
- **CLAMP, approach:** the gap closes at $\min(0.02,\ 0.001 + 10\,(\text{gap} - 0.002))$ m/s, slowing linearly from 2 cm/s to 1 mm/s at 2 mm and holding 1 mm/s inside that, **only while the hull's sideways speed is under 2 mm/s**. On a lit, hovering hull this never runs. It ends when a pad pushes more than half the setpoint, or once the gap is 0 and the arms have arrived, or 3 s after the gap reached 0.
- **CLAMP, force loop:** the commanded force ramps to **100 kN** (at most 300 kN) over 2 s, trimmed by $\dot I = 0.8(F_\text{cmd} - \bar F)$ on the force measured and filtered at 0.25 s. The arm is posed into the hull by $\delta = (F + I)/\hat k$, capped at 0.25 mm and moving at most 0.05 mm/s, with $\hat k = m_\text{eff}(2\pi\cdot 30\ \text{Hz})^2$ (`Core/ClampLoop.cs`). The game's contact spring makes the force. Each arm follows the hull with an equal force, so the clamp neither centres her nor holds her in place.
- **HOLD** once the clamp has held its setpoint within 15 % for 1 s. A slip alarm sounds if the rails carry under 20 % of the weight for 0.3 s. It is an alarm only.
- **RELEASE:** the clamp ramps off, then the arms back off at 0.02 m/s, **only to 5 cm**, about 2.5 s. Done once the back-off has arrived and the ship is off the rails: with the contact sensor, the rails carry under 10 % of the weight; without it, both pins are more than 5 cm up. Then STANDBY.

### ABORT and the aborts switch

In ABORT an arm with the ship inside it opens fully (60°, about 6 s); otherwise it holds the standoff. Then STANDBY.

**Aborts are off by default** since 2026-11-29. `KSASTARBASE_CATCH_ABORTS=1` or the TOWER ABORTS box turns them on (`CatchMachine.cs:330-338`). With them off, only ABORT pressed and a lost ship abort; everything else tracks and closes on whatever comes, including a ship the arms cannot reach.

With aborts on, before CONTACT, each held 0.3 s unless marked immediate:

| Abort | Test |
| --- | --- |
| time budget | the governor's time to the floor exceeds the time until the pins seat, less 0.3 s: the time to 0.3 m over the datum, then the last 0.3 m at their speed there (at least 0.3 m/s); only above pins 1 m |
| reach | out of reach, at $D_z < 6$ m |
| rails missed | a rail face not inside its pin's reach less 3 cm, at $D_z < 1$ m |
| along-arm | more than 0.8 m along the arms, at $D_z < 2$ m |
| roll | over 8°, at $D_z < 3$ m |
| pin-line tilt | over 2°, at $D_z < 1$ m |
| axis tilt | over 5°, at $D_z < 6$ m |
| missed (immediate) | pins more than 0.3 m below the datum |
| long frame (immediate) | a frame over 0.1 s |
| unexpected contact | a pad or other force over 50 kN twice; the first time it moves the floor out 5 cm for 1 s |
| ARMED: outside the capture box | the hull alongside the arms, near them, but outside the capture box, for 0.3 s (`CatchMachine.cs:190-198`, `CatchCore.cs:589-594`) |
| ARMED: unexpected contact (immediate) | any unexpected contact while ARMED (`CatchMachine.cs:190-192`) |

Disarm during TRACK or CLOSE waves the ship off. A manual move with a ship held goes to HOLD with an alarm. Time warp is refused from CLOSE to RELEASE. A ship found resting on the rails within 3 s of a load is taken into HOLD, unclamped.

## The plan as a forecast

AFC publishes its touchdown plan; the tower samples it (`Core/PlanSampler.cs`). Position and velocity are cubic Hermite between samples; acceleration and mass are linear, and the acceleration is never blended across the ignition. The tower's catch point along the plan is $\mathbf C(t) = \mathbf r(t) + \hat{\mathbf n}(t)\,d$, with $d$ the live centre-of-mass-to-catch-point distance.

The plan is **trusted** when its site is within 50 m of the tower's target on the same body, and its catch point is within **1 m sideways and 2 m vertically** of the measured one (`CatchCore.cs:537-546`). Otherwise the tower extrapolates from the measured velocity and filtered acceleration. Past the plan's end its last point is held.

It is used for TRACK's 0.1 s look-ahead, `TimeToSeat` (walking the plan in 0.05 s steps), and the hold-open's arrival forecasts.

The plans' near-term **sideways** predictions were biased on 15:01: over 1 s they promised +0.14 to +0.87 m/s of $\Delta v_y$ against −0.85 to +0.04 flown. A time-to-go schedule should lean on the vertical timing, which nothing shows to be biased.

## The sprung strips

A rigid rail stops a ship at first touch: two pins at 7×10⁶ to 4×10⁷ Pa, and KSA can only teleport tower colliders. So each rail carries a **strip**: a massless spring and damper riding **0.40 m above the rail top**. The strips are **forces on the ship with no collider**. The rail collider underneath stays the hard stop (`Core/CatchStrips.cs:34-53`).

Per side, each tick (`CatchStrips.cs:181-249`):

- **Over:** the pin centre is past the rail's inner face and within ±4 m of the ship's station along the arm.
- Compression $x = \operatorname{clamp}(-h, 0, S)$, with $h$ the pin's height over the strip top; sink rate $u = -(\mathbf V + \boldsymbol\omega\times\mathbf r_\text{pin})\cdot\hat X$.
- **On first touch** it latches the ship's mass $M$ and weight $W = Mg$. Then

$$
k = \frac{0.95\,W}{S},\qquad c = 2\zeta\sqrt{kM},\ \zeta = 1,\qquad
F_n = \max\Big(0,\ \tfrac k2\,x + r\,\tfrac c2\,u\Big)\cdot\text{fade},\qquad r = \min(1, x/0.05\ \text{m}).
$$

For 100 t, $k = 2.33$ MN/m and $c = 0.97$ MN s/m. The natural frequency is $\omega = \sqrt{0.95\,g/S} = 4.83$ rad/s (0.77 Hz) **for any mass**, since $k$ and $c$ scale with the latched mass.

- **Support 0.95** puts the spring's rest point at $S/0.95 = 0.42$ m below the strip top, 2 cm under the rail top, so the critically damped approach reaches the rail at about 0.08 m/s instead of creeping toward it for ever.
- The damper ramps in over 5 cm, so the first touch is no force step. The strip never pulls.
- **Friction stand-in:** a drag $\min(\mu F_n, \tfrac c2\lvert v_\text{lat}\rvert)$ against a sliding pin, $\mu = 0.95$. The rails carry nothing during the stroke, so this is the only grip along the rail.
- **Fade:** after 3 readings with both rails loaded, or 3 s after first touch, the spring fades out over 1 s and the rails carry the weight. A pin first seen flush on a rail spends its spring at once. The latch resets after 0.3 s clear of both strips, and at once when a ship rises out of CLOSE back to TRACK (`CatchCore.cs:786-793`).
- **Caught:** both strips push at least 5 % of the weight.

The force is computed once per tower tick from the measured ship, and applied by a postfix on the game's derivative function to every integrator substep of the next frame (a zero-order hold), at the pin's underside (`Game/StripForcePatch.cs`). It is not applied if more than 2 ticks old, at time warp, or in STANDBY or ABORT. The reaction on the tower is off by default.

Modelled in one dimension (from the strips' design notes, not flown):

| Arrival at the strip top | Peak force | Speed at the rail |
| --- | --- | --- |
| 0.35 to 1.05 m/s, typical | 1.14 W | 0.08 m/s |
| 3 m/s | 3.0 to 3.2 W | 0.10 m/s |
| a stall drop | 2.5 W | under 0.12 m/s |

The stability margin $2\zeta\omega\,dt$ is 0.16 at 60 frames a second, 0.32 at 30. AFC's 3 m/s drop rule allows a stroke of at most about 0.46 m ($3^2/2g = 0.459$ m) with no catch exception (`CatchSpec.cs:136-141`). The 0.40 m stroke keeps a full-stroke fall at $\sqrt{2g\cdot 0.4} = 2.8$ m/s, under it.

The tower assumes AFC's plan end is unchanged, pins at the rail top, so **the ship meets the strips 0.4 m above it while the plan is still flying**. In the 13:20 to 13:36 catches AFC's post-plan drop rule cut the engine 0.05 to 0.21 s before both strips bore (Caught, then Held). In 13:20, 13:28 and 13:36 one strip had already borne alone for 0.25 to 0.43 s, at 12 to 35 % of the weight, with the engine lit; in 13:24 the cut came before either strip pressed. See [The last metres](contact.md).

## The snug, the cradle and the pads

In CLOSE, before CONTACT, the arms **snug** when all of these hold (`CatchCore.cs:198-237`, `:900-979`):

- the lower pin is within **1.0 m** of its strip top (pins 1.4 m over the rail top; the pads, 4 m under the rail top, then meet the hull about 5.4 m under the pins);
- both arms in position mode and in reach;
- within **1.2 m** across and **0.8 m** along;
- tilt ≤ **5°** and roll ≤ **12°**.

It lets go before CONTACT at tilt over 7°, roll over 16°, or 1.5 m across or 1.1 m along.

Snugging, the arms' gap ramps from 0.05 to **0.02 m** at 0.1 m/s. The **cradle** is latched at the seated-pose axis and walks to the tower's target at 0.1 m/s, jumping along with a ship moving toward the target, so it only ever resists drift away. Each arm's target is the larger of the floor (led by 0.15 s) and the hold, where the hold is the smaller of the cradle angle and the angle for the hull at $R + g + 0.05$ m. So an arm never closes past the floor, follows a hull that drifts more than 5 cm away from it, and otherwise sits on the cradle.

**The pads' spring** (`Core/CatchPads.cs`): each pad within **0.07 m** of the hull pushes

$$
F = \min\big(15\ \text{kN},\ k(\text{range} - \text{gap}) + c\,\dot{\text{gap}}_\text{closing}\big) \ge 0,\qquad k = 300\ \text{kN/m},\ c = 150\ \text{kN s/m},
$$

straight across the arms, through the hull axis, at the pad's height, with no friction. The damper term ramps in over the first 3 cm of the spring's travel (`CatchPads.cs:39`, `:60`). A pad pushes only where the hull is (not past her base or tip) and only from its own side of her (`CatchPads.cs:112`). Its share comes in over 0.3 s in the snug and goes out over 1 s after SEATED.
At the 2 cm snug gap a centred ship is squeezed at the cap from both sides, which nets to zero. An offset is pushed back at 300 kN/m, up to **15 kN at 5 cm**: about 1.5 % of a 100 t ship's weight and about 0.14 MN·m about her centre of mass at a 9 m lever. Like the strips it is a force on the ship, so the contact sensor does not see it.

## The tower's stall contact

In CLOSE before CONTACT, with both pins at least 0.05 m past their rail faces and over their strips, the tower declares contact if (`CatchCore.cs:239-252`, `:981-1014`):

- both pins are within **0.30 m** of their strip tops, sinking under **0.05 m/s**, for **0.5 s**; or
- one strip bears at least 5 % of the weight and the other pin is within **0.10 m** of its top, for **0.3 s**.

CONTACT then follows after 3 readings, then Held, then AFC's cut. The worst drop is $\sqrt{2g\cdot 0.3} = 2.43$ m/s. A ship leaning along the pin line is left to the one-pin form and to AFC's own [stall cut](contact.md#catch-stall-cut-new).

## The contact sensor

The sensor reads the game solver's contacts between tower and ship in the tower tick: the force is the impulse over the frame's **last chunk** only (`Game/CatchContactSensor.cs`). It classes a contact as a rail (normal mostly vertical, within 0.3 m of the datum), a pad (normal across, within 1 m of a pad) or other. A sliver of a frame under 1/240 s is replaced by the last whole reading for up to 0.1 s. Past that (a steady frame rate that always ends in a sliver), each sliver moves a running estimate by its share of a whole 1/60 s chunk, so a sliver's reading is blended in, not dropped (`Core/CatchContact.cs:114-205`). Its pad force feeds the clamp and the unexpected-contact abort; the pads' spring is invisible to it.

## Reports to AFC

The tower sends one report every frame through `AdvancedFlightComputer.Api.ExternalContact.Report(vehicle, kind, 0.5 s)`, bound by reflection, retried every 5 s, schema 1 (`Game/AfcBridge.cs`):

- **Held** while NoOpen holds in CLOSE, CLAMP, HOLD or RELEASE.
- **WaveOff** in ABORT, and for 3 s after an abort's arms are open or a capture was abandoned by disarm or takeover. "SHIP CLIMBED AWAY" and "SHIP ROSE" send nothing.

What AFC does with each is on [The last metres](contact.md#held-and-waveoff).

## Round two

!!! info "In the working tree, not flown, still changing (2026-11-29, from about 16:20)"
    The user's direction: the arms should start wide and come in at their own rate on the time to go, brushing the hull as the ship settles straight onto them. In the 15:11 catch, by the user's account, the arms idled ARMED until pins 19 m, went to CLOSE at pins 1.9 m and snugged at 1.4 m, and the engine was cut on Held 3 s after they first moved: the ship waited for the arms.

    What the working tree does now (read at about 16:40; the values and some of the logic were still being changed, so cite by name, not line):

    1. **No TRACK state** (`CatchMachine.cs`: Standby, Armed, Close, Clamp, Hold, Release, Abort). The arms wait in ARMED at a **12 m** standoff (`CatchSpec.DefaultStandoffM`, `mod/KSAStarbaseTowers.toml` `standoffM = 12`), 16.63° display, which gives the hull 2.46 m of clearance at no cost to AFC's plan.
    2. **Each arm closes on time to go.** $\tau$ is the time until the lower pin's underside reaches its strip top, along AFC's trusted plan, else extrapolated, and never more than braking to rest there takes, $2h/\lvert v_z\rvert$. The extrapolation says nothing with the pins over 40 m up or the ship leaning past 20° (her flip). An arm falls **due** once $\tau \le t_\text{travel} + 0.7 + 0.4$ s, its own governor time to its floor plus a lead and a margin (`CatchCore.DueLeadS`, `DueMarginS`). From then its gap to the hull comes down at a steady rate and eases onto the floor's gap **0.7 s before the pins reach the strips**, the ease at half the arms' braking at the pads (`EaseShare`), so each arm comes in at its own rate and settles onto the hull rather than arriving at speed for the floor guard.
    3. **Backstops on the schedule.** The gap is never more than the floor's plus 1 m per metre the lower pin is over its strip top above 0.3 m, and it never opens again while she sinks. A climb faster than 0.5 m/s for 0.3 s in ARMED ends the close, and the arms wait wide again.
    4. **The flap floor.** While the hull's lowest 9 m (the aft flaps) is in the arms' band, no arm face comes nearer the hull than the flaps' reach plus 0.5 m, 8.0 m from the axis. From there to the floor takes about 1.7 s, which sets the last of the close.
    5. **The reach hold, with aborts off too.** Once the close is near ($\tau \le 1.5$ s, the pins within 6 m of their strips, or a scheduled gap inside the flaps' reach), if either arm's rail face on its closing stop is further from the hull's axis than the pins reach, both arms are held at the flaps' reach plus 0.5 m off the hull until she is back in reach. At 15:01 the near arm hugged a hull that the far arm could never reach.
    6. **The first pad touch re-centres the catch.** A pad within the pads' spring range (0.07 m) of the hull, or the sensor reading over 1 kN on a pad, while the arms close and can reach her: both arms go to the floor's gap at once, CLOSE starts ("PAD TOUCH: THE OTHER ARM CLOSES"), and the snug starts there with its cradle on the hull where she is, with no walk back to the target.
    7. **CLOSE** also starts once both scheduled gaps are at the floor's ("THE ARMS ON THE HULL"), or at the old floor height $D_z \le -0.95$ m. A ship more than 1 m above the height at which CLOSE began goes back to ARMED ("SHIP ROSE").
    8. **Cradled** (3) is reported every frame in CLOSE before CONTACT while the touch holds, the arms are snugged and no reach hold is on, and only to an AFC whose `KindsKnown` is 3 or more (read by reflection, `Game/AfcBridge.cs`); an older AFC gets nothing new. What AFC does with it is on [The last metres](contact.md#since-2026-11-29).
    9. **A strip pushes only with its pin clearly over the rail.** Its push is scaled from none at the rail's inner face to all of it 5 cm past it (`CatchStrips.OverShare`, `OverRampM`). At 15:01 one strip pushed 61 % of the weight on a pin only 1 to 14 mm past the rail face, which then slid off inboard. An upright hull at the floor's gap has its pins 0.10 to 0.14 m past.

    **Timing to meet** *(calc)*: closing from 10.5 or 12 m takes 2.4 or 2.8 s from rest. The aft flaps are alongside the arms' band from pins about 37 m down to 18.5 m. The 8 m flap floor leaves the last 1.7 s of closing to after the flaps clear, which is about the whole of the faster round-two arrival (13.3 m/s at pins 10 m, 8.1 m/s at pins 5 m) from pins 18.5 m. The schedule and the flap floor interact closely, and nothing of this has been flown.

## Code map

| File (`src/KSAStarbase/`) | Role |
| --- | --- |
| `Core/CatchMachine.cs` | the states, CONTACT, SEATED, aborts, reports |
| `Core/CatchCore.cs` | each arm's target in each state, hold-open, snug, cradle, stall, time budget |
| `Core/ArmPlant.cs`, `Core/ArmController.cs` | the arm's motor model, governor, tracking and floor guard, `TimeToPose` |
| `Core/CatchGeometry.cs`, `Core/CatchSpec.cs`, `Core/SeatMath.cs` | arm geometry, reach, the closing line, the declared defaults |
| `Core/CatchStrips.cs`, `Core/CatchPads.cs`, `Core/ClampLoop.cs` | the strips, the pads' spring, the clamp |
| `Core/PlanSampler.cs` | sampling AFC's published plan |
| `Core/CatchContact.cs`, `Game/CatchContactSensor.cs` | the contact gate and the solver contacts |
| `Game/CatchController.cs`, `Game/StripForcePatch.cs`, `Game/AfcBridge.cs` | posing, the force patch, the report to AFC |
| `mod/KSAStarbaseTowers.toml`, `mod/AfcCatchPoints.toml` | declared arms and AFC's catch file, written by Bundle |
