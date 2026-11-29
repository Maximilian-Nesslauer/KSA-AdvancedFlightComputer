# Fin mixing

`KsaAeroTorqueControl` commands a craft's aerodynamic control surfaces, called fins here, for a torque, and says how much torque they can give.
It does for the fins what [RCS mixing](rcs.md) does for the thrusters, and it is usable by any mode.
The stock flight computer allocates torque to gimbals and RCS only, so this is the only allocator AFC has for fins.

A fin's torque is the air's, so it changes with the flight.
The mixer therefore needs three things: a list of the fins (the control-surface interface), what each fin does at each deflection and flight condition (the fin tables), and a programme that picks deflections from those curves.
The shared problem is set out in [The common torque-allocation problem](index.md#the-common-torque-allocation-problem).

## The control-surface interface

AFC learns of fins from whoever provides them, through `ControlSurfaces.Register`.
A parts mod registers by reflection, with KSA and .NET types only, so it needs no reference to AFC's assembly and the load order does not matter.
KSAero registers its all-moving fins this way today; when KSA has control surfaces of its own, AFC can register a provider for them and nothing that steers with them changes.

A provider gives four functions, all called on the main thread except where noted:

| Function | What it does |
| --- | --- |
| `collect` | the fins on a vehicle, each as (part, name, min deg, max deg, rate deg/s) |
| `deflection` | the deflection a fin has reached, degrees |
| `command` | ask a fin for a deflection; the provider moves it at its own rate |
| `poser` | for the aero sweep: a binder that finds the fin in a private copy of the aero mesh and returns an action that turns it to a deflection there. The binder and the action run on the sweep's thread. |

Each fin becomes a `ControlSurface`: its part, name, range and rate.
A fin whose range is empty is skipped, and one that reports no rate is treated as reaching any deflection at once.

## The fin tables

The aero sweep (`KsaAeroSweep`) measures the craft's aerodynamics by calling the game's own force function on a copy of the craft, with the airspeed set per sample.
It runs on its own background thread (`afc-aero-sweep`, below normal priority), on a private aero mesh gathered from the craft's parts, so it holds up neither the main thread nor the shared thread pool.

It works in two passes.
The body table comes first and is handed over as soon as it is fitted, so a boostback or a SOLVE waiting on the craft's aero goes on with it.
The fins follow on the same private mesh and are attached to the same result when they are all done.
On one test craft the body took 2 s and four fins 5.2 s.

For each fin, alone, the sweep:

1. turns it to each deflection of its grid (`KsaAeroSweep.SurfaceDeflections`): rest, every 15 deg outward from rest (`SurfaceStepDeg`), and both ends of its range. A +/-45 deg fin is swept at -45, -30, -15, 0, 15, 30 and 45 deg;
2. flies the body table's grid again at each deflection: the same Mach rows (0 to 5 in the default grid, then 6, 7 and 8) and the same $\alpha$ and $\beta$ breakpoints (every degree to +/-5 deg, then +/-8, +/-12, +/-16 and +/-20 deg);
3. records, per node, the **change** the fin makes to the body's force coefficients (per $qS$) and moment coefficients (per $qSL$, about the centre of mass the sweep saw);
4. turns it back to rest, whatever happens, so the next fin is swept against the craft as built.

Each deflection's table is a cubic B-spline over (Mach, $\alpha$, $\beta$), like the body table (`BodyAeroTable`).
A fin is swept with the body angles because it is panels of the craft's mesh like any other, shielded by the body and the other fins as the flow turns: what it does depends on $\alpha$ and $\beta$, not only on its own angle.
During the sweep, `KsaAeroSweep.SamplingFlow.Prepare(u)` tracks `_lastFlowDir` and issues the cache-busting `_flow.Update(+u)` only when $\mathbf d_{\text{last}}\cdot(-\mathbf u) \ge \cos(1^\circ)$ before calling `_flow.Update(-u)`, preventing stale shielding caches without redundant backwards solves.
The sweep also captures speed-invariant **rotational aerodynamic damping** $(C_{lp}, C_{mq}, C_{nr})$ via four `ForceProbe.WrenchWithRates` probes at $\mathbf u_{\text{retro}} = (-1, 0, 0)$, $v_{\text{damp}} = 100$ m/s and $\omega_{\text{damp}} = 0.10$ rad/s:

$$
C_{lp,mq,nr} = \max\!\left(0,\ -\frac{M_i(\omega_i) - M_i(0)}{\tfrac12\rho_{\text{SL}}\,v_{\text{damp}}\,\omega_{\text{damp}}}\right),
$$

together with the geometry stiffness and damping bounds $(K_{\text{sub}}, C_{\text{sub}})$ measured once at $v = 150$ m/s, $\alpha = 5^\circ$ retrograde.
The fins are swept one at a time and added in flight; the interference between two deflected fins is left out.

## From tables to torque curves

Each step, `KsaAeroTorqueControl.Measure` reads every fin's tables at the local Mach number, $\alpha$ and $\beta$ flown now and builds one curve per fin.
At each swept deflection $\delta_k$:

$$
\mathbf t_i(\delta_k) = \frac{q S L\,\Delta\mathbf C_{M,i}(\delta_k) + (\mathbf r_\text{sweep} - \mathbf r_\text{now}) \times q S\,\Delta\mathbf C_{F,i}(\delta_k)}{D(q, v, \Delta t)},
\qquad
\mathbf f_i(\delta_k) = q S\,\Delta\mathbf C_{F,i}(\delta_k),
$$

where $D(q, v, \Delta t)$ is KSA's exact closed-form mass-varying 2-term moment limiter (`KsaAeroSweep.TryComputeMomentLimiterClosedForm`):

$$
D(q, v, \Delta t) = 1 + \lVert I_{\text{asmb}}^{-1}\rVert_\infty\,\Delta t\,q\!\left(\tfrac12\Delta t\,K_{\text{sub}} + \frac{C_{\text{sub}}}{v}\right),
\qquad
\lVert I_{\text{asmb}}^{-1}\rVert_\infty = \max_i \sum_j \lvert(I_{\text{asmb}}^{-1})_{ij}\rvert.
$$

Between swept deflections the curve is straight; past its ends it is held.
Every curve is zero at rest. Controllable AoA ceilings are derived directly from measured aerodynamic restoring moment against available actuator authority.

### Authority limits

The fins report **no authority**, rather than a guess, when

- the dynamic pressure is under 50 Pa (`MinQPa`),
- the airspeed is under 1 m/s,
- the craft flies nose first without nose-first surface tables (`SurfaceTable.NoseForce`/`NoseMoment`), or
- the airflow is outside every table set the sweep has for all the fins (`KsaAeroSweep.TryPickTables` with `surfacesToo`): for a plain sweep, $|\alpha|$ or $|\beta|$ over 20 deg (`KsaAeroSweep.BodyAngleMaxDeg` engine first, `KsaAeroSweep.NoseAngleMaxDeg` nose first); a belly-flopper's sweep also has belly-first, flip-band and whole-sphere fin tables.

Then every fin is sent home and the whole demand goes to the RCS.

## The programme

### Segments

The fins' curves are not straight, so the programme works on pieces of them.
Each fin's travel from where it is now is split into **segments**, outward each way, at its swept deflections, at rest, and at its reach.
Segment $j$ has a width $w_j$ in degrees and a slope $\mathbf b_j$, its torque per degree.
The command is how far along each segment the fin travels, $0 \le u_j \le w_j$, and the fin's deflection is where its segments add up to.

| Common term | Fins |
| --- | --- |
| commands $\mathbf u$ | travel along each segment of each fin's curve, degrees |
| effectiveness $B$ | each segment's slope $\mathbf b_j$, N m per degree |
| bounds | $0 \le u_j \le w_j$, inside what the fin reaches by the next step |
| command cost $\mathbf c$ | a price per degree away from rest, and a price per degree moved |
| shortfall price $p$ | 1 per N m at priority 1 |
| priorities $w_a$ | $(1, 1, 0.3)$ from the attitude controller |
| side force | $\sum_i \mathbf f_i(\delta_i)$, left free and reported |
| backup columns | the RCS thrusters (below) |

$$
\begin{aligned}
\min\quad & \sum_j \big(\pm c_\delta \pm c_\Delta\big)\,u_j + \sum_k c_k\,d_k + \sum_a w_a\,(e^{+}_a + e^{-}_a) \\
\text{s.t.}\quad & \boldsymbol\tau_0 + \sum_j \mathbf b_j\,u_j + \sum_k \mathbf t_k\,d_k + \mathbf e^{+} - \mathbf e^{-} = \boldsymbol\tau \\
& 0 \le u_j \le w_j,\quad 0 \le d_k \le 1,\quad \mathbf e^{\pm} \ge 0
\end{aligned}
$$

$\boldsymbol\tau_0$ is what the fins give where they are now.
The $d_k$ are the RCS backup columns, absent when there is no backup.

- $c_\delta$, the **price of a degree away from rest**, is $10^{-3}$ of the best segment's slope (`DegreePriceShare`). It is earned back moving towards rest. It makes the answer unique and keeps fins home that the demand does not need.
- $c_\Delta$, the **price of a degree moved**, is half that (`ChangePriceShare`), and earned back moving towards where the fin is now.

A degree that buys a newton metre of torque costs about a thousandth of a newton metre of shortfall, so the fins give everything they can before any demand goes unmet.

### Rate reach

Each fin is asked only for a deflection it reaches by the next step:

$$
\delta_i \in \big[\max(\delta_{\text{min},i},\ \delta_{\text{now},i} - r_i\,\Delta t),\ \min(\delta_{\text{max},i},\ \delta_{\text{now},i} + r_i\,\Delta t)\big]
$$

$r_i$ is the fin's rate and $\Delta t$ the time to the next command: the attitude controller's last step, or on its first the game's physics step where that is under 0.2 s, else 0.05 s.
So what the mixer reports the fins give is what they do give at the next step, and the RCS, which is fired for the rest, is told the truth.
A fin asked for a deflection it cannot reach in time would leave a gap that nothing filled.

### Sticky, and going home

With the price of a degree moved, a fin stays where it is unless moving buys torque.
A demand that four fins can meet in many ways does not swap between them from one step to the next.
A fin the demand does not need goes home at its rate, since a degree towards rest is worth more than a degree moved costs.

### Straightened where they steepen

A real fin must pass through the inside of its travel before the outside.
A linear programme does not know that: it would happily take a steep outer segment alone.
So each direction's segments are **straightened where they steepen** (`AddDirection`): a segment steeper than the one inside it is merged with it into one straight piece, and again with the next one in, until the slopes only get shallower outward.
The programme then fills them inside first.

This is exact for the usual curve, where a fin's effectiveness falls off as it stalls.
Where a curve steepens outward, the straight piece is a chord that promises a little more than the curve gives on its way out.

### Trust-region refinement

The first pass is the programme above.
Where the curves bend the wrong way, its answer can count on torque they do not give; from a deflection on a bend it can even fill a steep piece one way and a shallow one back, moving nowhere for torque it does not get.
On one craft's +/-45 deg fins, whose drag grows faster outward, it gave 48 of 51 kN m of pitch with 12 kN m of roll and 14 of yaw nobody asked for.

So `AeroTorqueAllocator.Allocate` refines its own answer.
Each further pass gives each fin **one straight slope**, the secant of its curve across a window of $\pm W$ around the best answer so far, the same slope both ways so there is nothing to play off:

1. Solve the programme on those secants.
2. Read the torque the new deflections really give off the curves, and the true cost in the programme's own prices.
3. If the cost fell, keep the answer and double the window, up to 15 deg. If not, halve it.
4. Stop when the window is under 0.05 deg, after 24 passes, or once the torque the pass planned is within $1 + 0.005\,|\boldsymbol\tau|$ N m of what the curves give.

The window starts at 10 deg.
A window that could only shrink settled 8 % short on scaled-up fins, where one large coordinated move of several fins was needed, so it can grow back.
If the first start does not settle, a second one runs from where the fins are now, and the better answer is kept.

<!-- viz: fin-mixing 620 -->
*Drag the demand and step time forward: watch each fin travel at its rate, the refinement window shrink and grow, and the RCS take what the fins cannot reach yet.*

## Fins and RCS in one programme

The attitude controller passes the RCS thrusters into the fins' programme as **backup columns** (`KsaAeroTorqueControl.Command`'s `backup`).
Column $k$ is thruster $k$'s full-duty torque $\mathbf t_k$, bounded $0 \le d_k \le 1$, at a cost

$$
c_k = \dot m_k\,\max\!\Big(\frac{0.004}{b},\ \min\Big(\frac{0.02}{b},\ \frac{0.25\,p_{\min}}{w}\Big)\Big),
$$

with $b$ and $w$ the least and most propellant per newton metre among the thrusters and $p_{\min}$ the lowest axis priority (0.3, roll) (`AttitudeControlMath.BackupPricePerKgS`). So the best thruster costs 0.02 per newton metre (`BackupPricePerNm`) and the others more, by their propellant, but the dearest never more than a quarter of the cheapest shortfall (`BackupShortfallCapShare`) and none under 0.004 (`MinBackupPricePerNm`).
The prices then line up as: a fin about $10^{-3}$ per newton metre, a thruster 0.02 or more, and a shortfall 1 (0.3 in roll).

- The fins take every axis they can, whichever it is; the RCS takes the axes the fins cannot reach or find dear.
- A demand beyond the fins goes to the RCS before any of it goes unmet.

The programme's thruster duties are flown as they are (`KsaRcsTorqueControl.CommandDuties`) when it solved and the phase-plane RCS is off.
Otherwise the controller reads what the fins will give and fires the RCS through [RCS mixing](rcs.md) for the rest.

With the phase-plane RCS (orbital entry, bellyflop, the retro burn's glide under **NEW ATTITUDE CONTROL**, hand flying) there are no backup columns.
The fins are asked, alone, for the demand on the axes they own and for the trim alone on the RCS's, that trim including the RCS's steady torque moved onto them over 10 s ([Per-axis ownership](index.md#per-axis-ownership)).

### Frequency split (unused)

`AttitudeController.Settings.SurfaceSmoothS` (default 0) can split the demand by frequency instead: slow torque to the fins, fast to the RCS (`KsaAeroTorqueControl.Command`'s `smoothS`).
No mode has set it since 2026-11-22, when orbital entry went back to one programme: the split spent the RCS on the jitter, at 2.4 times the propellant, where the flaps alone held the attitude.
It needs the RCS as backup columns, so it never runs with the phase-plane RCS, and the RCS's measured reach (authority-aware capture); without that reach the RCS takes none of the fast part.
Each step the torque demand is lagged, $\bar{\boldsymbol\tau} \leftarrow \bar{\boldsymbol\tau} + \frac{\Delta t}{T + \Delta t}\,(\boldsymbol\tau - \bar{\boldsymbol\tau})$, the RCS is given the fast part $\boldsymbol\tau - \bar{\boldsymbol\tau}$ axis by axis up to half its pure-axis reach (`BackupFastShare`), the fins are asked for the rest alone within one step's reach, and the lag restarts from what the fins gave (back-calculation), so it never winds up past their reach.
It lags the torque, not the deflections: a lag of the deflections held 30°/s flaps to about 1°/s (2026-11-21), and one over the fins' whole range cost 140 to 700 ms a step on the main thread (2026-11-22).

## What the fins can reach

`AeroTorqueAllocator.Characterise(axis, sign)` is the common characterise step, run from rest over each fin's whole range on the straightened segments.
Because those segments are chords where the curves steepen, the programme's maximum can promise more than the fins give.
So the reach is checked: the mixer allocates that maximum and keeps what the curves really give about the axis.
It then allocates half the reach and reports the side force per newton metre.
`KsaAeroTorqueControl.TryCharacterise` gives all six directions at the condition flown now.

### Measured for the capture

The attitude controller's authority-aware capture and its per-axis owners need the fins' reach every step, and characterising is six programmes on the main thread.
So it measures it again only when Mach moves 5 % (at least 0.05), the airflow turns 2 deg in body axes, at most every 0.5 s of real time, or after 5 s regardless, and scales it in between by $q/(1 + kq)$ ([Authority-aware capture](index.md#authority-aware-capture)).

## Touchdown guidance

Touchdown guidance does not use this programme.
Its plan carries the fins (`BodyAero6Dof.Fins`, built from the same tables), keeps back a share of each fin's range and rate for the attitude feedback, and the flight commands the plan's own deflections fin by fin (`GuidanceWindow.FlyPlanFins`).
The fins go home when a plan has none.

## What you see in flight

- **The fins move smoothly and settle.** They would chatter if they chased a jittering demand or swapped work between them every step; the filtered rate error on the [overview](index.md#rate-error-and-its-filter), the price of a degree moved, and asking each fin only for what it reaches stop that.
- **The RCS fires when the fins cannot reach.** That happens in thin air, while the fins are still travelling to a new deflection, when they are at their stops, and when the airflow is outside the fin tables (for a plain sweep, more than 20 deg off engine first). With the phase-plane RCS, on an axis the fins own it fires only once the error passes 1.5 times **RCS DEAD BAND** and is still growing.
- **In an entry the flaps take the axes as the air thickens**, one by one, once their spare torque holds a 1 deg band.
- **Idle fins drift home** at their own rate when the demand does not need them.
- **Fins take roll too**, by deflecting against each other, so the RCS rolls the craft only when the fins have no roll left.

## Code map

| File | Main type or method |
| --- | --- |
| [ControlSurfaces.cs](../../../AdvancedFlightComputer/Features/AeroControl/ControlSurfaces.cs) | `ControlSurfaces.Register`, `Collect`; `ControlSurface` |
| [AeroTorqueAllocator.cs](../../../AdvancedFlightComputer/Features/AeroControl/AeroTorqueAllocator.cs) | `AeroTorqueAllocator.Allocate`, `SolvePass`, `AddDirection`, `SecantsWithin`, `Characterise` |
| [KsaAeroTorqueControl.cs](../../../AdvancedFlightComputer/Features/AeroControl/KsaAeroTorqueControl.cs) | `KsaAeroTorqueControl.Measure`, `Build`, `Command`, `TryCharacterise`, `Release` |
| [KsaAeroSweep.cs](../../../AdvancedFlightComputer/Features/Guidance/Adapters/KsaAeroSweep.cs) | `KsaAeroSweep.SurfaceTable`, `SurfaceDeflections`, `Job` |
| [BodyAeroTable.cs](../../../AdvancedFlightComputer/Features/Guidance/Numerics/Flight/BodyAeroTable.cs) | `BodyAeroTable.Coefficients` |
| [RcsLpSolver.cs](../../../AdvancedFlightComputer/Features/RcsTranslation/RcsLpSolver.cs) | `RcsLpSolver.Solve` |
| [AttitudeController.cs](../../../AdvancedFlightComputer/Features/Guidance/Control/AttitudeController.cs) | `AttitudeController.Step`, which passes the RCS in as backup |
| [SixDof.cs](../../../AdvancedFlightComputer/Features/Guidance/Modes/SixDof.cs) | `GuidanceWindow.FlyPlanFins` |
