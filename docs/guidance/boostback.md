# Boostback and returnable-stage reserve

A returnable booster separates during ascent, flips back toward its landing site (or flies downrange to a drone-ship target), burns to place its atmospheric impact point on target, glides engine-off, and hands over to [Entry (3-DOF)](scvx/entry.md) and [Touchdown (6-DOF)](scvx/touchdown.md).
The mathematics of the drag-integrated impact Jacobian and finite-burn shooter are detailed in [Impact steering](reference-material/impact-steering.md); this page covers the flight state machine, the glide controller, and how convex ascent sizes the booster propellant reserve.

## Booster adoption and phase machine

```mermaid
stateDiagram-v2
    [*] --> Separation: TryAdoptBooster + aero ready
    Separation --> Glide: miss <= 3 km<br/>or small boostback climbing
    Separation --> Rotation: small boostback falling<br/>or large boostback (0.2 s settle)
    Rotation --> Boostback: aligned <= 10 deg
    Rotation --> Glide: miss <= 3 km or timeout / low tgo
    Boostback --> Glide: planTgo <= 0 or missDv < 5 m/s<br/>or dry / overrun
    Glide --> Rotation: apex recheck miss > 3 km
    Glide --> [*]: RETRO BURN (3-DOF Entry)
```

### Separation adoption (`Autopilot.cs`)

1. `OnDecouplerActivating` records a `BoosterHandover` (valid for `30 s`, `HandoverWindowS`) storing the attachment root, landing site latitude/longitude, `GlideOnly` flag (for `OPTIMAL RETURN`), landing engine group, and parent stage reference.
2. `TryAdoptBooster` matches the newly split child `Vehicle`, cuts inherited throttle (`EngineOn = false`), stores `BoostbackClearOf`, and schedules `StepBoosterHandover`.
3. `StepBoosterHandover` retries `ExecuteBoostback` every `0.5 s` (`HandoverRetryS`) until the part tree settles and `KsaAeroSweep` produces a valid aero surrogate.
4. **Non-sticky error recovery:** stale `_s.AeroError` is cleared as soon as `_s.Aero?.Table != null` (strictly preserving `KsaAeroSweep.RebuildingError` while a mesh rebuild is active) so transient setup errors never latch boostback permanently disabled.

### Phase rules (`Boostback.cs`)

- **`Separation` ("SETTLE"):** Holds separation attitude (`BoostbackHoldDir`) engine-off until the gap from `BoostbackClearOf` opens by `30 m` (`BoostbackClearanceM`, or `30 s` timeout). Once `ImpactSteering` reports initial miss:
  - `missKm <= 3.0 km` (`BoostbackGlideMissKm`): skips burn -> `Glide`.
  - `missKm <= 20.0 km` (`BoostbackLargeMissKm`) or `BoostbackGlideOnly`: "small boostback" (no lit settle). Defers to apex in `Glide` if climbing, or enters `Rotation` engine-off if falling.
  - Otherwise ("large boostback"): lights at `SettleThrottle` (min throttle, fallback `5 %`) for `0.2 s` (`BoostbackSeparationS`) -> `Rotation`.
- **`Rotation` ("SLEW"):** Slews toward `BoostbackShooter`'s initial burn direction at `30 deg/s` (`BoostbackSlewDegS`), lifting the slew cap once within `135 deg` (`BoostbackFlipFreeDeg`). Large boostbacks keep `SettleThrottle` lit for gimbal authority. Transitions to `Boostback` once both command and craft errors are within `10 deg` (`BoostbackAlignDeg`), triggering an immediate plan refresh and setting a burn-duration backstop (`max(3 * planTgo, 30 s)`).
- **Keep clear of the stage (`BoosterKeepClear`, all three lit phases):** a booster handed over at separation keeps the stage it left (`BoostbackKeepClearOf`), and the settle, the lit flip and the burn each light only once, lit, it cannot come within `BoostbackClearanceM` of it. Lit now at its throttle's acceleration $a$, its thrust axis $\theta_0$ off the line to the stage and assumed to turn away at only `5 deg/s`, with the stage's own opening acceleration $a_S$ measured while the booster coasts, the opening goes $x(t) = g + v t + \tfrac12 a_S t^2 - a\left[\frac{\cos\theta_0 - \cos(\theta_0+\omega t)}{\omega^2} - \frac{t\sin\theta_0}{\omega}\right]$; it lights when $x$ stays above the margin until the thrust has turned a half turn from the stage. Until then the engine stays off and the turn goes on, on RCS and fins. Once a phase has lit it stays lit through that phase. The stage is let go past `5 km` or once it is gone. The old 30 m coast alone let a hot-staged Super Heavy at its 40 % floor (about 50 m/s2, against the ship's 11) drive into the ship within a second or two of lighting (2026-12-06).
- **Engine count (`BoostbackEngineCount`, all three lit phases):** a booster with more thrust than its structure takes shuts engines down, a balanced set at a time, so the ones left run at about 80 % at the structural limit (stock's `0.9 x MaxGLoad`). The engines are grouped into rings about the thrust axis: fixed rings go first, outermost first, then gimballed rings, an opposite pair at a time and spread round the ring; the innermost gimballed ring always stays, so the booster keeps its steering. The count only goes up as the propellant burns. The settle and the lit flip, at the engines' minimum, shut down only fixed engines for the 80 % rule, so the gimbals' torque is unchanged; in any phase it shuts down more while the engines' minimum thrust would pass the limit. In the burn the throttle is held to the limit on the engines left. An unlit booster waits up to a second for the shutdowns to land before it lights. Every engine it shut down is switched back on when the lit phases end (the glide, an abort, a release), so the landing sees the craft as it was. Super Heavy at 553 t: 15 of its 33 Raptors (the 13 gimballed and one outer pair) at 79 %, where 33 at their 40 % floor made the 6.25 g that destroyed it (2026-12-06).
- **`Boostback` ("BURN"):** Flies full throttle along `BoostbackShooter`'s linear-tangent law $\hat{\mathbf i}_F(\tau) = \operatorname{unit}(\boldsymbol\lambda + \dot{\boldsymbol\lambda}\tau)$ on a receding horizon:
  - **Cruise cadence:** re-solves every `2.0 s` sim time (`BoostbackPlanIntervalS`), with `BoostbackShooter.Shoot` rotating cutoff-epoch CCF impact by $-\Omega_z t_{\text{burn}}$ in `Dual` arithmetic and rotating the ground target forward by $+\Omega_z t_{\text{flown}}$ into the live epoch.
  - **Terminal cadence:** inside `5.0 s` (`BoostbackTerminalS`), switches to `2 Hz` (`BoostbackTerminalIntervalS = 0.5 s`). The burn's thrust follows the back pressure, $T(h) = T_{\text{vac}} - k\,P(h)$ with $k = (T_{\text{vac}} - T_{\text{sl}})/P_{\text{sl}}$ (`PoweredBurnSystem.ThrustPressureSlope`), and the shooting's Jacobian carries the coast's area over mass and roll reference time through the burn's duration.
  - **Tail lock:** inside `1.0 s` (`BoostbackLockTgo`), stops re-solving and flies the standing linear-tangent law to cutoff on the plan's clock.
  - Cuts off to `Glide` when `planTgo <= 0`, `!BoostbackLocked && missDv < 5 m/s` (`BoostbackCutoffDvMs`), tanks run dry, or the backstop expires.
- **`Glide` ("GLIDE"):** Engine off. While climbing after a small/skipped burn (`BoostbackClimbHold`), holds nose-first along airflow until apex, then runs a single apex recheck (restarting a boostback burn if `apexKm > 3.0 km`).
  - **Vacuum & dynamic-pressure continuity:** above the atmosphere (`q < 10 Pa`), holds the planned orientation, or while climbing the entry attitude mirrored about the horizon, $-(\mathbf v_{\text{air}} - 2v_{\uparrow}\hat{\mathbf r})$ (`VacuumClimbHoldMaxQPa`), which meets retrograde at apogee, and updates `ImpactPredictor` / `_s.GlideTgo` *before* returning so `ThreeDofEngageTgoS` never freezes on `NaN`.
  - **Entry burn (#170, `BoostbackEntryBurn.cs`):** the glide's coast prediction also tracks the entry's loads (`EntryLoads`: peak aerodynamic acceleration, peak dynamic pressure, a Sutton-Graves heat flux $k\sqrt{\rho}\,v^3$ at a 1 m nose radius, and the state where $q$ first reaches the 3-DOF's standby pressure). Over `0.85` (`BoosterEntryLoadShare`) of what destroys the booster (stock's g limit, `0.9 x EffectiveMaxGLoad`, and `200 kPa`), it sizes an entry burn at the predicted interface, as the plan does (`EntryBurn.Size`; from near the apex no null-direction impulse is found), turns to it `25 s` ahead and lights so that the burn, at the structural limit, ends at the interface. It thrusts along the slowing null direction of the impact's velocity Jacobian, re-read from every prediction, so the impact stays where the boostback put it; where no such direction slows it, it burns retrograde and says so. It stops when the coast from where it is stays under the limits (`0.99`), when the propellant is down to what the landing keeps, or when $q$ reaches the 3-DOF's take-over pressure; the 3-DOF's hand-over waits for it. The engine count runs as in the boostback burn. Heating limits nothing: KSA models no aerodynamic heating.
  - **`RETRO BURN` hand-over:** engages [Entry (3-DOF)](scvx/entry.md) in standby pre-planning at `0.5 kPa` (`ThreeDofStandbyQkPa`) with active take-over at `1.0 kPa` (`ThreeDofEngageQkPa`), backed by a time-to-go backstop at `GlideTgo <= 45 s` (`ThreeDofEngageTgoS`).

## Aerodynamic glide steering (`BoostbackGlide.cs`)

Between boostback cutoff and 3-DOF entry take-over, `BoostbackGlide` runs at `10 Hz` (`GlideIntervalMs = 100 ms`):

- Computes `ImpactPredictor.VelocityJacobian` with nominal AoA `2.5 deg` (`GlideNominalAoaDeg`, max `7.5 deg`) and updates `GlideTgo = max(nom.TimeOfFlight.V, 5.0 s)`.
- When `GlideSteerMiss` is enabled and aerodynamic authority exceeds `0.05 m/s^2` (`GlideMinAuthority`, with $L/D \ge 0.02$), a ZEM/PID controller (`GlideKp = 15.0`) requests impact velocity $-\mathbf u_{\text{pid}} / t_{\text{go}}$, mapped via damped $2\times 2$ least squares (`GlideSolveDamping = 1e-3`) to body lift accelerations and inverted to body tilt via 2x2 Newton on `BodyAeroTable` (`GlideTiltOnBodyTable`, 12 iters max) or roll-averaged `GlideAoaForLift`.
- Attitude control runs through AFC's own [AttitudeController](attitude/index.md) (`BoostbackGlideOwnAttitude = true`, fins + RCS).

## Returnable-stage reserve sizing (`AscentRecovery` & `BoostbackOracle`)

Convex ascent sizes each returning booster's propellant reserve inside the ascent optimization itself rather than guessing a fixed fraction:

### Rocket-equation reserve model

For a required boostback impulse $\Delta v_{\text{bb}}$ and entry burn $\Delta v_{\text{entry}}$, `BoostbackOracle.RequiredKg` computes:

$$
m_{\text{res}} = m_{\text{dry,booster}}\!\left[\exp\!\left(\frac{1.25\,\Delta v_{\text{bb}} + 1.2\,\Delta v_{\text{entry}} + 100\ \text{m/s}}{v_{e,\text{bb}}} + \frac{\Delta v_{\text{land}}}{v_{e,\text{land}}}\right) - 1\right],
$$

where $\Delta v_{\text{land}}$ is derived from sea-level terminal velocity $v_{\text{term}} = \sqrt{2 m_{\text{dry}} g / (\rho_0 C_D(0.3, 0) A)}$ as $1.1\,v_{\text{term}}\,a / (a - g)$ with $a = \max(a_{\text{land}}, 1.2 g)$ (or $1.3\,v_{\text{term}}$ if landing acceleration is unknown).
For `OPTIMAL RETURN` (downrange drone ship), $\Delta v_{\text{bb}} = 0$ and only the landing, the entry burn and the `100 m/s` correction reserve are kept.

### Entry burn reserve (#170)

`BoostbackOracle.EntryDv` predicts the booster's coast after its boostback impulse with its loads (`ImpactOptions.TrackLoads`). If a peak passes `AscentRecovery.EntryLimits` (set by the convex ascent to `0.85` of stock's g limit for the booster's own bounding radius, half its swept box's diagonal, and of `200 kPa`), `EntryBurn.Size` finds the smallest impulse at the entry interface ($q$ = `500 Pa`, `EntryInterfaceQPa`) along the slowing null direction of that point's velocity Jacobian that brings the peaks back under: a bracket from the ballistic-entry scaling $\Delta v \approx v\,(1 - 1/\sqrt{r})$, then Illinois regula falsi to `0.005 m/s`, ending on the feasible side. The impulse keeps the impact where the boostback put it, to first order: on the offline check a 688 m/s burn moved it 0.5 km, against 10.8 km for the same burn retrograde. It is priced with `EntryMargin = 1.2` (flown higher up than the interface, gravity puts speed back, held to the structural limit), and its finite-difference slope is added to the boostback's. The plan's status line shows `ENTRY ... m/s (PEAKS ... WITHOUT, ... WITH)` or `NO ENTRY BURN (PEAKS ...)`. A plan with the limit can keep less than one without: it reshapes the climb so the booster separates where a smaller burn will do, and pays for it in orbit (offline: a 163 m/s burn, 7.47 t to orbit against 7.87 t).

### SCvx coupling (`AscentCase`, `AscentSubproblem`)

- `BoostbackOracle.Boostback` propagates the separation state through `BurnDelayS = 15.0 s`, solves minimum-norm impulse via damped Gauss-Newton (`MissToleranceM = 1.0 m`, 40 iters), and applies up to `6` null-space projections (`NullToleranceMs = 0.5 m/s`) for the unique smallest $\Delta v_{\text{bb}}$.
- `BoostbackOracle.Evaluate` computes finite-difference gradients $(\mathbf g_r, \mathbf g_v, g_t)$ with steps `(200 m, 2 m/s, 2 s)`.
- The SCvx subproblem adds a per-stage reserve variable $\Delta R$ (trust box `0.2` canonical mass) and linearised constraint at separation node $k_s$:

    $$
    R_0 + \Delta R + s_{\text{rec}} \ge \bar m_{\text{need}} + \mathbf g_r\cdot(\mathbf r - \bar{\mathbf r}) + \mathbf g_v\cdot(\mathbf v - \bar{\mathbf v}) + g_t(t - \bar t), \qquad s_{\text{rec}} \ge 0,
    $$

    penalised by `RhoRecovery = 1e3` (far above orbital propellant weight `1`) so the ascent never buys payload mass by stranding a booster.

- For side boosters (`FlowShare < 1`), reserving $R$ ends the stage $R / \chi$ early and carries the core's unburned share $R(1/\chi - 1)$ into the next stage.

### Two-lever flight execution and `OPTIMAL RETURN`

1. **UPFG planning (`ApplyAscentReserve`):** raises stage 0's dry mass by `ReserveKg / FlowShare` so UPFG pitches for early separation.
2. **Staging cues (`ShouldStageForReserve` / `ShouldStageForDroneShip`):** stages as soon as remaining booster propellant reaches `ReserveKg`. For `OPTIMAL RETURN`, `BoosterReturn.Compute` freezes the converged separation impact point as the drone-ship target at lift-off; during climb, `ShouldStageForDroneShip` predicts live booster impact at `10 Hz` using the booster's swept aero (`KsaAeroSweep.TryStartBooster`) and stages when impact reaches the drone ship (or at `ReserveKg`, whichever comes first).

## Code map

| File | Main type or method | Role |
| --- | --- | --- |
| [Boostback.cs](../../AdvancedFlightComputer/Features/Guidance/Modes/Boostback.cs) | `StepBoostback`, `UpdateBoostbackPlan` | 4-phase state machine, 2 s -> 5 Hz -> 1 s lock, 3-DOF hand-over |
| [BoostbackGlide.cs](../../AdvancedFlightComputer/Features/Guidance/Modes/BoostbackGlide.cs) | `GlideDirection`, `UpdateGlidePid`, `GlideTiltOnBodyTable` | 10 Hz aerodynamic glide guidance and lift inversion |
| [DroneShipSeparation.cs](../../AdvancedFlightComputer/Features/Guidance/Modes/DroneShipSeparation.cs) | `ShouldStageForDroneShip` | 10 Hz live impact cue for `OPTIMAL RETURN` boosters |
| [PoweredBurn.cs](../../AdvancedFlightComputer/Features/Guidance/Numerics/Flight/PoweredBurn.cs) | `BoostbackShooter.Solve`, `Shoot`, `PoweredBurnSystem` | Finite-burn direct shooting with planetary rotation |
| [ImpactPredictor.cs](../../AdvancedFlightComputer/Features/Guidance/Numerics/Flight/ImpactPredictor.cs) | `ImpactPredictor.Predict`, `VelocityJacobian` | Dual-number RK4 drag coast and co-rotating Jacobian |
| [ImpactSteering.cs](../../AdvancedFlightComputer/Features/Guidance/Numerics/Flight/ImpactSteering.cs) | `ImpactSteering.Correction`, `FreeDirection` | Damped Gauss-Newton impulse and Jacobian null-space |
| [AscentRecovery.cs](../../AdvancedFlightComputer/Features/Guidance/Scvx/Ascent/AscentRecovery.cs) | `AscentRecovery.RequiredKg`, `BoostbackOracle.Evaluate` | Rocket-equation reserve model and finite-difference gradients |
| [EntryLoads.cs](../../AdvancedFlightComputer/Features/Guidance/Numerics/Flight/EntryLoads.cs) | `EntryLoads.Tracker`, `EntryLimits`, `EntryBurn.Size` | Entry peaks on the coast prediction, and the impact-holding entry burn |
| [BoostbackEntryBurn.cs](../../AdvancedFlightComputer/Features/Guidance/Modes/BoostbackEntryBurn.cs) | `StepEntryBurn`, `SizeEntryBurn` | In-flight entry burn in the glide: timing, direction, cutoff |
| [BoosterReturn.cs](../../AdvancedFlightComputer/Features/Guidance/Scvx/Ascent/BoosterReturn.cs) | `BoosterReturn.Compute` | Ground-fixed return tracks and `OptimalReturn` site placement |
