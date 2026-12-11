# What the models leave out

Three models fly a belly-flopper from the glide to the tower or the pad, and none of them is the game:

- **the bellyflop glide model** (`BellyflopModel`, planned by `BellyflopPlanner`): a 3-DOF point mass in the rotating site frame, attitude a control, air force from the belly-first body table with the flaps at rest. See [Orbital entry and bellyflop](orbital-entry.md);
- **the 6-DOF touchdown model** (`Dynamics6Dof`, `BodyAero6Dof`): a rigid body in the site frame, treated as inertial, with uniform gravity. See [Touchdown guidance (6-DOF)](scvx/touchdown.md);
- **the control and tracker layer** that flies a plan: `Tracker6Dof`, the attitude feedback `AttitudeFeedback6Dof` (PD with an integral), the gimbal and RCS allocators, and the fallback rules after the plan. See [Touchdown guidance on the craft](scvx-bridge.md).

This page lists what the game does that these models do not, where the difference goes instead, and what should be modelled in its place. It comes from a read-only review of 2026-12-05 (tree at 79c4d092). Every point was checked against the code by two separate reviewers; where they narrowed or refuted a claim, this page gives the narrowed form, and the [last section](#claims-that-did-not-hold) lists what was dropped. Code is cited as `File.cs:line` relative to `AdvancedFlightComputer/Features/Guidance/`. The line numbers drift.

None of the corrections on this page was in the code when it was written (2026-12-06). It is a list of work, not a record of it: move an item out when it is done.

## The ledger

Each force and moment, in each model. **Once** means it is modelled and counted once. **Missing** means the model does not have it. **Approx.** means the model has a simpler form of it. Where a missing or approximate term ends up is in the cell and in [Where the residuals go](#where-the-residuals-go).

| Term | Bellyflop glide model | 6-DOF touchdown model | Control and tracker layer |
| --- | --- | --- | --- |
| Gravity | **Once**: central, inverse square | **Approx.**: uniform at the site, plus AccelBias | — |
| Coriolis and centrifugal | **Once** | **Missing** (`Dynamics6Dof.cs:232`); learnt by AccelBias | — |
| Body air force | **Once**: belly table, flaps at rest, times ForceScale | **Once**: four table families blended, shares sum to 1 | — |
| Air force 20-28 deg off engine first | — | **Approx.**: engine-first tables read past their 20 deg edge | — |
| Flaps' trim force | **Missing** (`KsaBellyflopSetup.cs:66`) | **Once**: each fin at its deflection | — |
| Lift against drag | **Approx.**: one \|F\| ratio scales both (`Bellyflop.cs:114`) | **Once**: separate coefficients | — |
| Force that does not depend on airspeed (buoyancy, if any) | **Missing**, and not learnt | **Missing**; learnt by AccelBias | — |
| Skin friction, Reynolds number | **Approx.**: sea-level tables | **Approx.**: the same tables | — |
| Engine thrust | — | **Once**, with the back-pressure correction | **Once**; the tracker scales it by $m_\text{now}/m_\text{plan}$ |
| Engine response to the throttle | — | **Approx.**: instant; the bias estimator subtracts the curve's thrust at the commanded throttle | — |
| RCS force, odd part | **Missing**, and not learnt | **Once** (`Ksa6DofSetup.cs:321`) | The feedback's share is learnt by AccelBias |
| RCS force, even (one-way) part | **Missing** | **Missing** (`Ksa6DofSetup.cs:320`); learnt by AccelBias | — |
| Gimbal moment | — | **Once** | **Approx.**: the re-solve anchor carries the feedback and its integral (`Ksa6DofGuidance.cs:2619`) |
| Engine rest moment, coupled roll | — | **Once** | **Once**: the allocator subtracts the coupled roll |
| Air moment | Roll trim only, for the bank limit | **Once**, plus MomentBiasPerPa, one body-axis constant per pascal | The integral can overlap the bias for a moment, at most about $0.225\,I$ |
| Moment reference at the present CoM | — | **Approx.**: CoM shift frozen at build and at the rebuild at ignition | — |
| Damping, moment limiter, gyroscopic | — | **Once** | **Once** |
| Pitch trim | **Missing**: only roll trim is checked (`Bellyflop.cs:258`) | — | — |
| Flap travel kept back from the plan | — | Range times surfaceShare, rate times torqueShare | **Missing**: the feedback has no fin channel |
| Cosine loss of the feedback's extra deflection | — | — | **Missing** (`Ksa6DofGuidance.cs:2627`), up to about 2 % |
| CoM, inertia and engine arm over the horizon | — | **Approx.**: refreshed each solve, constant within it | — |
| Tower's sprung strips | — | **Missing**: the plan ends on the rail top; learnt by AccelBias until flying to contact | — |
| Solve latency | — | — | **Approx.**: each plan is flown from $t$ = its latency (delay compensation off) |

Nothing is counted twice in steady flight. The one overlap is a transient one between the feedback integral and the moment bias; see [Integral and moment bias](#integral-and-moment-bias).

## One bias for everything

Most of what the 6-DOF model leaves out of the force goes to one place: **AccelBias**, a single site-frame vector learnt with a 2 s low-pass from measured acceleration less the model's thrust, air force, plan RCS force and gravity (`SixDof.cs:932-950`). Each re-solve adds it to gravity at every node of the plan, coast, flip and burn alike (`Ksa6DofGuidance.cs:407-410`; the coast too since 2026-11-29, `Scvx6DofSolver.CoastFollowsDyn`). See [Offset-free bias](scvx/touchdown.md#offset-free-bias).

On the catch flights its typical value was **0.66 m/s² upward**, and nothing in the repo says what it is. The coast's air model matched the game to 0.02 m/s² (AERO CHECK, `Scvx6DofSolver.cs:253-256`). The terms known to be missing do not add up to it:

- The rotating frame's terms are about 0.03 m/s² (centrifugal) and at most 0.015 m/s² (Coriolis at 100 m/s).
- The RCS's one-way force is 0.1-0.2 m/s², but mostly along the body axis: horizontal belly first, so not the vertical residual of the coast.
- Buoyancy of air, if KSA applies it, would be a few tenths of a m/s² on a Starship-sized hull and vertical. It is the best candidate, but AERO CHECK cannot see it (it subtracts a crawl-speed baseline, which removes any force that does not depend on airspeed), and no one has checked that KSA applies buoyancy in air at all. The only buoyancy inputs visible in the repo are the ocean's.

Why it matters to split it. One constant is the right structure for a force that is fixed in the site frame and does not change with the flight regime: gravity's error, centrifugal, buoyancy. It is the wrong one for a force fixed to the body (the RCS's one-way push turns 90 deg through the flip), one that scales with dynamic pressure (an air-force error dies away as the ship slows), one that scales with thrust (absent in the coast, present from ignition), or one that scales with velocity (Coriolis falls to zero). Each plan carries today's value unchanged into a burn whose attitude, dynamic pressure and thrust differ. The estimate re-learns through the flip, and the ignition search re-runs until the engine is lit, so the value is not locked at the coast. But the ignition is chosen on a plan that assumes the coast's residual holds through the burn. Whether the residual actually changes at the flip has not been measured; the offline proof of the ignition search used a constant bias (0 and ±0.3 m/s², `IgnitionSearch.cs:9-12`). A tie between the bias and the ship's 0.5 s lag behind its plan is not shown either.

The first step is cheap and changes nothing in flight: **log the residual split by phase** (coast, flip, burn) with the crawl-baseline force from `KsaAeroSweep.TryLiveAero` ($|d_0|$) beside it. Then model the parts that have a known structure (the RCS's one-way force, buoyancy if it exists, Coriolis) and subtract them in `UpdateAccelBias`, so that what is left in the site-frame constant is only what has no better home.

## Where the residuals go

| Where | What it is | What it absorbs now |
| --- | --- | --- |
| **AccelBias** (`SixDof.UpdateAccelBias`) | One site-frame vector, 2 s low-pass, ±5 m/s² per axis, constant within each solve | Coriolis and centrifugal, the RCS's one-way force and the feedback's RCS force, buoyancy if any, thrust-model error, a dead relight's missing thrust, the strips' push before flying to contact |
| **MomentBiasPerPa** (`SixDof.UpdateMomentBias`, `BodyAero6Dof.cs:315-321`) | One body-axis moment per pascal, learnt above 300 Pa with a 1 s time constant, the same at every node | The air moment's error at the present attitude and fin deflection; the moment of the CoM's travel since the last build |
| **ForceScale** (`Bellyflop.MeasureBellyflopForceScale`) | One ratio of the game's to the model's air-force magnitude, 0.5-2, 5 s low-pass | Density and table errors, the flaps' trim force, skin friction at altitude; not their direction |
| **The catch thrust reserve** (`CatchThrustReserve`, r 0.10-0.45, default 0.30) | A share of the lit group's thrust the plan may not use before ignition (LitShare 0.90 after) | The ship lagging its plan, sized on a hand-set 1.5 s lag; moves the ignition earlier |
| **The feedback integral** (`AttitudeFeedback6Dof`) | Integral of attitude error while burning, capped at 0.1 rad of P torque (about $0.225\,I$ per axis) | Any steady moment the plan does not carry: an off-centre engine's rest, the air moment's error before the bias has it |

The catch's TorqueShare 0.6 (`CatchTurnAuthority.cs:5-12`) is not one of these. It keeps 40 % of the gimbals' authority at floor thrust for the feedback; it is not a margin for a moment the model gets wrong.

## Forces the 6-DOF model leaves out

### RCS one-way force

- **The game.** The Starship's hot-gas thrusters fire mostly one way. A torque either way brings a net push along the body axis, 0.1-0.2 m/s² (the 2026-11-28 audit quoted at `Ksa6DofSetup.cs:319-320`; not measured separately since).
- **The models.** The 6-DOF models the odd part of the RCS force, $(f_+ - f_-)/2$ per N m, and drops the even part $(f_+ + f_-)/2\,|\tau|$ on purpose: a model of it needs one-way controls, which the conic solver handles badly. Bellyflop models no RCS force at all.
- **Where it lands.** AccelBias, as a site-frame constant. Belly first the push is horizontal in the site frame; engine first it is vertical. Promotion from standby zeroes the sideways bias when the gimbal direction is measured (`SixDofStandby.cs:566-567`), and the 2 s filter re-learns it after the flip.
- **The correction.** Treat it as a known force per node: in each SCvx iteration evaluate $(f_+ + f_-)/2\,|\tau_\text{rcs}|$ on the reference's RCS torque and add it to the dynamics as a fixed term, re-evaluated each iteration like the air. Subtract the same term, for the plan's own RCS torque only, in `UpdateAccelBias`. The even force of the feedback's RCS command stays in the bias, as its odd force does now.
- **Priority: medium.** It is the largest known term with the wrong structure in the bias.

### Buoyancy and other forces that do not depend on airspeed

- **The game.** Unknown. The aero sweep and `TryLiveAero` subtract the wrench at a crawl of 0.01 m/s from every sample, which takes out "everything that does not depend on airspeed - buoyancy" (`KsaAeroSweep.cs:985`, `:1913-1915`). Whether KSA applies buoyancy in air, and where, has not been checked.
- **The models.** Neither model has it. The 6-DOF's tables, the moment-error integrator's "game" moment and AERO CHECK all exclude it.
- **Where it lands.** The force, in AccelBias. On the bellyflop path the standby learns it and promotion keeps the vertical part, so it is missing only from cold solves. A moment, if KSA applies the force away from the centre of mass, would be invisible to the model and to the moment-error integrator alike; only the feedback would meet it.
- **Size.** For a hull of about 3,000 m³, $\rho V g$ is 35-40 kN at sea level: a few tenths of a m/s². Unmeasured.
- **The correction.** Log $|d_0|$ (force and torque) from `TryLiveAero` first. If it is significant, add $\rho(h)\,V\,g$ upward in the site frame and its moment about the CoM, with $V$ and the centre of buoyancy from the crawl wrench.
- **Priority: low**, but the log is the cheapest way to explain part of the 0.66 m/s².

### The rotating frame

- **The game.** The site frame turns with the body. The state's velocity is surface-relative (`KsaFrameBridge.cs:122-123`).
- **The models.** Bellyflop and the 3-DOF carry $-2\boldsymbol\omega\times\mathbf v$, the centrifugal term and central gravity (`BellyflopModel.cs:59-68`). The 6-DOF treats the frame as inertial with uniform gravity, by design ([touchdown.md](scvx/touchdown.md), "At a glance").
- **Where it lands.** AccelBias. The bias is a finite difference of the rotating-frame velocity, re-learnt every step, so it takes the centrifugal term (constant near the site) whole and Coriolis at the present speed. What is left is the change in Coriolis within one plan as the burn slows the ship, and the first seconds of a cold solve.
- **Size.** Centrifugal about 0.034 m/s² on an Earth-sized body, absorbed. Coriolis at most about 0.015 m/s² at 100 m/s: up to about 0.5 m open-loop over a 15 s plan, centimetres at touchdown once re-solves take it up.
- **The correction.** Add $-2\boldsymbol\omega\times\mathbf v$ (linear in $\mathbf v$; dual numbers give its Jacobian) to `Dynamics6Dof.F`, with $\boldsymbol\omega$ in the site frame as `KsaBellyflopSetup.cs:30` already computes it, and subtract it in `UpdateAccelBias`. The centrifugal term gains nothing while the bias is on. It would also make the two models agree at the hand-over.
- **Priority: low.**

### Thrust delivered against thrust commanded

- **The game.** The estimator subtracts the engine curve's thrust at the last commanded throttle (`SixDof.cs:2504-2507`), not the live reading `KsaEnginePerf.LiveEngineThrust` (`EnginePerf.cs:47`).
- **The models.** The plan assumes the commanded thrust from the ignition node on, with no lag.
- **Where it lands.** AccelBias, if the two differ. No throttle lag or ignition ramp in KSA's liquid engines is shown in the repo; the "lag" at `SixDof.cs:3053` compares a previous-step reading. With the 2 s filter a one-frame mismatch is about 1 % of its size. What does reach the bias in full is thrust that never comes: the catch relight that "produced no thrust, for an unknown reason" ([The last metres](catch/contact.md)), starvation, a failed light. The bias then learns phantom force up to its 5 m/s² clamp.
- **The correction.** Log `LiveEngineThrust` against the command for a few ignitions and throttle steps. Use it in `UpdateAccelBias` if they differ, or at least refuse to learn while commanded thrust is absent.
- **Priority: low.**

### The tower's sprung strips

- **The game.** Each rail carries a spring and damper 0.40 m above its top (`CatchAimRules.cs:185`, [The tower](catch/tower.md)). On the flown catches one strip bore alone for 0.25 to 0.43 s, at 12 to 35 % of the weight, with the engine lit.
- **The models.** The plan ends with the pins on the rail top (`ApproachClearanceM = 0`, `CatchAimRules.cs:16`), deliberately, after the 0.3 m clearance broke up five of five ships (07:31). The strips are not in the plan.
- **Where it lands.** AccelBias, which has no contact gate (`SixDof.cs:885`): about 0.2-0.6 m/s² upward during the last part of the plan. It stops updating once flying to contact starts (`SixDof.cs:2126-2130`). The drop rule uses raw gravity; Starship never reaches SinkToContact (floor thrust-to-weight 0.98-1.02 on the flown catches). What remains is a stale upward bias carried into a re-solve, a wave-off divert, or the no-plan law if the ship sinks faster than about 1 m/s in the stroke. Listed as open on [The last metres](catch/contact.md).
- **The correction.** Freeze `UpdateAccelBias`, keeping its last value, once the lower pin is within a strip's stroke or ExternalContact reports a bearing strip. A strip model on the last nodes, from the tower's declared constants, is the fuller fix.
- **Priority: low.**

### Air force past the engine-first tables' edge

- **The game.** Real air at 20-28 deg off engine first, through the end of the flip.
- **The models.** The engine-first grid ends at ±20 deg (`KsaAeroSweep.cs:73`), but its fade runs from 20 to 28 deg (`BodyAero6Dof.cs:189-190`), so the tables are extrapolated linearly over the fade: weight about 0.88 at 22 deg and 0.5 at 24 deg. Only when α or β alone passes 20 deg. On a belly-flopper this pushes aside the flip band's 5 deg data. [Touchdown](scvx/touchdown.md) says the tables end at 28 deg; they end at 20.
- **Where it lands.** The force error in AccelBias, the moment error in MomentBiasPerPa, for about a second of the flip.
- **The correction.** Fade from 12-14 deg to 20 deg, at least where band tables exist, or widen the grid to 28 deg.
- **Priority: medium-low.** The size of the error is not measured.

## Moments

### The air moment's error is one constant

- **The game.** The air moment's error changes with attitude and flap deflection. Before the flip-band tables, a Starship's flip was planned on a moment 0.5 to 1.2 MN m off the game's between 115 and 45 deg of tilt, the flaps credited three times what they gave (2026-11-24, `SixDof.cs:2733`).
- **The models.** MomentBiasPerPa is one body-axis moment per pascal, learnt at the present attitude and fins (`SixDof.cs:2765-2767`) and applied at every node (`BodyAero6Dof.cs:315-321`). It shifts the moment but not its slope: a gain error in the fins' effectiveness is not corrected at the margin.
- **Where it lands.** The rest of the horizon carries the present error, mostly mid-flip at high dynamic pressure. Re-solves re-learn it at each new attitude with about 1 s of lag, and it fades with $\bar q$ in the burn. How much attitude dependence is left after the flip-band tables (CHANGELOG, "Touchdown reads a belly-flopper's belly-first tables...") has not been measured, and the integrator's effect has not been flown.
- **The correction.** Learn it per attitude band (10-15 deg bins across the flip, read at each node's attitude), and a multiplicative effectiveness per fin from two deflections. Better, fix the band and flap tables where AERO CHECK points.
- **Priority: low-medium.**

### CoM-dependent terms frozen at build

- **The game.** The Starship's header tank drains over the burn and its CoM comes 1.1-1.4 m nearer the engine (`Ksa6DofInputs.cs:31-33`).
- **The models.** Each solve refreshes the inertia and the engine arm `LArm` (`Ksa6DofGuidance.cs:393-394`). The aero moment's CoM shift (`ComShift`, `Ksa6DofSetup.cs:517-518, 535`), the thrust moment per newton and the gimbal trim tangent (`:778-785, 851-852`) are set only in `TryBuild`: at engage and, for a catch, at the rebuild just after ignition (`SixDof.cs:441-442`). The comment at `Ksa6DofSetup.cs:778` says each re-solve has the thrust moment; it does not, though for axial thrust the axial CoM travel leaves $\mathbf r\times\mathbf F$ unchanged, so the frozen thrust moment is close to right.
- **Where it lands.** The aero moment of the CoM's travel since the last build goes to MomentBiasPerPa. The gimbal cone and feedback centre are off by $(L_\text{live}/L_\text{build} - 1)$ of the trim: about 6 %, zero for a balanced cluster.
- **The correction.** Carry the CoM shift and the thrust moment per newton in `Ksa6DofInputs` and apply them in `CommitInputs` as `LArm` is; express the trim per newton so it does not depend on $L$. Fix the comment.
- **Priority: low.**

### CoM, inertia and arm over the horizon

- **The game.** The same drain moves them through each plan's horizon.
- **The models.** `Dynamics6Dof` has one `LArm` and one inertia for every node. The catch's end height uses the present CoM (`CatchAim.cs:272-274`).
- **Where it lands.** Plans solved before the header tank is dry (coast, ignition search, early burn) end high by the drain still to come, about 1 m, on the conservative side. Every warm re-solve moves the end height to the live CoM (`FollowTargetHeight`), and the tank runs dry 34-78 m above the catch, so the plans flown at the end finish at the right height. A known approximation (`Ksa6DofGuidance.cs:1764`).
- **The correction.** Predict the end CoM from `PublishedEndMass`, and make arm and inertia functions of node mass.
- **Priority: low.**

## The bellyflop glide model

### Flap trim force and one magnitude scale

- **The game.** The flaps hold the glide at a trim deflection that changes with pitch, bank and Mach, and their force is part of what the ship feels.
- **The model.** Bellyflop reads only the belly body table with the flaps at rest (`KsaBellyflopSetup.cs:23, 54-73`). The surfaces' belly force deltas are never read; their moments only set the bank limit. The game's force comes in as one ratio of magnitudes, clamped 0.5-2 and smoothed over 5 s, applied to lift, drag and side force alike at every node (`Bellyflop.cs:110-114`, `BellyflopModel.cs:88`). The entry's L/D scale is frozen during bellyflop (`OrbitalEntry.cs:309`).
- **Where it lands.** ForceScale, as a magnitude. A change in direction (lift against drag) is not seen, and a ratio measured at the present attitude mis-scales parts of the plan flown at another pitch. Each 1 s re-solve re-measures it, so the error is the one built up within a plan's horizon, mostly toward the belly-flat last 30 s, plus a mismatch with the 6-DOF's per-fin force at the hand-over. Not quantified.
- **The correction.** Add the surfaces' force at the trim deflection each node needs, as the 6-DOF does. At least learn drag along the airflow and lift across it separately (the L/D pattern, or `KsaPointMassModel`'s LiftScale/DragScale split).
- **Priority: medium.** It is the main force the glide model is known to lack.

### Pitch trim is never checked

- **The game.** The flaps may not reach the pitch moment a planned angle needs.
- **The model.** Before each solve the bank limit is set from roll trim at the present pitch and Mach (`Bellyflop.cs:201, 258`), with 40 % of the flaps' reach kept back (RollTrimShare 0.6). Pitch is bounded only by the static settings (BELLYFLOP PITCH UP 55 deg, BELLYFLOP PITCH DOWN 20 deg).
- **Where it lands.** Nowhere: a node the flaps cannot trim is flown short, or the RCS takes it.
- **The correction.** Tabulate the bank and pitch limits over (Mach, α) from the belly body and surface moments, and apply them per node from the reference's Mach and α.
- **Priority: low.**

### Forces that are not air

- **The game.** Bellyflop flies hard on the RCS (98 kg/s at times, `Bellyflop.cs:253`).
- **The model.** `BellyflopModel.Derivative` has gravity, the rotating frame and the air only. `TryLiveAero`'s crawl subtraction removes the RCS from the force ForceScale measures, so it is neither modelled nor learnt.
- **Where it lands.** Nowhere until the 6-DOF standby takes over 45 s before the ground; it models the RCS's odd force and learns AccelBias. The net RCS force is mostly zero-mean, since the bank limit keeps a steady roll torque off the thrusters.
- **The correction.** A smoothed residual acceleration in `BellyflopModel.Derivative`, as the 6-DOF's AccelBias, with ForceScale learnt from the air part alone.
- **Priority: low.**

### Reynolds number and skin friction

- **The game.** The skin-friction law takes density and temperature.
- **The models.** The sweep flies every sample at sea-level density and temperature, at the sea-level speed for each Mach row (`KsaAeroSweep.cs:977-981`). `Atmosphere.ReynoldsNumber` and the sampled viscosity exist but have no production callers. Both models use these tables.
- **Where it lands.** ForceScale in bellyflop, with a 5 s lag; AccelBias in touchdown.
- **The correction.** Sweep one or two more density rows at altitude and interpolate, or scale the friction share by a $C_f(\mathrm{Re})$ law from the sampled viscosity.
- **Priority: low.**

### BELLYFLOP AIM SHORT

- **The game.** The flip and landing burn cover ground that depends on the vehicle, its speed and the wind.
- **The model.** Bellyflop aims a fixed **BELLYFLOP AIM SHORT** (50 m, `VehicleAutopilotState.cs:1988`) short of the target, on the tower's side of a catch that declares its open side, and plans its fall to the ground. LEVEL BY THE END makes the last 30 s a near-vertical fall at 0.1-0.4 m/s across, so ending at the ground rather than at ignition moves the hand-over point very little.
- **Where it lands.** The touchdown standby takes the difference. With 0 m the standby often found no plan (commit 50988fbc); 50 m fixed that for the Starship. Other vehicles and speeds are untested.
- **The correction.** Not obvious. Taking the offset from the standby's ignition-to-end travel was argued against when the setting was added (CHANGELOG, "Bellyflop aims short of the site for the flip"): that travel depends on where the plan starts.
- **Priority: low.**

## Catch geometry the plan simplifies

### The funnel holds the CoM, not the pins

- **The game.** The arms catch the pins, about 13-15 m above the CoM in flight.
- **The model.** The funnel rows and their merit use the CoM's distance from the axis (`Scvx6DofSubproblemScs.cs:1405-1428`, `Scvx6DofSolver.cs:887-890`), as documented (`CatchCorridor.cs:54`). The terminal node is upright, but softly (late tilt priced above 1 deg).
- **Where it lands.** The pins can end $h_\text{fit}\sin\theta_\text{end}$ off the axis, about 0.25 m per degree, while the CoM-based end and ignition-search tests pass. The live wave-off, reach and cradle rules measure the pins.
- **The correction.** Constrain the fitting point at the end node, CoM + $h_\text{fit}R(\mathbf q)\hat{\mathbf z}$, with the keep-outs' point machinery.
- **Priority: low.**

### Keep-outs at four hull points

- **The model.** Each keep-out box is kept from four points on the hull axis (`CatchCorridor.cs:406-407`): engine base, CoM, and two above. A box can sit across the hull between two points. With the shipped KSAStarbase file (no upright window, so the boxes grow by the full clearance) the upright straddle needs points more than about 23 m apart, roughly the engine-base-to-CoM gap, so it is about closed; it stays open for tilted crossings of a box corner, for files with a hard upright window, and for thinner boxes. Separately, the rows are linearised in position only, not attitude (`Scvx6DofSubproblemScs.cs:1349-1361`), and the ratio test cannot see the violation.
- **The correction.** Choose the point spacing from the smallest grown box; add the attitude derivative of each hull point to its rows.
- **Priority: low** for the spacing; the attitude derivative is a medium bug on its own.

### The pins-miss predictor ignores body rates

- **The model.** `CatchMissWithoutBudget` advances the CoM but not the attitude (`SixDof.cs:1929-1935`), so a tilt rate's sideways motion of the pins (about 0.45-0.5 m/s at 2 deg/s) is missed. The error is multiplied by the plan time left in the live-plan wave-off checks. The stall rule is not affected: it judges the pins' own height.
- **The correction.** Pins' velocity $\mathbf v_\text{com} + R(\mathbf q)(\boldsymbol\omega\times h_\text{fit}\hat{\mathbf z})$.
- **Priority: low.**

## The control and tracker layer

### Integral and moment bias

- **What happens.** The attitude feedback's integral and the moment-error integrator can both pick up the air moment's error. In steady flight nothing is counted twice: the integral is driven by attitude error against a plan that already carries the bias. A transient overlap remains when the bias steps (after a run of refused re-solves, or when a per-pascal bias lags a misfit that changes with attitude), and the integral is a fixed torque while the bias fades with $\bar q$. The integral only runs while the engine burns.
- **Size.** At most $0.225\,I$ per axis (0.1 rad of P torque), usually a fraction of that.
- **The correction.** When `CommitInputs` folds a new MomentBiasPerPa or thrust moment into the model, bleed the integral by the torque it absorbed. Do not subtract the integral from the bias's target.
- **Priority: low.** The two reviewers disagreed on whether it counts at all.

### The integral cannot see the allocator

- **What happens.** The integral's anti-windup flag sees only the feedback's own room model (`AttitudeFeedback6Dof.cs:167`). The allocator's scaling (`SaturationScale`, `WeakAxisScale`) and gimbal slew lag are measured but only logged. Roll is the worst case: the feedback books roll room the allocator then gives up first.
- **Size.** Capped at the same $0.225\,I$ per axis, reached in 3-8 s of a 2-5 deg error under saturation.
- **The correction.** Pass the last pass's achieved fraction into the feedback and freeze integration on any axis that falls short in the sign of the error, as `AttitudeController` does with its shortfall.
- **Priority: medium.**

### The gimbal anchor carries the feedback

- **What happens.** A warm re-solve's node-0 gimbal box is centred on the last demanded torque, feedback and integral included (`Ksa6DofGuidance.cs:2609-2619`). Where the plan wants node 0 more than one band (0.3 s of slew) away, the integral's part is counted in the plan and again by the feedback. When the allocator saturates, the anchor overstates where the gimbals are. Catches pass no anchor except after a rebuild without a coast.
- **The correction.** Anchor on what the gimbals give (measured angles), or bleed the integral by what node 0 absorbed; clip the anchor into the plan cone.
- **Priority: low.**

### Cosine loss and mass scaling

- **What happens.** The commanded thrust magnitude counts only the plan's lateral thrust (`Ksa6DofGuidance.cs:2577, 2627`); the feedback's extra deflection loses up to about 2 % axially. The tracker scales the plan's thrust by $m_\text{now}/m_\text{plan}$ but not the air and RCS forces that share the same $1/m$ (`Tracker6Dof.cs:74`), about 0.01 m/s².
- **The correction.** Add the feedback's lateral force to the current-node plan force before the magnitude: $l_x = t_x - \tau_{fb,y}/L$, $l_y = t_y + \tau_{fb,x}/L$. Not the led torque, which carries the coupled roll and the trim. Add the model's axial air and RCS force times $(m_\text{now}/m_\text{plan} - 1)$.
- **Priority: low.**

### The flaps are flown from the plan only

- **What happens.** For the fins, the plan gets a share of the range (surfaceShare) and the rate (torqueShare), and the rest is said to be "kept for the feedback" (`Ksa6DofSetup.cs:863-866`). But `AttitudeFeedback6Dof` has only gimbal and RCS outputs, and `Ksa6DofGuidance.Command` writes each fin's plan deflection directly (`:2552`). So in the 6-DOF coast and flip the feedback has only the RCS, and the flap travel kept back goes unused. Bellyflop, by contrast, flies its flaps through `AttitudeController`, which splits the torque demand between the surfaces and the RCS (`KsaAeroTorqueControl.Command` with the RCS as backup). Range and rate are also scaled by different shares, and a share of deflection is not a share of torque.
- **The correction.** Give the feedback a fin channel: a per-fin increment from the fin tables' local slope at the flown state, with room from the hardware range less the plan's deflection, capped by the rate left over. Routing the feedback's leftover torque through the same surface-and-RCS split the attitude controller uses would be another way; it has not been tried. If neither, fix the comment.
- **Priority: medium.**

### Solve latency

- **What happens.** A warm re-solve starts from the state at dispatch and its plan is stamped with the dispatch time, so its first 0.03-0.06 s (0.13-0.29 s on a loaded machine) is never flown. Delay compensation (`AFC_X_SOLVE_LEAD=1`) is off by default and never runs in the coast. The coast loses nothing: ignition is anchored at SolveTime + Coast in absolute time.
- **Status.** An A/B was run (CHANGELOG, "Touchdown experiment: delay-compensated re-solves"): better sideways speed and tilt at contact, not sink.
- **Priority: low.** The open question is whether to turn it on for the powered burn.

## Margins that stand in for models

### The catch thrust reserve

- **What it is.** A catch's plan may use only $1-r$ of the lit group's thrust until ignition, with $r$ sized so a ship running `LagS` late can still stop: $1/a_n = 1/(a-g) + 2\tau/v_b$ (`CatchThrustReserve.cs:9-16`). `LagS` = 1.5 s is hand-set after the 12:01 flight, documented as such ([Approach](catch/approach.md)); the measured lag on the 11:27 catch was 0.5 s. No caller passes a measured lag, so the reserve is a constant. After ignition the ceiling is LitShare 0.90.
- **The gap.** It is sized on raw site gravity (`Ksa6DofSetup.cs:606, 829`) while the plan flies gravity plus AccelBias. Since $r$ falls as $g$ rises, an upward bias makes the reserve slightly too small (about 0.31 against 0.33 on the 11:27 numbers): ignition slightly late, the unsafe side.
- **The correction.** Pass `siteGravity` less the plan's vertical bias, clamped as the floor's hover line is (`:616`). Later, measure the lag in flight (the time shift between planned and flown velocity over the burn) and pass it with a low floor, so removing the causes gives the margin back.
- **Priority: low.**

## Priorities

1. **Log before modelling.** AccelBias by phase, with the crawl-baseline wrench beside it, and `LiveEngineThrust` against the command. Changes nothing in flight; names the 0.66 m/s².
2. **Medium:** the RCS one-way force as a known term; the flaps' trim force (or a lift/drag split) in the glide model; a fin channel for the feedback; the integral's anti-windup seeing the allocator.
3. **Medium-low:** the engine-first fade inside its data; the air moment's error per attitude band.
4. **Low:** Coriolis in the 6-DOF; buoyancy if the log finds it; freezing the bias on the strips; the reserve on the plan's gravity; CoM terms at commit and per node; pitch trim; Reynolds number; the funnel at the pins; the keep-out spacing; the pins-miss predictor; the anchor, cosine loss and mass scaling; bellyflop's own residual.

## Claims that did not hold

The review raised these and its checks dropped or narrowed them:

- **Missing Coriolis costs 1-2 m at the catch.** No: the bias takes it at the present speed; the residual is centimetres.
- **Solve latency puts the coast's ignition 10-25 m off.** No: ignition is anchored in absolute time.
- **TorqueShare 0.6 is a workaround for the moment error.** No: it is gimbal authority at floor thrust.
- **The integral and the moment bias count the same moment twice.** Not in steady flight; only the bounded transient above.
- **The strips' push makes the drop rule under-thrust.** Mostly unreachable: the bias freezes when flying to contact, and the drop rule uses raw gravity.
- **The stall rule ignores body rates.** No: it judges the pins' height from the attitude. Only the pins-miss predictor does.
- **The cosine loss also has a lead error.** No: the lead is the gimbal's own ramp delay.
- **The bias holds a 10.3 % thrust shortfall.** That note (`Ksa6DofGuidance.cs:422`) is history: the estimator now takes delivered thrust from the engine curve.
- **The cut supervisor can cut beside the arms.** Not with any shipped site file; documented as a latent case on [The last metres](catch/contact.md).
