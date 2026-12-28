# Mission planner: constraints and planet blocks (design)

Status, 2026-12-27: all steps of the [order of work](#order-of-work) are built. Nothing of steps 0 to 8 has been flown in the game. [What is not built](#what-is-not-built) lists the rest. The text below is the design as it was written, so some of it differs from what was built. How the planner works today: [Transfer planning](transfer-planning.md).

## The proposal in short

1. **An event is a visit, not a goal.** It says where, by what means (gravity, engine or air) and what holds afterwards (pass on, orbit, ground or craft). Every combination with a price is allowed.
2. **Every quantity of a visit is FREE, SET or LIMITED.** The solver picks the free ones and says what decided them. Active limits are never broken.
3. **A planet and its moons are one block with one contract:** arrival date and velocity in, departure date and velocity out, a cost, and the active limits. The Sun search only sees that contract.

Aerocapture at Titan straight from the arrival already works. Together these also cover aerocapture at Saturn into an orbit that meets a moon, moon flybys on the way in or out, and flybys with a fixed periapsis or plane, without a special case for each.

**Out of scope:** N-body propagation, low thrust, automatic choice of moon tours, several craft in one plan.

## What is wrong today

The first list is what steps 0 to 3 fixed, and the second what steps 4 to 8 fixed.

| Fixed | How |
| --- | --- |
| Means and outcome were one value, `PlanGoal` | `PlanEvent` has `Means`, `Then` and `Lowers` |
| The penalty of an arrival was thrown away when the craft goes on from there | The grid and `PlanSolver.Evaluate` count it. See [the example below](#an-arrival-the-craft-cannot-bear). |
| No aerocapture at a moon straight from the arrival | `DirectToMoon` accepts it, and `EntryWindow` searches past 30 deg |
| Broken limits did not show | `PlanCheck` finds them, and the event says **OFF LIMIT** |

| Fault | Where | Effect |
| --- | --- | --- |
| A moon needs an event at its planet first | `PlanEdit.Fix`, `DirectToMoon` | No capture by way of a moon. A straight arrival works only if the moon is the last stop. |
| Limits are prices, 300 m/s per day | `PlanSolver.Evaluate`, `PlanTour.Fly` | A plan can arrive after **LIMIT ARRIVAL** and count as solved. It says **OFF LIMIT**. |
| The search about the star does not see dates asked for at a moon | `StarEvent`, `MoonCost` | See [the finding below](#latest-arrivals-at-moons) |
| An inclination that can't be reached is moved to the nearest one | `PlanCosts.PlaneThrough` | The event says **OFF LIMIT**, but the plan still counts as solved |
| The estimate to a moon ignores **INC** and **TOUR PE ALT** | `MoonCost` | The dates are chosen for another problem than the one asked |
| A departure after a stop is priced by speed only | `BurnFromOrbit` | See [the example below](#a-departure-from-the-wrong-orbit) |
| The route search does not know the price of a moon | yarnball, `RouteSession.Beyond` | A route that pays off only at the moon can be dropped before it is priced |

### An arrival the craft cannot bear

Earth, Mars by air into a 20,000 km apoapsis, L/D 0.35, planned offline:

Before step 0:

| Craft limit | Mars is the last event | Mars, then back to Earth |
| --- | --- | --- |
| 1.0 g | Picks a slower arrival, 3.35 km/s, inside the entry window | Keeps 4.38 km/s, which has **no** entry window |
| 0.7 g | Finds no arrival with a window. 9,000 m/s penalty. | No window either, and no penalty |

All four showed **GO** in the event bar.

Now:

| Craft limit | Mars is the last event | Mars, then back to Earth |
| --- | --- | --- |
| 1.0 g | 3.33 km/s, a window of 1.0 km. **THIN WINDOW** | 3.33 km/s, a window of 1.1 km. **THIN WINDOW** |
| 0.7 g | 4.38 km/s, no window, 9,000 m/s penalty. **NO WINDOW** | The same |

### A departure from the wrong orbit

Earth, Mars orbit for at least 30 days, Earth. The departure costs 1,066 m/s in the plan whatever inclination is asked for:

| **INC** at Mars | Angle between the capture plane and the way out |
| --- | --- |
| Not set (9.0 deg) | 32 deg |
| 45 deg | 12 deg |
| 90 deg | 56 deg |

The periapsis also points the wrong way, by more than 100 deg in all three.

## A visit

```csharp
public enum Means { Gravity, Engine, Air }
public enum Outcome { Start, PassOn, Orbit, Ground, Craft }

public sealed record PlanEvent
{
    public required string Body { get; init; }
    public required Means Means { get; init; }
    public required Outcome Then { get; init; }
    /// Drag passes lower the orbit after the capture.
    public bool Lowers { get; init; }
    // ... and the limits, as single fields
}
```

This is built, except for the limits. They are still single fields, such as `Hold`, `NoLaterThan`, `Pe` and `Inc`. Step 4 puts a `LimitSet` in their place. The type kept the name `PlanEvent`. `Start` is the departure of the plan.

The choices on the page are presets (`GoalChoice`), which `PlanEdit.Make` turns into events. The buttons on the page stayed.

| Choice | Means | Then |
| --- | --- | --- |
| **FLYBY** | Gravity | Pass on |
| **CAPTURE** | Engine | Orbit |
| **AEROBRAKE**, first pass by engine | Engine | Orbit, with `Lowers` |
| **AEROBRAKE**, capture by air | Air | Orbit, with `Lowers` |
| **LAND** | Air | Ground |
| **CAPTURE TO LAND** | Engine | Ground. The orbit is in **PE ALT** and **AP ALT**. |
| **RENDEZVOUS** | Engine | Craft |
| **FLYBY**, by air | Air | Pass on |

`PlanEvent.Modelled` lists the combinations with a price, and a plan with another one fails with `NOT MODELLED`.

The page has other names since: **FLYBY**, **ORBIT**, **LAND** and **RENDEZVOUS** say the result, and rows **BY**, **VIA** and **DRAG PASSES** say how. Air and orbit without `Lowers` has a price now. [Transfer planning](transfer-planning.md#events) has the table.

There is no "leaves for" field: the next event says where the craft goes. In the end these are all plain sequences:

| Mission | Events after Earth |
| --- | --- |
| Aerocapture at Titan (works today, with an event at Saturn before it) | TITAN: air, orbit |
| Use Titan to help capture at Saturn | TITAN: gravity, pass on. SATURN: engine, orbit |
| Brake at Saturn, then Titan | SATURN: air, orbit. TITAN: engine, orbit |
| Brake in Titan's air, stay about Saturn | TITAN: air, pass on. SATURN: engine, orbit |

`PlanEdit.Fix` still inserts an orbit about the planet. In this design it no longer does. An event at the planet exists only if the user wants something there. Between a planet arrival and a moon, a **PATH** limit replaces `MoonPath`: free (the solver compares both), **VIA ORBIT** or **DIRECT**.

## Limits

### States

| State | Meaning | On the page |
| --- | --- | --- |
| **FREE** | The solver picks it | The solved value, dimmed, and what decided it |
| **SET** | One value | An edit field |
| **LIMIT** | A lower bound, an upper bound, or both | One or two edit fields |

Pressing a free value sets it to the number shown, so "keep what you found, but hold this" is one click.

### Quantities

| Group | Quantity | Applies to |
| --- | --- | --- |
| Time | **ARRIVE**, **DEPART**, **STAY** | all |
| Pass | **PE ALT**, **INC**, **LAN**, B-plane angle | gravity, engine, air |
| Pass | **SIDE**: day or night, leading or trailing | gravity |
| Speed | **V INF**, entry speed, load | all, air |
| Orbit after | **PE ALT**, **AP ALT**, **INC**, **LAN**, **ARG PE** | orbit |
| Ground | site, sun elevation, local time | ground |
| Way | **PATH**, turns to wait, tour periapsis | moons |
| Burns | delta-v of one event, delta-v of one leg | all |

- Each quantity is one entry in a table: name, unit, how to read it from a trajectory, and which visits have it. A new quantity is a new entry. The page, the checker and the saves use the same table.
- The table exists, as `PlanCheck.Quantities`, and only the checker uses it so far. It has no **LAN**, **ARG PE**, B-plane angle, **SIDE**, load, **PATH** or delta-v yet.
- Angles are in the equatorial frame of the body, as **INC** is today.
- Some limits come from the body and the craft and are always active: lowest safe altitude, sphere of influence, the entry window.

### Hard limits

**An active limit holds in the answer, or there is no answer.** A search still needs a slope to follow, so limits work in three layers:

1. **By construction.** A set date, plane or periapsis is not a variable. A limited date is a variable with bounds. This covers most limits and costs nothing.
2. **By a rising price.** Quantities that follow from others (sun elevation, entry speed, plane after a tour) add a price for each scaled unit of violation. It rises between stages of the polish. The date grid uses a soft price too, because a hard cut on a grid with steps of days can miss a narrow window altogether.
3. **By a check.** `PlanCheck` reads every quantity again from the finished trajectory. Outside the tolerance, the plan is not accepted.

All three are built. It flies the legs again, but takes the aims at each body from `PlanFlight` and the periapsis of a flyby from its price.

Its tolerances: 1 minute, 1 km or 0.1 % of the radius, 0.05 deg, 1 m/s. The miss of a leg, the site and the light have [wider ones](transfer-planning.md#checking-a-plan).

`PlanAim` and delta-v only rank plans that hold their limits.

**One exception:** light keeps its **PREFER** state, with its price in m/s, because it already works that way. I would not add PREFER to other quantities until one needs it.

### When nothing fits

1. **Before solving:** contradictions that need no search, such as arrival before departure, or periapsis above apoapsis.
2. **After solving:** drop one limit at a time and solve again. The result names the limits that clash and the nearest value that works, for example:

```
NO PLAN HOLDS: E3 INC 0.0, E3 ARRIVE BEFORE 2041-03-12
INC 0.0 ALONE:     ARRIVE 2041-05-02
ARRIVE ALONE:      INC 9.0
```

### What a limit costs

The same trick prices each limit: solve without it and show the difference, such as `INC 90.0  SET  +340 M/S`. It runs after the refinement, on the worker thread that now solves the landing variants, and starts from the known plan. With $n$ limits it takes $n$ solves, so it only runs for limits the user turned on.

## A pass is one function

A gravity flyby, an engine burn and an air pass all turn one arrival velocity into one departure velocity:

$$\mathbf v_{\text{out}} = P(\mathbf v_{\text{in}};\ \text{plane},\ r_p,\ \text{means})$$

| Means | Free numbers | Speed after |
| --- | --- | --- |
| Gravity | plane, periapsis | unchanged |
| Engine | plane, periapsis, burn at periapsis | what the burn gives |
| Air | plane, exit speed | the exit speed. The periapsis follows from the entry window. |

A bound exit is an orbit, and an unbound one goes on to the next event. This replaces the separate price formulas in `Flyby`, `BurnFromOrbit` and `Aerocapture.Of`.

**A flyby with a fixed periapsis or plane** usually can't reach the wanted departure velocity. The rest, $|\mathbf v_{\text{wanted}} - \mathbf v_{\text{out}}|$, is a burn after the pass. The refinement then tries to remove it by moving dates and deep-space burns. If nothing is set, the periapsis and the plane follow from the two velocities, as today, and the page shows `PE 4,210 KM  FREE  E4 TITAN`.

**For air,** the entry window already gives the range of exit speeds the craft can reach. `EntryWindow.ForOrbit` takes an apoapsis radius now and would take an exit energy, positive or negative.

## The planet block

### Contract

```csharp
/// Date and velocity against the planet, in the common frame. Null at the end of the plan.
internal readonly record struct Gate(double T, V3 Speed);

internal interface IPlanetBlock
{
    /// Cheap: for the grid and the first polish.
    double Estimate(Gate? arrive, Gate? leave);
    /// The real trajectory, with its limits.
    BlockFlight? Fly(Gate? arrive, Gate? leave, BlockHint? near);
}
```

- **Both methods obey the same active limits,** which the block gets when it is made. That closes the gap where the estimate ignores **INC** and **TOUR PE ALT**, and the one with [dates at a moon](#latest-arrivals-at-moons).
- The block owns everything inside the sphere of influence: passes, orbits, waits, moon transfers. The Sun search never asks what is in it.
- A plain flyby, a capture and a moon tour are the same type. A single visit is a block with nothing else in it.

```mermaid
flowchart LR
    legIn[Leg about the Sun] -- date, velocity --> block
    subgraph block [Planet block]
        pass1[Pass at the planet] --> coast[Orbit or hyperbola]
        coast --> moon[Pass at a moon]
        moon --> coast
    end
    block -- date, velocity --> legOut[Leg about the Sun]
```

### Latest arrivals at moons

`PlanCheck` found this in the planner tests. The search about the star reads only the event at the planet. A latest arrival at the moon counts later, inside the block, when the date at the planet is all but fixed.

- In 120 random plans, five arrived at a moon after the latest date asked for, by 87 to 4,894 days. The check does not say whether an earlier plan existed.
- Earth to Titan by engine, with the limit 200 days before the arrival of the free plan: **DIRECT** ignores it and arrives 199.7 days late, at 12,299 m/s. With a limit at Saturn as well, the same search holds it, at 12,268 m/s. **ORBIT** holds it either way.

So `Estimate` has to take the dates asked for inside the block, not only its planes and altitudes. A latest arrival at a moon has to limit the arrival at the planet, less the time of the way between them.

### Estimate

- **Arrival to a moon:** the table keeps its two axes, arrival speed and angle to the moon's plane, and gains a third, the roll of the capture plane. The build already loops over the roll and throws it away, so it costs memory and little time. If **INC** is set, the arrival direction gives the roll. If **TOUR PE ALT** is set, the loop over raised periapses becomes that one value.
- **Stops the craft leaves again:** two parts.
    - **Plane.** Free: use the plane through the arrival and departure directions, which always exists, so the turn costs nothing. Set: add the turn between the two planes, at the best point of the orbit.
    - **Periapsis direction.** The cheapest single burn from the real ellipse onto the departure velocity, over the true anomaly.
- **On the grid,** pricing every arrival against every departure of a stop is too slow. The grid keeps the price by speed, but hands over several candidates for each start, and the polish prices the pair.

### The real trajectory

`PlanTour` stays the engine inside a block. Its state is either free or an orbit about the planet now. It gains two:

- **Arriving hyperbola** at the start, with plane and periapsis free. A moon can then come before any orbit.
- **Leaving hyperbola** at the end, which must reach the velocity the next Sun leg needs. A moon can then help on the way out.

`MoonCost.Meet` and `Phase` become the case "hyperbola, then moon, then stop", and are removed once the results agree.

### One polish over the whole mission

Today the arrival date at the planet is fixed before an **ORBIT** transfer is solved. A last polish would vary the Sun dates, the deep-space burns and the numbers in each block together.

It is not worth it everywhere. Moving the planet arrival over one turn of Titan changes the total by:

| Way | Cheapest | Dearest |
| --- | --- | --- |
| **ORBIT** | 10,483 m/s | 10,506 m/s |
| **DIRECT** | 12,250 m/s | 21,754 m/s |

So the joint polish runs only when a block has no orbit to wait in, when a moon event has an active limit, or when the block is left again.

## Solving, end to end

1. **Compile.** Events and limits become blocks, free variables, bounds and derived quantities. Contradictions stop here.
2. **Grid.** The backward pass over dates, as today, with `Estimate`. Keep the best few candidates.
3. **Phase.** Blocks with a moon and no orbit to wait in: shift the arrival over one turn of the moon.
4. **Polish.** Plain first, then the evolution with deep-space burns, then the joint polish where it applies.
5. **Check.** `PlanCheck` on every active limit.
6. **Explain,** in the background: what decided each free value, what each limit costs, and which limits clash.

The budget stays as it is: a first answer in about a second, everything else behind it. The eight moon plans measured on 2026-12-27 took from under 0.2 s to 0.8 s before refinement.

## Route search

Yarnball stays the search between planets. Moons stay outside it: they need directions and dates finer than its grid.

- **Give it the moon's price.** The caller passes a table of arrival price over speed and angle to a given plane, and the search and SADE use it in place of the fixed capture ellipse. Pruning is then right for the moon.
- **Keep variety.** Among routes of similar price, keep some with different arrival directions.

This changes `yarnball.h`, `YarnballNative.cs` and `build/NativeChecks` together, and the interface version goes up.

## Flying it

- `FlownStop` stores numbers for every aim, and whether each is **held** or **free**. A correction burn may move the free ones if that is cheaper, but not the held ones. Today only the apoapsis before a moon has such a flag, `FreeAp`.
- `afc-mission-plan.json` stores the `Outcome` of a stop as a number, under the name `Then`. Older files have the number of the old goal under `Goal`, and `FlownStop.Goal` still reads it, so a flight under way survives the update. The file has no version. The names tell the two apart.
- **AEROPASS** aimed at an apoapsis only and turned the orbit plane by 5-13 deg on the way to exits of up to 2,000 km. It now takes an exit energy of either sign, a plane and a turn.
- The plan on the page isn't saved with the game, only flights under way. With limits a plan takes more work to set up, so it should be.

## The page

One row for each quantity: value, state, reason. The numbers are only an example.

```
E3 TITAN      AIR > ORBIT                          GO
ARRIVE     2041-03-12     FREE    TITAN PHASE
PE ALT         262 KM     FREE    ENTRY WINDOW 255-268
INC           90.0 DEG    SET     +340 M/S
AP ALT       1,500 KM     LIMIT   < 2,000
```

- Presets first, as now. A new event shows only the rows that matter for it, and **MORE** shows the rest.
- **GO** only if `PlanCheck` passes. This is built: the event says **OFF LIMIT**, and its page names the limit. A thin entry window is a warning too. The other margins, and the margin as a number, are not built.

## Order of work

Each step ships alone, with the existing tests green.

| Step | What | Done when |
| --- | --- | --- |
| 0, built | Keep the arrival penalty at stops in the middle, and show it in the event bar | The 1.0 g example picks an arrival with a window. The 0.7 g one doesn't show **GO**. |
| 1, built | Titan by air: `DirectToMoon` accepts air, `EntryWindow` searches past 30 deg, thin windows cost something | Earth to Titan by air solves both ways, with the periapsis inside the window |
| 2, built | Quantity table and `PlanCheck`, reporting only | Runs over every plan in the planner tests, and each breach it finds is explained |
| 3, built | `Means`, `Outcome` and `Lowers` in `PlanEvent` in place of `PlanGoal`, with presets | Same dates and delta-v as before for every test plan. Old saves load. |
| 4, built | FREE, SET and LIMIT, hard limits, clash report, page rows | Random limits: every answer holds them, or names a clash that a solve without it confirms |
| 5, built | Block contract: estimates obey limits, also [dates at a moon](#latest-arrivals-at-moons), departures priced from the real orbit | Estimate within 5 % of the real cost with limits on. It is within about 3 % today without them. |
| 6, built | Hyperbolas in `PlanTour`: moon passes on the way in and out | Reproduces today's **DIRECT** plans, then drops `Meet` and `Phase` |
| 7, built | AEROPASS to an exit energy and a plane, then "air, pass on" | Offline flights with errors: done. A flight in the game: open. |
| 8, built | Moon price in yarnball | Never returns a dearer best route to a moon than now, on the same window |

Steps 2 to 4 give the constraints. Steps 5 to 8 give the new trajectories.

### Why moon-assisted capture comes late

It is worth less than it sounds. One pass of Titan 1,500 km up, against a burn at Saturn 5,000 km up that only just captures:

| Speed at Titan | Turn | Change of velocity |
| --- | --- | --- |
| 3 km/s | 23 deg | 1.2 km/s |
| 5 km/s | 9 deg | 0.8 km/s |

| Arrival speed at Saturn | Capture burn without Titan |
| --- | --- |
| 3 km/s | 130 m/s |
| 5.5 km/s | 434 m/s |

The burn is cheap because it happens deep in Saturn's gravity, so an assist can only save up to that amount. Aerocapture at Titan is the large prize, and it is built: in the planner tests it takes about 7,680 m/s from low Earth orbit, against 10,580 m/s with engines. The tests use a model of Titan's air, not the air of the game.

## Risks

| Risk | Answer |
| --- | --- |
| Narrow limits fall between the dates of the grid | Soft price on the grid, more candidates, and a finer grid near a limit. A failure says **NO PLAN FOUND**, not that none exists. |
| The joint polish has too many variables | Only where it pays, and always from a good start |
| Too many rows on the page | Presets, and **MORE** |
| Spheres of influence are points, which is poor for the Moon (17 % of its distance) | Not solved here. Burns are still worked out from the real orbit, one at a time. |
| Air passes rest on a model of the craft | The margin is shown and priced. Step 7 needs flights in the game. |

## What is not built

- **Quantities:** **SIDE**, the b-plane angle, **ARG PE**, a delta-v limit for one leg, turns to wait, and a periapsis or an apoapsis of an orbit that is limited instead of set.
- **Refinement of a route to a moon** is a search by chance. The grid route is never dearer than before, but a refined one can be.
- **A pass by air** rests on a model of the craft and, for Titan, of the air. It needs a flight in the game.

## Decisions

All three were agreed on 2026-12-27.

1. **Hard limits everywhere, with PREFER only for light?** Recommended: yes. Otherwise a plan can quietly miss what was asked for.
2. **No plan, or the nearest plan, when limits clash?** Recommended: draw the nearest plan greyed out with the clash named, and don't let it make burns.
3. **Drop the automatic orbit event at a planet before a moon?** Recommended: yes. The page shows the orbit as part of the way to the moon, and one press turns it into an event.
