# Transfer planning

This page explains how the mission planner gets from a destination to dates, burns and a delta-v: the model it uses, the date grid, the two evolutionary searches, and what happens at a planet with moons.

- For the controls, see [Mission planner](../user-guide/maneuvers.md#mission-planner) in the User Guide.
- For the short code overview, see [Maneuvers and transfers](maneuvers-and-transfers.md#mission-planner-planner).

The planner only calculates. The burns come one at a time from `PlannerBurns`: see [The next burn](#the-next-burn).

## The chain

Two separate searches do the work. They answer different questions.

| | Route search | Sequence solver |
| --- | --- | --- |
| **Question** | Which bodies to fly past, and roughly when? | What are the best dates and burns for this list of events? |
| **Used by** | **MODE > SEARCH** | **MODE > SEQUENCE**, and every route put in the plan |
| **Input** | Start, destination, limits | Events in a fixed order, each with a means, an outcome and limits |
| **First stage** | Forward dynamic programming over dates, for each order of bodies | Backward dynamic programming over dates, for the one order given |
| **Second stage** | SADE, a self-adaptive differential evolution | A different self-adaptive differential evolution, then a downhill polish |
| **Flybys** | Powered in the first stage, unpowered in the second | Powered or not, whichever is cheaper |
| **Code** | `third_party/yarnball` (Rust), `Features/Routes` | `Features/Planner/Engine` (C#) |

```mermaid
flowchart TD
    pick([Pick a destination]) --> mode{MODE}
    mode -- SEARCH --> orders[Try the flyby orders<br/>on a date grid]
    orders --> list[Up to 8 routes]
    list --> sade[SADE on each route:<br/>one deep-space burn per leg]
    sade --> list
    list -- click a route --> events
    mode -- SEQUENCE --> events[Events with limits<br/>and held dates]
    events --> grid[Date grid and<br/>downhill polish]
    grid --> plain([Plan])
    plain --> evo[REFINING:<br/>differential evolution<br/>with deep-space burns]
    evo -- only if cheaper --> plan([Refined plan])
```

A clicked route becomes ordinary events with held dates. From there on, the sequence solver owns it.

## The model

### Events

A `PlanEvent` names a body and describes what happens there with three values:

- `Means`: what changes the path. Gravity, engine or air.
- `Then`: what it leads to, as an `Outcome`. The start of the plan, a pass on to the next body, an orbit, the ground, or a craft in orbit.
- `Lowers`: drag passes lower the orbit after the capture.

The page has a row **EVENT** for the result (`EventKind`) and other rows for how it is done. `GoalChoice` has the forms with defaults of their own, and `PlanEdit.Make` puts them together with limits that suit the body.

| Rows on the page | Means | Then | Lowers |
| --- | --- | --- | --- |
| **FLYBY**, **BY > GRAVITY** | Gravity | Pass on | no |
| **FLYBY**, **BY > AIR** | Air | Pass on | no |
| **ORBIT**, **BY > ENGINE** | Engine | Orbit | no |
| **ORBIT**, **BY > AIR** | Air | Orbit | no |
| **ORBIT**, **BY > ENGINE**, **DRAG PASSES > ON** | Engine | Orbit | yes |
| **ORBIT**, **BY > AIR**, **DRAG PASSES > ON** | Air | Orbit | yes |
| **LAND**, **VIA > DIRECT** | Air | Ground | no |
| **LAND**, **VIA > ORBIT** | Engine | Ground | no |
| **RENDEZVOUS** | Engine | Craft | no |

**SOI ENTRY** and **SOI EXIT** are an orbit about a planet with a `MoonPath`, which the craft may fly past. `PlanEvent.Dips` is true for an orbit that starts with its periapsis in the air: by air, or with drag passes.

**VIA > DIRECT** is grey for a landing at a moon, at a body that turns slowly, or without an atmosphere. A landing there goes through an orbit.

`PlanEvent.Modelled` lists the combinations that have a price. These are the ones in the table and the start of the plan. A plan with any other one fails with `NOT MODELLED`. The page cannot make one.

### Bodies, units and frames

`PlannerFrame` reads the game on the main thread. Every body becomes a fixed Kepler ellipse, with the period taken from the game. The reading is checked against the game at two later times, and a body more than `1e-4` of its distance off its ellipse is left out. The result holds no game object, so worker threads can use it.

| | Sequence solver | Route search |
| --- | --- | --- |
| Length, speed | km, km/s | SI at the interface, km and km/s inside |
| Time | days of game time | seconds from the moment of the read, days inside |
| Delta-v | m/s | m/s at the interface, km/s inside |
| Frame | CCE frame of the star | CCI frame of the body the route flies about |

`RouteFrame.Common` turns route vectors into the CCE frame when a route goes into the plan.

### Patched conics

About the star, a sphere of influence is a point. A leg starts at the centre of one body and ends at the centre of the next. Only the velocity against the body matters there, the excess velocity

$$
\mathbf v_\infty = \mathbf v_{\text{craft}} - \mathbf v_{\text{body}} .
$$

What happens near the body is then priced with a hyperbola that has this $\mathbf v_\infty$ far away.

### Lambert arcs

Lambert's problem asks for the conic that joins two positions in a given time. The two dates of a leg give both positions, so **the dates alone fix a leg without a burn**. Both searches solve it with universal variables and bisection, for prograde arcs of at most one revolution. At a transfer angle of 0 or 180 degrees the plane is undefined, so arcs very close to that are rejected.

### Departure and capture burns

A burn between a hyperbola and an orbit happens at periapsis, where the craft is fastest and a burn changes the energy most (the Oberth effect). For periapsis radius $r_p$ and apoapsis radius $r_a$ of the orbit:

$$
\Delta v = \sqrt{v_\infty^2 + \frac{2\mu}{r_p}} - \sqrt{\frac{2\mu}{r_p} - \frac{2\mu}{r_p + r_a}} .
$$

The first term is the speed on the hyperbola and the second the speed on the orbit. A higher apoapsis makes the burn smaller. A craft as a target has no gravity, so there the burn is the whole $v_\infty$.

The legs join at the sphere of influence, so the speed of a leg against the body is the speed at its edge, radius $r_s$. For $v_\infty^2$ the formula takes $v^2 - 2\mu / r_s$ (`PlanBody.FarSq`). At a small moon this is worth tens of m/s.

The formula has the whole burn in an instant. A real departure burn starts before periapsis and ends after it at one attitude. `PlanBurnTime` flies that burn with the thrust, flow and mass of the craft and finds the best attitude. The difference is **LONG DEPARTURE BURN**: 109 m/s for a burn of 539 s from Earth to Saturn. It shows when the plan leaves from the orbit of the craft, and counts in **MARGIN**, but not in **TOTAL DV**.

The formula assumes that the orbit already points the right way: its periapsis is where the hyperbola needs it. An aerobrake adds the burn that raises periapsis out of the air at the end, and the burns between the passes. The air lowers the periapsis a little on every pass, and a burn puts it back when it is off by 2 % of the height of the air (`EntryAir.Trims`). Landings and rendezvous have their own prices in `PlanCosts`.

### Flybys

Gravity turns $\mathbf v_\infty$ without changing its length. A lower pass turns it more. With $\bar v^2$ the mean of the squared excess speeds in and out, a turn by $\delta$ needs the periapsis

$$
r_p = \frac{\mu}{\bar v^2}\left(\frac{1}{\sin(\delta/2)} - 1\right).
$$

The sequence solver prices a flyby in two parts:

- **Speed change.** If the excess speeds differ, a burn at periapsis makes up for it:
  $\left\lvert\sqrt{v_{\text{in}}^2 + 2\mu/r_p} - \sqrt{v_{\text{out}}^2 + 2\mu/r_p}\right\rvert$.
- **Missing turn.** If $r_p$ would lie below **MIN PE ALT**, the pass stays at that altitude and a burn turns the rest: $2\bar v\,\sin\big((\delta - \delta_{\max})/2\big)$, where $\delta_{\max}$ is the turn at the lowest pass.

With a set periapsis or plane the pass usually cannot reach the wanted velocity, and a burn after it does the rest.

A flyby is free when both parts are zero. A craft has no gravity, so a flyby of one costs the whole change of velocity. The grid of the route search uses a simpler price: gravity turns as far as it can, and the burn is the velocity difference that remains far from the body.

## Route search: which bodies

`mga.rs` in the Yarnball engine tries orders of bodies. The orders form a tree, searched depth first:

1. **Candidates.** A body is worth a flyby if it lies no further out than 1.05 times the larger of the two end orbits, and if its gravity is strong enough: the circular speed at its lowest flyby radius must be at least 8 % of its own orbital speed. The departure body also counts if there is room for a flyby. A body may appear more than once.
2. **Dates.** All dates lie on one grid. The Lambert arcs between two bodies are computed once and shared by all orders that use the pair.
3. **Dynamic programming.** For each arc the search keeps only the cheapest way to have flown up to it. The cost of a flyby depends only on the arc before it and the arc after it, so this finds the best route on the grid for that order without trying every combination of dates.
4. **Pruning.** A branch ends when even its cheapest entry costs over 15 % more than the best complete route so far. The target is tried first at each level, so there is a bound early.

The result is the best route of each order within that 15 %. **ORDER > FIXED** searches one order and returns up to five separate launch windows within 50 % of the best. The list shows up to eight routes.

The default ranges come from the two orbital periods (`RouteDefaults`), so moons of one planet get hours where planets get months. **TIME COST** adds a price per day of flight. It counts in the score that sorts the list, but not in the delta-v shown.

### Refining a route with SADE

The grid route has no deep-space burns and may need burns at its flybys. The refinement changes the model: every flyby is **unpowered**, and every leg has **one deep-space burn**, which may shrink to nothing. This is the MGA-1DSM model (multiple gravity assists, one deep-space manoeuvre per leg). One trajectory is a list of numbers:

| Part | Variables |
| --- | --- |
| First leg | departure date, two numbers for the direction of $\mathbf v_\infty$, its size, burn position $\eta$, flight time |
| Each later leg | plane angle $\beta$ of the flyby, its periapsis, burn position $\eta$, flight time |

Each leg leaves its body with a known velocity, coasts for the share $\eta$ of the flight time, and burns onto a Lambert arc to the next body. $\eta$ lies between 0.01 and 0.9.

`sade.rs` searches these numbers. **Differential evolution** keeps a population of candidate trajectories and builds new ones from the differences between members. It needs no gradients, and a spread-out population can leave a local minimum. **Self-adaptive** means that it also tunes its own two settings:

- **Mutation, `rand/1`.** For member $i$, three other members are drawn at random: $\mathbf m = \mathbf x_a + F\,(\mathbf x_b - \mathbf x_c)$.
- **Crossover, exponential.** A run of consecutive variables is taken from $\mathbf m$, and the rest stays as in member $i$. The crossover rate $CR$ sets how long the run gets.
- **Selection.** The trial replaces member $i$ if it is no worse.
- **Adaptation, as in jDE.** Each member carries its own $F$ and $CR$. For each trial, each of them is drawn again with a probability of 10 %, $F$ from 0.1 to 1 and $CR$ from 0 to 1. The new values stay only if the trial replaces the member, so good settings survive with the members they produced.

Only $F$ and $CR$ adapt. The mutation strategy is the same throughout. A variable outside its bounds is drawn again inside them.

| Setting | Value |
| --- | --- |
| Population | 30: the grid route, 5 copies with small changes, 24 random |
| Round | 500 generations, or until the population has collapsed. A new round draws every $F$ and $CR$ again and keeps the members. |
| Islands | half of the processor threads, 1 to 6, each with its own random numbers |
| Stop | after at least 5 000 generations, when 3 000 bring less than 0.5 m/s, and at 40 000 in any case |

The islands do not exchange members. The best island wins, and the grid route stays if nothing beats it. `RouteSession` refines the listed routes one after another, the best first.

### Routes to a moon

The engine flies between bodies about one centre, so a route to a moon of another planet ends at its planet. The list still counts as far as the moon. `RoutesView.Onward` takes the [estimate for the way to the moon](#the-estimate-for-the-dates) and puts it in the place of the arrival burn at the planet, with the cheaper of the ways by orbit and straight. A flyby of the moon counts only the way by orbit.

The engine gets this estimate as a table (`ArrivalPrice`, `System::arrival`): prices over the arrival speed and the angle to the orbital plane of the moon. The grid search, its pruning and SADE all use it, so the delta-v in the list, its order and what survives are those of the whole way. On the same grid the best route to a moon is therefore never dearer than one found by the arrival at the planet alone.

- **Other directions.** An order also keeps up to two routes that cost at most 5 % more than its best and arrive at least 20 deg from it and from each other. The table takes the moon as always in place, and another direction may suit the real moon better.
- **Margin.** Orders within 35 % of the best stay, against 15 % without a moon. The refinement can save thousands of m/s on one order and nothing on another.
- **The list** shows one route of each order before a second one of any (`Route.Pick`).

In `tests/AdvancedFlightComputer.Routes.Tests` (`Moons.cs`), over two windows for six moons, the best grid route got cheaper by up to 180 m/s, and never dearer. After the refinement, the result is a search by chance: it came out from 83 m/s cheaper to 172 m/s dearer than before with two short islands. For the dearest case, 12 longer islands from the same route gave the same spread with either price.

A start at a moon, and the way to a craft at another planet, are not in the total. The plan adds them.

## Sequence solver: which dates

`PlanSolver` works on a list of events. It first groups them into **blocks**: one event about the star, together with the events at the moons of the same planet. The blocks form a chain of legs about the star. The [moons](#planets-with-moons) are solved inside their block.

The solver minimises

$$
J = \sum \Delta v + \text{penalties} + c_d\,(t_{\text{end}} - t_{\text{start}}),
$$

where $c_d$ is 0 with **MINIMISE > DV**, and 4 m/s per day with **MINIMISE > TIME**.

### The date grid

Each leg gets a table with departure dates as rows and arrival dates as columns:

- The rows of the first leg cover **WINDOW** from **EARLIEST DEPARTURE**.
- The arrival range comes from the Hohmann time $t_H$ between the two orbits: from $0.3\,t_H$ to $3.5\,t_H$. Flights far longer than half a turn stay cheap, and a short **WINDOW** may have no others. A leg back to the same body gets 0.35 to 1.9 of its periods.
- A leg on either side of a stop may make one full turn about the star when both orbits are smaller than 4 AU and **MAX TURNS** is on **AUTO**. The wait for the next good transfer can then be at the stop, or on the turn. With a **STAY** of 30 to 60 days at Mars this is the way home for 7,200 m/s instead of 8,750.
- Dates are about 3 days apart. A side has at most 170 dates in a plan with one leg about the star, 130 with two and 100 with more, so long ranges get wider steps.
- A set date shrinks a side to one date, and a bound cuts off the dates outside it.
- After a flyby, the next leg departs on the arrival dates. After a stop, it gets its own departure dates, from the earliest arrival plus the least **STAY** to 700 days after the latest one, or to the longest stay.

Every cell with a flight time in range holds one Lambert arc with its two excess velocities.

### From the last event to the first

The tables are then filled with costs, starting at the last leg. A cell of the last leg costs its arrival. A cell of an earlier leg costs what happens at its end body, plus the cheapest continuation:

$$
C_k(t_k, t_{k+1}) = \min_{\text{next cell}} \Big[\, \text{cost at body } k{+}1 \;+\; C_{k+1}(\text{next cell}) \,\Big].
$$

- At a **flyby**, the continuation must leave on the arrival date, and the cost is the flyby price for the two excess velocities.
- At a **stop**, it may leave on any date after the stay, and the cost is the capture plus the departure burn.

At the first leg the departure burn is added. Each cell then holds the cheapest complete mission for its departure date and first arrival date. This table is the **PORKCHOP** picture, so for a plan with several legs it already includes everything that follows. A click on it holds both dates. A plan that starts with a flight to a moon has no porkchop.

### Polish

The grid is only as fine as its steps. The solver takes up to seven good ways, or twelve in a plan with a stop, and moves the dates of each downhill with the Nelder-Mead simplex method (`PlanMath.Minimise`), with starting steps of 12, 3 and 0.6 days. Nelder-Mead compares only cost values, which suits a cost with kinks.

Two ways count as different when they depart more than three rows apart, or when the flight times of one of their legs differ by more than a quarter. A row has a way for every dip over the arrivals, because a slow flight and a fast one are different ways to go. Ways with other flight times are taken first and the same flight on other days after them. In a short window the days next to the best one would otherwise take every place. In a plan with a stop, each of the best 100 ways also gets a variant for every other good time to leave that stop.

Off the grid, the dates cannot leave their limits. Other limits become prices:

| Limit | How it counts |
| --- | --- |
| Departure after the end of **WINDOW** | 300 m/s per day |
| Departure before **EARLIEST DEPARTURE** | not allowed |
| Leg about the star of 5 days or less | not allowed |
| Set date | not varied at all |
| **DEPART**, **ARRIVE** and **STAY** inside a bound | moved back inside. A latest arrival at a moon also limits the arrival at its planet: see [below](#a-latest-arrival-at-a-moon). |
| **INC** and **LAN** off by an angle | 2,000 m/s per degree |
| **V INF** over its limit | 200 m/s for each m/s |
| **DV** over its limit | 200 times the excess |
| Capture or pass by air without an [entry window](#the-entry-window) | 9,000 m/s |
| Capture or pass by air with a window under 10 km of periapsis | up to 200 m/s, more for a thinner one |

A price only leads the search towards a limit. Whether a plan holds it is for [the check](#checking-a-plan) to say, and a plan that does not is no answer. Prices are not part of the delta-v shown. The price of a pass by air counts on the grid too, and also where the craft goes on afterwards.

The best result is the plain plan, and the page shows it at once.

## Limits of an event

Each event has a `LimitSet`. A quantity is free, set to one value, or inside a bound on one side or both (**FREE**, **SET**, **MIN**, **MAX**, **RANGE**). `PlanLimits.Rows` lists what an event can limit:

| Row | Where |
| --- | --- |
| **DEPART**, **ARRIVE** | every event |
| **STAY** | a stop that the craft leaves again |
| **PE ALT** | a flyby without air. Free means above the lowest safe altitude, which always holds. |
| **INC**, **LAN** | flybys and orbits |
| **TOUR PE ALT** | an orbit about a planet with a moon next |
| **V INF** | an arrival from outside |
| **DV** | the burns at one event |

**A plan holds every active limit, or it does not count.** The light at a landing site is the one exception: **PREFER** pays for it with delta-v.

- **When no plan holds them,** the page draws the nearest one greyed out and makes no burns from it. `PlanClash` takes one limit away at a time and solves again. Its table has each limit that clashes, the value the quantity takes without it, and the total delta-v then. No plan found is not a proof that none exists.
- **When one does,** the same solves run after the refinement and show what each limit costs, as **LIMIT COSTS**.
- The plan on the page, with its limits, is saved in `afc-mission-page.json`.

## Refining a plan with deep-space burns

After the plain solve, **REFINING** runs a second search on the same legs (`PlanRefine`). It is also a differential evolution with self-adapting settings, but not the SADE of the route search.

### What a member holds

A member holds the free dates, as days from its starting plan, and four numbers for each leg: a **share** $s$ and a **kick** $\mathbf k$ with three components. The leg is then built like this:

1. Solve Lambert for the two dates. This gives the departure velocity $\mathbf v_L$ of the leg without a burn.
2. Leave with $\mathbf v_L + \mathbf k$ and coast for the share $s$ of the flight time.
3. Solve Lambert from there to the end body. The burn is the velocity change between the two arcs.

The burn has to lie outside 1.2 times the spheres of influence of both bodies. Inside one, the leg is not where the plan has it.

With $\mathbf k = \mathbf 0$ the craft is still on the first arc, so the burn is zero. **A leg without a deep-space burn is therefore one point in the search space, and every plan of the grid is a member with all kicks at zero.**

This is how burns emerge. Nobody decides that a leg needs one. A small kick changes the departure burn, the burn on the way and the excess velocity at the next body. If the sum gets cheaper, for example because a flyby then turns the craft without a burn, the member survives and later generations build on it. If no kick helps, the members at zero win.

The share lies between 0.02 and 0.95. A leg with a burn must also stay above half the distance of its lower end from the star, unless the leg without one already goes lower. This keeps the search away from burns next to the star.

### How it evolves

- **Mutation, `current-to-pbest/1`.** $\mathbf m = \mathbf x_i + F\,(\mathbf x_{\text{good}} - \mathbf x_i) + F\,(\mathbf x_a - \mathbf x_b)$. The good member is drawn from the best seventh of the population. This pulls every member towards good plans, which `rand/1` does not.
- **Crossover, binomial.** Each variable is taken from $\mathbf m$ with probability $CR$, and at least one always is.
- **Adaptation.** The same rule as above: each member has its own $F$ and $CR$, starting at 0.5 and 0.9, each drawn again with a probability of 10 % and kept only when the trial replaces the member.
- **Moves on whole burns.** In 1 of 25 trials a random leg loses its burn. In about as many, it takes over the share and kick of the good member.

| Setting | Value |
| --- | --- |
| Population | 4 times the number of variables, from 24 to 72 |
| First members | the starting plan without burns, then random ones over a wide range of sizes. Every third looks up to 200 days away, the others up to 25. If there are known burns, every fourth member starts at or near them. |
| Islands | half of the processor threads, 1 to 4 |
| Stop | after at least 800 generations, when 600 bring less than 0.5 m/s, and at 6 000 in any case |

Every other island starts from the known plan, if there is one, and otherwise from the best departure of the grid. The rest start from other good departures. The islands do not exchange members. A second round starts from the good departures of the grid that are more than a day from those of the first. A plan with one leg gets each round twice, with other random numbers.

Between two bodies, a leg with a burn may not go round the star more often than **MAX TURNS** allows. Otherwise the search would reach a transfer with a full turn by a kick, with a burn of nothing on the way.

### Polish and burn removal

The best member of each island is polished with Nelder-Mead, over the free dates and the burns that exist. Then `Tidy` takes out one burn at a time and polishes again. If the plan without it costs less than 5 m/s more, the burn stays out, so each burn has to earn its place.

### Never worse than the known plan

- `Refine` returns the known plan unless an island beats it. Without a known plan and without a moon on the way, `SolveWays` first solves without burns and starts from that.
- The real transfers to moons come after the search about the star, so the total can still come out higher. `PlannerSession` therefore compares the whole plans, and takes the refined one only if it is more than 0.5 m/s cheaper.

## Re-solves

An edit starts a new solve 350 ms after the last change, and cancels the one that runs. These run one after the other in the background: the plain solve, the refinement, the clash of the limits when one is broken, **EARLIER**, the variants of **OTHER WAYS** or **ASSIST**, **AIR SAVES** and **LIMIT COSTS**.

**The same events and limits give the same plan, whichever clicks led there.** An edit therefore solves from nothing, and only its own plain solve is the start of its refinement. `PlanNear` carries the dates and burns of a known plan into a solve in these cases:

- a clicked route
- a click on a row of **AIR SAVES**, whose plan is solved already
- the same plan read again, by **RE-SOLVE**, after the craft moved on or with other numbers for the craft
- a [change of a plan in flight](#changing-a-plan-in-flight), which starts from the plan flown

With a known plan the solver does this:

1. If the new plan has the same bodies about the star in the same order, the old dates are moved to fit the held dates, the stays and the earliest departure. The dates and burns are then polished under the new limits, and burns that save too little go out.
2. The date grid runs as usual.
3. The cheaper of the two is the plain plan. The refinement starts from both.

If the bodies differ, only the grid counts.

A **clicked route** works the same way. `PlannerView.ShowRoute` makes its bodies into events, holds their dates and passes its burns on as the starting point. The refinement can then still change the burns. For a destination at a moon, the arrival at its planet is not held, because it has to move to meet the moon. **RELEASE DATES** frees the other dates, within a window of up to 60 days on each side of the departure.

### EARLIER

The first plan is the cheapest in the window, and that can be on its last day. When the plan waits 60 days or more, `PlanSolver.Earlier` solves it again with a window that ends halfway through the wait. If that plan holds its limits and costs at most 10 % more, the page has a line **EARLIER** with how much sooner it departs, how much sooner or later it arrives, and the delta-v it adds. The line shows dots while the search runs. A click sets **WINDOW** to that half, and the solver then gives the same plan. There is no line for a held departure, or once the craft has left.

## Planets with moons

About a planet, distances are short and the moons move fast, so the date grid used about the star does not fit. `PlanTour` handles these legs.

### Tours

A tour is the list of coasts inside one block, such as orbit to moon, moon to moon, or moon back to orbit. Each coast has three numbers:

- the **wait** before it, in days, or in turns of the orbit if that is an ellipse
- the **flight time**
- the **raised periapsis** to leave from (**TOUR PE ALT**), for a coast that starts in an elliptical orbit about the planet, or the **full turns** on the way, for a coast from one body to another. `PlanTour.Straight` in its place is one burn on the way in to the periapsis, wherever the craft is on the orbit

A **beam search** goes through the coasts in order. It tries many waits and flight times from the states it holds, then keeps up to 90 of the best results, which must differ in arrival time by over 3 % of the period of the moon. After the last coast it keeps ten, and polishes the best nine with Nelder-Mead over the whole tour. A day costs 0.3 m/s here, or 20 m/s with **MINIMISE > TIME**, so of two similar tours the shorter one wins.

The search runs twice, without turns and with up to **MAX TURNS** of them (8 when it is on **AUTO**), and the best nine of each are polished. A tour with turns replaces one without only if it saves more than 1 m/s for each day it takes longer. Lambert has two arcs for each number of turns, a fast and a slow one, and the sign of the third number picks between them. The arcs go round the pole of the orbit of the moon, because the moons of a tilted planet do not go round the pole of the star.

A tour also gets what a transfer about the star has: a chart of its dates (**PORKCHOP**), burns on the way from the same evolution as [below](#refining-a-plan-with-deep-space-burns), and a known plan as a starting point.

**Craft at moons.** A craft in orbit about a moon is one system further down: star, planet, moon. A part of the plan that starts and ends at such a craft is solved about the moon, and the rest of the plan goes on from the moon.

From an elliptical orbit, the craft can change its orbit at periapsis so that it comes back when the moon is right, turn the plane and raise periapsis at apoapsis, and leave at periapsis. Or it leaves with one burn far out, which turns the plane, raises the periapsis and meets the moon at once. `InwardStart` lists the places for that burn, and the [next burn](#the-next-burn) looks in the same places, so plan and flight cost the same: eight flights from Earth to Titan, Rhea, Callisto and Io end within 50 m/s of their plans.

If a tour takes longer than the stay at the planet, the stay is extended and the search about the star runs again. If the fourth pass still does not fit, the solver gives up with `TOUR EXCEEDS STAY`. The stays settle before the refinement starts.

### From the arrival to the first moon

The arrival at a planet and the flight to its first moon depend on each other. A long capture ellipse is cheap to enter, and the direction of the arrival decides how much the plane has to turn. On the event at the planet, the row **VIA** (**AP** when the event is an **ORBIT**) sets how the solver treats this (`MoonPath`):

| Choice | What the solver does |
| --- | --- |
| **SET** | Captures into **PE ALT** and **AP ALT** as entered. The dates about the star do not take the moon into account. |
| **ORBIT** | Captures at **PE ALT**, and picks the apoapsis and the plane of the orbit. With **BY > AIR** the air makes that orbit. |
| **DIRECT** | Flies from the arrival hyperbola straight to the moon, with no burn at the planet. |
| **BEST** | Solves **ORBIT** and **DIRECT** and keeps the cheaper. The refinement then runs on that one. |

The choice exists for a **CAPTURE** at a planet between a moon and another planet, on the way in or out. The capture at the moon can be by engine or by [air](#capture-in-the-air-of-a-moon). The moon can also be a flyby, see [below](#past-a-moon-on-the-way-in-or-out).

An event at the planet that the planner put in itself has the mark `Auto` and shows as **SOI ENTRY** or **SOI EXIT**. It asks for nothing, and it goes when the moon goes.

Drag passes save nothing before a moon, because the transfer needs a high apoapsis. They need **AP > SET** there.

With **ORBIT**, the capture plane can roll about the arrival asymptote at no cost, because the craft can pass the planet on any side. The roll is free unless **INC** is set.

### The estimate for the dates

The searches about the star price a great many arrivals, far too many to solve a tour for each. `MoonCost` therefore fills a table before the search. It holds the cost from the arrival as far as the moon over two values: the excess speed, up to 80 km/s, and the angle between the arrival and the orbital plane of the moon. The grid, the polish and the evolution all read it.

- For **ORBIT**, an entry is the cheapest mix of the capture burn, one burn at apoapsis that turns the plane and raises periapsis, and the arrival at the moon. The apoapsis goes from just past the moon to 90 % of the sphere of influence. By air, the capture costs the lift of the periapsis half a turn later and the price of the [entry window](#the-entry-window), each at the apoapsis picked.
- For **DIRECT**, it is the arrival at the cheapest point where the arrival hyperbola can meet the orbit of the moon, on either side of the planet.

The arrival at the moon is a burn or, for a capture by air, the trim after the pass and the price of a missing or thin window.

The table takes the orbit of the moon as a circle, and the moon as always in the right place. With **INC** or **LAN** limited it has a third value, the roll of the capture plane about the arrival. **TOUR PE ALT** and the dates asked for at the moon count too.

### A latest arrival at a moon

The search about the star sees only the planet, so it does not know how long the way on to the moon takes. `PlanSolver.ByDates` handles a latest arrival at a moon in steps:

1. It solves without the limit. When that plan is early enough, it is the answer.
2. Otherwise it solves with the arrival at the planet 15, 40, 80, 150 and 280 days before the limit, side by side, and once with the limit as it is.
3. The cheapest plan inside all limits wins, and the search for burns runs on that one.

The search for clashing limits only asks whether there is a plan, so it stops at the first one.

### The real transfer

The estimate picks the date about the star. Then the moon has to be there:

- **ORBIT:** `MoonCost.Starts` lists transfers of the same shape, with the number of turns in the capture orbit chosen so that the moon is in place. `PlanTour` flies them exactly and polishes the best, with the apoapsis and the roll among the free numbers. If the arrival at the moon is held or **TOUR PE ALT** is set, the beam search finds the starting points instead.
- **DIRECT:** `Phase` shifts the arrival at the planet by up to half a turn of the moon each way, in 48 steps, with the exact encounter for each. It then polishes the five best, with all free dates and burns. If the arrival at the planet is held, only that date is tried.

The finished plan shows the exact values, not the estimate.

### Past a moon on the way in or out

A moon can be passed between the arrival at its planet and the capture there, or on the way out to another planet. The craft is on a hyperbola about the planet on the outer side of the moon and has no orbit to wait in. `PlanJoin` therefore moves the arrival within one turn of the moon until the moon is there, and then polishes all dates, burns and numbers of the way together.

One pass of Titan by gravity helps less than it sounds, because a capture deep at Saturn is cheap:

| Periapsis asked for at Saturn | Saved by Titan's gravity |
| --- | --- |
| 5,000 km | nothing |
| 100,000 km | about 90 m/s |

### Through the air on the way

**BY > AIR** on a **FLYBY** goes through the air and on to the next body (`PlanAir`). The air takes speed off and turns the path. `EntryWindow.Through` flies the craft for pairs of speeds in and out. It gives the entry angles that work, and the turn that comes with each. What the air cannot do is a burn after the pass. The periapsis follows from the window and cannot be limited.

From the planner tests, with the model of Titan's air and a craft of 207 kg/m², L/D 0.35 and 2.5 g:

| Plan from Earth | By engine | Through the air | Window |
| --- | --- | --- | --- |
| Saturn, periapsis 5,000 km | 8,572 m/s | 7,562 m/s, by Titan | 4 km |
| Saturn, periapsis 100,000 km | 9,114 m/s | 7,593 m/s, by Titan | 10 km |

Both captures at Saturn cost nothing after the pass. The thin window at 5,000 km adds 233 m/s of price, which the delta-v does not show.

### What air would save

`PlanSavings` puts air into a solved plan at one more place at a time and solves each of those plans the way the one on the page was solved. It looks at two kinds of place: an **ORBIT** or a **FLYBY** without air at a body that has some, and a moon with air that the craft can pass on the way in, before an orbit about the planet or before another moon. It offers a plan that saves at least 50 m/s, holds every limit and has an entry window. The search runs after the plan, its refinement and the **ASSIST** table, so it delays none of them, and the list is empty from an edit until the new plan has its own answers. Air at a planet before a moon goes through the same search for the transfer as a capture by engine, so it is offered there too. For a change of a plan in flight it looks only at the stops ahead, and solves them from where the craft is. A plan shown as it is flown is not searched, so it has no list. **ENGINE** stays the default: only a click on a row changes the plan.

### Capture in the air of a moon

A moon with an atmosphere, such as Titan, can capture the craft by air. It works from an orbit about the planet and straight from the arrival there, so **ORBIT**, **DIRECT** and **BEST** all apply. The speed against the moon sets the [entry window](#the-entry-window).

This can change which way is cheaper. By engine, a slow arrival at the moon saves a lot of delta-v. By air, the speed costs almost nothing while there is a window. Earth to Titan in the planner tests, with a model of Titan's air and a craft of 207 kg/m², L/D 0.35 and 2.5 g:

| Way | Capture at Titan | Delta-v | Speed against Titan |
| --- | --- | --- | --- |
| **ORBIT** | by air | 8,760 m/s | 7.1 km/s |
| **DIRECT** | by air | 7,680 m/s | 7.05 km/s |
| **BEST**, which takes **ORBIT** | by engine | 10,580 m/s | 2.1 km/s |

Both arrivals by air have a window of about 10 km.

## Checking a plan

The solver moves some limits and prices others. So `PlanCheck` reads every solved plan again, the refined one too, and holds it against what the events ask. A plan that breaks an active limit does not count as solved.

`PlanCheck.Quantities` is a table. Each `PlanQuantity` has a name, a unit, a way to read it from the plan, the least and the most that the event allows, and a tolerance.

| Group | Quantities | Tolerance |
| --- | --- | --- |
| Time | **DEPART**, **ARRIVE**, **STAY**, **TIME AFTER BRAKING**, **PASS**, **RENDEZVOUS** | 1 minute |
| Leg | **MISS**: how far the leg ends from its body | 1 % of the sphere of influence, or 10 km without one, and at least 1e-5 of the distance from the centre |
| Orbit and pass | **PE ALT**, **AP ALT**, **TOUR PE ALT** | 0.1 % of the radius, at least 1 km |
| Orbit and pass | **INC**, **LAN** | 0.05 deg |
| Air | **ENTRY WINDOW**, **ENTRY SPEED**, **ENTRY ANGLE** | at least 0.1 km wide, 1 m/s, 0.05 deg |
| Landing | **SITE MISS**, **SUN ELEVATION**, **SOLAR TIME** | 0.5 % of the radius, 0.5 deg, 0.05 h |

The light counts only with **REQUIRE**.

The check flies each leg from its start, over its burn, to its end. It takes the periapsis, the apoapsis and the plane from `PlanFlight`, which holds what the craft will aim at. The periapsis of a flyby comes from its price.

**OTHER MOON** is no limit of an event, but it breaks a plan like one. `PlanStray` follows every leg about a planet, and the orbits it waits in, through the real spheres of influence. A moon that the plan does not name there would bend the path into another one. When the cheapest tour has such a moon in its way, `Tour.Solve` searches once more for one that keeps 1.1 times the sphere of influence away from all of them, and shows the first one only if there is no other.

Some limits cannot hold whatever the dates are: an orbit about a small moon that would leave its sphere of influence, or an inclination below the declination of the arrival. The clash report names them. `tests/AdvancedFlightComputer.Planner.Tests` (`limits`) puts random limits on plans. Every answer has to hold them or name a clash.

`PlanStatus` turns the result into the word in the event bar. **OFF LIMIT** appears only where the word would otherwise be a good one, such as **GO**. The page of the event names the broken limit with its value. **TIME AFTER BRAKING**, **ENTRY WINDOW** and, at an arrival from another planet, **INC** have warnings of their own there.

## Limits

- **Spheres of influence are points** about the star. Bodies move on fixed ellipses, and only the central body pulls on a coast. The dates and burns are a good start, not a flyable solution, so expect corrections.
- **The first orbit is assumed to point the right way.** Turning it into the departure plane costs extra. A departure after a stop is priced from the real orbit: its plane, its long axis, and a turn at apoapsis when that is cheaper (`PlanLeave`).
- **Launch and final descent:** the delta-v leaves out the launch, and the final descent of a landing with an atmosphere.
- **At most one full turn** about the star on a leg, unless **MAX TURNS** asks for more. On **AUTO** it is allowed only next to a stop and inside 4 AU.
- **One deep-space burn** at most for each leg.
- **A pass at a moon without a burn is hard to fly** when it has to bend the path a lot. In the offline flights, Earth, Callisto, Jupiter and Saturn cost 900 to 1,000 m/s more in corrections than planned.
- **No automatic flybys of moons** about a planet in the sequence solver. It uses a moon flyby only if that is an event in the plan.
- **A start at a moon is solved in two steps:** first the way to the orbit about its planet, with at most 40 days to choose the departure from, then the flight about the star. The two are not optimised together.
- **Bodies:** the planets and small bodies of one star, their moons, and craft around any of these. Orbits with an eccentricity of 0.98 or more, and unbound ones, are left out.
- **Chained passes of moons without burns** drift from the plan, because the plan has the moons as points. What the first pass leaves off grows over the next. The corrections aim through each pass at what follows, and take most of it out: with two or three passes of one moon about nine in ten test plans fly within about 10 %. The others cost up to 90 % more, and a few flights lose their way before the last moon. With four passes that happens more often.
- **Long legs about a planet with many turns** can have a departure that costs more than planned. Two of the test flights cost 1 km/s more.
- **No guarantee of the best plan.** The grid has a finite step and the evolution is random. A cheaper plan can exist.

## Code map

| File | Main type or method | Role |
| --- | --- | --- |
| [PlannerSession.cs](../../AdvancedFlightComputer/Features/Planner/PlannerSession.cs) | `Poll`, `Begin`, `TakeRefined` | The current plan, undo, and the background jobs |
| [PlanFlight.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanFlight.cs), [PlanKeep.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanKeep.cs) | `Of`, `At`, `Shown`, `KeptSolution` | A plan as a craft flies it, and its solution in a save |
| [PlanRest.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanRest.cs) | `Of`, `Solve`, `Join`, `Take` | What is left of a plan in flight, solved from where the craft is |
| [PlanAgain.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanAgain.cs) | `Find`, `Can` | The rest of a flown plan solved again after a burn |
| [PlanRoll.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanRoll.cs) | `Of` | What a flight costs up to its next stop, flown on with exact burns |
| [PlanNext.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanNext.cs) | `Find`, `Steps` | The next burn from the real orbit |
| [PlannerBurns.cs](../../AdvancedFlightComputer/Features/Planner/PlannerBurns.cs) | `Create`, `Guard`, `TakeShown` | The plans that crafts fly, and their burns in the game |
| [CraftBurn.cs](../../AdvancedFlightComputer/Features/Planner/Engine/CraftBurn.cs), [CraftSpot.cs](../../AdvancedFlightComputer/Features/Planner/Engine/CraftSpot.cs) | `Of`, `Out`, `Escapes`, `Near` | The real departure burn and the place of the craft, for the pictures |
| [PlannerFrame.cs](../../AdvancedFlightComputer/Features/Planner/PlannerFrame.cs) | `Read`, `Start` | Bodies and craft of the game as a `PlanSystem` |
| [PlanEvent.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanEvent.cs) | `PlanEvent`, `Means`, `Outcome`, `MissionPlan`, `MoonPath` | The input of the solver |
| [PlanEdit.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanEdit.cs) | `Make`, `Fix`, `Insert`, `PicksMoonPath` | The choices on the page as events, and edits that keep a sequence flyable |
| [PlanSolver.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanSolver.cs) | `Solve`, `SolveStar`, `Evaluate`, `Phase`, `Earlier` | Blocks, date grid, polish, exact cost |
| [PlanRefine.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanRefine.cs) | `Refine`, `Island`, `Approach`, `PlanNear` | Evolution with deep-space burns, and re-solves |
| [PlanTour.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanTour.cs) | `Solve`, `Fly` | Coasts about one planet |
| [MoonCost.cs](../../AdvancedFlightComputer/Features/Planner/Engine/MoonCost.cs) | `Of`, `Grid`, `Starts` | Estimate from an arrival to a moon, and transfers to start from |
| [PlanCosts.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanCosts.cs) | `BurnFromOrbit`, `Flyby`, `Arrive` | Prices of burns, flybys, landings and rendezvous |
| [EntryWindow.cs](../../AdvancedFlightComputer/Features/Planner/Engine/EntryWindow.cs) | `At`, `ForOrbit`, `Through` | Entry angles of a craft in the air of a body |
| [PlanHeat.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanHeat.cs) | `Of`, `High` | Peak heating of a pass or an entry |
| [PlanSavings.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanSavings.cs) | `Ways`, `Find` | Where air would save delta-v |
| [PlanAir.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanAir.cs) | `Pass` | A pass through the air that goes on |
| [PlanLeave.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanLeave.cs) | `Place` | Departures from the real orbit |
| [PlanBurnTime.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanBurnTime.cs) | `Departure` | What the length of the departure burn costs |
| [PlanOwnWay.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanOwnWay.cs) | `Next` | The plan's own departure, for a pass of a moon that keeps its date, or a burn on the way where that is the cheaper way |
| [PlanThrough.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanThrough.cs) | `Least`, `ToBurn` | The cheapest aim through a pass of a moon, with what comes after it |
| [PlanStray.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanStray.cs) | `Of` | Moons in the way of a leg about a planet |
| [PlanJoin.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanJoin.cs), [PlanHyperbola.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanHyperbola.cs) | | Moons passed on the way in and out |
| [PlanLimits.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanLimits.cs) | `Rows`, `LimitSet` | What an event can limit |
| [PlanClash.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanClash.cs) | `Prices` | Limits that clash, and what each limit costs |
| [PlanCheck.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanCheck.cs) | `Quantities`, `Read`, `Breaches` | A solved plan against the limits of its events |
| [PlanStatus.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanStatus.cs) | `Of` | The word for an event in the event bar |
| [PlanMath.cs](../../AdvancedFlightComputer/Features/Planner/Engine/PlanMath.cs) | `Lambert`, `Coast`, `Minimise` | Two-body maths and Nelder-Mead |
| [PlannerView.cs](../../AdvancedFlightComputer/Features/Ui/Console/Pages/PlannerView.cs) | `ShowRoute` | A clicked route as events with held dates |
| [RoutesView.cs](../../AdvancedFlightComputer/Features/Ui/Console/Pages/RoutesView.cs) | `Onward` | The route list, and the way on to a moon |
| [RouteSession.cs](../../AdvancedFlightComputer/Features/Routes/RouteSession.cs) | `Solve`, `Refine` | The search inputs, results and jobs |
| [RouteFrame.cs](../../AdvancedFlightComputer/Features/Routes/RouteFrame.cs) | `Find`, `Read` | Ends and bodies of a route search |
| [RouteJob.cs](../../AdvancedFlightComputer/Features/Routes/Engine/RouteJob.cs) | `Search`, `Refine` | Threads, islands and the stop rule |
| [RouteDefaults.cs](../../AdvancedFlightComputer/Features/Routes/Engine/RouteDefaults.cs) | `For`, `LooseCapture` | Search ranges and the capture ellipse |
| [yarnball.h](../../third_party/yarnball/capi/include/yarnball.h) | `yb_search`, `yb_refiner_evolve` | C interface of the route engine |
| [mga.rs](../../third_party/yarnball/engine/src/mga.rs) | `search_in`, `extend` | Flyby orders and dynamic programming |
| [mga1dsm.rs](../../third_party/yarnball/engine/src/mga1dsm.rs) | `Mga1Dsm`, `Refiner` | Trajectory model with one burn per leg |
| [sade.rs](../../third_party/yarnball/engine/src/sade.rs) | `Sade` | Self-adaptive differential evolution |

`tests/AdvancedFlightComputer.Planner.Tests` and `tests/AdvancedFlightComputer.Routes.Tests` check both searches without the game.

## The next burn

A mission takes months, and no burn ends exactly where it should. So the planner never puts a whole plan into the flight computer. `PlannerBurns` creates one burn, waits until it has flown, and works out the next one from the orbit the craft is really on.

- `PlanFlight` is the solution as the craft flies it: legs with a start and an end, and what happens at each stop. The craft holds it from the first burn on, and the save keeps it in `afc-mission-plan.json`, with its events and limits (`Plan`) and its solution (`Solved`). Later edits on the page do not change it, see [below](#changing-a-plan-in-flight). A flown burn can, see [here](#solving-the-rest-again). A stop is saved with its `Outcome` as a number. Older saves have a number for the goal in its place, and `FlownStop.Goal` still reads it.
- `PlanNext.Find` gives the next burn: the departure, a deep-space burn, a correction, a flyby burn, a capture, a trim of a drag pass or a trim of the orbit after a capture.
- A departure half a turn away from its target cannot pick the side on which the craft passes. If the craft goes past a planet straight to a moon, that departure aims at the planet itself, because the time of the arrival counts more than the side. The first correction then picks the side.
- When no burn can pick the side of a body for a fair price, the departure aims at the body itself, and the first correction picks the side.
- A departure to another body looks along its way out for a moon of the body it leaves. If the way goes through the sphere of influence of one, the burn waits some orbits, up to three days.
- A flyby that a later burn or another moon counts on keeps its date, except that a leg with turns may miss it by up to 2 % of its time when the transfer does not exist from the edge of the sphere of influence. Other arrivals at moons may move a little where that is cheaper.
- A correction before a flyby aims through the pass at the body after it, with the time of the pass free. So it takes out the error that counts later, not the one at the flyby. When the exact aim is not found, the pass that comes within a quarter of the sphere of influence of that body will do, because an early small burn and a trim after the pass cost far less than one large burn later.
- `NextBurn.PlannedDv` is what the plan has for a departure, a deep-space burn, a flyby burn or a capture. A correction has none, unless the rest of the plan was solved again. A capture at a moon after a stop at its planet has none, because the way there is found anew for the least of both burns. Neither has a deep-space burn after a departure from orbits about its centre, because the two share their cost another way than in the plan. The page warns when the burn costs over 10 % and over 100 m/s more, and offers **PLAN FROM CRAFT** where a plan can start.
- With a deep-space burn still ahead, a correction before it is made only if that is cheaper than putting the error into that burn.
- About a planet, a pass of a moon with a burn on the way after it is aimed so that the sum of the burn now, the correction after the pass, the burn on the way and what the arrival costs more is least (`PlanThrough`). An exact aim at the burn place costs more, and an aim at the pass alone leaves an error of hundreds of m/s behind it. The aim counts a way through another moon as a loss. A burn beside a moon under 30 m/s goes into these corrections. When the craft leaves the pass too far off for a correction to be found, it burns the transfer to the next moon at the date of the plan, which is what the aim counted.
- A correction on the way to a capture counts what the capture then costs. A late correction can be small and still make the arrival at a small moon 40 to 80 m/s dearer.
- A correction too small to burn now waits until the same error takes a larger one, before a flyby and on the way to a large sphere of influence too.
- An aim that costs more than the way out in its direction and a correction at the edge of the sphere went astray, and is not used. Without a flyby burn under 5 km/s the planner says **OFF COURSE**.
- After the departure burn at a stop, the planner does not capture again when going on costs less.
- The turn at apoapsis before a departure compares both ways round the orbit. Near a right angle they cost the same to turn to, and only one goes out the right way.
- A transfer from the orbit about a planet to a moon does not go through the sphere of influence of another moon.
- After a capture by air, the periapsis goes up at the next apoapsis, and the transfer to the moon starts from there.
- Before a pass by air there is only the correction to the middle of the window. **SET AEROPASS** then hands the speed, the direction and the plane of the way out to [AEROPASS](../guidance/orbital-entry.md#aeropass). What the pass leaves of the error is taken out by the next correction.
- The rest of a departure that ended early is offered while it is still cheaper than a correction outside the sphere of influence. A craft still in a bound orbit gets a new departure at a later periapsis.
- Without a burn under 5 km/s that reaches the target, or with one over the limit for a craft far off course, the planner tries a new transfer from the orbit the craft is on, for a target that is not a pass on to somewhere else.
- A leg starts at the edge of the sphere of influence, not at the body. After turns, or after weeks inside the sphere of a giant planet, a metre per second at the start moves the arrival very far. The departure and a correction outside are then minimised together.
- A flyby burn at a small moon is planned from outside its sphere of influence, because inside there are only minutes left.
- A target without gravity gets a **Match** burn beside it. A moon counts as such a target when its sphere of influence is under 1.5 of its radii (`PlanBody.LeastSphere`), as with Phobos and Deimos.
- About a planet, a correction over 50 m/s competes with a new transfer from the orbit the craft is on. Each further burn counts 10 m/s, so the planner prefers fewer burns.
- From a long orbit about a planet to one of its moons, `PlanNext.Steps` compares three ways: a transfer from a periapsis, a small burn on the way in to a periapsis that moves the time at the moon, and burns at apoapsis and periapsis before the transfer. The second is often the cheapest once the periapsis is up at the moon's orbit. The checks `Flights.ToMoons` fly 16 of these and allow 30 m/s over the plan.
- The plan prices burns as instant. A long departure burn costs more, which the page shows as [**LONG DEPARTURE BURN**](#departure-and-capture-burns) until the craft has left.
- A pass of a moon that has to keep its date is flown to with the departure of the plan itself (`PlanOwnWay`): a burn at periapsis that moves the apoapsis, one at apoapsis that turns the orbit and lifts the periapsis, and the transfer. The cheapest way to the moon alone comes there at another date and speed, and what follows then costs thousands of m/s more. The size of each burn comes from the orbit the craft has, so that it is at periapsis on the day of the departure. The way counts what the arrival velocity is off the plan's, keeps clear of other moons, and gives up to `PlanNext.Steps` when it costs over 30 % and 100 m/s more than planned. Right after a capture at the planet it goes up to 5 km/s more, because the capture comes on another day than planned and `Steps` costs still more later. The apoapsis of that capture is the one with which the first orbits of the plan still end on their date. `FlownLeg.Lead`, `Going` and `Arriving` have the plan's numbers. An older save has none, and uses `Steps`. On the last turn before the pass, once the coast enters the sphere of influence of the moon, only the aim through the pass (`PlanThrough`) acts: it moves the periapsis on purpose, and a departure back to that of the plan would undo it.
- A leg to a goal without a date, with a deep-space burn after orbits to wait in, has two ways: the plan's own, whose departure counts on the place and the date of that burn, and the one that `PlanNext.Steps` finds anew. The next burn is of the own way only when its departure, its burn on the way, its arrival and its days cost no more in total than the other (`PlanNext.Cheapest`). A way that leaves the sphere of influence of the planet does not count. Each search compares again until the departure, also where the orbit comes near the moon by chance. From a long orbit about the Earth to the Moon it is often the cheaper one, and about Saturn and Jupiter mostly not.
- Any other phasing burn clears the planned date of the departure after it. The date is worked out again from the new orbit.
- The search runs again when the orbit changes, when the burn comes near, and every 20 s.
- The flight moves on (`PlanFlight.With`) when a burn has flown, not when it is created. `PlannerBurns.Guard` tells the two apart by the momentum and the shape of the orbit before and after (`CraftBurn.Share`): over 5 % of the burn counts as flown, also when it was cut short or flown by hand up to 10 minutes late. A burn that was deleted or let go by changes nothing. A burn that runs is over when it leaves the flight plan, or after 10 s without thrust. Those are seconds of game time, so a pause does not count, and the orbit is compared with the one at their start, so a weak engine does.
- After a departure burn, `PlannerAgain` looks once for a rest of it, also with the page closed, and one alert names it.
- `PlannerBurns.Guard` keeps a created burn at its place in the orbit. Attitude firings change the period a little, which adds up over the hundreds of turns before a departure. It looks every 500 ms, moves the burn when the craft would be more than 0.1 degrees off, and turns the delta-v with it. It leaves a burn alone from 30 s before ignition, on an open orbit, and once the player changes it. The places are saved in `afc-mission-burns.json`. After a load, each one finds its burn in the flight plan by time and delta-v.

The offline test `sloppy` flies plans with each burn a share too long or too short, and checks what the page says: no plan is complete on an orbit into the ground, and every wait has an end. Most cases ask for no price or arrival. Earth to Venus, Earth and Jupiter with the burn at Venus up to 5 % or 2 degrees off has a limit on both.

### Changing a plan in flight

`MissionPlan.Flight` names the craft that a plan on the page belongs to. From that, `PlanFlight.Shown` tells what the plan is to the craft, and **PLAN SHOWN** says it on every page:

| Words | Meaning |
|---|---|
| **FLOWN BY** X | The plan as X flies it, X being this craft or another one. The page shows the kept solution (`KeptSolution`) and searches nothing, because a new search can find another mission. **RE-SOLVE** by this craft [solves the rest again](#solving-the-rest-again) once it is about the star. **RE-SOLVE** on the plan of another craft makes a copy for this one. |
| **CHANGED** | The plan of this craft with edits it does not fly. |
| **NOT FLOWN.** X **FLIES ANOTHER PLAN** | Any other plan. |
| **NOT FLOWN** | The craft flies none. |

**SHOW** brings the flown plan back to the page. **FLY CHANGES** or **FLY THIS PLAN** makes the craft take the one on the page. A burn already planned has to be deleted first.

Before the departure a changed plan is solved like any other. After it, `PlanRest` solves only what is left:

- **In orbit at a stop**, the rest starts from the real orbit, now. The way on may take a turn about the star, as in the whole plan.
- **On the way**, the coast of the craft goes into the system as a body, and the rest starts at that body. The next arrival is held at its date. About a planet it may move to where the coast really meets the moon.
- `Join` puts the answer behind the part already flown, so the events keep their numbers. `Take` makes the flight from it and leaves the current leg as it is.
- Events behind the craft cannot be edited. Another next stop, or an arrival limit that the coast does not meet, is refused with the reason. **PLAN FROM CRAFT** then starts a new plan.
- Inside a sphere of influence there is no answer until the craft is on a closed coast to its next stop.
- **FIRST BURN** is the next burn after the change. Close to a stop it can be large, because the side and the plane of the arrival are then expensive to move. The total delta-v does not include it.

A save from before the events were kept has only the stops. If the plan kept from the page has the same stops, `PlanRest.Restored` solves it with the dates of the flight and gives the events back. Otherwise the page says that the events are not in the save. The offline test `held` flies 16 missions and changes the plan before every burn.

The kept solution has to have every field of `PlanLeg` and `PlanStop`, such as the apoapsis picked for a pass (`AirAp`) and the peak heating (`Heat`). A field that is not public needs `[JsonInclude]`, and `held` checks that.

### Solving the rest again

A correction back to the dates of the plan is seldom the cheapest way on. So after each flown burn the rest of the plan is solved again. Only a coast about the star counts, more than 5 days before the next arrival. Inside a sphere of influence the plan stays, and is solved again once the craft is out.

`PlanAgain.Find` does it without the game:

1. The coast of the craft goes into the system as a body. The rest starts at it from now on, with the limits of the player. Unlike in `PlanRest`, the next arrival is free, so a correction can become a part of a deep-space burn. The search starts from the dates and burns of the held plan.
2. `Join` puts the answer behind the part already flown. The burn at the start becomes `PlanLeg.Trim`, a correction on the leg the craft is on, and `FlownLeg.FixAt` in the flight. A leg can have both that and a deep-space burn. The events keep their numbers and limits, and a plan with other centres or other stops is not taken.
3. `PlanRoll` flies both plans from here up to the first stop, with `PlanNext`, exact burns and the real spheres of influence. What the plan has after that stop is added. The burns of the held plan alone would leave out the corrections it still needs.
4. The new plan is taken if it saves more than 10 m/s, more than 1 % of what is left, and 10 m/s for each burn more. A smaller gain is noise of the search, and the plan would go to and fro. It also must not break a limit in the flown price further than the held plan does.

With **MINIMISE > TIME** the end may not move later than the held plan really gets there, because the player paid for that date. Then the new plan is taken only if it is cheaper and not later.

`PlannerAgain` does it in the game. `PlanFlight.Due` marks a flight with a new burn, and stays in the save. `PlannerBurns.Guard` calls it each 500 ms, also with the page closed, for the craft in control. One worker runs at a time.

- It waits while a burn is in the flight plan or the page has an edit of the plan (**CHANGED**). Both also stop a search that runs.
- Under warp the first burn is planned later, by what passes in 1.5 times the last search, and in 5 s at least. With a moon tour behind the arrival a search takes 5 to 20 s. When over 10 days pass in that time, it waits.
- Within 5 days of the next event nothing is solved. The flight stays due as long as a later leg is about the star, because a flyby without a burn would not ask again.
- An answer is dropped when the coast has changed or its first burn has passed. The next search starts 5 s later.
- It creates no burn. **PLAN CHANGED** on the page says what changed until the next burn has flown (`PlanFlight.Changed`), and the log has both prices.

The offline test `again` flies missions with one burn off, or none, and compares the held plan with the one solved again, in m/s from the parking orbit:

| Mission, error of the departure | Clean | Held | Solved again |
|---|---|---|---|
| Earth, Venus, Mars, -5 % | 6575 | 13154 | 7112 |
| the same, -2 % | 6575 | 6893 | 6770 |
| the same, +2 % | 6575 | 7053 | 6921 |
| the same, +5 % | 6575 | 8600 | 7419 |
| Earth, Venus, Earth, Jupiter, -5 % | 6816 | 8417 | 6999 |
| the same, -2 % | 6816 | 6902 | 6902 |
| the same, +2 % | 6816 | 7132 | 7074 |
| the same, +5 % | 6816 | 7589 | 7360 |
| the same from day 12853, 2 degrees off | 6069 | 10260 | 6185 |
| Earth, Earth, Jupiter, +1 % | 5615 | 5788 | 5727 |
| Earth, Saturn, Titan pass, Rhea, -2 % | 11927 | 12412 | 11634 |
| Earth, Saturn, Titan pass, Iapetus, -2 % | 9986 | 10722 | 10050 |
| Earth, Jupiter, Ganymede pass, Callisto, +2 % | 10184 | 11064 | 10736 |
| Earth, Venus, Earth, Jupiter, Ganymede pass, Callisto, -2 % | 9905 | 10002 | 10002 |

The rest of the departure is not flown there, so these errors are what a player makes who leaves the sphere of influence without it. On clean flights nothing is changed. The clean flights with moons cost at most 200 m/s more than their plans. `PlanRoll` stops at the planet and takes the price of the plan for the moons, so a new plan can cost some tens of m/s more there than it promised. The mock scenarios `again` and `deleted` run the part in the game.

### When to correct

A correction costs less the earlier it is. But the cutoff error of the burn also has longer to grow, so an early burn can miss by more than the error it removes. The planner compares the times along the leg by the total cost: the burn itself, plus the later trim that its own cutoff error makes necessary. The trim is at the first place where a cutoff error stays inside half of the miss the arrival can bear.

- Far off course, the burn itself is the large part, so it comes early.
- Close to the course, the cutoff error is the large part, so the burn waits until it is less sensitive.
- Inside the bearable miss, there is no burn.

The cutoff error is 0.1 m/s, plus the speed gained in one 0.02 s frame at full thrust, plus 0.3 % of the burn.

## The entry window

At the speeds of an arrival from another planet, a craft can enter only between two angles. Below the shallow one, the lift cannot hold the craft in the air, even pointed straight down. Above the steep one, the load is over the limit at every bank, or the craft reaches the ground before it is slow. The roll counts: entry guidance turns 5 deg/s, so from lift up to lift down takes about as long as the dip.

`EntryWindow` finds both by flying the craft: a point mass with the ballistic coefficient, the L/D and the load limit of the craft, through the atmosphere of the game. For 207 kg/m², L/D 0.35 and 2.5 g at Earth:

| Speed at the top of the air | Entry angle | Periapsis |
| --- | --- | --- |
| 11.0 km/s | 4.6 - 5.35 deg | 63 - 77 km |
| 11.8 km/s | 5.0 - 5.4 deg | 68 - 76 km |
| 12.5 km/s | none | none. 3.5 g opens it |

The search looks up to 30 deg first, and up to 75 deg if nothing works below that. A small body with a high atmosphere needs the steep angles. With the same craft and the model of Titan's air in the planner tests, a capture to an apoapsis of 1,500 km needs 33 to 36 deg at an arrival speed of 3 km/s, and 35 to 38 deg at 5 km/s.

- A landing is planned at the middle of the window, with 15 % of its width free on both sides. The glide that the same flights give places the site.
- `PlanNext` corrects until the periapsis is inside a quarter of the window, and closer when the aim is near an edge.
- **MEASURE** takes the craft from the belly-first sweep of entry guidance, with its mass now. The angles hardly depend on the mass.
- **Capture by air:** the window to an orbit needs the lift down to bring the apoapsis low enough, and the lift up to let the craft out again. `Aerocapture` aims at the middle of it. The price is the burn at the apoapsis that moves the periapsis to the drag passes, and the raise at the end. An arrival without a window counts 9,000 m/s more in the search, and one with a window under 10 km up to 200 m/s more. A flight that leaves the air again below the orbit asked for counts as held. The event bar says **NO WINDOW**, or **THIN WINDOW** under 4 km, before it says **ASSUMED CRAFT**. A return from a moon still captures by engine.
- [Above orbital speed](../guidance/orbital-entry.md#above-orbital-speed) explains the guidance that flies both.
- **Heating:** `PlanHeat` flies the planned pass at the one bank that comes out as asked, and takes the peak of the Sutton-Graves formula that entry guidance has in `EntryModel.HeatingRate`. Drag passes after a capture burn count at the periapsis, with the speed of the arrival. The limit and the nose radius belong to the craft (`EntryCraft.MaxHeat`, `Nose`), and **MEASURE** reads both from the settings on **LAND**. Too much heating is only a warning, **HEAT HIGH**: it moves no window and adds no price. The planner tests fly `FastEntry` through the same air. Without its heating limit, the guidance peaks within 12 % of the planner's number, and with the limit up to 16 % lower at Earth, because it then keeps the lift up for longer.
- The model leaves out the rotation of the body. This is the largest error of the window, about the width of the free margin at Earth.
