# For other mods: planned trajectories and external contact

AFC offers two small public hooks to other mods. Both live in the namespace `AdvancedFlightComputer.Api`, use only .NET types and KSA's `Vehicle`, and are meant to be bound by reflection, so neither mod needs a reference to the other and either can be absent.

- **`PlannedTrajectories`**: the trajectory AFC's landing guidance is flying for a craft, read-only.
- **`ExternalContact`**: a mod that holds or catches a craft tells AFC so, or tells it that the capture was given up.

Both are main-thread APIs in the game loop. AFC steps each craft in a `Vehicle.PrepareWorker` prefix; a hook in a `Universe.ApplyVehicleSolvers` postfix runs earlier in the same frame.

## Planned trajectories

```csharp
namespace AdvancedFlightComputer.Api;
public static class PlannedTrajectories
{
    public const int SchemaVersion = 1;
    public const double StaleAfterS = 0.5;
    public static ReadOnlyMemory<double> Get(Vehicle vehicle);   // empty: nothing published
}
```

`Get` returns one flat buffer of doubles per plan, or empty. The same buffer comes back until AFC flies a new plan, and it is never written again, so a reader may keep it. It is empty when no landing plan is flown, after the plan ends, and when AFC has not confirmed the plan for more than half a second of sim time (a fault, guidance switched off, the craft on rails, a load).

Published today:

- the touchdown planner's plan (6-DOF), while it flies one: not a standby plan, and not after the plan's end, when the craft flies the rest of the way to contact;
- the G-FOLD descent's plan.

The entry glide and burn (3-DOF) are not published yet.

### Layout (schema 1)

A header of `HeaderLength` values, then `Count` samples of `Stride` values each; sample k starts at `HeaderLength + Stride * k`. Read the lengths from the buffer (values 1 and 2) and check only the minimums: fields are only ever appended within a schema version. `PlannedTrajectoryLayout` has a constant for every index below.

| Header | Field | Meaning |
|---|---|---|
| 0 | SchemaVersion | 1 |
| 1 | HeaderLength | 32 or more |
| 2 | Stride | 17 or more |
| 3 | Count | samples, 2 or more |
| 4 | PlanId | increases with every new plan, about 10 a second; a new id is not a jump |
| 5 | Source | 1 touchdown (6-DOF), 2 entry (3-DOF, not yet), 3 G-FOLD |
| 6 | Flags | bit 0 nose, bit 1 body +Y, bit 2 the planner's own acceleration (else a finite difference), bit 3 an old plan flown open loop while the planner restarts, bit 4 the plan ends on its aim |
| 7 | AdoptedAt | sim time AFC began to fly the plan |
| 8 | ValidFrom | time of sample 0 |
| 9 | ValidUntil | time of the last sample; nothing past it |
| 10 | IgnitionTime | sim time of ignition, NaN for none; do not blend across it |
| 11 | BodyMeanRadius | m |
| 12, 13 | SiteLatDeg, SiteLonDeg | the LAND AT site the plan was solved for |
| 14 | OriginHeight | the origin above the mean radius, m: terrain, a fixed deck, or a catch point |
| 15-17 | OriginCcf | the origin in the body-fixed frame, m |
| 18-20, 21-23, 24-26 | East, North, Up | the frame's axes in the body-fixed frame |
| 27-29 | AimEnu | where the plan steers the centre of mass, NaN if unknown |
| 30, 31 | reserved | NaN |

| Sample | Field | Meaning |
|---|---|---|
| 0 | t | absolute sim seconds (`Universe.GetElapsedSeconds`), strictly increasing |
| 1-3 | r | centre of mass from the origin, east-north-up, m |
| 4-6 | v | velocity relative to the surface, m/s |
| 7-9 | a | total acceleration in the rotating frame, gravity included, m/s² |
| 10-12 | nose | body +X as a unit vector, NaN without flag bit 0 |
| 13-15 | bodyY | body +Y as a unit vector, NaN without flag bit 1 |
| 16 | mass | kg |

The frame is fixed to the ground, so a reader on the ground maps a whole plan with one constant transform: `p_ccf = OriginCcf + East*r.x + North*r.y + Up*r.z`, and velocities and accelerations take the rotation only. Interpolate r and v with cubic Hermite, a and mass linearly, and the axes with a normalised blend. Before `ValidFrom` take sample 0, which is the measured state at the solve.

### Binding

```csharp
static Func<Vehicle, ReadOnlyMemory<double>>? _get;

static void Bind()
{
    foreach (var asm in AppDomain.CurrentDomain.GetAssemblies())
    {
        var m = asm.GetType("AdvancedFlightComputer.Api.PlannedTrajectories", false)
                   ?.GetMethod("Get", BindingFlags.Public | BindingFlags.Static, null, [typeof(Vehicle)], null);
        if (m?.ReturnType != typeof(ReadOnlyMemory<double>)) continue;
        _get = (Func<Vehicle, ReadOnlyMemory<double>>)Delegate.CreateDelegate(typeof(Func<Vehicle, ReadOnlyMemory<double>>), m);
        return;
    }
}
```

Mod load order is not fixed, so retry the bind now and then until it succeeds. Treat the plan as a hint: anything that needs it must also work without it.

## External contact

```csharp
namespace AdvancedFlightComputer.Api;
public static class ExternalContact
{
    public const int SchemaVersion = 1;
    public const int Held = 1;      // the craft is held by something else
    public const int WaveOff = 2;   // the capture was abandoned
    public const int Cradled = 3;   // a pad bears on the craft and the catcher has re-centred on it
    public const int KindsKnown = 3; // the highest kind this AFC takes
    public const double MaxValidForS = 5.0;
    public static void Report(Vehicle vehicle, int kind, double validForS);
}
```

Report on every frame it is true, with a validity of a few frames (for example 0.25 s). A report that is not renewed lapses, so a sender that stops or faults never leaves a craft marked.

- **Held**: AFC treats it as a touchdown. It cuts the engines on the same step, lets go of the gimbals, RCS and its attitude hold, and ends the landing, as it does on ground contact. KSA raises no contact flag for a craft resting on another vehicle, which is what this report stands in for.
- **WaveOff**: while the craft's landing is aimed at a catch point (below), AFC gives the catch up and diverts: to the catch's `divertSite` if the body has that site, else to the nearest pad within 3 km, else to the ground under the catch point. A craft already past its plan's end, sinking the last of the way to contact, leaves the sink and solves again for the new site. Without a catch aim it changes nothing.
- **Cradled**: while the craft's landing is aimed at a catch point, a pad of the catcher bears on the craft and the catcher has taken the craft's place as its new centre (it closes the other arm onto the craft where it is). From the first report AFC's plan ends upright under where the craft's catch fitting (its pins, where your pads meet the hull) was then, so it stops steering back to the catch's axis and stands the hull up where the pad touched it; it keeps its heading and its touchdown sink and cuts nothing. **Held** still ends the landing. Report it on every frame it holds, as Held. `KindsKnown` is new with this kind: read it by reflection and send Cradled only when it is 3 or more (an AFC without the field knows kinds 1 and 2 and refuses 3). `SchemaVersion` stays 1.
- When **Held** ends a landing, the catch aim ends with it: the craft's own heights and legs come back for its next flight, and LAND AT stays on the catch point.

Bind it the same way, as an `Action<Vehicle, int, double>`.

## Catch points and fittings

A catch is declared in `AfcCatchPoints.toml` (see [Landing sites for mod authors](landing-sites.md)): a `[[catch]]` on the part that catches and a `[[fitting]]` on the part of the craft that is caught. SET on a CATCHES row of the TARGETS window aims the landing at the catch. The touchdown plan then:

- ends with the craft's fitting 0.3 m above the catch point, sinking at the touchdown rate, the centre of mass placed from the fitting's height above it along the thrust axis;
- ends upright with the fitting's line along the catch's line, the nearer of the two headings;
- has no braking limit of its own: it comes in as a landing on the ground would, at the catch point's height;
- pays for leaning more than 1° in its last 30 m above its end (opening over the 20 m above that), unless the catch declares an upright window of its own, so it sorts its sideways motion out higher and flips earlier;
- follows the catch point as it moves, such as on a carriage subpart.

The published plan's origin is the catch point, so its samples read directly as heights above the catch.

### The catch approach

A catch may also declare how a craft comes in, in the same `[[catch]]` table, and the structure it must keep clear of, in `[[keepOut]]` tables (keys: [Landing sites for mod authors](landing-sites.md)). With them the touchdown plan keeps to a **corridor** as well:

- a **funnel** about the catch's vertical, narrow where the hull meets the structure and flaring above it (`funnel*`), as declared (the catcher's **capture box**, `capture*`, no longer narrows it);
- an **upright window** (`uprightTiltDeg`) wherever the hull can reach a box;
- the **keep-out boxes**, grown by the craft's own size (measured from its colliders) and a margin, but never into the funnel, so the gap the craft is caught in stays open;
- an approach **speed envelope** (`approachDecelMs2`), the sink allowed at each height, which is what lights the burn early enough (for a craft whose engines at their floor brake harder than that, AFC raises it to 1.25 times what they brake, since it could never be met);
- a propellant floor, so a corridor the craft cannot pay for shows as such rather than as a plan that flies dry.

There is **no fixed hand-over gate** for a catch. Touchdown guidance's standby plans with the corridor (tightened a little), so its ignition comes as early as the corridor needs, and the hand-over comes the usual lead before that ignition; it also comes at once when the standby's plans use up half their margin while bellyflop flies on. Bellyflop aims a catch's fall **BELLYFLOP AIM SHORT** (50 m) out on the structure's side, opposite `openX/Y/Z`, with the nose over the structure toward the catch point, whatever direction the craft comes from; it then flips over the structure. `overflyM`, a fall aimed past the catch point on the open side, is read but ignored for now (the log says so).

A **WaveOff** for a catch with an open side climbs first when it is late (the burn lit, or the craft under `waveOffLateM` above the catch point): to rest `waveOffHoverUpM` above and `waveOffHoverOutM` out from the catch point, as high as the propellant allows after the divert. It then lands on the first of these clear of the structure: `waveOffM` out on the open side (and `waveOffAcrossM` across), measured from the catch point as it stands; `divertSite`; the nearest pad; the ground under the catch point.
