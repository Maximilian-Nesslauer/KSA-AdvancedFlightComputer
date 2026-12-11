# Landing sites for mod authors

A mod can add named landing sites, such as landing pads or a moored landing barge, by placing an `AfcLandingSites.toml` file in its mod folder. AFC reads this file from every enabled mod at load, and neither mod needs a dependency on the other.

- **RETURN TO** in each booster row of **LAUNCH > BOOSTER RETURN** lists the sites on the launch body, grouped and sorted nearest to the launch site first, and assigns each site to at most one booster.
- **LAND AT** under the site row of **LAND** lists sites sorted nearest to the craft first, and marks reachable sites while the craft is falling. Selecting a site sets the same target as **PICK SITE**.

```toml
[[site]]
id = "ExampleMod.LZ.A"             # unique id, required
name = "LZ A"                      # name in the lists, required
group = "Example launch complex"   # optional heading in the lists
system = "SolLite"                 # optional, the site shows only in this system
body = "Earth"                     # required
latitude = 28.6072                 # degrees, body-fixed, required
longitude = -80.6078               # degrees, body-fixed, required
height = "terrain"                 # "terrain" (default) or "fixed"
# heightAboveMeanRadius = 3.35     # metres, required with height = "fixed"
usableRadius = 30.0                # metres, default 20 (> 0 and <= 500)
```

## Field rules

- A `terrain` site is a pad on the ground, and AFC queries its height from the terrain.
- A `fixed` site is a deck at `heightAboveMeanRadius` above the body's mean radius, for a barge or offshore platform where the terrain query returns the sea.
- A target within `usableRadius` (`> 0` and `<= 500` m, default `20` m) of a site counts as on that site.
- Duplicate `id` values are skipped (the first loaded entry wins).
- Entries with missing or invalid values, or whose `system` or `body` is not loaded, are skipped with one line each in the game log.

## The TARGETS window

**AFC menu > TARGETS** opens an overview of the targets on each body. Only bodies that have targets get a heading, and the craft's body comes first and starts open. Each body has three lists:

- **PADS:** the sites the mods declare in `AfcLandingSites.toml`. These are built in and read-only.
- **CATCHES:** every vehicle in the session that carries a catch point (see below). Each row shows the point's latitude and longitude, and its catch height range when the mod gives one.
- **CUSTOM:** your own targets. Type a name, latitude and longitude, or press **HERE** to take the point under the craft, then press **ADD**. **DELETE** removes a target. Every change is saved at once to `afc-custom-targets.toml` in the AFC mod folder, which uses the `[[site]]` format above, so the targets are still there after a restart.

**SET** on any row makes that point the craft's **LAND AT** site, the same target that **PICK SITE** or a pick from the **LAND AT** list sets. SET works only on the craft's own body, and not while a committed deorbit holds the site. Custom targets also appear in the **LAND AT** and **RETURN TO** lists, in the group **Custom**.

## Catch points for mod authors

A mod can declare a catch point on one of its parts, such as the arms of a launch tower, by placing an `AfcCatchPoints.toml` file in its mod folder. AFC reads this file from every enabled mod at load. A vehicle has a catch point while it carries a part of the declared template, a subpart included, and it then appears under **CATCHES** in the TARGETS window. Neither mod needs a dependency on the other.

The same file declares the **fitting** a craft is caught by, such as a pair of pins: the point of the craft that arrives at the catch point, and the line the pins lie along.

```toml
format = 1                   # optional

[[catch]]
part = "ExampleMod_Carriage" # part template id, required; on a subpart the point moves with it
name = "Tower A"             # optional, name in the list (default: the vehicle's name)
pointX = 0.0                 # where the caught craft's fitting arrives, part's assembly frame, m, required
pointY = 0.0                 #   (KSA: +X up, +Y east, +Z north for an upright part)
pointZ = 0.0
upX = 1.0                    # optional up direction, part frame, default +X
upY = 0.0
upZ = 0.0
lineX = 0.0                  # optional: the craft's fitting line lies along this, either way round
lineY = 0.0
lineZ = 1.0
divertSite = "ExampleMod.LZ.A" # optional: the AfcLandingSites.toml site a wave-off lands on
heightMin = 35.0             # optional catch height range above grade, m, for the list; give both or neither
heightMax = 129.0

[[fitting]]
part = "ExampleMod_Nose"     # part template id on the caught craft, required
pointX = 2.9                 # the point that arrives at the catch point, part frame, m, required
pointY = 0.0
pointZ = 0.0
lineX = 0.0                  # optional: the line the pins lie along
lineY = 1.0
lineZ = 0.0
```

An entry with a missing or invalid value is skipped with one line in the game log. A part template can have more than one entry, one per catch point. Tables of other names are left for other readers of the file.

**SET on a CATCHES row** aims the craft's landing at the catch point, for a craft that has a fitting. The touchdown plan ends with the fitting 0.3 m above the point, lined up with the catch's line, and brakes near hover over its last seconds. A mod that catches the craft reports it to AFC with `ExternalContact`, and a wave-off diverts the craft to `divertSite` or the nearest pad: see [For other mods](for-other-mods.md).

### The approach and the structure

All of these are optional; a catch without them flies as before. Funnel heights are the craft's fitting's height above the catch point; the upright height is the craft's centre of mass above its plan's end.

```toml
[[catch]]
# ... the keys above, then:
openX = 0.0                  # the open side, part frame: from the structure toward where a craft comes in and leaves
openY = 1.0                  #   (projected normal to up; needed by overflyM and waveOff*)
openZ = 0.0
overflyM = 150               # read but ignored for now: a fall aimed this far past the catch point on the open side
waveOffM = 38                # a waved-off craft lands this far out on the open side...
waveOffAcrossM = 0           # ...and this far across it (up x open), from the catch point as it stands
waveOffLateM = 80            # a wave-off with the burn lit or the CoM under this (above the catch point) climbs first...
waveOffHoverUpM = 40         # ...to rest this high above the catch point...
waveOffHoverOutM = 30        # ...this far out on the open side
funnelRadiusM = 0.5          # the funnel: the CoM's distance from the catch's vertical at the bottom, m
funnelSlope = 0.02           #   its widening there
funnelNeckM = 40             #   narrow up to here, then flaring
funnelTopM = 300             #   to here, straight above at its slope there
funnelRadiusTopM = 90        #   the radius at funnelTopM; the wall must flare
captureAlongM = 3            # the catcher's tolerance on the catch point along the open side...
captureAcrossM = 5           # ...and across it...
captureBandBottomM = -2.5    # ...while any of the hull is in this band above the catch point (four keys or none)
captureBandTopM = 2.5
uprightTiltDeg = 3           # the tilt allowed wherever the hull can reach a keep-out box, deg
uprightAboveM = 0            # that height; 0 to take it from the boxes
uprightRampM = 30            # the limit opens to the craft's own over this far above it
approachDecelMs2 = 5         # the sink allowed is sqrt(v^2 + 2 a h) over the plan's floor; 0 = off
approachEndSpeedMs = 1       # v, the sink allowed at the floor

[[keepOut]]
part = "SomeMod_Tower"       # a part or subpart on ANY vehicle within 2 km of the catch point; the box moves with it
catch = "Tower A"            # optional: only for the catch of this name
name = "tower lattice"       # optional, for the log
centerX = 60.0               # the box's centre, part frame, m
centerY = 0.0
centerZ = 0.0
upX = 1.0                    # its up axis (default +X) and a second axis (default +Y, made normal to up)
alongY = 1.0
halfAlongM = 7.0             # half sizes, m
halfAcrossM = 7.0
halfUpM = 72.0
marginM = 5.0                # clearance kept on top of the craft's own size (default 3)

[[approachKeepOut]]          # optional: air to stay out of on the way in, not structure (the same keys as [[keepOut]])
part = "SomeMod_Tower"       # here a block over the tower's top, turned 8 deg so that it leans out over the catch
catch = "Tower A"
name = "over the tower"
centerX = 200.0
centerY = -60.0
centerZ = 0.0
upX = 0.9903
upY = 0.1392
alongX = -0.1392
alongY = 0.9903
halfAlongM = 75.0
halfAcrossM = 75.0
halfUpM = 75.0
marginM = 5.0
```

A bad group of approach keys is left out with one line in the game log and the rest of the catch kept. Leave the gap the craft is caught in out of every box: AFC grows the boxes by the craft's size, but never into the funnel. SET refuses a catch point whose plan end would sit inside a grown box ("THE CATCH POINT IS TOO LOW FOR THIS CRAFT").

An `[[approachKeepOut]]` may close the catch's vertical from 40 m above the plan's end up: the craft then comes in from outside it and back onto the vertical under it. A wave-off does not climb over it. The more it leans and the taller it is, the more propellant the approach takes.
