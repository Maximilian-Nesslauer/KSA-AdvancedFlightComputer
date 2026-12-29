using System.Collections.Concurrent;
using System.Text.Json;
using AdvancedFlightComputer.Planner.Engine;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Tests;

/// <summary>The plan a craft flies: kept with a save and read again, and edited on the way. Run with "held".</summary>
internal static class Held
{
    private const double Start = 12053.0;

    private static PlanFlight Reload(PlanFlight f) => JsonSerializer.Deserialize<PlanFlight>(JsonSerializer.Serialize(f))!;

    public static void Run(PlanSystem points, Action<bool, string> check, bool verbose, string? only = null)
    {
        PlanSystem system = Flights.WithSpheres(points, Entries.Air);
        if (only == null)
            States(system, check);
        PlanEvent From(string body) => PlanEdit.Start(system[body]);
        PlanEvent E(string body, GoalChoice goal = GoalChoice.Capture) => PlanEdit.Make(system[body], goal);
        PlanEvent Limited(PlanEvent e, LimitOn on, Bound b) => e with { Limits = e.Limits.With(on, b) };
        PlanEvent Air(string body, GoalChoice goal) => E(body, goal) with { Means = Means.Air, Ship = Entries.Ship };
        // Each flight, and what a player adds to it on the way.
        var cases = new (string Name, PlanEvent[] Events, string Then)[]
        {
            ("EARTH MARS", new[] { From("EARTH"), Limited(Limited(E("MARS"), LimitOn.Inc, new Bound(30.0, 61.5)), LimitOn.Burn, new Bound(null, 4321.0)) }, "EARTH"),
            ("EARTH MARS EARTH", new[] { From("EARTH"), E("MARS"), E("EARTH") }, "MOON"),
            ("EARTH VENUS MARS", new[] { From("EARTH"), E("VENUS", GoalChoice.Flyby), E("MARS") }, "DEIMOS"),
            ("EARTH MOON", new[] { From("EARTH"), E("MOON") }, "EARTH"),
            ("EARTH SATURN TITAN", new[] { From("EARTH"), E("SATURN"), E("TITAN") }, "RHEA"),
            ("EARTH TITAN DIRECT", new[] { From("EARTH"), E("SATURN") with { Moon = MoonPath.Direct }, E("TITAN") }, "RHEA"),
            ("EARTH TITAN PASS SATURN", new[] { From("EARTH"), E("TITAN", GoalChoice.Flyby), E("SATURN") with { Pe = 100000.0 } }, "TITAN"),
            ("TITAN RHEA DIONE", new[] { From("TITAN"), E("RHEA"), E("DIONE") }, "TITAN"),
            ("GANYMEDE EARTH", new[] { From("GANYMEDE"), E("EARTH") }, "MOON"),
            ("MOON EARTH", new[] { From("MOON"), E("EARTH") }, "MARS"),
            ("EARTH MARS BY AIR", new[] { From("EARTH"), Air("MARS", GoalChoice.Capture) }, "EARTH"),
            ("EARTH MARS DRAG PASSES", new[] { From("EARTH"), E("MARS", GoalChoice.Aerobrake) }, "EARTH"),
            ("EARTH MARS LAND", new[] { From("EARTH"), E("MARS", GoalChoice.LandDirect) }, ""),
            ("EARTH PHOBOS", new[] { From("EARTH"), PlanEdit.ForCraft(system, system["PHOBOS"], From("EARTH"), GoalChoice.Capture) }, "DEIMOS"),
            ("EARTH SATURN BY AIR TITAN", new[] { From("EARTH"), Air("SATURN", GoalChoice.Capture), E("TITAN") }, "RHEA"),
            ("EARTH TITAN AIR RHEA", new[] { From("EARTH"), AirPasses.Air(system, "TITAN"), E("RHEA") }, "DIONE"),
        };
        var found = new ConcurrentQueue<(bool Ok, string What)>();
        var lines = new ConcurrentDictionary<string, string>();
        Parallel.For(0, cases.Length, new ParallelOptions { MaxDegreeOfParallelism = 6 }, i =>
        {
            (string name, PlanEvent[] events, string then) = cases[i];
            if (only != null && !name.Contains(only))
                return;
            var log = new System.Text.StringBuilder();
            string seen = "";
            PlanFlight Step(PlanFlight flight, CraftState now)
            {
                PlanFlight kept = Reload(flight);
                PlanSolution was = flight.Solved!.In(system, flight.Plan!)!;
                PlanSolution? read = kept.Solved!.In(system, kept.Plan!);
                found.Enqueue((kept.Plan!.Events.SequenceEqual(flight.Plan!.Events), $"{name}: a save keeps the events and limits"));
                found.Enqueue((read != null && read.Dv == was.Dv && read.Stops.Zip(was.Stops).All(x => x.First.T == x.Second.T && x.First.Dv == x.Second.Dv)
                    && JsonSerializer.Serialize(PlanFlight.Of(system, read, "TEST").Stops) == JsonSerializer.Serialize(PlanFlight.Of(system, was, "TEST").Stops), $"{name}: a save keeps the solution, {read?.Dv:F1} m/s for {was.Dv:F1}"));
                // Of every field, the heating of a pass and the apoapsis picked for one too.
                found.Enqueue((read != null && Enumerable.Range(1, was.Plan.Last).All(k => PlanHeat.Of(system, was, k) == PlanHeat.Of(system, read, k)) && JsonSerializer.Serialize(new KeptSolution(system, read)) == JsonSerializer.Serialize(new KeptSolution(system, was)), $"{name}: a save keeps all of the solution"));
                found.Enqueue((read is { Holds: true }, $"{name}: the solution of a save holds its limits: {string.Join(", ", read?.Broken.Select(b => $"E{b.Event + 1} {b.Quantity.Name} {b.Value}") ?? Array.Empty<string>())}"));
                if (!PlanRest.Departed(system, kept, now))
                    return flight;
                string at = $"{name}, day {now.T - Start:F1} at {(now.Centre.Length == 0 ? "STAR" : now.Centre)} leg {kept.Leg + 1}";
                var clock = System.Diagnostics.Stopwatch.StartNew();
                // The plan as it is: the same mission comes out, and the craft goes on with it.
                PlanFlight own = kept;
                if (PlanRest.Of(system, kept, kept.Plan!, now, out string why) is { } same)
                {
                    PlanSolution s = same.Solve(same.Near(read));
                    double left = Left(was, same.First), again = s.Ok ? Left(s, same.First) : double.NaN;
                    log.AppendLine(FormattableString.Invariant($"  {at}: first {same.First + 1} in orbit {same.InOrbit}, left {left:F0} m/s, solved again {again:F0} {s.Failure} {string.Join(", ", s.Broken.Select(b => $"E{b.Event + 1} {b.Quantity.Name} {b.Value:F2}"))} {clock.ElapsedMilliseconds} ms"));
                    found.Enqueue((s is { Ok: true, Holds: true }, $"{at}: the rest solves and holds: {s.Failure} {string.Join(", ", s.Broken.Select(b => $"E{b.Event + 1} {b.Quantity.Name} {b.Value} for {b.Least} to {b.Most}"))}"));
                    if (s.Ok)
                    {
                        found.Enqueue((again < left * 1.05 + 150.0, $"{at}: the rest costs {again:F0} m/s, {left:F0} in the plan flown"));
                        found.Enqueue((same.InOrbit || Math.Abs(s.Legs[same.First - 1].Arrive - same.Arrive) < 0.01 && (now.Centre.Length > 0 || same.Arrive == kept.Stops[same.First].T), $"{at}: the next arrival stays"));
                        own = same.Take(s);
                        found.Enqueue((own.Leg == kept.Leg && own.Legs.Take(same.First - 1).SequenceEqual(kept.Legs.Take(same.First - 1)), $"{at}: what is flown stays"));
                        found.Enqueue((same.Fits(system, own, s, now), $"{at}: the solution still fits a moment later"));
                    }
                }
                else
                {
                    log.AppendLine($"  {at}: {why}");
                    found.Enqueue((why.StartsWith("NO EVENT LEFT") || why.StartsWith("CRAFT IS NOT ON A CLOSED COAST") || why.StartsWith("WAIT UNTIL"), $"{at}: {why}"));
                }
                // Another event at the end.
                if (then.Length > 0 && PlanEdit.Append(system, kept.Plan!, then, out _) is { } more && PlanRest.Of(system, kept, more, now, out why) is { } rest && seen != at)
                {
                    seen = at;
                    clock.Restart();
                    PlanSolution s = rest.Solve(rest.Near(read));
                    log.AppendLine(FormattableString.Invariant($"  {at}: {then} added, {(s.Ok ? Left(s, rest.First) : double.NaN):F0} m/s left {s.Failure} {string.Join(", ", s.Broken.Select(b => $"E{b.Event + 1} {b.Quantity.Name} {b.Value:F2}"))} {clock.ElapsedMilliseconds} ms"));
                    found.Enqueue((s is { Ok: true, Holds: true }, $"{at}: with {then} after it the rest solves and holds: {s.Failure} {string.Join(", ", s.Broken.Select(b => $"E{b.Event + 1} {b.Quantity.Name} {b.Value} for {b.Least} to {b.Most}"))}"));
                    if (s.Ok)
                    {
                        PlanFlight taken = rest.Take(s);
                        NextBurn next = PlanNext.Find(system, taken.At(system, now), now, new CraftLimits(0.15, 0.003, 0.02)), before = PlanNext.Find(system, kept, now, new CraftLimits(0.15, 0.003, 0.02));
                        found.Enqueue((taken.Stops[^1].Body == rest.Whole.Events[^1].Body && (next.Ready || next.Why.StartsWith("ON COURSE") || next.Why.StartsWith("NEXT TRIM") || next.Why.StartsWith("LEAVING") || next.Why.StartsWith("NO BURN AT") || next.Why == before.Why)
                            
                            // Close to a stop its other side and plane have their price, which the page shows.
                            && !(now.Centre != kept.Stops[kept.Leg + 1].Body && next.Kind == NextKind.Correction && next.Dv > before.Dv + 100.0), $"{at}: with {then} after it the next burn is {next.Kind} {next.Dv:F0} m/s {next.Why}, before {before.Kind} {before.Dv:F0} {before.Why}"));
                    }
                }
                return own;
            }
            string text = Flights.One(system, "HELD " + name, events, 40 + i, Start, (ok, what) => found.Enqueue((ok, what)), edit: Step);
            lines[name] = text + "\n" + log;
        });
        if (verbose)
            foreach ((string _, string text) in lines)
                Console.WriteLine(text);
        foreach ((bool ok, string what) in found)
            check(ok, what);
    }

    // What a player can meet around a flight: other crafts, old saves, edits that cannot be flown, a complete plan, another name, a body that is gone.
    private static void States(PlanSystem system, Action<bool, string> check)
    {
        MissionPlan plan = new() { Events = new[] { PlanEdit.Start(system["EARTH"]), PlanEdit.Make(system["MARS"], GoalChoice.Capture), PlanEdit.Make(system["JUPITER"], GoalChoice.Flyby) }, Earliest = Start };
        PlanSolution s = PlanSolver.Solve(system, plan);
        check(s.Holds, "states: Earth, Mars and Jupiter solve: " + s.Failure);
        if (!s.Holds)
            return;
        PlanFlight flight = Reload(PlanFlight.Of(system, s, "TEST"));
        MissionPlan marked = JsonSerializer.Deserialize<MissionPlan>(JsonSerializer.Serialize(plan with { Flight = "TEST" }))!;
        check(marked.Flight == "TEST" && marked.Key() == plan.Key() && !JsonSerializer.Serialize(plan).Contains("Flight"), "states: the page plan keeps its craft in a save, which is no input of the solver");

        MissionPlan higher = marked.With(1, marked.Events[1] with { Pe = 900.0 }), window = marked with { Window = 100.0 };
        PlanShown Of(MissionPlan p, PlanFlight? own, bool departed, string craft, bool holds) => PlanFlight.Shown(p, own, departed, craft, holds);
        check(Of(marked, flight, false, "TEST", true) == PlanShown.Flown && Of(marked, flight, true, "TEST", true) == PlanShown.Flown, "states: the plan flown is shown as flown");
        check(Of(higher, flight, true, "TEST", true) == PlanShown.Changed, "states: an edit of it is a change");
        check(Of(window, flight, false, "TEST", true) == PlanShown.Changed && Of(window, flight, true, "TEST", true) == PlanShown.Flown, "states: the window counts until the departure");
        check(Of(plan, null, true, "TEST", true) == PlanShown.Other && Of(marked, flight, true, "BETA", true) == PlanShown.OtherCraft && Of(marked, flight, true, "BETA", false) == PlanShown.OtherCraft, "states: another craft has its own");
        check(Of(plan, null, false, "TEST", false) == PlanShown.NotFlown && Of(marked, null, false, "TEST", false) == PlanShown.NotFlown, "states: a plan nobody flies says so, and one that was dropped");

        // Halfway to Mars.
        PlanLeg first = s.Legs[0];
        CraftState Coasting(double t) => Coast(first.From, first.Velocity, t - first.Depart, system.Mu) is var (r, v) ? new CraftState("", r, v, t) : default;
        CraftState now = Coasting(0.5 * (first.Depart + first.Arrive));
        string Why(PlanFlight f, MissionPlan p, CraftState at) => PlanRest.Of(system, f, p, at, out string why) == null ? why : "";
        check(first.Burn == null, "states: the way to Mars has no burn");
        check(Why(flight, marked, now) == "", "states: the rest of the plan can be flown: " + Why(flight, marked, now));
        check(Why(flight, marked.With(new[] { marked.Events[0], marked.Events[2] }), now).StartsWith("NEXT STOP IS NOT MARS"), "states: another next stop has its reason");
        check(Why(flight, marked.With(marked.Events.Take(1)), now).StartsWith("NO EVENT LEFT"), "states: a plan without the next stop has its reason");
        check(Why(flight, marked.With(0, PlanEdit.Start(system["VENUS"])), now).StartsWith("EVENTS BEHIND THE CRAFT"), "states: another start has its reason");
        PlanEvent late = marked.Events[1] with { Limits = marked.Events[1].Limits.With(LimitOn.Time, new Bound(first.Arrive + 30.0, null)) };
        check(Why(flight, marked.With(1, late), now).StartsWith("ARRIVAL AT MARS"), "states: an arrival that the coast does not have has its reason");
        (MissionPlan same, int changed) = PlanRest.Keep(system, flight, marked.With(0, marked.Events[0] with { Pe = 999.0 }), now);
        check(changed == 0 && same.Key() == marked.Key(), "states: an event behind the craft stays as flown");
        check(PlanRest.Keep(system, flight, higher, now) is { Changed: -1 } ahead && ahead.Plan.Key() == higher.Key(), "states: an event ahead takes its edit");
        check(PlanRest.Departed(system, flight, now) && !PlanRest.Departed(system, flight, Orbit("EARTH", 300.0, Start)), "states: the departure is known from the orbit");

        // The way to a moon is a closed orbit about the planet too.
        PlanSolution moonward = PlanSolver.Solve(system, new MissionPlan { Events = new[] { PlanEdit.Start(system["EARTH"]), PlanEdit.Make(system["MOON"], GoalChoice.Capture) }, Earliest = Start });
        PlanFlight tothemoon = PlanFlight.Of(system, moonward, "TEST");
        PlanLeg out1 = moonward.Legs[0];
        (V3 rm, V3 vm) = Coast(out1.From, out1.Velocity, 0.3 * out1.Days, system["EARTH"].Mu);
        var coasting = new CraftState("EARTH", rm, vm, out1.Depart + 0.3 * out1.Days);
        check(PlanNext.Shape(rm, vm, system["EARTH"].Mu).E < 1.0 && PlanRest.Departed(system, tothemoon, coasting), "states: on the coast to the Moon the craft has departed");
        check(!PlanRest.Departed(system, tothemoon, Orbit("EARTH", 300.0, out1.Depart)) && !PlanRest.Departed(system, tothemoon, Orbit("EARTH", 300.0, Start)), "states: in the parking orbit it has not");

        // A capture that ends seconds before the periapsis with its apoapsis just past the sphere of influence wants a little more of the same.
        PlanSolution inward = PlanSolver.Solve(system, new MissionPlan { Events = new[] { PlanEdit.Start(system["EARTH"]), PlanEdit.Make(system["JUPITER"], GoalChoice.Capture), PlanEdit.Make(system["GANYMEDE"], GoalChoice.Capture) }, Earliest = Start });
        PlanFlight wide = PlanFlight.Of(system, inward, "TEST");
        FlownStop low1 = wide.Stops[1];
        PlanBody jupiter = system["JUPITER"];
        double peak = 1.08 * jupiter.Sphere, pe1 = low1.Pe + 0.04 * jupiter.Radius;
        V3 there1 = Basis(low1.Normal).U;
        // Before the periapsis is after it with the time turned round.
        (V3 r1, V3 v1) = Coast(there1 * pe1, V3.Cross(low1.Normal.Unit(), there1) * -Math.Sqrt(2.0 * jupiter.Mu * peak / (pe1 * (pe1 + peak))), 10.0 / DayS, jupiter.Mu);
        NextBurn more1 = PlanNext.Find(system, wide with { Leg = 0 }, new CraftState("JUPITER", r1, -v1, low1.T), new CraftLimits(0.15, 0.003, 0.02));
        check(more1.Kind != NextKind.Correction && more1.Dv < 400.0, $"states: with the apoapsis past the sphere the next burn is {more1.Kind} {more1.Dv:F0} m/s {more1.Why}");

        // Air is offered for what is still ahead, against the plan in flight.
        PlanSolution Left(MissionPlan p) => PlanRest.Of(system, flight, p, now, out string none) is { } part ? part.Solve(part.Near(s)) : PlanSolution.Fail(p, none);
        AirSaving[] air = PlanSavings.Find(system, Left(marked), p => p.With(p.Events.Select(e => e.MeetsAir ? e with { Ship = Entries.Ship } : e)), Left, first: 1).ToArray();
        check(air is [{ Event: 1, By: "MARS", Saves: > 500.0 } mars1] && mars1.Plan.Flight == "TEST" && Math.Abs(mars1.Solution.Legs[0].Arrive - first.Arrive) < 0.01, $"states: on the way to Mars its air is offered, with the arrival of the coast: {string.Join(", ", air.Select(a => $"E{a.Event + 1} {a.By} {a.Saves:F0}"))}");
        check(PlanSavings.Ways(system, marked, 2).All(w => w.Event == 2), "states: air is not offered at a stop behind the craft");
        // A field that a save leaves out would make another plan of it after a load.
        foreach (Type type in new[] { typeof(PlanLeg), typeof(PlanStop) })
            foreach (System.Reflection.FieldInfo field in type.GetFields(System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic))
                check(field.IsPublic || field.Name.StartsWith('<') || field.IsDefined(typeof(System.Text.Json.Serialization.JsonIncludeAttribute), false), $"states: {type.Name}.{field.Name} is in a save");

        // Limits of the rest that clash, and what they cost, carry the numbers of the whole plan.
        MissionPlan tight = marked.With(1, marked.Events[1] with { Limits = LimitSet.None.With(LimitOn.Burn, new Bound(null, 50.0)) });
        PlanRest? hard = PlanRest.Of(system, flight, tight, now, out _);
        PlanSolution? over = hard?.Solve(hard.Near(s));
        check(over is { Ok: true, Holds: false } && over.Broken.All(b => b.Event == 1), "states: a limit that the rest breaks is named at its event");
        LimitTrial? clash = hard == null ? null : hard.Join(PlanClash.Find(hard.System, hard.Plan, near: hard.Near(s))).Clash.FirstOrDefault();
        check(clash is { Limit: { Event: 1, Quantity: "DV" }, Solution: { Holds: true } } && clash.Drop(tight).Events[1].Limits[LimitOn.Burn] == null && Math.Abs(clash.Solution.Dv - s.Dv) < 0.05 * s.Dv, $"states: freeing it gives the whole plan again, {clash?.Limit.Quantity} {clash?.Solution.Dv:F0} m/s for {s.Dv:F0}");
        MissionPlan loose = marked.With(1, marked.Events[1] with { Limits = LimitSet.None.With(LimitOn.Burn, new Bound(null, 9000.0)) });
        LimitTrial[] costs = PlanRest.Of(system, flight, loose, now, out _) is { } easy ? PlanClash.Prices(easy.System, easy.Plan, easy.Near(s)!, null, default).Select(easy.Join).OfType<LimitTrial>().ToArray() : Array.Empty<LimitTrial>();
        check(costs.Length == 1 && costs[0].Limit.Event == 1 && costs[0].Solution.Stops.Count == 3, $"states: the price of a limit is for the whole plan: {string.Join(", ", costs.Select(c => $"E{c.Limit.Event + 1} {c.Limit.Quantity} {c.Solution.Stops.Count}"))}");

        // A save from before the events were kept.
        PlanFlight old = Reload(flight with { Plan = null, Solved = null, Leg = 0 });
        check(old is { Plan: null, Solved: null } && Why(old, plan, now).StartsWith("EVENTS OF THE FLOWN PLAN"), "states: an old flight loads without events, and says so");
        PlanFlight? found = PlanRest.Restored(system, old, plan with { Earliest = now.T });
        check(found is { Plan.Flight: "TEST" } && found.Stops.SequenceEqual(old.Stops) && Math.Abs(found.Solved!.In(system, found.Plan!)!.Dv - s.Dv) < 0.02 * s.Dv, $"states: the page plan of an old save gives its events back, {found?.Solved?.In(system, found.Plan!)?.Dv:F0} m/s for {s.Dv:F0}");
        check(PlanRest.Restored(system, old, higher) == null, "states: another plan on the page of an old save is not taken for the flown one");

        // A burn on the way that is still to come is a part of the coast.
        MissionPlan far = new() { Events = new[] { PlanEdit.Start(system["EARTH"]), PlanEdit.Make(system["MARS"], GoalChoice.Capture) with { Hold = first.Arrive + 60.0 } }, Earliest = Start };
        PlanSolution plain = PlanSolver.Solve(system, far), deep = PlanSolver.Solve(system, far, refine: new PlanRefine(), near: PlanNear.Of(plain));
        if (deep is { Ok: true } && deep.Legs[0].Burn is { } mid)
        {
            PlanLeg leg = deep.Legs[0];
            PlanFlight bent = Reload(PlanFlight.Of(system, deep, "TEST"));
            (V3 r, V3 v) = Coast(leg.From, leg.Velocity, 0.5 * (mid.T - leg.Depart), system.Mu);
            PlanRest? before = PlanRest.Of(system, bent, bent.Plan!, new CraftState("", r, v, 0.5 * (mid.T + leg.Depart)), out string none);
            PlanSolution? s2 = before?.Solve(before.Near(deep));
            check(s2 is { Holds: true } && Math.Abs(s2.Dv - deep.Dv) < 0.05 * deep.Dv + 50.0 && before!.Take(s2).Legs[0] == bent.Legs[0], $"states: with a burn of {mid.Dv:F0} m/s still to come the rest is the same, {s2?.Dv:F0} m/s for {deep.Dv:F0} {none}{s2?.Failure}");
        }
        else
            check(false, "states: a plan with a burn on the way was not found " + deep.Failure);

        // A created burn stays over its place on a long ellipse too, however far its date is off.
        foreach (double e in new[] { 0.0, 0.3, 0.9 })
        {
            const double Mu = 398600.4418, Pe = 7000.0;
            V3 r0 = new(Pe, 0.0, 0.0), v0 = new(0.0, Math.Sqrt(Mu * (1.0 + e) / Pe), 0.0), place = Coast(r0, v0, 0.021, Mu).R;
            double turn = 2.0 * Math.PI * Math.Sqrt(Math.Pow(Pe / (1.0 - e), 3.0) / Mu) / DayS;
            foreach (double off in new[] { -0.3, 0.001, 0.2 })
            {
                double near = 0.021 + 40.0 * turn + off * turn, at = OverPlace(r0, v0, place, near, Mu).Days;
                check(V3.Dot(Coast(r0, v0, at, Mu).R.Unit(), place.Unit()) > 1.0 - 1e-9 && Math.Abs(at - near) < 0.51 * turn, $"states: a burn is over its place again, e {e}, {off} turns off");
            }
        }

        // At Mars, before the flight counts on.
        CraftState there = Orbit("MARS", 300.0, first.Arrive + 5.0);
        PlanRest? stay = PlanRest.Of(system, flight, marked, there, out string no);
        check(stay is { InOrbit: true, First: 2 } && stay.Solve(stay.Near(s)) is { Holds: true } on && on.Legs[1].Depart > there.T && on.Stops[1].T <= there.T, "states: from the orbit at Mars the next departure is ahead " + no);

        MissionPlan brief = marked.With(1, marked.Events[1] with { Limits = LimitSet.None.With(LimitOn.Stay, new Bound(null, 1.0)) });
        check(PlanRest.Of(system, flight, brief, there, out no) == null && no.StartsWith("STAY AT MARS IS OVER"), "states: a stay that is over has its reason " + no);

        // Complete, and then more.
        MissionPlan one = new() { Events = plan.Events.Take(2).ToArray(), Earliest = Start };
        PlanFlight done = Reload(PlanFlight.Of(system, PlanSolver.Solve(system, one), "TEST"));
        FlownStop last = done.Stops[1];
        PlanBody mars = system["MARS"];
        V3 low = V3.Cross(last.Normal, new V3(0.0, 0.0, 1.0)).Unit();
        var end = new CraftState("MARS", low * last.Pe, V3.Cross(last.Normal.Unit(), low) * Math.Sqrt(mars.Mu * (2.0 / last.Pe - 2.0 / (last.Pe + last.Ap))), last.T + 50.0);
        check(PlanNext.Find(system, done.At(system, end), end, new CraftLimits(0.15, 0.003, 0.02)).Why == "PLAN COMPLETE" && Why(done, one, end).StartsWith("NO EVENT LEFT"), "states: a complete plan has nothing left");
        check(PlanEdit.Append(system, done.Plan!, "EARTH", out _) is { } home && PlanRest.Of(system, done, home, end, out no) is { } back && back.Solve() is { Holds: true } way && back.Take(way) is { Leg: 0 } goes
            && PlanNext.Find(system, goes.At(system, end), end, new CraftLimits(0.15, 0.003, 0.02)) is { } burn && (burn.Kind is NextKind.Departure or NextKind.Phasing || double.IsFinite(burn.Until)), "states: a complete plan goes on with an event after it " + no);

        // Names and bodies.
        PlanFlight met = flight with { Plan = marked.With(1, marked.Events[1] with { Craft = "TEST" }) }, named = Reload(met.Renamed("TEST", "ALPHA"));
        check(named.Craft == "ALPHA" && named.Plan!.Flight == "ALPHA" && named.Plan.Events[1].Craft == "ALPHA" && named.Solved!.In(system, flight.Plan!)?.Dv == s.Dv, "states: another name goes through the whole flight");
        var fewer = new PlanSystem(system.Star, system.Mu, system.All.Where(b => b.Name != "JUPITER"));
        PlanFlight again = Reload(flight);
        check(again.Solved!.In(fewer, again.Plan!) == null && PlanRest.Of(fewer, again, marked, now, out no) == null && no.StartsWith("FLOWN PLAN CANNOT BE READ") && again.Solved.In(system, again.Plan!)?.Dv == s.Dv, "states: without one of its bodies the solution is not there, and it comes back with it");
        PlanFlight broken = JsonSerializer.Deserialize<PlanFlight>(JsonSerializer.Serialize(flight with { Solved = null })[..^1] + ",\"Solved\":{\"Legs\":7}}")!;
        check(broken.Solved!.In(system, broken.Plan!) == null && broken.Stops.Count == 3, "states: a solution that cannot be read does not lose the flight");

        CraftState Orbit(string body, double alt, double t)
        {
            PlanBody b = system[body];
            double r = b.Radius + alt, v = Math.Sqrt(b.Mu / r);
            return new CraftState(body, b.FromBody(new V3(r, 0.0, 0.0)), b.FromBody(new V3(0.0, v, 0.0)), t);
        }
    }

    // What the burns from a stop on cost, with those on the legs after it.
    private static double Left(PlanSolution s, int first) => s.Stops.Skip(first).Sum(x => x.Dv) + (s.Stops[first - 1].DepartDv ?? 0.0) + s.Legs.Skip(first).Sum(l => l.Burn?.Dv ?? 0.0);
}
