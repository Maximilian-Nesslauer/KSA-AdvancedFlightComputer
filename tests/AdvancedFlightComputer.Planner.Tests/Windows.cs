using System;
using System.Linq;
using System.Threading.Tasks;
using AdvancedFlightComputer.Planner.Engine;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Tests;

/// <summary>A longer window has all the departures of a shorter one, so its plan holds wherever the other does, and it is no dearer, but for the wider gaps between the dates tried.</summary>
internal static class Windows
{
    public static void Run(PlanSystem system, Action<bool, string> check)
    {
        PlanBody saturn = system["SATURN"], earth = system["EARTH"];
        V3 across = new V3(0.085504, 0.462439, 0.882519).Unit(), towards = new V3(0.983332, -0.181817, 0.0).Unit();
        PlanEvent High(PlanBody b, double alt, V3 normal, V3 at, double t) => PlanEdit.Start(b) with
        {
            Pe = alt, Ap = alt, Inc = Math.Round(Math.Acos(Math.Clamp(V3.Dot(normal, b.AxisZ), -1.0, 1.0)) * 180.0 / Math.PI, 2), Parked = new HeldOrbit(t - 0.4, at, normal, alt, alt),
        };
        void Case(string name, Func<double, PlanEvent[]> events, double[] windows)
        {
            var one = new object();
            void Check(bool good, string text)
            {
                lock (one)
                    check(good, text);
            }
            Parallel.For(0, 12, i =>
            {
                double t = 12053.0 + 2.57 * i;
                foreach (PlanRefine? refine in new[] { null, new PlanRefine { Islands = 1 } })
                {
                    PlanSolution? before = null;
                    double least = 0.0;
                    foreach (double window in windows)
                    {
                        PlanSolution s = PlanSolver.Solve(system, PlanEdit.Fix(system, new MissionPlan { Events = events(t), Earliest = t, Window = window }), default, refine);
                        if (before != null)
                            Check(s.Holds && s.Dv < 1.01 * before.Dv + 5.0, $"{name} day {t:F2} refined {refine != null}: {before.Dv:F0} m/s in {least:F0} days, in {window:F0} days {(s.Ok ? $"{s.Dv:F0} m/s after {s.Stops[0].T - t:F2} days" : s.Failure)} {string.Join(",", s.Broken.Select(b => b.Quantity.Name))}");
                        if (s.Holds && (before == null || s.Dv < before.Dv))
                            (before, least) = (s, window);
                    }
                    Check(before != null, $"{name} day {t:F2}: a plan in the longest window");
                }
            });
        }
        Drawn(system, earth, check);
        double[] windows = { 5.0, 10.0, 20.0, 30.0, 45.0, 60.0, 61.0, 90.0 };
        Case("SATURN HIGH TITAN", t => new[] { High(saturn, 2e6, across, towards, t), PlanEdit.Make(system["TITAN"], GoalChoice.Capture) }, windows);
        Case("SATURN LOW TITAN", t => new[] { PlanEdit.Start(saturn), PlanEdit.Make(system["TITAN"], GoalChoice.Capture) }, windows);
        Case("RHEA TITAN", t => new[] { PlanEdit.Start(system["RHEA"]), PlanEdit.Make(system["TITAN"], GoalChoice.Capture) }, windows);
        Case("EARTH MOON", t => new[] { PlanEdit.Start(earth), PlanEdit.Make(system["MOON"], GoalChoice.Capture) }, windows);
    }

    // Two planes of one inclination hold the way out, so the picture has to take the one the craft is in. The orbit is that of a real launch to the departure of a plan to Saturn, where the other plane is 54 deg off.
    internal static void Drawn(PlanSystem system, PlanBody earth, Action<bool, string> check)
    {
        V3 way = PlanCosts.Direction(209.0, -11.8) * 5.141;
        double far = 0.0;
        foreach (V3 real in new[] { new V3(0.05829656, -0.48274013, 0.87382119), Other(way, new V3(0.05829656, -0.48274013, 0.87382119)) })
        {
            V3 n = earth.FromBody(real);
            PlanEvent start = PlanEdit.Start(earth) with { Pe = 201.0, Ap = 203.0, Inc = 29.09, Parked = new HeldOrbit(12050.0, Basis(n).U, n, 201.0, 203.0) };
            var plan = new MissionPlan { Events = new[] { start, PlanEdit.Make(system["MARS"], GoalChoice.Capture) }, Earliest = 12053.0, Window = 700.0 };
            PlanSolution s = PlanSolver.Solve(system, PlanEdit.Fix(system, plan), default, null);
            check(s.Ok && s.Plan.Events[0].Parked != null, "DRAWN DEPARTURE: a plan from the orbit of the craft");
            if (!s.Ok)
                continue;
            s.Legs[0].Leaving = earth.FromBody(way);
            PlanScene scene = PlanScene.Event(system, s, 0, null);
            double off = Math.Acos(Math.Clamp(V3.Dot(scene.Passes[0].Normal, real), -1.0, 1.0)) * 180.0 / Math.PI;
            check(off < 0.1, $"DRAWN DEPARTURE: the way out is {off:F1} deg from the plane of the craft");
            check(scene.Lines.Where(l => l.Ink == SceneInk.Orbit).SelectMany(l => l.Points).All(p => Math.Abs(V3.Dot(p.Unit(), real)) < 1e-6), "DRAWN DEPARTURE: the orbit is that of the craft");
            // A burn anywhere on an orbit that is not round: the picture has to take the place, the plane and the way out of the burn itself, and stay with the stars.
            V3 p = Basis(n).U, r = p * (earth.Radius + 201.0), v = V3.Cross(n, p) * Math.Sqrt(2.0 * earth.Mu / (earth.Radius + 201.0) * 0.6);
            (r, v) = Coast(r, v, 0.02, earth.Mu);
            var burn = new CraftBurn("EARTH", 0, s.Stops[0].T + 0.3, r, v, v.Unit() * 6.0);
            PlanScene made = PlanScene.Event(system, s, 0, null, burn);
            V3 at = earth.ToBody(r), out_ = earth.ToBody(burn.Out.V);
            check((made.Marks.Find(m => m.Label == "DEPARTURE BURN")!.At - at).Length < 1e-6, "DRAWN BURN: at the place of the burn");
            check(Math.Abs(V3.Dot(made.Passes[0].Normal, at.Unit())) < 1e-9 && Math.Abs(V3.Dot(made.Passes[0].Normal, out_.Unit())) < 1e-9, "DRAWN BURN: in the plane it leaves the craft in");
            check((made.Lines.Last(l => l.Ink == SceneInk.PathNow).Points[0] - at).Length < 1e-3, "DRAWN BURN: the way out starts at the burn");
            check(V3.Dot(Coast(at, out_, 2000.0, earth.Mu).V.Unit(), made.Passes[0].Along) > 1.0 - 1e-4, "DRAWN BURN: the asymptote is where the craft goes");
            check(made.Marks.All(m => m.Ground == null) && made.Lines.All(l => l.Ground == null) && Math.Abs(made.Spin - earth.Spin(burn.T)) < 1e-9, "DRAWN BURN: with the stars, and the ground of the time of the burn");
            check(made.Lines.Where(l => l.Ink == SceneInk.Orbit).Any(l => l.Points.Min(x => (x - at).Length) < 0.04 * at.Length), "DRAWN BURN: on the orbit of the craft");
            // The game stops the engine far from the place of the instant burn, and the way out goes on from there.
            (V3 R, V3 V) cut = Coast(r, v + v.Unit() * 5.8, 0.004, earth.Mu);
            PlanScene flown = PlanScene.Event(system, s, 0, null, burn with { Cut = cut });
            check((flown.Lines.Last(l => l.Ink == SceneInk.PathNow).Points[0] - earth.ToBody(cut.R)).Length < 1e-3 && (flown.Marks.Find(m => m.Label == "DEPARTURE BURN")!.At - at).Length < 1e-6, "DRAWN CUTOFF: the way out starts at the cutoff, and the mark is at the burn");
            check(V3.Dot(Coast(earth.ToBody(cut.R), earth.ToBody(cut.V), 2000.0, earth.Mu).V.Unit(), flown.Passes[0].Along) > 1.0 - 1e-4 && Math.Abs(flown.Passes[0].Speed.Length - Math.Sqrt(V3.Dot(cut.V, cut.V) - 2.0 * earth.Mu / cut.R.Length)) < 1e-6, "DRAWN CUTOFF: the asymptote is that of the cutoff");
            // Neither a burn before the departure nor a first part of it takes the way out from the picture.
            foreach (CraftBurn first in new[] { burn with { Phasing = true, Change = v.Unit() * 0.3 }, burn with { Change = v.Unit() * 0.3 } })
            {
                PlanScene phasing = PlanScene.Event(system, s, 0, null, first);
                check((phasing.Marks.Find(m => m.Label == "PHASING BURN")!.At - at).Length < 1e-6 && phasing.Marks.Count(m => m.Label == "DEPARTURE BURN") == 1, "DRAWN PHASING: both burns are named");
                check(phasing.Passes.Count == 1 && (phasing.Passes[0].Speed - scene.Passes[0].Speed).Length < 1e-9, "DRAWN PHASING: the planned way out stays");
                check(phasing.Burn != null && Math.Abs(phasing.Burn.T - s.Stops[0].T) < 1e-9 && Math.Abs(phasing.Spin - scene.Spin) < 1e-9, "DRAWN PHASING: the departure keeps its date");
                V3 after = earth.ToBody(first.Out.V), half = Coast(at, after, 0.5 * Math.PI * 2.0 * Math.Sqrt(Math.Pow(1.0 / (2.0 / at.Length - V3.Dot(after, after) / earth.Mu), 3) / earth.Mu) / DayS, earth.Mu).R;
                check(phasing.Lines.Where(l => l.Ink == SceneInk.PathNow).Any(l => l.Points.Min(x => (x - half).Length) < 0.04 * half.Length), "DRAWN PHASING: the orbit after the burn");
            }
            // From the state the search read, the burn counts once, also when the craft has flown it.
            PlanFlight flight = PlanFlight.Of(system, s, "CRAFT");
            var next = new NextBurn { Kind = NextKind.Departure, Centre = "EARTH", Target = "MARS", T = burn.T, Change = burn.Change };
            (V3 r0, V3 v0) = Coast(r, v, -0.3, earth.Mu);
            (V3 r1, V3 v1) = Coast(burn.Out.R, burn.Out.V, 200.0 / DayS, earth.Mu);
            check(CraftBurn.Of(system, flight, next, new CraftState("EARTH", r0, v0, burn.T - 0.3)) is { Stop: 0, Phasing: false } before && (before.R - r).Length < 1e-3 && (before.Out.V - burn.Out.V).Length < 1e-6, "DRAWN AFTER CUTOFF: the burn on the orbit it was found for");
            check(CraftBurn.Of(system, flight, next, new CraftState("EARTH", r1, v1, burn.T + 200.0 / DayS)) == null, "DRAWN AFTER CUTOFF: not on top of the orbit it has made");
            check(burn.Near(burn with { T = burn.T + 60.0 / DayS, Change = burn.Change * 1.05 }) && !burn.Near(burn with { T = burn.T + 0.02 }) && !burn.Near(burn with { Change = v.Unit() * 0.3 }), "DRAWN BURN: another burn of the player is not the departure");
            check(CraftBurn.Runs(700.0, 1000.0, 710.0) && CraftBurn.Runs(700.0, 1000.0, 1300.0) && !CraftBurn.Runs(700.0, 1000.0, 1400.0) && !CraftBurn.Runs(1e18, 1000.0, 1011.0), "DRAWN BURN: a burn that stopped short holds the picture");
            far = scene.Marks.Find(m => m.Label == "DEPARTURE BURN")!.At.Unit().Z - far;
        }
        PlanBody titan = system["TITAN"], saturn = system["SATURN"];
        var there = new CraftState("TITAN", new V3(4000.0, 0.0, 0.0), new V3(0.0, 1.0, 0.0), 12100.0);
        CraftSpot star = CraftSpot.Of(system, null, there)!.Value, planet = CraftSpot.Of(system, saturn, there)!.Value, moon = CraftSpot.Of(system, titan, there)!.Value, other = CraftSpot.Of(system, earth, there)!.Value;
        check(star.Near == saturn && (star.At - titan.FromStar(12100.0) - there.R).Length < 1e-3, "CRAFT SPOT: at Saturn on the map of the star");
        check(planet.Near == titan && (planet.NearAt - titan.Orbit.At(12100.0).R).Length < 1e-3, "CRAFT SPOT: at Titan on the map of Saturn");
        check(moon.Near == titan && moon.At == there.R && moon.NearAt == V3.Zero, "CRAFT SPOT: on the map of Titan");
        check(other.Outside && other.Near == null && (other.At + earth.FromStar(12100.0) - star.At).Length < 1e-3, "CRAFT SPOT: outside the map of the Earth");
        CraftSpot coast = CraftSpot.Of(system, null, there with { Centre = "" })!.Value;
        check(coast.Near == null && !coast.Outside && coast.At == there.R, "CRAFT SPOT: on a coast about the star");
        check(CraftSpot.Of(system, null, there with { Centre = "LEFT OUT" }) == null, "CRAFT SPOT: no place at a body the planner has left out");
        ToMoon(system, saturn, titan, check);
        Grounds(system, earth, GoalChoice.LandDirect, check);
        Grounds(system, earth, GoalChoice.CaptureToLand, check);
        check(Math.Abs(far) > 0.3, "DRAWN DEPARTURE: the two planes put the burn in two places");
    }

    // To a moon there is no hyperbola to keep, but the coast of the plan.
    private static void ToMoon(PlanSystem system, PlanBody planet, PlanBody moon, Action<bool, string> check)
    {
        V3 n = moon.NormalInParent, u = planet.FromBody(Basis(n).U), v = planet.FromBody(V3.Cross(n, Basis(n).U));
        PlanEvent start = PlanEdit.Start(planet) with { Pe = 140000.0, Ap = 140000.0, Parked = new HeldOrbit(12050.0, u, planet.FromBody(n), 140000.0, 140000.0) };
        PlanSolution s = PlanSolver.Solve(system, PlanEdit.Fix(system, new MissionPlan { Events = new[] { start, PlanEdit.Make(moon, GoalChoice.Capture) }, Earliest = 12053.0, Window = 60.0 }), default, null);
        check(s.Ok, "DRAWN TO MOON: a plan");
        if (!s.Ok)
            return;
        double r = planet.Radius + 140000.0, speed = Math.Sqrt(planet.Mu / r);
        var burn = new CraftBurn(planet.Name, 0, s.Stops[0].T - 0.5, u * r, v * speed, v * (0.1 * speed), Phasing: true);
        foreach (bool map in new[] { false, true })
        {
            PlanScene plain = map ? PlanScene.Map(system, s.Plan, s, planet, 0) : PlanScene.Event(system, s, 0, null), phasing = map ? PlanScene.Map(system, s.Plan, s, planet, 0, null, burn) : PlanScene.Event(system, s, 0, null, burn), last = map ? PlanScene.Map(system, s.Plan, s, planet, 0, null, burn with { Phasing = false }) : PlanScene.Event(system, s, 0, null, burn with { Phasing = false });
            V3[] coast = plain.Lines.Find(l => l.Leg == 0)!.Points;
            check(phasing.Lines.Where(l => l.Leg == 0).Any(l => l.Points.Length == coast.Length && l.Points.Zip(coast).All(p => (p.First - p.Second).Length < 1e-6)), $"DRAWN TO MOON map {map}: the planned coast stays with a phasing burn");
            check(phasing.Marks.Any(m => m is { Label: "PHASING BURN", Burn: not null }) && phasing.Burn == null && phasing.Marks.Any(m => m.Label == "DEPARTURE BURN") == !map, $"DRAWN TO MOON map {map}: the phasing burn is not the departure");
            check(last.Marks.Any(m => m is { Label: "DEPARTURE BURN", Burn: not null }) && last.Lines.Where(l => l.Leg == 0).All(l => (l.Points[0].Length - r) < 1e-3 * r), $"DRAWN TO MOON map {map}: the real departure is drawn from its place");
        }
    }

    // Only places on the ground turn with it, and turned back they are at their longitude.
    private static void Grounds(PlanSystem system, PlanBody earth, GoalChoice goal, Action<bool, string> check)
    {
        PlanBody mars = system["MARS"];
        PlanEvent site = PlanEdit.Make(mars, goal) with { Lat = 12.0, Lon = 40.0 };
        var plan = new MissionPlan { Events = new[] { PlanEdit.Start(earth) with { FromSite = true, Lat = 28.5, Lon = -80.6 }, site }, Earliest = 12053.0, Window = 700.0 };
        PlanSolution s = PlanSolver.Solve(system, PlanEdit.Fix(system, plan), default, null);
        check(s.Ok, $"DRAWN GROUND {goal}: a plan from a site to a site");
        if (!s.Ok)
            return;
        LaunchPlan launch = PlanLaunch.Find(system, s.Plan.Events[0], s.Plan.Events[1], s.Legs[0], 12053.0 - PlanLaunch.Span(earth, s.Plan.Events[0]));
        for (int i = 0; i < 2; i++)
        {
            PlanEvent e = s.Plan.Events[i];
            PlanScene scene = PlanScene.Event(system, s, i, launch);
            check(scene.Marks.Count(m => m.Ink == SceneInk.Site) == 1 && scene.Marks.All(m => m.Ground != null == (m.Ink == SceneInk.Site)), $"DRAWN GROUND {goal} {i}: only the site turns");
            check(scene.Marks.Find(m => m.Ink == SceneInk.Site) is { Ground: { } spin } mark && PlanPass.Ground(mark.At, spin) is var (lat, lon) && Math.Abs(lat - e.Lat) < 0.01 && Math.Abs(lon - e.Lon) < 0.01, $"DRAWN GROUND {goal} {i}: the site is at its place");
            check(scene.Lines.All(l => l.Leg < 0 && l.Ink is SceneInk.Target or SceneInk.Track || l.Ground == null), $"DRAWN GROUND {goal} {i}: orbits and ways stay with the stars");
            check(scene.Lines.Count(l => l.Ground != null) == i, $"DRAWN GROUND {goal} {i}: the entry ring or the ground track turns");
        }
    }

    // The other plane of the same inclination through a direction.
    private static V3 Other(V3 way, V3 normal)
    {
        V3 across = V3.Cross(V3.UnitZ, way).Unit();
        return normal - across * (2.0 * V3.Dot(normal, across));
    }
}
