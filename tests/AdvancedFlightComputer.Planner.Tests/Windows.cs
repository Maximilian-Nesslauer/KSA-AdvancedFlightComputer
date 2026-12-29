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
    private static void Drawn(PlanSystem system, PlanBody earth, Action<bool, string> check)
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
            far = scene.Marks.Find(m => m.Label == "DEPARTURE BURN")!.At.Unit().Z - far;
        }
        check(Math.Abs(far) > 0.3, "DRAWN DEPARTURE: the two planes put the burn in two places");
    }

    // The other plane of the same inclination through a direction.
    private static V3 Other(V3 way, V3 normal)
    {
        V3 across = V3.Cross(V3.UnitZ, way).Unit();
        return normal - across * (2.0 * V3.Dot(normal, across));
    }
}
