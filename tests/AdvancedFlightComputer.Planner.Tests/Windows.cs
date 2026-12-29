using System;
using System.Linq;
using System.Threading.Tasks;
using AdvancedFlightComputer.Planner.Engine;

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
        double[] windows = { 5.0, 10.0, 20.0, 30.0, 45.0, 60.0, 61.0, 90.0 };
        Case("SATURN HIGH TITAN", t => new[] { High(saturn, 2e6, across, towards, t), PlanEdit.Make(system["TITAN"], GoalChoice.Capture) }, windows);
        Case("SATURN LOW TITAN", t => new[] { PlanEdit.Start(saturn), PlanEdit.Make(system["TITAN"], GoalChoice.Capture) }, windows);
        Case("RHEA TITAN", t => new[] { PlanEdit.Start(system["RHEA"]), PlanEdit.Make(system["TITAN"], GoalChoice.Capture) }, windows);
        Case("EARTH MOON", t => new[] { PlanEdit.Start(earth), PlanEdit.Make(system["MOON"], GoalChoice.Capture) }, windows);
    }
}
