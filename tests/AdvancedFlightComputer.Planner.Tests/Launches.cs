using System;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using AdvancedFlightComputer.Planner.Engine;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Tests;

/// <summary>A lift-off the planner picks can be flown: it is ahead, in time for the departure burn, in the azimuth limits, and into a plane that a launch from the site reaches.</summary>
internal static class Launches
{
    public static void Run(PlanSystem system, Action<bool, string> check)
    {
        const double Start = 12053.0;
        var cases = (from way in new[] { ("EARTH", "MARS"), ("EARTH", "SATURN"), ("EARTH", "MOON"), ("MOON", "EARTH"), ("MARS", "EARTH") }
                     from lat in new[] { 26.0, 0.0, -45.0, 62.0 }
                     select (From: way.Item1, To: way.Item2, Lat: lat)).ToArray();
        var gate = new object();
        void Check(bool ok, string what)
        {
            lock (gate)
                check(ok, what);
        }
        Parallel.ForEach(cases, new ParallelOptions { MaxDegreeOfParallelism = 6 }, c =>
        {
            string name = $"LAUNCH {c.From} {c.Lat} TO {c.To}";
            PlanBody home = system[c.From];
            PlanEvent site = PlanEdit.Start(home) with { FromSite = true, Lat = c.Lat, Lon = -97.0 };
            double earliest = Start + PlanLaunch.Span(home, site);
            MissionPlan plan = PlanEdit.Fix(system, new MissionPlan { Events = new[] { site, PlanEdit.Make(system[c.To], GoalChoice.Capture) }, Earliest = earliest });
            PlanSolution s = PlanSolver.Solve(system, plan, CancellationToken.None);
            if (!s.Ok)
            {
                Check(false, name + ": " + s.Failure);
                return;
            }
            LaunchPlan Find(PlanEvent e, double now = Start, double? anchor = null) => PlanLaunch.Find(system, e, plan.Events[1], s.Legs[0], now, anchor);
            double depart = s.Legs[0].Depart;

            LaunchPlan launch = Find(plan.Events[0]);
            if (launch.Best is not { } best)
            {
                Check(false, name + ": no lift-off");
                return;
            }
            Check(best.T >= Start && best.InLimits, $"{name}: lift-off at {best.T - depart:F3} d from the departure");
            Check(best.BurnAt <= depart + 2e-3 && best.BurnAt > best.T, $"{name}: burn {24.0 * (best.BurnAt - depart):F2} h after the departure");
            Check(best.T > depart - 1.3, $"{name}: {depart - best.T:F2} d in orbit before the departure");
            Check(best.IncDeg >= Math.Abs(c.Lat) - 1e-6, $"{name}: inclination {best.IncDeg:F3} under the latitude");
            // The site is under the plane at the middle of the climb.
            V3 then = PlanCosts.Direction(home.Spin(best.T + PlanLaunch.LeadS / DayS) + site.Lon, c.Lat);
            Check(Math.Abs(V3.Dot(then, best.Normal)) < 1e-9, name + ": site out of the plane");
            Check(launch.Options.Contains(best) || launch.Options.Any(o => Math.Abs(o.T - best.T) < 1.0 / 1440.0), name + ": the best one is not in the list");
            Check(launch.Options.Zip(launch.Options.Skip(1)).All(p => p.First.T < p.Second.T), name + ": list out of order");

            // Picking a row does not move the others.
            LiftOffOption row = launch.Options[^2];
            LaunchPlan picked = Find(plan.Events[0] with { LiftOff = LiftOff.Time, LiftOffAt = row.T }, anchor: launch.Options[0].T);
            Check(picked.Best!.T == row.T && launch.Options.All(o => picked.Options.Any(p => Math.Abs(p.T - o.T) < 2.0 / 1440.0)), name + ": the list moves with a pick");

            // Late in the day before the departure there is less to pick from, and nothing behind the craft.
            double late = depart - 0.2;
            Check(Find(plan.Events[0], late).Best is not { } rest || rest.T >= late - 1e-9, name + ": a lift-off that has passed");

            if (launch.Aim is not { } away)
                return;
            (double least, double most) = PlanLaunch.Inclinations(c.Lat, away);
            Check(least >= Math.Abs(c.Lat) - 1e-9 && launch.Options.All(o => o.IncDeg >= least - 0.01 && o.IncDeg <= most + 0.01), $"{name}: a lift-off outside {least:F1} to {most:F1} deg");
            // Every inclination in the range comes by within a turn of the body.
            double turn = 360.0 / Math.Abs(home.SpinRate), soon = Math.Min(Start, depart - turn - 1.0);
            foreach (double inc in new[] { least + 1.0, 0.5 * (least + 90.0), 89.0 })
            {
                LiftOffOption? got = Find(plan.Events[0] with { Inc = inc }, soon).Best;
                Check(got != null && Math.Abs(got.IncDeg - inc) < (turn > 5.0 ? PlanLaunch.IncOffDeg : 0.05) && Math.Abs(V3.Dot(got.Normal, away.Unit())) < 1e-9, $"{name}: asked for {inc:F2} deg, got {got?.IncDeg:F2}");
            }
            // One that does not come in time is said.
            if (turn > 5.0 && s.Ok)
            {
                PlanEvent asks = plan.Events[0] with { Inc = 89.0 };
                LiftOffOption none = Find(asks, depart - 0.3).Best!;
                Check(PlanLaunch.Misses(asks, none) == Math.Abs(none.IncDeg - 89.0) > PlanLaunch.IncOffDeg, name + ": a missed inclination is not said");
            }
        });
    }
}
