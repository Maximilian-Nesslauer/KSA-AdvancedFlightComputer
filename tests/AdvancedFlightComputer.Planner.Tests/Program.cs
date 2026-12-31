using System.Diagnostics;
using System.Text.Json;
using AdvancedFlightComputer.Planner.Engine;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Tests;

/// <summary>Runs the planner on the bodies of the mock-up and holds its results against those of the mock-up solver, then flies them with a separate integrator.</summary>
internal static class Program
{
    private static int _checks, _failures;

    private static void Check(bool ok, string what)
    {
        _checks++;
        if (ok)
            return;
        _failures++;
        Console.WriteLine("FAIL " + what);
    }

    private static void Near(double a, double b, double tolerance, string what) => Check(Math.Abs(a - b) <= tolerance, $"{what}: {a:R} against {b:R}");

    private static int Main(string[] args)
    {
        using JsonDocument file = JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "mockup.json")));
        PlanSystem system = MockupSystem.Read(file.RootElement);
        if (args.Contains("drawn"))
        {
            Windows.Drawn(system, system["EARTH"], Check);
            Console.WriteLine($"{_failures} of {_checks} drawn checks failed");
            return _failures;
        }
        if (args.Contains("gaps"))
        {
            Gaps.Run(system, Check, args.FirstOrDefault(a => a.StartsWith("only="))?[5..]);
            Console.WriteLine($"{_failures} of {_checks} gap checks failed");
            return _failures == 0 ? 0 : 1;
        }
        if (args.Contains("windows"))
        {
            Windows.Run(system, Check);
            Console.WriteLine($"{_failures} of {_checks} window checks failed");
            return _failures == 0 ? 0 : 1;
        }
        if (args.Contains("launches"))
        {
            CoastTimes.Run(Check);
            Launches.Run(system, Check);
            Console.WriteLine($"{_failures} of {_checks} launch checks failed");
            return _failures == 0 ? 0 : 1;
        }
        if (args.Contains("held"))
        {
            Held.Run(system, Check, verbose: args.Contains("-v"), args.FirstOrDefault(a => a.StartsWith("only="))?[5..]);
            Console.WriteLine($"{_failures} of {_checks} held plan checks failed");
            return _failures == 0 ? 0 : 1;
        }
        if (args.Contains("entries"))
        {
            Entries.Run(system, Check, true);
            Heats.Run(system, Check, true);
            Console.WriteLine($"{_failures} of {_checks} entry checks failed");
            return _failures == 0 ? 0 : 1;
        }
        if (args.Contains("passes"))
        {
            Passes.Run(system, Check, true);
            Console.WriteLine($"{_failures} of {_checks} pass checks failed");
            return _failures == 0 ? 0 : 1;
        }
        if (args.Contains("air"))
        {
            AirPasses.Run(system, Check, true);
            Savings.Run(system, Check, true);
            Console.WriteLine($"{_failures} of {_checks} air pass checks failed");
            return _failures == 0 ? 0 : 1;
        }
        if (args.Contains("moons"))
        {
            MoonPaths(system, true);
            Console.WriteLine($"{_failures} of {_checks} moon checks failed");
            return _failures == 0 ? 0 : 1;
        }
        if (args.Contains("sloppy"))
        {
            Sloppy.Run(system, Check, verbose: args.Contains("-v"), args.FirstOrDefault(a => a.StartsWith("only="))?[5..]);
            Console.WriteLine($"{_failures} of {_checks} sloppy flight checks failed");
            return _failures == 0 ? 0 : 1;
        }
        if (args.Contains("again"))
        {
            Again.Run(system, Check, verbose: args.Contains("-v"), args.FirstOrDefault(a => a.StartsWith("only="))?[5..]);
            Console.WriteLine($"{_failures} of {_checks} checks of solving again failed");
            return _failures == 0 ? 0 : 1;
        }
        if (args.Contains("chains"))
        {
            Chains.InTheWay(system, Check);
            Chains.Saved(system, Check);
            Chains.Edge(system, Check);
            Chains.Run(system, Check, args.Contains("-v"), args.FirstOrDefault(a => a.StartsWith("only="))?[5..], args.FirstOrDefault(a => a.StartsWith("seeds=")) is { } seeds ? int.Parse(seeds[6..]) : 2);
            Console.WriteLine($"{_failures} of {_checks} chain checks failed");
            return _failures == 0 ? 0 : 1;
        }
        if (args.Contains("dates"))
        {
            Tours.Dates(system, Check);
            Console.WriteLine($"{_failures} of {_checks} date checks failed");
            return _failures == 0 ? 0 : 1;
        }
        if (args.Contains("tours"))
        {
            Tours.Run(system, Check, true);
            Console.WriteLine($"{_failures} of {_checks} tour checks failed");
            return _failures == 0 ? 0 : 1;
        }
        if (args.Contains("limits"))
        {
            Limits.Run(system, Check, true, args.FirstOrDefault(a => a.StartsWith("part=")) is { } part ? int.Parse(part[5..]) : -1);
            Console.WriteLine($"{_failures} of {_checks} limit checks failed");
            return _failures == 0 ? 0 : 1;
        }
        // "rest" and "refined" are all that the other arguments do not run, so a script can run the parts side by side. Flights take "early" or "late" for one half of them.
        bool flights = args.Contains("flights"), refined = args.Contains("refined"), rest = refined || args.Contains("rest"), verbose = args.Contains("-v");
        for (int round = args.Contains("late") ? 3 : 0; !rest && round < (!flights ? 2 : args.Contains("early") ? 3 : 6); round++)
            Flights.Run(system, Check, verbose, round, args.FirstOrDefault(a => a.StartsWith("only="))?[5..]);
        if (flights || !rest)
            Flights.ToMoons(system, Check, verbose);
        if (flights)
        {
            Flights.Timing(system, Check, verbose);
            Console.WriteLine($"{_failures} of {_checks} flight checks failed");
            return _failures == 0 ? 0 : 1;
        }
        if (!rest)
        {
            Entries.Run(system, Check, verbose);
            Heats.Run(system, Check, verbose);
            Limits.Run(system, Check, verbose);
            Tours.Run(system, Check, verbose);
            Tours.Dates(system, Check);
            Chains.InTheWay(system, Check);
            Chains.Saved(system, Check);
            Chains.Edge(system, Check);
            Chains.Run(system, Check, verbose, null, 1);
            Flights.Timing(system, Check, verbose);
            Passes.Run(system, Check, verbose);
            AirPasses.Run(system, Check, verbose);
            Savings.Run(system, Check, verbose);
            Held.Run(system, Check, verbose);
            Gaps.Run(system, Check, null);
            MoonPaths(system, verbose);
        }
        void Part(string name, Action run)
        {
            if (rest && refined != (name == "refined"))
                return;
            var clock = System.Diagnostics.Stopwatch.StartNew();
            run();
            if (verbose)
                Console.Error.WriteLine($"{name}: {clock.ElapsedMilliseconds} ms");
        }
        Part("saves", () => Flights.Saves(system, Check));
        Part("mathematics", () => Mathematics(system));
        Part("sequences", () => Sequences(system));
        Part("mock-up", () =>
        {
            foreach (JsonElement one in file.RootElement.GetProperty("cases").EnumerateArray())
                Compare(system, one, verbose);
        });
        Part("from a moon", () => FromAMoon(system));
        Part("holds", () => Holds(system));
        Part("stopping", () => Stopping(system));
        Part("coasts", Coasts);
        Part("refined", () => Refined(system, file.RootElement, verbose));
        Part("resolves", () => Resolves(system, verbose));
        Part("starts", () => Starts(system));
        Part("moon to moon", () => MoonToMoon(system));
        Part("past a craft", () => PastACraft(system));
        Console.WriteLine(_failures == 0 ? $"PASS {_checks} planner checks" : $"FAIL {_failures} of {_checks} planner checks");
        return _failures == 0 ? 0 : 1;
    }

    private static MissionPlan ReadPlan(JsonElement one)
    {
        var events = new List<PlanEvent>();
        foreach (JsonElement e in one.GetProperty("ev").EnumerateArray())
        {
            double N(string key) => e.GetProperty(key).GetDouble();
            double? O(string key) => e.TryGetProperty(key, out JsonElement v) && v.ValueKind == JsonValueKind.Number ? v.GetDouble() : null;
            string T(string key) => e.GetProperty(key).ValueKind == JsonValueKind.String ? e.GetProperty(key).GetString()! : "";
            events.Add(new PlanEvent
            {
                Body = T("body"),
                Then = T("goal") switch { "DEP" => Outcome.Start, "SLING" => Outcome.PassOn, "CAPTURE" or "AEROBRAKE" => Outcome.Orbit, "LAND" => Outcome.Ground, _ => Outcome.Craft }, Lowers = T("goal") == "AEROBRAKE",
                Means = T("goal") == "SLING" ? Means.Gravity : T("goal") == "LAND" && T("mode") != "ORBIT" ? Means.Air : Means.Engine,
                Hold = O("hold"), NoLaterThan = O("nlt"), Pe = N("pe"), Ap = N("ap"), Inc = O("inc"), Stay = N("stay"), Passes = (int)N("passes"), FromSite = T("start") == "SITE",
                AzMin = N("azmin"), AzMax = N("azmax"), MinAlt = N("minalt"), TourPe = O("pe2"), Dip = N("dip"), FinalAp = N("fin"), BrakePasses = (int)N("n"), Lat = N("lat"), Lon = N("lon"),
                PassMin = N("pmin"), PassMax = N("pmax"), Fpa = N("fpa"), FpaMax = N("fpamax"), EntryVMax = N("vmax"), Light = T("lim") switch { "OFF" => LightLimit.Off, "REQ" => LightLimit.Require, _ => LightLimit.Prefer },
                LstFrom = N("lst0"), LstTo = N("lst1"), SunElMin = N("elmin"), LightDv = N("pref"), Craft = T("veh"), RdvMax = N("rmax"), RdvWanted = O("rwant"),
            });
        }
        return new MissionPlan { Events = events, Earliest = one.GetProperty("t0").GetDouble(), Window = one.GetProperty("win").GetDouble(), Aim = one.GetProperty("opt").GetString() == "TIME" ? PlanAim.LeastTime : PlanAim.LeastDv };
    }

    private static void Compare(PlanSystem system, JsonElement one, bool verbose)
    {
        string name = one.GetProperty("name").GetString()!;
        // The mock-up knows no turns about the star.
        MissionPlan plan = ReadPlan(one);
        plan = plan.With(plan.Events.Select((e, i) => i == 0 ? e : e with { MostTurns = 0 }));
        var clock = Stopwatch.StartNew();
        PlanSolution s = PlanSolver.Solve(system, plan);
        double took = clock.Elapsed.TotalMilliseconds;
        Check(s.Ok, name + ": " + s.Failure);
        if (!s.Ok)
            return;
        double dv = one.GetProperty("dv").GetDouble(), pen = one.GetProperty("pen").GetDouble();
        double[] theirs = one.GetProperty("stops").EnumerateArray().Select(x => x.GetProperty("dv").GetDouble()).ToArray();
        if (verbose)
            Console.WriteLine($"{name}: {s.Dv:F0} ({dv:F0})  {string.Join(" ", s.Stops.Select(x => x.Dv.ToString("F0")))} ({string.Join(" ", theirs.Select(x => x.ToString("F0")))}) {took:F0} ms");
        // The searches start from grids that differ in the last digits, so a result may be better, but not worse.
        // It leaves a stop as if from any orbit of that size. Here the plane and the long axis of the orbit count too.
        double real = s.Stops.Select((at, k) => k == 0 || at.DepartDv is not { } leave || s.Legs[k].Leaving is not { } far || s.Legs[k].Centre != null || system[plan.Events[k].Body].Craft ? 0.0
            : PlanCosts.OrbitAfter(system, plan.Events[k]) is var o ? leave - PlanCosts.BurnFromOrbit(system[plan.Events[k].Body], far.Length, o.Pe, o.Ap) : 0.0).Sum();
        Check(real > -0.01, $"{name}: leaves a stop for {real:F1} m/s less than it can");
        dv = real > 0.0 ? 1.02 * dv + real : dv;
        Check(s.Dv + s.Penalty <= dv + pen + 5.0 + 0.005 * dv, $"{name}: {s.Dv + s.Penalty:F1} m/s against {dv + pen:F1}");
        Check(s.Dv + s.Penalty >= (dv + pen) * 0.95 - 5.0, $"{name}: {s.Dv + s.Penalty:F1} m/s is far under {dv + pen:F1}");
        Near(s.Stops.Sum(x => x.Dv), s.Dv, 1e-6, name + " total");
        for (int i = 0; i < s.Legs.Count; i++)
            FlyLeg(s, i, name);
        for (int i = 1; i < s.Stops.Count; i++)
        {
            Check(s.Stops[i].T > s.Stops[i - 1].T, name + ": events in order");
            if (s.Stops[i].Meet is { AtNode: false } meet)
                FlyMeeting(system, plan.Events[i], s.Stops[i], meet, name);
        }
        if (s.Stops[^1].Land is { Orbit: { } orbit } land)
            FlyPass(system[plan.Events[^1].Body], plan.Events[^1], orbit, land, name);
        if (s.Stops[^1].Land is { Mode: LandingMode.Direct, Ok: true } direct)
            FlyEntry(system[plan.Events[^1].Body], plan.Events[^1], direct, name);

        Scenes(system, s, plan, name);
        JsonElement lift = one.GetProperty("launch");
        if (lift.ValueKind != JsonValueKind.Object)
            return;
        LaunchPlan launch = PlanLaunch.Find(system, plan.Events[0], plan.Events[1], s.Legs[0], plan.Earliest);
        Check(launch.Best != null, name + ": launch");
        if (launch.Best is not { } best)
            return;
        Near(best.IncDeg, lift.GetProperty("inc").GetDouble(), 0.6, name + " launch inclination");
        Near(best.RotationLoss + best.OffPlaneDv, lift.GetProperty("pen").GetDouble() + 2.0 * 7788.0 * Math.Sin(lift.GetProperty("off").GetDouble() * Deg / 2.0), 3.0, name + " launch loss");
        Check(launch.Options.Count == lift.GetProperty("rows").GetInt32(), name + ": launch rows");
        foreach (LiftOffOption o in launch.Options)
        {
            Near(V3.Dot(o.Normal, o.Site), 0.0, 1e-9, name + " site in plane");
            V3 normal = new(Math.Sin(o.IncDeg * Deg) * Math.Sin(o.LanDeg * Deg), -Math.Sin(o.IncDeg * Deg) * Math.Cos(o.LanDeg * Deg), Math.Cos(o.IncDeg * Deg));
            Near((normal - o.Normal).Length, 0.0, 1e-9, name + " LAN and inclination give the plane");
            if (launch.Asymptote is { } v)
                Near(V3.Dot(o.Normal, v.Unit()), 0.0, 1e-9, name + " asymptote in plane");
        }
    }

    // Two-body motion with Runge-Kutta steps.
    private static (V3 R, V3 V) Fly(double mu, V3 r, V3 v, double days, int steps)
    {
        double h = days * DayS / steps;
        V3 A(V3 x) => x * (-mu / Math.Pow(x.Length, 3.0));
        for (int i = 0; i < steps; i++)
        {
            V3 a = A(r), r2 = r + v * (h / 2), v2 = v + a * (h / 2), a2 = A(r2), r3 = r + v2 * (h / 2), v3 = v + a2 * (h / 2), a3 = A(r3), r4 = r + v3 * h, v4 = v + a3 * h, a4 = A(r4);
            r += (v + v2 * 2 + v3 * 2 + v4) * (h / 6);
            v += (a + a2 * 2 + a3 * 2 + a4) * (h / 6);
        }
        return (r, v);
    }

    private static void FlyLeg(PlanSolution s, int i, string name)
    {
        PlanLeg leg = s.Legs[i];
        double span = leg.Days;
        // A landing leg ends 10 deg of glide after the entry, so its end is not on the conic at the arrival.
        if (s.Stops[i + 1].Land is { Mode: LandingMode.Return })
            return;
        (V3 r, _) = Fly(leg.Mu, leg.From, leg.Velocity, span, 60000);
        Near((r - leg.To).Length / leg.To.Length, 0.0, 2e-4, $"{name} leg {i + 1} reaches its end");
        V3[] path = leg.Path(50);
        Near((path[^1] - leg.To).Length / leg.To.Length, 0.0, 1e-3, $"{name} leg {i + 1} drawn to its end");
    }

    private static void FlyRest(PlanPass pass, SceneLine[] rest, string name)
    {
        V3 r0 = pass.ToPeriapsis * pass.PeRadius, v0 = V3.Cross(pass.Normal, pass.ToPeriapsis) * Math.Sqrt(V3.Dot(pass.Speed, pass.Speed) + 2.0 * pass.Mu / pass.PeRadius);
        foreach (int side in new[] { -1, 1 })
        {
            // Well out, but short of the end of the line.
            double days = 0.6 * rest.Max(l => l.Points.Max(p => p.Length)) / v0.Length / DayS;
            (V3 r, _) = Fly(pass.Mu, r0, v0 * side, days, 40000);
            double off = rest.SelectMany(l => l.Points.Zip(l.Points.Skip(1))).Select(p =>
            {
                V3 along = p.Second - p.First;
                double at = Math.Clamp(V3.Dot(r - p.First, along) / Math.Max(V3.Dot(along, along), 1e-9), 0.0, 1.0);
                return (p.First + along * at - r).Length;
            }).DefaultIfEmpty(1e9).Min();
            Near(off / r.Length, 0.0, 2e-3, $"{name}: the {(side < 0 ? "way in" : "way on")} on the line");
        }
    }

    private static void FlyMeeting(PlanSystem system, PlanEvent e, PlanStop at, Meeting m, string name)
    {
        PlanBody b = system[e.Body], craft = system[e.Craft];
        V3 n = craft.NormalInParent, p = m.ToPeriapsis;
        double ve = Math.Sqrt(2.0 * b.Mu * (1.0 / m.Radius - 1.0 / (m.Radius + m.ApRadius)));
        (V3 ra, V3 va) = Fly(b.Mu, p * m.Radius, V3.Cross(m.Normal, p) * ve, m.T / 2.0, 20000);
        Near((ra + p * m.ApRadius).Length, 0.0, 1.0, name + " apoapsis opposite the capture");
        V3 turned = V3.Cross(n, -p) * va.Length;
        Near((turned - va).Length * 1000.0, m.PlaneDv, 0.5, name + " plane change");
        (V3 r, V3 v) = Fly(b.Mu, ra, turned, m.T / 2.0, 20000);
        (V3 rs, V3 vs) = craft.Orbit.At(at.T + m.T);
        Near((r - b.ToBody(rs)).Length, 0.0, 2.0, name + " meets the craft, km");
        Near((v - b.ToBody(vs)).Length * 1000.0, m.CircleDv, 1.0, name + " last burn");
    }

    private static void FlyPass(PlanBody b, PlanEvent e, SiteOrbit o, Landing land, string name)
    {
        double rp = b.Radius + o.Pe, speed = Math.Sqrt(2.0 * b.Mu * (1.0 / rp - 1.0 / (2.0 * b.Radius + o.Pe + o.Ap)));
        (V3 r, _) = Fly(b.Mu, o.ToPeriapsis * rp, V3.Cross(o.Pass.Normal, o.ToPeriapsis) * speed, o.PassAt - o.CaptureAt, 200000);
        V3 site = PlanCosts.Direction(b.Spin(o.PassAt) + e.Lon, e.Lat);
        Near(Acos(V3.Dot(r.Unit(), site)) * b.Radius, 0.0, 1.0, name + " passes over the site, km");
        Near(V3.Dot(o.Pass.Normal, land.Arrival.Unit()), 0.0, 1e-9, name + " arrival in the plane");
        Check(o.DeorbitAt > o.CaptureAt - 0.6 * o.Period && o.DeorbitAt < o.PassAt, name + " deorbit before the pass");
    }

    private static void FlyEntry(PlanBody b, PlanEvent e, Landing land, string name)
    {
        // The site is under the landing point once the arrival has moved by the shift.
        Near(land.Site!.P.Z, Math.Sin(e.Lat * Deg), 1e-6, name + " latitude of the site");
        Check(Math.Abs(land.Shift) <= 180.01 / Math.Abs(b.SpinRate), name + " shift within half a turn");
    }

    private static void Mathematics(PlanSystem system)
    {
        var random = new Random(5);
        for (int i = 0; i < 300; i++)
        {
            V3 r = new(random.NextDouble() * 2 - 1, random.NextDouble() * 2 - 1, random.NextDouble() * 0.6 - 0.3), v = new(random.NextDouble() * 2 - 1, random.NextDouble() * 2 - 1, random.NextDouble() * 0.6 - 0.3);
            r = r.Unit() * (7000.0 + 30000.0 * random.NextDouble());
            v = v.Unit() * (Math.Sqrt(398600.4 / r.Length) * (0.4 + 0.8 * random.NextDouble()));
            if (V3.Cross(r, v).Length < 0.05 * r.Length * v.Length)
                continue;
            double t = random.NextDouble() * 1000.0;
            PlanEllipse o = PlanEllipse.Of(r, v, t, 398600.4);
            (V3 r2, V3 v2) = o.At(t);
            Check((r2 - r).Length < 1e-3 && (v2 - v).Length < 1e-6, "an ellipse gives back its state");
        }
        foreach (PlanBody b in system.All.Where(b => !b.Craft))
        {
            (V3 r, V3 v) = b.Orbit.At(1000.0);
            (V3 later, _) = b.Orbit.At(1000.0 + 1e-3);
            Near((later - r).Length / (v.Length * 86.4), 1.0, 2e-3, b.Name + " speed");
            Near(Asin(b.ToBody(b.AxisZ).Z), Math.PI / 2.0, 1e-6, b.Name + " axes");
        }
    }

    private static void Scenes(PlanSystem system, PlanSolution s, MissionPlan plan, string name)
    {
        LaunchPlan? launch = plan.Events[0].FromSite ? PlanLaunch.Find(system, plan.Events[0], plan.Events[1], s.Legs[0], plan.Earliest) : null;
        var centres = new List<PlanBody?> { null };
        centres.AddRange(s.Legs.Where(l => l.Centre != null).Select(l => l.Centre).Distinct());
        var scenes = centres.Select((c, k) => ("map" + k, PlanScene.Map(system, plan, s, c, 0))).ToList();
        scenes.AddRange(plan.Events.Select((_, i) => ("e" + (i + 1), PlanScene.Event(system, s, i, launch))));
        foreach ((string id, PlanScene scene) in scenes)
        {
            Check(scene.Lines.Count > 0 && scene.Extent > scene.Radius && Math.Abs(scene.Eye.Length - 1.0) < 1e-9, $"{name} {id}: a scene to draw");
            Check(scene.Lines.All(l => l.Points.All(p => double.IsFinite(p.X + p.Y + p.Z))) && scene.Marks.All(m => double.IsFinite(m.At.X + m.At.Y + m.At.Z)), $"{name} {id}: finite lines");
            // An arc joins the next at the burn, so a mark of a burn lies on a line.
            foreach (SceneMark m in scene.Marks.Where(m => m.Leg >= 0))
                Check(scene.Lines.Any(l => l.Leg == m.Leg && l.Points.Any(p => (p - m.At).Length < 1e-6 * m.At.Length)), $"{name} {id}: {m.Label} on its leg");
            foreach (PlanPass pass in scene.Passes)
                FlyPlane(pass, name + " " + id);
            // A capture shows the rest of the pass: the way in from far out, and where the craft goes without the burn.
            if (scene.Marks.Find(m => m.Label.StartsWith("CAPTURE")) is { } burn)
            {
                SceneLine[] rest = scene.Lines.Where(l => l is { Dashed: true, Ink: SceneInk.Path } && l.Leg == int.Parse(id[1..]) - 2).ToArray();
                Check(rest.Any(l => (l.Points[0] - burn.At).Length < 1e-6 * burn.At.Length), $"{name} {id}: a line on past the capture");
                if (scene.Passes.Find(p => p.Inbound) is { } pass && rest.Length > 0)
                    FlyRest(pass, scene.Lines.Where(l => l.Leg == rest[0].Leg).ToArray(), name + " " + id);
            }
            foreach (SceneMark m in scene.Marks.Where(m => scene.Radius > 0.0 && m.Ink == SceneInk.Burn))
                Check(scene.Lines.Min(l => l.Points.Min(p => (p - m.At).Length)) < 0.05 * m.At.Length, $"{name} {id}: {m.Label} on a line");
            if (Environment.GetEnvironmentVariable("PLANNER_SVG") is { Length: > 0 } folder)
                File.WriteAllText(Path.Combine(folder, (name + " " + id).Replace(',', ' ').Replace(' ', '_') + ".svg"), Svg(scene, name + " " + id));
        }
    }

    // The scenes as plain drawings, to look at without the game.
    // From periapsis out along the hyperbola: the flight has to end on the asymptote the b-plane says, at the time it says.
    private static void FlyPlane(PlanPass p, string name)
    {
        double sign = p.Inbound ? -1.0 : 1.0, day = 0.0, far = 400.0 * p.PeRadius * Math.Max(1.0, 2.0 * p.Mu / (p.PeRadius * V3.Dot(p.Speed, p.Speed)));
        V3 r = p.ToPeriapsis * p.PeRadius, v = p.Prograde * p.PeSpeed;
        // Short steps near the body, and longer ones further out.
        for (double radius = 1.5 * p.PeRadius; day < p.DaysTo(far); radius *= 2.0)
        {
            double next = p.DaysTo(Math.Min(radius, far));
            (r, v) = Fly(p.Mu, r, v, sign * (next - day), 200);
            day = next;
        }
        Near(r.Length / far, 1.0, 1e-4, name + " time to a distance");
        V3 along = p.Along;
        // The speed there still bends a little, so the line through the flight stands in for the asymptote.
        V3 end = v.Unit();
        Near((end - along).Length, 0.0, 0.005, name + " asymptote");
        V3 miss = r - end * V3.Dot(r, end);
        Near((miss - p.B).Length / p.Miss, 0.0, 0.01, name + " b-plane");
        Near(V3.Dot(p.T, V3.UnitZ), 0.0, 1e-9, name + " T in the equator");
        Near(p.BT * p.BT + p.BR * p.BR, p.Miss * p.Miss, 1e-6 * p.Miss * p.Miss, name + " b-plane axes");
    }

    private static string Svg(PlanScene scene, string title)
    {
        (double yaw, double pitch) = SceneCamera.Aim(scene.Eye);
        var camera = new SceneCamera(yaw, pitch);
        double k = 190.0 / scene.Extent;
        string[] ink = { "#667", "#9ab", "#5cf", "#8d8", "#fb4", "#f66", "#b9f", "#dc6", "#fe8" };
        var b = new System.Text.StringBuilder("<svg xmlns='http://www.w3.org/2000/svg' width='400' height='400' viewBox='-200 -200 400 400'><rect x='-200' y='-200' width='400' height='400' fill='#0b0d10'/>");
        b.Append(FormattableString.Invariant($"<circle r='{Math.Max(3.0, scene.Radius * k):F1}' fill='#1a2530' stroke='#678'/><text x='-190' y='-184' fill='#ccc' font-size='11'>{title}</text>"));
        foreach (SceneLine l in scene.Lines)
            b.Append($"<polyline fill='none' stroke='{ink[(int)l.Ink]}' {(l.Dashed ? "stroke-dasharray='3 3'" : "")} points='{string.Join(' ', l.Points.Select(camera.See).Where(p => p.Z > 0 || Math.Sqrt(p.X * p.X + p.Y * p.Y) > scene.Radius).Select(p => FormattableString.Invariant($"{p.X * k:F1},{-p.Y * k:F1}")))}'/>");
        foreach (SceneMark m in scene.Marks)
        {
            V3 p = camera.See(m.At);
            b.Append(FormattableString.Invariant($"<circle cx='{p.X * k:F1}' cy='{-p.Y * k:F1}' r='3.5' fill='{ink[(int)m.Ink]}'/><text x='{p.X * k + 6:F1}' y='{-p.Y * k - 4:F1}' fill='#ddd' font-size='10'>{m.Label}</text>"));
        }
        return b.Append("</svg>").ToString();
    }

    private static PlanEvent Depart(PlanSystem system) => PlanEdit.Start(system["EARTH"]);

    internal static string KindOf(PlanEvent e) => e.Then == Outcome.Start ? "Depart" : PlanEdit.ChoiceOf(e) is GoalChoice.LandDirect or GoalChoice.CaptureToLand ? "Land" : PlanEdit.ChoiceOf(e).ToString();

    private static string Shape(MissionPlan plan) => string.Join(" ", plan.Events.Select(e => e.Body + ":" + KindOf(e)));

    private static void Sequences(PlanSystem system)
    {
        MissionPlan plan = new() { Events = new[] { Depart(system) }, Earliest = 10958.0, Window = 500.0 };
        MissionPlan Add(MissionPlan p, string body, GoalChoice goal, int at = 99) => PlanEdit.Insert(system, p, at, body, goal, out _)!;
        void Is(MissionPlan p, string want) => Check(Shape(p) == want, Shape(p) + " is not " + want);

        Is(Add(plan, "EUROPA", GoalChoice.Capture), "EARTH:Depart JUPITER:Capture EUROPA:Capture");
        MissionPlan moon = Add(plan, "MOON", GoalChoice.Capture);
        Is(moon, "EARTH:Depart MOON:Capture");
        Is(Add(moon, "MARS", GoalChoice.LandDirect), "EARTH:Depart MOON:Capture EARTH:Capture MARS:Land");
        MissionPlan mars = Add(plan, "MARS", GoalChoice.LandDirect);
        Is(Add(mars, "VENUS", GoalChoice.Flyby), "EARTH:Depart MARS:Capture VENUS:Flyby");
        Is(Add(mars, "VENUS", GoalChoice.Flyby, 1), "EARTH:Depart VENUS:Flyby MARS:Land");
        Is(Add(plan, "MARS STATION", GoalChoice.Capture), "EARTH:Depart MARS:Rendezvous");
        Is(Add(plan, "EARTH STATION", GoalChoice.Capture), "EARTH:Depart EARTH STATION:Capture");
        Is(Add(Add(plan, "MARS", GoalChoice.Capture), "MARS STATION", GoalChoice.Capture), "EARTH:Depart MARS:Rendezvous");
        Check(PlanEdit.Append(system, moon, "MOON", out string already) == null && already == "E2 IS IN ORBIT AT MOON ALREADY", "a second click on the last body: " + already);
        Is(PlanEdit.Move(system, Add(mars, "VENUS", GoalChoice.Flyby), 2, -1, out _), "EARTH:Depart VENUS:Flyby MARS:Capture");
        Is(PlanEdit.Remove(system, Add(moon, "MARS", GoalChoice.Capture), 1), "EARTH:Depart EARTH:Capture MARS:Capture".Replace("EARTH:Capture ", ""));
        Check(PlanEdit.GoalsAt(system, moon, 1).Contains(GoalChoice.Rendezvous), "a station offers a rendezvous");
        Check(!PlanEdit.GoalsAt(system, mars, 1).Contains(GoalChoice.Flyby) == false, "a planet offers a flyby");
        // What the player typed stays through a change of the event, and the page names what has to go.
        MissionPlan stop = Add(plan, "MARS", GoalChoice.Capture);
        MissionPlan held = stop.With(1, stop.Events[1] with { Limits = stop.Events[1].Limits.With(LimitOn.Time, new Bound(null, 11400.0)).With(LimitOn.Inc, Bound.At(30.0)) });
        MissionPlan landed = PlanEdit.SetGoal(system, held, 1, GoalChoice.LandDirect);
        Check(landed.Events[1].Limits[LimitOn.Time] == new Bound(null, 11400.0), "a latest arrival stays when an orbit becomes a landing");
        Check(PlanEdit.Dropped(system, held, 1, landed, 1).StartsWith("LIMIT", StringComparison.Ordinal), "the inclination that goes is named: " + PlanEdit.Dropped(system, held, 1, landed, 1));
        Check(PlanEdit.Dropped(system, held, 1, held, 1).Length == 0, "nothing goes without a change");
        Check(PlanEdit.Append(system, mars, "MARS", out string ground) == null && ground == "E2 LANDS AT MARS ALREADY", "a click on the body of the landing: " + ground);
        // Every sequence an edit can make has to be one the solver takes.
        var random = new Random(11);
        string[] names = system.All.Select(b => b.Name).ToArray();
        for (int i = 0; i < 4000; i++)
        {
            MissionPlan p = plan;
            for (int k = 0; k < 4; k++)
            {
                string name = names[random.Next(names.Length)];
                List<GoalChoice> goals = PlanEdit.Goals(system, system[name], true);
                p = PlanEdit.Insert(system, p, 1 + random.Next(p.Events.Count), name, goals[random.Next(goals.Count)], out _) ?? p;
                if (random.Next(5) == 0 && p.Events.Count > 2)
                    p = PlanEdit.Remove(system, p, 1 + random.Next(p.Events.Count - 1));
            }
            string shape = Shape(p);
            Check(p.Events[0].Then == Outcome.Start, shape);
            for (int k = 1; k < p.Events.Count; k++)
            {
                PlanBody at = system[p.Events[k].Body], before = system[p.Events[k - 1].Body];
                Check(at.Parent == null || before == at.Parent || before.Parent == at.Parent, "moon without its planet: " + shape);
                Check(before.Parent == null || at == before.Parent || at.Parent == before.Parent, "leaves a moon for elsewhere: " + shape);
                Check(k == p.Last || p.Events[k].Then != Outcome.Ground, "goes on from the ground: " + shape);
            }
            Check(Shape(PlanEdit.Fix(system, p)) == shape, "a second pass changes " + shape + " to " + Shape(PlanEdit.Fix(system, p)));
        }
    }

    private static void FromAMoon(PlanSystem system)
    {
        MissionPlan plan = new() { Events = new[] { PlanEdit.Start(system["MOON"]) }, Earliest = 10958.0, Window = 500.0 };
        PlanSolution home = PlanSolver.Solve(system, PlanEdit.Insert(system, plan, 1, "EARTH", GoalChoice.Capture, out _)!);
        // The way out is priced to the edge of the sphere of the Moon, about 30 m/s under one to infinity.
        Check(home.Ok && home.Stops[0].Dv is > 760.0 and < 1100.0, "Moon to Earth: " + home.Failure + " " + (home.Ok ? home.Stops[0].Dv : 0));
        PlanSolution mars = PlanSolver.Solve(system, PlanEdit.Insert(system, plan, 1, "MARS", GoalChoice.Capture, out _)!);
        Check(mars.Ok && mars.Stops.Count == 3, "Moon to Mars through an Earth orbit: " + mars.Failure);
        PlanSolution land = PlanSolver.Solve(system, PlanEdit.Insert(system, plan, 1, "EARTH", GoalChoice.CaptureToLand, out _)!);
        Check(land.Ok && land.Stops[^1].Land!.Ok, "Moon to a site on Earth: " + land.Failure);
        if (land.Ok)
            Near(land.Stops.Sum(s => s.Dv), land.Dv, 1e-6, "Moon to a site total");
        Check(!PlanSolver.Solve(system, plan).Ok, "a plan without a destination has no solution");
    }

    private static void Holds(PlanSystem system)
    {
        MissionPlan plan = new() { Events = new[] { Depart(system) }, Earliest = 12053.0, Window = 500.0 };
        plan = PlanEdit.Insert(system, plan, 1, "MARS", GoalChoice.Capture, out _)!;
        PlanSolution free = PlanSolver.Solve(system, plan);
        double depart = free.Stops[0].T + 10.0, arrive = free.Stops[1].T + 15.0;
        PlanSolution held = PlanSolver.Solve(system, plan.With(0, plan.Events[0] with { Hold = depart }).With(1, plan.Events[1] with { Hold = arrive }));
        Near(held.Stops[0].T, depart, 1e-9, "departure held");
        Near(held.Stops[1].T, arrive, 1e-9, "arrival held");
        Check(held.Dv >= free.Dv, "a held plan is no cheaper");
        Check(free.Chart is { } c && c.Dv.Min() >= free.Dv - 30.0 && c.Dv.Min() < free.Dv * 1.05, "the chart shows the same optimum");
        PlanSolution early = PlanSolver.Solve(system, plan.With(1, plan.Events[1] with { NoLaterThan = free.Stops[1].T - 20.0 }));
        Check(early.Ok && early.Stops[1].T <= free.Stops[1].T - 19.9, "arrival limit");

        // A route of the search comes in with every date held.
        MissionPlan tour = PlanEdit.Insert(system, new() { Events = new[] { Depart(system) }, Earliest = 10958.0, Window = 1500.0 }, 1, "VENUS", GoalChoice.Flyby, out _)!;
        tour = PlanEdit.Insert(system, PlanEdit.Insert(system, tour, 2, "EARTH", GoalChoice.Flyby, out _)!, 3, "JUPITER", GoalChoice.Capture, out _)!;
        PlanSolution open = PlanSolver.Solve(system, tour);
        PlanSolution fixedDates = PlanSolver.Solve(system, tour.With(tour.Events.Select((e, i) => e with { Hold = open.Stops[i].T })));
        Check(open.Ok && fixedDates.Ok, "a held tour: " + open.Failure + fixedDates.Failure);
        Near(fixedDates.Dv, open.Dv, 1.0, "a held tour costs the same");

        MissionPlan moon = PlanEdit.Insert(system, new() { Events = new[] { Depart(system) }, Earliest = 10958.0, Window = 60.0 }, 1, "MOON", GoalChoice.Capture, out _)!;
        PlanSolution first = PlanSolver.Solve(system, moon);
        PlanSolution later = PlanSolver.Solve(system, moon.With(0, moon.Events[0] with { Hold = first.Stops[0].T + 3.0 }));
        Near(later.Stops[0].T, first.Stops[0].T + 3.0, 1e-9, "Moon departure held");
        Check(PlanStatus.Of(system, first, 1, null).Tone == PlanVerdict.Good, "Moon capture is go");
    }

    private static void Coasts()
    {
        var random = new Random(17);
        for (int i = 0; i < 200; i++)
        {
            V3 r = new V3(random.NextDouble() * 2 - 1, random.NextDouble() * 2 - 1, random.NextDouble() - 0.5).Unit() * Au, v = new V3(random.NextDouble() * 2 - 1, random.NextDouble() * 2 - 1, random.NextDouble() - 0.5).Unit();
            if (V3.Cross(r.Unit(), v).Length < 0.3)
                continue;
            // From far under the circular speed to an escape.
            double mu = 1.32712440018e11, days = 5.0 + 900.0 * random.NextDouble();
            v *= Math.Sqrt(mu / Au) * (0.6 + 1.2 * random.NextDouble());
            (V3 r1, V3 v1) = Coast(r, v, days, mu);
            (V3 r2, V3 v2) = Fly(mu, r, v, days, 40000);
            Near((r1 - r2).Length / r2.Length, 0.0, 1e-6, "a coast ends where the flight does");
            Near((v1 - v2).Length / v2.Length, 0.0, 1e-6, "a coast ends as fast as the flight does");
        }
    }

    private static double Days(PlanSolution s) => s.Plan.Aim == PlanAim.LeastTime ? 4.0 * (s.Stops[^1].T - s.Stops[0].T) : 0.0;

    // Each leg flown on both sides of its burn, by the separate integrator.
    private static void FlyBurns(PlanSolution s, string name)
    {
        for (int i = 0; i < s.Legs.Count; i++)
        {
            PlanLeg leg = s.Legs[i];
            if (leg.Burn is not { } burn)
            {
                FlyLeg(s, i, name);
                continue;
            }
            (V3 r, V3 v) = Fly(leg.Mu, leg.From, leg.Velocity, burn.T - leg.Depart, 40000);
            Near((r - burn.Position).Length / r.Length, 0.0, 2e-5, $"{name} leg {i + 1} reaches its burn");
            Near((v - burn.Before).Length * 1000.0, 0.0, 1.0, $"{name} leg {i + 1} speed before its burn");
            (r, _) = Fly(leg.Mu, r, v + burn.Change, leg.Arrive - burn.T, 40000);
            Near((r - leg.To).Length / leg.To.Length, 0.0, 2e-4, $"{name} leg {i + 1} reaches its end after its burn");
            V3[] path = leg.Path(400);
            Near((path[^1] - leg.To).Length / leg.To.Length, 0.0, 1e-3, $"{name} leg {i + 1} drawn to its end");
            Check(path.Any(p => (p - burn.Position).Length < 1e-6 * burn.Position.Length), $"{name} leg {i + 1} drawn through its burn");
            Check(path.Zip(path.Skip(1)).All(p => (p.First - p.Second).Length < 0.2 * p.First.Length), $"{name} leg {i + 1} drawn without a gap");
        }
        Near(s.Stops.Sum(x => x.Dv) + s.Legs.Sum(l => l.Burn?.Dv ?? 0.0), s.Dv, 1e-6, name + " total");
    }

    private static void Refined(PlanSystem system, JsonElement root, bool verbose)
    {
        void One(string name, MissionPlan plan)
        {
            PlanSolution plain = PlanSolver.Solve(system, plan);
            var clock = Stopwatch.StartNew();
            PlanSolution s = PlanSolver.Solve(system, plan, refine: new PlanRefine());
            if (verbose)
                Console.WriteLine($"refined {name}: {plain.Dv + plain.Penalty:F0} to {s.Dv + s.Penalty:F0}, burns {string.Join(" ", s.Legs.Select(l => l.Burn?.Dv.ToString("F0") ?? "-"))}, {string.Join(" ", s.Legs.Select(l => l.Days.ToString("F0")))} d, {clock.Elapsed.TotalSeconds:F1} s");
            Check(s.Ok, name + ": refined " + s.Failure);
            if (!s.Ok)
                return;
            // Moons come after the search about the star, so only a plan without them has to get cheaper as a whole.
            if (plan.Events.All(e => !system[e.Body].IsMoon))
                Check(s.Dv + s.Penalty + Days(s) <= plain.Dv + plain.Penalty + Days(plain) + 1.0, $"{name}: refined {s.Dv + s.Penalty:F1} m/s against {plain.Dv + plain.Penalty:F1}");
            for (int i = 0; i < plan.Events.Count; i++)
            {
                if (plan.Events[i].Hold is { } hold)
                    Near(s.Stops[i].T, hold, 1e-9, name + " held while refined");
                Check(plan.Events[i].NoLaterThan is not { } limit || s.Stops[i].T <= limit + 0.1, name + " refined past its latest arrival");
            }
            Check(s.Legs.All(l => l.Burn == null || (l.Burn.T > l.Depart && l.Burn.T < l.Arrive)), name + ": burns during their legs");
            FlyBurns(s, name + " refined");
            Scenes(system, s, plan, name + " refined");
        }
        foreach (JsonElement one in root.GetProperty("cases").EnumerateArray())
        {
            MissionPlan plan = ReadPlan(one);
            if (PlanSolver.Solve(system, plan).Legs.Any(l => l.Centre == null))
                One(one.GetProperty("name").GetString()!, plan);
        }

        // Dates far from the best ones, where a change of plane on the way pays.
        MissionPlan mars = PlanEdit.Insert(system, new() { Events = new[] { Depart(system) }, Earliest = 12053.0, Window = 500.0 }, 1, "MARS", GoalChoice.Capture, out _)!;
        PlanSolution free = PlanSolver.Solve(system, mars);
        MissionPlan held = mars.With(0, mars.Events[0] with { Hold = free.Stops[0].T + 5.0 }).With(1, mars.Events[1] with { Hold = free.Stops[0].T + 255.0 });
        One("BROKEN PLANE", held);
        PlanSolution broken = PlanSolver.Solve(system, held, refine: new PlanRefine());
        Check(broken.Legs[0].Burn != null && broken.Dv < PlanSolver.Solve(system, held).Dv - 500.0, "a change of plane on the way saves");
        Check(broken.Dv == PlanSolver.Solve(system, held, refine: new PlanRefine()).Dv, "the same plan gives the same result");
        // A burn known from elsewhere is a place to start from.
        PlanLeg leg = broken.Legs[0];
        PlanSeed seed = PlanSeed.Of(system, "EARTH", "MARS", leg.Depart, leg.Arrive, leg.Burn!.T, leg.Velocity)!;
        Near((seed.Kick - leg.Burn.Kick).Length, 0.0, 1e-9, "the seed of a burn");
        var near = new PlanNear(new[] { new PlanNear.Leg("EARTH", "MARS", leg.Depart, leg.Arrive, seed) });
        Check(PlanNear.Of(broken).Legs.Single() is { From: "EARTH", To: "MARS", Burn: not null }, "a solution as a place to start from");
        PlanSolution again = PlanSolver.Solve(system, held, refine: new PlanRefine { Islands = 1 }, near: near);
        Check(again.Dv <= broken.Dv + 0.5, "a seeded search does not lose its seed");
        Check(PlanSeed.Of(system, "EARTH", "MARS", leg.Depart, leg.Arrive, leg.Burn.T, free.Legs[0].Velocity) != null && PlanSeed.Of(system, "EARTH", "NOWHERE", leg.Depart, leg.Arrive, leg.Burn.T, leg.Velocity) == null, "a seed needs both bodies");
    }

    // An edit starts from the plan before it, also without the search for new burns.
    private static void Resolves(PlanSystem system, bool verbose)
    {
        MissionPlan plan = new() { Events = new[] { Depart(system) }, Earliest = 12053.0, Window = 900.0 };
        foreach ((string body, GoalChoice goal) in new[] { ("VENUS", GoalChoice.Flyby), ("EARTH", GoalChoice.Flyby), ("JUPITER", GoalChoice.Capture) })
            plan = PlanEdit.Insert(system, plan, plan.Events.Count, body, goal, out _)!;
        PlanSolution full = PlanSolver.Solve(system, plan, refine: new PlanRefine());
        Check(full.Ok && full.Legs.Any(l => l.Burn != null), "a tour with a burn on the way");
        PlanNear near = PlanNear.Of(full);
        void Edited(string what, MissionPlan now, Func<PlanSolution, bool> fits)
        {
            PlanSolution grid = PlanSolver.Solve(system, now), s = PlanSolver.Solve(system, now, near: near);
            if (verbose)
                Console.WriteLine($"re-solve {what}: grid {PlanSolver.Cost(grid):F0}, from the plan before {PlanSolver.Cost(s):F0}, before the edit {PlanSolver.Cost(full):F0}");
            Check(s.Ok && fits(s), what + ": limits of the edit");
            Check(PlanSolver.Cost(s) <= PlanSolver.Cost(grid) + 0.5, what + ": no worse than the grid");
            Check(PlanSolver.Cost(s) < PlanSolver.Cost(grid) - 100.0, what + ": keeps what the refinement found");
            FlyBurns(s, "re-solve " + what);
        }
        Edited("unchanged", plan, s => PlanSolver.Cost(s) <= PlanSolver.Cost(full) + 0.5);
        Edited("lower orbit", plan.With(3, plan.Events[3] with { Ap = plan.Events[3].Ap / 2.0 }), _ => true);
        Edited("inclination", plan.With(3, plan.Events[3] with { Inc = 70.0 }), _ => true);
        double arrive = full.Stops[3].T;
        Edited("held arrival", plan.With(3, plan.Events[3] with { Hold = arrive - 15.0 }), s => Math.Abs(s.Stops[3].T - (arrive - 15.0)) < 1e-9);
        Edited("limited arrival", plan.With(3, plan.Events[3] with { NoLaterThan = arrive - 10.0 }), s => s.Stops[3].T <= arrive - 9.9);
        Edited("later start", plan with { Earliest = full.Stops[0].T + 2.0 }, s => s.Stops[0].T >= full.Stops[0].T + 2.0 - 1e-6);
        // Another chain has nothing to start from.
        MissionPlan other = PlanEdit.Remove(system, plan, 2);
        Check(PlanSolver.Solve(system, other, near: near).Dv == PlanSolver.Solve(system, other).Dv, "the legs of another plan are not used");
    }

    // A plan may start at any body, planned by nobody in particular.
    private static void Starts(PlanSystem system)
    {
        foreach (PlanBody body in system.All.Where(b => (!b.Craft || b.Parent == null) && b.Name != "MARS"))
        {
            MissionPlan mars = PlanEdit.Insert(system, new() { Events = new[] { Depart(system) }, Earliest = 12053.0, Window = 800.0 }, 1, "MARS", GoalChoice.Capture, out _)!;
            MissionPlan plan = PlanEdit.SetBody(system, mars, 0, body.Name);
            Check(plan.Events[0].Body == body.Name && plan.Events[0].Then == Outcome.Start, body.Name + " as the start: " + Shape(plan));
            PlanSolution s = PlanSolver.Solve(system, plan);
            Check(s.Ok || body.Parent?.Parent != null, $"from {body.Name}: {Shape(plan)}: {s.Failure}");
            Check(Shape(PlanEdit.SetBody(system, plan, 0, "EARTH")) == "EARTH:Depart MARS:Capture", body.Name + " and back: " + Shape(PlanEdit.SetBody(system, plan, 0, "EARTH")));
        }
    }

    // The ways to a moon: what the search about the star assumes is near what the transfer costs, the solver takes the cheaper one, and both fly.
    private static void MoonPaths(PlanSystem system, bool verbose)
    {
        var all = new (string Planet, string Moon, double? Inc, double? TourPe)[] { ("SATURN", "TITAN", null, null), ("JUPITER", "EUROPA", null, null), ("JUPITER", "CALLISTO", null, null), ("JUPITER", "CALLISTO", 30.0, null), ("MARS", "PHOBOS", null, null),
            ("SATURN", "TITAN", 90.0, null), ("SATURN", "TITAN", null, 200000.0), ("JUPITER", "CALLISTO", 120.0, 500000.0), ("JUPITER", "GANYMEDE", 60.0, null) };
        // Independent plans, so they run side by side.
        string[] lines = all.AsParallel().AsOrdered().WithDegreeOfParallelism(Math.Clamp(Environment.ProcessorCount / 2, 1, 4)).Select(c =>
        {
            MissionPlan plan = PlanEdit.Insert(system, new() { Events = new[] { PlanEdit.Start(system["EARTH"]) }, Earliest = 12053.0, Window = 900.0 }, 1, c.Moon, GoalChoice.Capture, out _)!;
            plan = plan.With(1, plan.Events[1] with { Inc = c.Inc, TourPe = c.TourPe });
            string name = c.Moon + (c.Inc is { } tilt ? " inclined " + tilt : "") + (c.TourPe != null ? " tour" : "");
            PlanSolution Way(MoonPath path)
            {
                PlanSolution s = PlanSolver.Solve(system, plan.With(1, plan.Events[1] with { Moon = path }));
                lock (Together)
                {
                    Check(s.Ok, $"{name} {path}: {s.Failure}");
                    if (!s.Ok)
                        return s;
                    for (int i = 0; i < s.Legs.Count; i++)
                        FlyLeg(s, i, name + " " + path);
                    Check(s.Stops[2].T > s.Stops[1].T && s.Stops[1].T > s.Stops[0].T, $"{name} {path}: events in order");
                    Near((system[c.Moon].Orbit.At(s.Stops[2].T).R - s.Legs[1].To).Length, 0.0, 5.0, $"{name} {path}: the moon is there, km");
                    Near(s.Stops.Sum(x => x.Dv), s.Dv, 1e-6, $"{name} {path} total");
                    Scenes(system, s, s.Plan, name + " " + path);
                }
                return s;
            }
            PlanSolution set = Way(MoonPath.Set), orbit = Way(MoonPath.Orbit), direct = Way(MoonPath.Direct), best = Way(MoonPath.Best);
            if (!set.Ok || !orbit.Ok || !direct.Ok || !best.Ok)
                return "";
            string text = name + ":";
            lock (Together)
            {
                foreach (PlanSolution s in new[] { orbit, direct })
                {
                    double told = new MoonCost(system, s.Plan.Events[1], s.Plan.Events[2], s == direct).Of(s.Legs[0].Arriving!.Value), real = s.Stops[1].Dv + s.Stops[2].Dv;
                    text += $"  {(s == direct ? "direct" : "orbit")} {s.Dv:F0} (at the planet {real:F0}, estimate {told:F0})";
                    Near(told / real, 1.0, s == direct ? 0.03 : 0.05, $"{name} estimate {told:F0} against {real:F0}");
                }
                Check(best.Dv <= Math.Min(orbit.Dv, direct.Dv) + 1.0, $"{name}: the cheaper way {best.Dv:F0}");
                Check(best.Dv < set.Dv + 5.0, $"{name}: {best.Dv:F0} against the orbit asked for {set.Dv:F0}");
                Check(best.Plan.Events[1].Moon == MoonPath.Best && direct.Stops[1].Direct && orbit.Stops[1].Orbit != null, name + ": says the way it took");
                if (c.Inc is { } inc)
                    Near(Acos(system[c.Planet].ToBody(orbit.Stops[1].Orbit!.Value.Normal).Z) / Deg, Math.Max(inc, PlanStatus.LeastInclination(system, orbit, 1)!.Value), 0.01, name + " inclination");
            }
            return text + $"  set {set.Dv:F0}";
        }).ToArray();
        // A moon on the way to another planet, and the search for burns after the choice of the way.
        MissionPlan start = new() { Events = new[] { PlanEdit.Start(system["EARTH"]) }, Earliest = 12053.0, Window = 900.0 };
        MissionPlan on = PlanEdit.Insert(system, PlanEdit.Insert(system, start, 1, "CALLISTO", GoalChoice.Capture, out _)!, 3, "SATURN", GoalChoice.Capture, out _)!;
        PlanSolution middle = PlanSolver.Solve(system, on);
        Check(middle.Ok && Shape(on) == "EARTH:Depart JUPITER:Capture CALLISTO:Capture JUPITER:Capture SATURN:Capture", "by Callisto to Saturn: " + middle.Failure + " " + Shape(on));
        if (middle.Ok)
        {
            Check(middle.Stops[1].Orbit != null && !middle.Stops[1].Direct, "an orbit when the craft goes on");
            Near(middle.Stops.Sum(x => x.Dv), middle.Dv, 1e-6, "by Callisto to Saturn total");
            for (int i = 0; i < middle.Legs.Count; i++)
                FlyLeg(middle, i, "by Callisto to Saturn");
        }
        MissionPlan titan = PlanEdit.Insert(system, start, 1, "TITAN", GoalChoice.Capture, out _)!;
        PlanSolution quick = PlanSolver.Solve(system, titan), refined = PlanSolver.Solve(system, titan, refine: new PlanRefine());
        Check(refined.Ok && PlanSolver.Cost(refined) <= PlanSolver.Cost(quick) + 1.0, $"refined Titan {refined.Dv:F0} against {quick.Dv:F0}");
        if (verbose)
            Console.WriteLine(string.Join("\n", lines) + $"\nby Callisto to Saturn {middle.Dv:F0}\nTitan refined {quick.Dv:F0} to {refined.Dv:F0}");
    }

    // A craft has no gravity to turn the path with, so a flyby of one costs the whole change of velocity.
    private static void PastACraft(PlanSystem system)
    {
        // As the game gives it: no mass at all.
        PlanBody craft = new() { Name = "PROBE", Craft = true, Orbit = system.All.First(b => b is { Craft: true, Parent: null }).Orbit };
        system = new PlanSystem(system.Star, system.Mu, system.All.Append(craft).ToList());
        MissionPlan plan = new() { Events = new[] { PlanEdit.Start(system["EARTH"]), PlanEdit.Make(craft, GoalChoice.Flyby), PlanEdit.Make(system["MARS"], GoalChoice.Capture) }, Earliest = 12053.0, Window = 500.0 };
        PlanSolution s = PlanSolver.Solve(system, plan);
        Check(s.Ok && double.IsFinite(s.Dv), "past a craft: " + s.Failure);
        if (s.Ok)
            Near(s.Stops[1].Dv, 1000.0 * (s.Legs[1].Leaving!.Value - s.Legs[0].Arriving!.Value).Length, 1e-6, "flyby of a craft");
    }

    private static readonly object Together = new();

    // A route between planets for a plan that starts at a moon and ends at one: the dates between the planets are held, and the moons fit around them.
    private static void MoonToMoon(PlanSystem system)
    {
        MissionPlan plan = PlanEdit.Insert(system, new() { Events = new[] { PlanEdit.Start(system["MOON"]) }, Earliest = 12053.0, Window = 500.0 }, 1, "JUPITER", GoalChoice.Capture, out _)!;
        PlanSolution free = PlanSolver.Solve(system, plan);
        Check(free.Ok && plan.Events[1] is { Auto: true, Body: "EARTH" }, "Moon to Jupiter: " + free.Failure);
        PlanLeg star = free.Legs.Single(l => l.Centre == null);
        MissionPlan held = PlanEdit.Insert(system, plan.With(2, plan.Events[2] with { Hold = star.Arrive }), 3, "EUROPA", GoalChoice.Capture, out _)!;
        held = held.With(1, held.Events[1] with { Stay = 1.0 }) with { Earliest = star.Depart - 60.0, Window = 120.0 };
        PlanEvent loose = PlanEdit.Loose(system["EUROPA"], held.Events[3]);
        Check(loose.Pe == system["EUROPA"].LowAlt && loose.Ap > loose.Pe && loose.Ap + system["EUROPA"].Radius <= system["EUROPA"].Sphere / 2.0 + 1e-6, $"loose capture {loose.Pe} x {loose.Ap}");
        PlanSolution s = PlanSolver.Solve(system, held, near: new PlanNear(new[] { new PlanNear.Leg("EARTH", "JUPITER", star.Depart, star.Arrive, null) }));
        Check(s.Ok && Shape(held) == "MOON:Depart EARTH:Capture JUPITER:Capture EUROPA:Capture", "Moon to Europa: " + s.Failure + " " + Shape(held));
        if (s.Ok)
            Near(s.Stops[2].T, star.Arrive, 1e-9, "the arrival of the route holds");
    }

    private static void Stopping(PlanSystem system)
    {
        MissionPlan plan = new() { Events = new[] { Depart(system) }, Earliest = 12053.0, Window = 500.0 };
        plan = PlanEdit.Insert(system, plan, 1, "MARS", GoalChoice.Capture, out _)!;
        using var stop = new CancellationTokenSource();
        stop.Cancel();
        bool stopped = false;
        try
        {
            PlanSolver.Solve(system, plan, stop.Token);
        }
        catch (OperationCanceledException)
        {
            stopped = true;
        }
        Check(stopped, "a cancelled solve ends");
        using var late = new CancellationTokenSource();
        MissionPlan two = PlanEdit.Insert(system, plan, 1, "VENUS", GoalChoice.Flyby, out _)!;
        var clock = Stopwatch.StartNew();
        PlanSolver.Solve(system, two);
        late.CancelAfter((int)clock.ElapsedMilliseconds + 60);
        stopped = false;
        try
        {
            PlanSolver.Solve(system, two, late.Token, new PlanRefine());
        }
        catch (OperationCanceledException)
        {
            stopped = true;
        }
        Check(stopped, "a cancelled refinement ends");
    }
}
