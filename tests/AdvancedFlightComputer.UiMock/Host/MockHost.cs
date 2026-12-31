using System.Diagnostics;
using System.Globalization;
using AdvancedFlightComputer.Features.Planner;
using AdvancedFlightComputer.Features.Ui.Console.Pages;
using ImGuiNET;

namespace AdvancedFlightComputer.UiMock;

internal static class MockHost
{
    /// <summary>The colour behind everything, ABGR.</summary>
    internal const uint Space = 0xFF0A0806u;
    /// <summary>How long a shot waits for the solver, s. Then it shows the page as it is.</summary>
    private const double Patience = 300.0;

    private static int Main(string[] args)
    {
        CultureInfo.CurrentCulture = CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
        var rest = new List<string>();
        var options = new Dictionary<string, string>();
        for (int i = 0; i < args.Length; i++)
        {
            if (args[i].StartsWith("--") && i + 1 < args.Length)
                options[args[i]] = args[++i];
            else
                rest.Add(args[i]);
        }
        float scale = options.TryGetValue("--scale", out string? size) ? float.Parse(size) : 1f;
        int Number(int at, int otherwise) => rest.Count > at ? int.Parse(rest[at]) : otherwise;
        string scenario = rest.ElementAtOrDefault(rest.FirstOrDefault() == "shot" ? 2 : 1) ?? "plan";
        if (Scenarios.All.All(s => s.Name != scenario))
            return Help("NO SCENARIO " + scenario);
        switch (rest.FirstOrDefault())
        {
            case "shot" when rest.Count >= 2:
                return Shot(rest[1], scenario, rest.ElementAtOrDefault(3) ?? "0", Number(4, 1920), Number(5, 1080), scale, options.GetValueOrDefault("--mouse"));
            case "window":
                DesktopWindow.Run(scenario, Number(2, 1600), Number(3, 900), scale);
                return 0;
            default:
                return Help("");
        }
    }

    private static int Help(string problem)
    {
        if (problem.Length > 0)
            Console.WriteLine(problem);
        Console.WriteLine("list");
        Console.WriteLine("shot <out.png> <scenario> <page> <w> <h> [--scale 1.2] [--mouse x,y]");
        Console.WriteLine("window [scenario] [w] [h] [--scale 1.2]");
        Console.WriteLine("PAGES: 0 plan, 1 event 1, 2 leg 1, 3 event 2 and so on. A list such as 0,3 or all writes out-0.png, out-3.png.");
        foreach ((string name, string what, _) in Scenarios.All)
            Console.WriteLine($"  {name,-12}{what}");
        return problem.Length > 0 ? 1 : 0;
    }

    private static int Shot(string path, string scenario, string pages, int width, int height, float scale, string? mouse)
    {
        var stage = new Stage(width, height, scale);
        ImGui.GetIO().Fonts.SetTexID(1);
        float[] at = mouse?.Split(',').Select(float.Parse).ToArray() ?? [-1f, -1f];
        var clock = Stopwatch.StartNew();
        double last = 0.0;
        string shown = "";
        void Frame()
        {
            if (stage.Waiting != shown)
                Console.WriteLine($"{clock.Elapsed.TotalSeconds,6:F1} s  {shown = stage.Waiting}");
            ImGui.GetIO().AddMousePosEvent(at[0], at[1]);
            stage.Frame((float)(clock.Elapsed.TotalSeconds - last));
            last = clock.Elapsed.TotalSeconds;
            Thread.Sleep(10);
        }
        // Real time, because the solver, the camera and the bar of the stages take some.
        bool Until(Func<bool> done, double limit)
        {
            double end = clock.Elapsed.TotalSeconds + limit;
            while (!done() && clock.Elapsed.TotalSeconds < end)
                Frame();
            return done();
        }
        stage.Play(scenario);
        bool ready = Until(() => stage.Waiting.Length == 0, Patience) && Until(() => Scenarios.Settled, Patience);
        Console.WriteLine($"{scenario}: {(ready ? "ready" : "NOT READY: " + stage.Waiting)} after {clock.Elapsed.TotalSeconds:F1} s, {PlannerSession.Solution?.Dv:F0} m/s, {PlannerBurns.Next?.Kind} {PlannerBurns.Next?.Dv:F1} m/s {PlannerBurns.Next?.Why} {PlannerSession.Failure} {Fonts.Name}");
        int count = PlannerSession.Plan is { } plan ? 2 * plan.Last + 2 : 1;
        int[] wanted = pages == "all" ? Enumerable.Range(0, count).ToArray() : pages.Split(',').Select(int.Parse).ToArray();
        var image = new SoftwareImage(width, height);
        foreach (int page in wanted)
        {
            PlannerView.Open(page);
            double end = clock.Elapsed.TotalSeconds + 1.5;
            Until(() => clock.Elapsed.TotalSeconds > end, 5.0);
            image.Draw(ImGui.GetDrawData(), Space);
            string file = wanted.Length == 1 ? path : Path.ChangeExtension(path, null) + "-" + page + ".png";
            image.Save(file);
            Console.WriteLine(file);
        }
        return ready ? 0 : 2;
    }
}
