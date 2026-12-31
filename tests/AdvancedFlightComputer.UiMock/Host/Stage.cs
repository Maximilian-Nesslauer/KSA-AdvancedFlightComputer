using System.Numerics;
using AdvancedFlightComputer.Features.Ui.Console;
using AdvancedFlightComputer.Planner.Engine;
using Brutal.Numerics;
using ImGuiNET;
using KSA;

namespace AdvancedFlightComputer.UiMock;

internal sealed class Viewport : IGameViewport
{
    public CameraMode Mode { get; private set; }
    public float2 Position { get; private set; }
    public int Width { get; set; }
    public int Height { get; set; }
    public MapController MapController { get; } = new();
    public Camera MapCamera { get; } = new();
    public Camera GetCamera() => MapCamera;
    public void SetCameraMode(CameraMode mode) => Mode = mode;
    public void SetPosition(float2 at) => Position = at;
}

/// <summary>One frame: the scene of the game in outline, and the real planner over it.</summary>
internal sealed class Stage
{
    public readonly Viewport View = new();

    private IEnumerator<string>? _scenario;

    public Stage(int width, int height, float scale)
    {
        ImGui.CreateContext();
        unsafe
        {
            ImGui.GetIO().NativePtr->IniFilename = null;
        }
        ImGuiHelper.InterfaceScale = scale;
        Fonts.Load(scale);
        Resize(width, height);
        Program.MainViewport = View;
    }

    /// <summary>What the scenario waits for, or empty once it stands.</summary>
    public string Waiting { get; private set; } = "";

    public void Resize(int width, int height)
    {
        (View.Width, View.Height) = (width, height);
        ImGui.GetIO().DisplaySize = new Vector2(width, height);
    }

    public void Play(string name)
    {
        _scenario = Scenarios.All.First(s => s.Name == name).Run().GetEnumerator();
        Waiting = "START";
        Step();
    }

    private void Step()
    {
        if (_scenario == null)
            return;
        if (_scenario.MoveNext())
        {
            Waiting = _scenario.Current;
            return;
        }
        _scenario = null;
        Waiting = "";
    }

    /// <summary>Everything up to the triangles of ImGui.</summary>
    public void Frame(float seconds)
    {
        ImGui.GetIO().DeltaTime = Math.Clamp(seconds, 1e-4f, 0.1f);
        ConsoleStyle.Apply();
        View.MapCamera.Place(View.MapController, View.Width, View.Height);
        ImGui.NewFrame();
        ConsoleStyle.PushValueFont();
        DrawScene();
        AfcConsole.DrawPlanner();
        ConsoleStyle.PopFont();
        ImGui.Render();
        InputEvents.Apply();
        Flight.Frame(seconds);
        AdvancedFlightComputer.Features.Planner.PlannerBurns.Guard();
        Step();
    }

    #region Scene

    // The game draws the ground, the orbits and the names. Here they are discs and lines, to see what the plan covers.
    private void DrawScene()
    {
        if (KSA.Universe.CurrentSystem is not { } system)
            return;
        ImDrawListPtr dl = ImGui.GetBackgroundDrawList();
        ConsoleStyle.PushSignatureFont();
        foreach (Astronomical one in system.All)
            if (one is IOrbiter orbiter && Shows(orbiter))
                DrawOrbit(dl, orbiter, one is Vehicle ? 0x9040C040u : 0x40A0A0A0u);
        foreach (Astronomical one in system.All.OrderByDescending(a => View.MapCamera.EclToEgo(a.GetPositionEcl()).Length()))
        {
            if (one is not IFollowable body || !See(one.GetPositionEcl(), out Vector2 at, out double distance))
                continue;
            if (one is Vehicle)
            {
                dl.AddRect(at - new Vector2(5f), at + new Vector2(5f), 0xFF60E060u);
                dl.AddText(at + new Vector2(8f, -8f), 0xFF60E060u, one.Id);
                continue;
            }
            float radius = (float)(body.MeanRadius / Math.Sqrt(Math.Max(1.0, distance * distance - body.MeanRadius * body.MeanRadius)) * PixelsPerRadian);
            if (radius > 1.5f)
                dl.AddCircleFilled(at, Math.Min(radius, 20000f), one is FixedStar ? 0xFFC0E8FFu : 0xFF3A2C22u, 96);
        }
        ConsoleStyle.PopFont();
    }

    // The planets always, a moon and a craft only from nearer than the orbit of their planet is wide.
    private bool Shows(IOrbiter orbiter) => orbiter.Parent is not Celestial planet || View.MapController.Scope < 0.5 * planet.Orbit.Periapsis;

    private double PixelsPerRadian => View.MapCamera.EclToScreen(View.MapCamera.PositionEcl + View.MapCamera.GetForwardEcl() + View.MapCamera.GetRightEcl(), false).X - 0.5 * View.Width;

    private bool See(double3 ecl, out Vector2 at, out double distance)
    {
        double3 ego = View.MapCamera.EclToEgo(ecl);
        distance = ego.Length();
        at = default;
        if (!(double3.Dot(ego, View.MapCamera.GetForwardEcl()) > 1e-3 * distance))
            return false;
        at = View.MapCamera.EclToScreen(ecl, false);
        return Math.Abs(at.X) < 1e5f && Math.Abs(at.Y) < 1e5f;
    }

    private void DrawOrbit(ImDrawListPtr dl, IOrbiter orbiter, uint color)
    {
        const int Points = 180;
        double now = KSA.Universe.GetElapsedTime().Days, span = Math.Min(orbiter.Orbit.Period / PlanMath.DayS, 1e5);
        // An open orbit up to a few days ahead.
        if (!orbiter.Orbit.IsBound())
            span = 10.0;
        double3 centre = ((Astronomical)orbiter.Parent).GetPositionEcl();
        Vector2 last = default;
        bool had = false;
        for (int i = 0; i <= Points; i++)
        {
            bool sees = See(centre + orbiter.Orbit.At(now + span * i / Points).R.Game() * 1000.0, out Vector2 at, out _);
            if (sees && had)
                dl.AddLine(last, at, color, 1f);
            (last, had) = (at, sees);
        }
    }

    #endregion
}
