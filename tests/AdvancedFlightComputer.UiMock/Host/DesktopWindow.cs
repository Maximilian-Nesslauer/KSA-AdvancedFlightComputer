using System.Numerics;
using ImGuiNET;
using KSA;
using Silk.NET.Input;
using Silk.NET.Maths;
using Silk.NET.OpenGL;
using Silk.NET.Windowing;

namespace AdvancedFlightComputer.UiMock;

/// <summary>The page in a window, with mouse, wheel and keyboard.</summary>
internal static class DesktopWindow
{
    private const string Keys = "F1 FLY BURN 1 % SHORT   F2 FLY BURN   F3 +1 DAY (SHIFT 10)   F4 NEXT SCENARIO   F5 OPEN PLANNER   F12 SAVE PNG";
    /// <summary>Of the map, rad for each px of a drag.</summary>
    private const double Turn = 0.005;

    private static readonly (Key Key, ImGuiKey Gui)[] Edits =
    {
        (Key.Tab, ImGuiKey.Tab), (Key.Left, ImGuiKey.LeftArrow), (Key.Right, ImGuiKey.RightArrow), (Key.Up, ImGuiKey.UpArrow), (Key.Down, ImGuiKey.DownArrow), (Key.PageUp, ImGuiKey.PageUp),
        (Key.PageDown, ImGuiKey.PageDown), (Key.Home, ImGuiKey.Home), (Key.End, ImGuiKey.End), (Key.Insert, ImGuiKey.Insert), (Key.Delete, ImGuiKey.Delete), (Key.Backspace, ImGuiKey.Backspace),
        (Key.Space, ImGuiKey.Space), (Key.Enter, ImGuiKey.Enter), (Key.KeypadEnter, ImGuiKey.KeypadEnter), (Key.Escape, ImGuiKey.Escape), (Key.A, ImGuiKey.A), (Key.C, ImGuiKey.C), (Key.V, ImGuiKey.V),
        (Key.X, ImGuiKey.X), (Key.Y, ImGuiKey.Y), (Key.Z, ImGuiKey.Z),
    };

    private static IWindow _window = null!;
    private static Stage _stage = null!;
    private static GlPainter _painter = null!;
    private static IKeyboard? _keyboard;
    private static string _scenario = "";
    private static Vector2 _mouse;

    public static void Run(string scenario, int width, int height, float scale)
    {
        _scenario = scenario;
        _window = Window.Create(WindowOptions.Default with { Size = new Vector2D<int>(width, height), Title = "AFC", API = new GraphicsAPI(ContextAPI.OpenGL, ContextProfile.Core, ContextFlags.ForwardCompatible, new APIVersion(3, 3)) });
        _window.Load += () => Load(scale);
        _window.Render += Render;
        _window.Run();
        _window.Dispose();
    }

    private static void Load(float scale)
    {
        Vector2D<int> size = _window.FramebufferSize;
        _stage = new Stage(size.X, size.Y, scale);
        _painter = new GlPainter(GL.GetApi(_window));
        IInputContext input = _window.CreateInput();
        foreach (IMouse mouse in input.Mice)
        {
            mouse.MouseMove += (_, at) => Move(at);
            mouse.MouseDown += (_, button) => Press(button, true);
            mouse.MouseUp += (_, button) => Press(button, false);
            mouse.Scroll += (_, wheel) => Scroll(wheel);
        }
        foreach (IKeyboard keyboard in input.Keyboards)
        {
            _keyboard ??= keyboard;
            keyboard.KeyDown += (_, key, _) => Press(key, true);
            keyboard.KeyUp += (_, key, _) => Press(key, false);
            keyboard.KeyChar += (_, c) => ImGui.GetIO().AddInputCharacterUTF16(c);
        }
        Console.WriteLine(Keys);
        Console.WriteLine("RIGHT DRAG TURNS THE MAP, THE WHEEL ZOOMS. FONT " + Fonts.Name);
        _stage.Play(_scenario);
    }

    private static void Render(double seconds)
    {
        Vector2D<int> size = _window.FramebufferSize;
        // Minimised.
        if (size.X <= 0 || size.Y <= 0)
            return;
        _stage.Resize(size.X, size.Y);
        _stage.Frame((float)seconds);
        _painter.Draw(ImGui.GetDrawData(), size.X, size.Y);
        _window.Title = $"AFC  {_scenario}  DAY {Universe.GetElapsedTime().Days:F1}  {_stage.Waiting}";
    }

    #region Input

    private static void Move(Vector2 at)
    {
        // The mouse counts in points, the page in pixels.
        at *= new Vector2((float)_window.FramebufferSize.X / Math.Max(1, _window.Size.X), (float)_window.FramebufferSize.Y / Math.Max(1, _window.Size.Y));
        MapController map = _stage.View.MapController;
        if (map.RotateMouseDragging)
        {
            map.OrbitView.Azimuth -= Turn * (at.X - _mouse.X);
            map.OrbitView.Elevation = Math.Clamp(map.OrbitView.Elevation - Turn * (at.Y - _mouse.Y), -1.55, 1.55);
        }
        _mouse = at;
        ImGui.GetIO().AddMousePosEvent(at.X, at.Y);
    }

    private static void Press(MouseButton button, bool down)
    {
        if (button == MouseButton.Right)
            _stage.View.MapController.RotateMouseDragging = down && !ImGui.GetIO().WantCaptureMouse;
        if (button <= MouseButton.Middle)
            ImGui.GetIO().AddMouseButtonEvent((int)button, down);
    }

    private static void Scroll(ScrollWheel wheel)
    {
        if (ImGui.GetIO().WantCaptureMouse)
            ImGui.GetIO().AddMouseWheelEvent(wheel.X, wheel.Y);
        else
            _stage.View.MapController.Scope *= Math.Pow(0.85, wheel.Y);
    }

    private static void Press(Key key, bool down)
    {
        ImGuiIOPtr io = ImGui.GetIO();
        bool Held(Key left, Key right) => _keyboard!.IsKeyPressed(left) || _keyboard.IsKeyPressed(right);
        io.AddKeyEvent(ImGuiKey.ModCtrl, Held(Key.ControlLeft, Key.ControlRight));
        io.AddKeyEvent(ImGuiKey.ModShift, Held(Key.ShiftLeft, Key.ShiftRight));
        io.AddKeyEvent(ImGuiKey.ModAlt, Held(Key.AltLeft, Key.AltRight));
        foreach ((Key one, ImGuiKey gui) in Edits)
            if (one == key)
                io.AddKeyEvent(gui, down);
        if (down)
            Command(key);
    }

    // Creates the burn first if the player has not.
    private static void FlyNext(Vehicle craft, double share)
    {
        if (!Features.Transfer.CourseCorrector.BurnPlanned(craft) && Features.Planner.PlannerBurns.Next is { Ready: true })
        {
            Features.Planner.PlannerBurns.Create(craft);
            InputEvents.Apply();
        }
        Flight.FlyBurn(craft, share);
    }

    private static void Command(Key key)
    {
        Vehicle? craft = KSA.Program.ControlledVehicle;
        switch (key)
        {
            case Key.F1 when craft != null:
                FlyNext(craft, 0.99);
                break;
            case Key.F2 when craft != null:
                FlyNext(craft, 1.0);
                break;
            case Key.F3:
                Flight.To(craft, Universe.GetElapsedTime().Days + (ImGui.GetIO().KeyShift ? 10.0 : 1.0));
                break;
            case Key.F4:
                int at = Array.FindIndex(Scenarios.All, s => s.Name == _scenario);
                _scenario = Scenarios.All[(at + 1) % Scenarios.All.Length].Name;
                _stage.Play(_scenario);
                break;
            case Key.F5:
                Features.Ui.Console.PlannerMap.Open();
                break;
            case Key.F12:
                var image = new SoftwareImage(_stage.View.Width, _stage.View.Height);
                image.Draw(ImGui.GetDrawData(), MockHost.Space);
                string file = Path.GetFullPath($"afc-{_scenario}-{DateTime.Now:HHmmss}.png");
                image.Save(file);
                Console.WriteLine(file);
                break;
        }
    }

    #endregion
}
