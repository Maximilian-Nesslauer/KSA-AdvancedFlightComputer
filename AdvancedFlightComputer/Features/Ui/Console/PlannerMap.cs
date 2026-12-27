using System;
using System.Reflection;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Planner;
using AdvancedFlightComputer.Features.Ui.Console.Pages;
using AdvancedFlightComputer.Planner.Engine;
using Brutal.Numerics;
using HarmonyLib;
using KSA;

namespace AdvancedFlightComputer.Features.Ui.Console;

/// <summary>
/// The mission planner over the map of the game, in place of the AFC window and of the stock UI. It owns the switch and the camera: <see cref="PlannerMapOverlay"/> draws the plan and AfcConsole the two
/// windows. Leaving puts back the camera mode, what the map followed and the stock UI.
/// </summary>
internal static class PlannerMap
{
    private const long MoveMs = 900;
    /// <summary>The share of half the screen height that a stage fills, and of the free width beside the window.</summary>
    private const double FillHeight = 0.66, FillWidth = 0.9;

    /// <summary>What the map looks at.</summary>
    /// <param name="Name">Changes when the camera has to move.</param>
    /// <param name="Eye">From the body toward the camera, in the ecliptic frame.</param>
    /// <param name="Reach">How far from the body the picture goes, m.</param>
    internal sealed record View(string Name, IFollowable Body, double3 Eye, double Reach);

    private readonly record struct Pose(double Azimuth, double Elevation, double Scope);

    private static CameraMode _modeBefore;
    private static IFollowable? _followedBefore;
    private static Pose _poseBefore;
    private static double3 _offsetBefore, _placeBefore;

    private static string _view = "";
    private static Pose _from, _to, _set;
    private static double3 _offset;
    private static long _start;
    private static bool _moving;

    public static bool Active { get; private set; }

    /// <summary>Whether the stock UI can be hidden. Without its patch the planner still opens, under the stock UI.</summary>
    public static bool HidesStock { get; private set; }

    public static void Open()
    {
        if (Active || Program.IsEditorOpen || Program.ControlledVehicle == null || Program.MainViewport is not { } viewport)
            return;
        MapController map = viewport.MapController;
        _modeBefore = viewport.Mode;
        _followedBefore = viewport.MapCamera.Following;
        _poseBefore = Read(map);
        _offsetBefore = map.PositionOffsetFollowing;
        _placeBefore = map.LastPositionCce;
        viewport.SetCameraMode(CameraMode.Map);
        _view = "";
        _moving = false;
        PlannerView.Active = true;
        Active = true;
    }

    /// <param name="keepCamera">The player or the game has already changed the camera, so it stays as it is.</param>
    public static void Close(bool keepCamera = false)
    {
        if (!Active)
            return;
        Active = false;
        _moving = false;
        ConsoleUi.ShapeChanged = true;
        if (MainViewport() is not { } viewport)
            return;
        MapController map = viewport.MapController;
        if (!keepCamera && viewport.Mode == CameraMode.Map && _modeBefore != CameraMode.Map)
            viewport.SetCameraMode(_modeBefore);
        if (_followedBefore is { } followed && followed is not Vehicle { IsDisposed: true })
        {
            if (viewport.MapCamera.Following != followed)
                viewport.MapCamera.SetFollow(followed, tidalLocking: false, changeControl: false, alert: false);
            // Without this the controller would take its default view of the body.
            map.LastFollowing = followed;
            map.LastPositionCce = _placeBefore;
            map.PositionOffsetFollowing = _offsetBefore;
            Write(map, _poseBefore);
        }
        else if (viewport.Mode != CameraMode.Map)
        {
            // Nobody had opened the map yet, so the game sets it up on its first use.
            viewport.MapCamera.Unfollow(changeControl: false);
            map.LastFollowing = null;
        }
        _followedBefore = null;
    }

    /// <summary>Whether it still holds this frame. The map key, the menu of the game, the editor and a lost craft end it.</summary>
    public static bool Check()
    {
        if (!Active)
            return false;
        if (Program.MainViewport is not { } viewport || viewport.Mode != CameraMode.Map)
            Close(keepCamera: true);
        else if (EscMenu.Open)
        {
            // The key leaves the planner and not also the flight.
            EscMenu.Open = false;
            Close();
        }
        else if (Program.IsEditorOpen || Program.ControlledVehicle == null || !PlannerView.Active)
            Close();
        return Active;
    }

    public static void Reset()
    {
        Close();
        _followedBefore = null;
        _view = "";
    }

    /// <summary>Moves the camera when the view changes. A drag or a zoom of the player ends the move.</summary>
    public static void Look(IGameViewport viewport, View view, float sideWidth)
    {
        MapController map = viewport.MapController;
        Camera camera = viewport.MapCamera;
        if (view.Name != _view)
        {
            _view = view.Name;
            MapController.ViewAngles angles = MapController.AnglesFacing(double3.Normalize(-view.Eye));
            // Half the screen is this high at a distance of 1.
            double3 ahead = camera.GetForwardEcl() + camera.GetUpEcl();
            float4 clip = camera.EgoToClip(ahead);
            double tall = Math.Abs(clip.Y / clip.W);
            double across = FillWidth * Math.Max(0.2, 1.0 - 2.0 * sideWidth / viewport.Width) * viewport.Width / viewport.Height;
            double scope = Math.Max(view.Reach * (tall > 1e-3 && double.IsFinite(tall) ? tall : 1.0) / Math.Min(FillHeight, across), 1.3 * view.Body.MeanRadius);
            _from = Read(map);
            _to = new Pose(_from.Azimuth + PlanMath.Wrap(angles.Azimuth - _from.Azimuth, 2.0 * Math.PI), angles.Elevation, scope);
            _offset = map.PositionOffsetFollowing;
            if (camera.Following != view.Body || map.LastFollowing != view.Body)
            {
                // SetFollow jumps to the body, and this frame is still to be drawn from where the camera was.
                double3 was = camera.PositionEcl;
                camera.SetFollow(view.Body, tidalLocking: false, changeControl: false, alert: false);
                camera.PositionEcl = was;
                // The controller flies the way between the two bodies itself.
                map.AnimateFocusChange = true;
                _from = _from with { Scope = scope };
                _offset = double3.Zero;
            }
            _set = _from;
            Write(map, _from);
            _start = Environment.TickCount64;
            _moving = true;
        }
        if (!_moving)
            return;
        if (map.RotateMouseDragging || map.TranslateMouseDragging || Math.Abs(map.Scope - _set.Scope) > 1e-9 * _set.Scope)
        {
            _moving = false;
            return;
        }
        double t = Math.Clamp((Environment.TickCount64 - _start) / (double)MoveMs, 0.0, 1.0), k = t * t * (3.0 - 2.0 * t);
        _set = new Pose(_from.Azimuth + (_to.Azimuth - _from.Azimuth) * k, _from.Elevation + (_to.Elevation - _from.Elevation) * k, _from.Scope * Math.Pow(_to.Scope / _from.Scope, k));
        Write(map, _set);
        if (_offset.LengthSquared() > 0.0)
            map.PositionOffsetFollowing = _offset * (1.0 - k);
        _moving = t < 1.0;
    }

    // The game has no main viewport left when it unloads the mods, and its property throws then.
    private static IGameViewport? MainViewport()
    {
        try
        {
            return Program.MainViewport;
        }
        catch (InvalidOperationException)
        {
            return null;
        }
    }

    private static Pose Read(MapController map) => new(map.OrbitView.Azimuth, map.OrbitView.Elevation, Math.Max(map.Scope, 1.0));

    private static void Write(MapController map, Pose pose)
    {
        map.OrbitView.Azimuth = pose.Azimuth;
        map.OrbitView.Elevation = pose.Elevation;
        map.Scope = pose.Scope;
    }

    #region Stock UI

    // Program.DrawUI off would also end the hook that AFC draws from, so the stock parts are skipped one by one: the main UI pass, the orbit lines and the map grid. The game skips the same three with its UI off.
    // With its UI off it also collects no orbit lines. Here it still does, so the skipped pass has to empty their buffers as the real one does: they grow without limit otherwise, until the device memory is gone.
    public static void ApplyPatches(Harmony harmony)
    {
        const BindingFlags Any = BindingFlags.Instance | BindingFlags.Static | BindingFlags.Public | BindingFlags.NonPublic;
        MethodInfo ui = typeof(Program).GetMethod("OnDrawUiThreadSafe", Any) ?? throw new MissingMethodException("Program.OnDrawUiThreadSafe");
        MethodInfo lines = typeof(OrbitLinePass).GetMethod("Run", Any) ?? throw new MissingMethodException("OrbitLinePass.Run");
        MethodInfo grid = typeof(Program).GetMethod("ShowMapGridFlag", Any) ?? throw new MissingMethodException("Program.ShowMapGridFlag");
        harmony.Patch(ui, prefix: new HarmonyMethod(typeof(PlannerMap), nameof(SkipPrefix)));
        harmony.Patch(lines, prefix: new HarmonyMethod(typeof(PlannerMap), nameof(LinesPrefix)));
        harmony.Patch(grid, postfix: new HarmonyMethod(typeof(PlannerMap), nameof(NoGridPostfix)));
        HidesStock = true;
    }

    private static bool SkipPrefix() => !Active;

    private static bool LinesPrefix(IViewport viewport, int frameIndex)
    {
        if (!Active)
            return true;
        OrbitLinePass.PositionDataVector[viewport.ShaderSlot][frameIndex].Clear();
        OrbitLinePass.ColorDataVector[viewport.ShaderSlot][frameIndex].Clear();
        return false;
    }

    private static void NoGridPostfix(ref bool __result) => __result &= !Active;

    #endregion
}
