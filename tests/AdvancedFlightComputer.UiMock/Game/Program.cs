using AdvancedFlightComputer.Planner.Engine;
using Brutal.Numerics;

// Stand-ins for the clock, the viewport and the map camera of KSA. The camera is one of its own: how a drag feels, the field of view and the order of the angles are not those of the game.
namespace KSA;

public static class Universe
{
    /// <summary>Game time, s. A scenario sets it.</summary>
    internal static double Clock;
    public static CelestialSystem? CurrentSystem { get; internal set; }

    public static double GetElapsedSeconds() => Clock;
    public static UniverseTime GetElapsedTime() => new(Clock);
    public static double GetSimulationSpeed() => Speed;
    internal static double Speed = 1.0;
}

public static class Program
{
    public static Vehicle? ControlledVehicle { get; internal set; }
    public static IGameViewport? MainViewport { get; internal set; }
    public static bool IsEditorOpen => false;
}

public static class EscMenu
{
    public static bool Open;
}

public enum CameraMode { Orbit, Map }

public interface IGameViewport
{
    CameraMode Mode { get; }
    float2 Position { get; }
    int Width { get; }
    int Height { get; }
    MapController MapController { get; }
    Camera MapCamera { get; }
    Camera GetCamera();
    void SetCameraMode(CameraMode mode);
    void SetPosition(float2 at);
}

/// <summary>Turns about what the map follows.</summary>
public sealed class MapController
{
    public struct ViewAngles
    {
        public double Azimuth, Elevation;
    }

    public ViewAngles OrbitView;
    /// <summary>The distance from what it follows, m.</summary>
    public double Scope = 1e12;
    public double3 PositionOffsetFollowing, LastPositionCce;
    public IFollowable? LastFollowing;
    public bool AnimateFocusChange, RotateMouseDragging, TranslateMouseDragging;

    public static ViewAngles AnglesFacing(double3 ahead) => new() { Azimuth = Math.Atan2(ahead.Y, ahead.X), Elevation = Math.Asin(Math.Clamp(ahead.Z, -1.0, 1.0)) };
}

/// <summary>A pinhole in the ecliptic frame, m.</summary>
public sealed class Camera
{
    private static readonly double Cot = 1.0 / Math.Tan(0.5 * 50.0 * PlanMath.Deg);

    private double3 _ahead = new(0.0, 0.0, -1.0), _right = double3.UnitX, _up = double3.UnitY;
    private double _width = 1.0, _height = 1.0;

    public IFollowable? Following { get; private set; }
    public double3 PositionEcl;

    public void SetFollow(IFollowable what, bool tidalLocking, bool changeControl, bool alert) => Following = what;
    public void Unfollow(bool changeControl) => Following = null;

    /// <summary>Puts the camera where the controller has it. Called before the frame draws.</summary>
    internal void Place(MapController map, int width, int height)
    {
        (_width, _height) = (width, height);
        (double az, double el) = (map.OrbitView.Azimuth, map.OrbitView.Elevation);
        _ahead = new double3(Math.Cos(el) * Math.Cos(az), Math.Cos(el) * Math.Sin(az), Math.Sin(el));
        _right = new double3(Math.Sin(az), -Math.Cos(az), 0.0);
        _up = double3.Cross(_right, _ahead);
        PositionEcl = (Following?.GetPositionEcl() ?? default) + map.PositionOffsetFollowing - _ahead * map.Scope;
    }

    public double3 GetForwardEcl() => _ahead;
    public double3 GetUpEcl() => _up;
    internal double3 GetRightEcl() => _right;

    /// <summary>From the camera, along the axes of the ecliptic.</summary>
    public double3 EclToEgo(double3 at) => at - PositionEcl;

    public float4 EgoToClip(double3 ego) => new((float)(double3.Dot(ego, _right) * Cot * _height / _width), (float)(double3.Dot(ego, _up) * Cot), 0f, (float)double3.Dot(ego, _ahead));

    /// <summary>Pixels from the corner of the viewport.</summary>
    public float2 EclToScreen(double3 at, bool clamp)
    {
        double3 ego = EclToEgo(at);
        double k = 0.5 * _height * Cot / double3.Dot(ego, _ahead);
        return new float2((float)(0.5 * _width + k * double3.Dot(ego, _right)), (float)(0.5 * _height - k * double3.Dot(ego, _up)));
    }

    public (double3 Origin, double3 Direction) ScreenToEgoRay(float2 at)
        => (default, double3.Normalize(_ahead * (0.5 * _height * Cot) + _right * (at.X - 0.5 * _width) + _up * (0.5 * _height - at.Y)));
}
