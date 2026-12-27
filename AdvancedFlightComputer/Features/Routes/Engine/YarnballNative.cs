using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace AdvancedFlightComputer.Routes.Engine;

/// <summary>
/// P/Invoke surface of the Yarnball library (third_party/yarnball, built by build/build-yarnball.ps1).
/// third_party/yarnball/capi/include/yarnball.h documents every struct and function, in SI units.
/// The structs mirror that header field for field, which build/NativeChecks verifies per platform.
/// Handles are ids that the library checks, so a wrong one is an error status and never a wild pointer.
/// </summary>
internal static unsafe class YarnballNative
{
    private const string Lib = "yarnball";

    internal const uint AbiVersion = 2;
    internal const int MaxRoute = 14;
    internal const int MaxBodies = 256;
    internal const int MaxCells = 4_000_000;

    [StructLayout(LayoutKind.Sequential)]
    internal struct YbVec3
    {
        public double X;
        public double Y;
        public double Z;
    }

    [StructLayout(LayoutKind.Sequential)]
    internal struct YbElements
    {
        public double SemiMajorAxis;
        public double Eccentricity;
        public double Inclination;
        public double Raan;
        public double ArgPeriapsis;
        public double MeanAnomaly;
        public double MeanMotion;
        public double RaanRate;
        public double ArgPeriapsisRate;
    }

    [StructLayout(LayoutKind.Sequential)]
    internal struct YbBody
    {
        public YbElements Orbit;
        public double Mu;
        public double Radius;
        public double SafeRadius;
        public double Soi;
    }

    [StructLayout(LayoutKind.Sequential)]
    internal struct YbProblem
    {
        public uint From;
        public uint To;
        public uint MaxFlybys;
        public uint Capture;
        public double LaunchStart;
        public double LaunchEnd;
        public double MaxTof;
        public double Step;
        public double TimeCost;
        public double Margin;
        public double ParkingRadius;
        public double ParkingE;
        public double CaptureRadius;
        public double CaptureE;
        public ulong MaxMemory;
        public double* ArrivalDv;
        public uint ArrivalSpeeds;
        public uint ArrivalTilts;
        public double ArrivalTopSpeed;
        public YbVec3 ArrivalPole;
        public double ArrivalVariety;
    }

    [StructLayout(LayoutKind.Sequential)]
    internal struct YbGrid
    {
        public uint From;
        public uint To;
        public uint NDep;
        public uint NTof;
        public double DepStart;
        public double DepEnd;
        public double TofMin;
        public double TofMax;
    }

    [StructLayout(LayoutKind.Sequential)]
    internal struct YbRoute
    {
        public uint Bodies;
        public uint Reserved;
        public double DepartureDv;
        public double FlybyDv;
        public double BurnDv;
        public double ArrivalDv;
        public double TotalDv;
        public double Score;
        public double VinfLaunch;
        public double VinfArrive;
        public double Depart;
        public double Arrive;
    }

    [StructLayout(LayoutKind.Sequential)]
    internal struct YbLeg
    {
        public uint BodyFrom;
        public uint BodyTo;
        public double Depart;
        public double Burn;
        public double Arrive;
        public YbVec3 Body1Position;
        public YbVec3 Body1Velocity;
        public YbVec3 Velocity1;
        public YbVec3 BurnPosition;
        public YbVec3 VelocityBefore;
        public YbVec3 VelocityAfter;
        public YbVec3 Body2Position;
        public YbVec3 Body2Velocity;
        public YbVec3 Velocity2;
        public double FlybyDv;
        public double FlybyRadius;
        public double FlybyTurn;
    }

    [StructLayout(LayoutKind.Sequential)]
    internal struct YbProgress
    {
        public double Share;
        public double BestScore;
        public ulong Branches;
        public ulong Pruned;
        public ulong Sequences;
        public ulong Arcs;
        public uint RouteLength;
        public fixed uint Route[MaxRoute];
        public uint Reserved;
    }

    [StructLayout(LayoutKind.Sequential)]
    internal struct YbRefinement
    {
        public ulong Generations;
        public ulong Evaluations;
        public ulong Rounds;
        public double SeedScore;
        public double BestScore;
    }

    [DllImport(Lib)]
    internal static extern uint yb_abi_version();

    [DllImport(Lib)]
    internal static extern nuint yb_last_error(byte* buffer, nuint capacity);

    [DllImport(Lib)]
    internal static extern nuint yb_live_handles();

    [DllImport(Lib)]
    internal static extern RouteStatus yb_free(ulong handle);

    [DllImport(Lib)]
    internal static extern RouteStatus yb_elements_from_state(double mu, in YbVec3 position, in YbVec3 velocity, out YbElements elements);

    [DllImport(Lib)]
    internal static extern RouteStatus yb_system_create(double mu, in YbVec3 pole, YbBody* bodies, nuint count, out ulong system);

    [DllImport(Lib)]
    internal static extern RouteStatus yb_system_solar(out ulong system);

    [DllImport(Lib)]
    internal static extern RouteStatus yb_system_state(YarnballHandle system, uint body, double time, out YbVec3 position, out YbVec3 velocity);

    [DllImport(Lib)]
    internal static extern RouteStatus yb_monitor_create(out ulong monitor);

    [DllImport(Lib)]
    internal static extern RouteStatus yb_monitor_cancel(YarnballHandle monitor);

    [DllImport(Lib)]
    internal static extern RouteStatus yb_monitor_read(YarnballHandle monitor, out YbProgress progress);

    [DllImport(Lib)]
    internal static extern RouteStatus yb_porkchop(YarnballHandle system, in YbGrid grid, YarnballHandle monitor, double* departure, double* arrival, nuint length);

    [DllImport(Lib)]
    internal static extern RouteStatus yb_search(YarnballHandle system, in YbProblem problem, uint* sequence, nuint count, YarnballHandle monitor, out ulong routes);

    [DllImport(Lib)]
    internal static extern RouteStatus yb_routes_count(YarnballHandle routes, out uint count);

    [DllImport(Lib)]
    internal static extern RouteStatus yb_routes_get(YarnballHandle routes, uint index, out YbRoute route, YbLeg* legs, nuint capacity);

    [DllImport(Lib)]
    internal static extern RouteStatus yb_route_compute(YarnballHandle system, in YbProblem problem, uint* bodies, double* dates, nuint count, out YbRoute route, YbLeg* legs, nuint capacity);

    [DllImport(Lib)]
    internal static extern RouteStatus yb_refiner_create(YarnballHandle system, in YbProblem problem, uint* bodies, double* dates, nuint count, ulong seed, out ulong refiner);

    [DllImport(Lib)]
    internal static extern RouteStatus yb_refiner_evolve(YarnballHandle refiner, uint generations, YarnballHandle monitor, out YbRefinement refinement);

    [DllImport(Lib)]
    internal static extern RouteStatus yb_refiner_best(YarnballHandle refiner, out YbRoute route, YbLeg* legs, nuint capacity);
}

/// <summary>Status codes of the library, the YB_ values of yarnball.h.</summary>
public enum RouteStatus
{
    Ok = 0,
    Cancelled = 1,
    NullPointer = -1,
    BadArgument = -2,
    BadHandle = -3,
    BufferTooSmall = -4,
    OutOfMemory = -5,
    NoSolution = -6,
    Busy = -7,
    Internal = -8,
}

/// <summary>Owns one object of the library. Closing it while a call runs lets that call end first.</summary>
internal sealed class YarnballHandle : SafeHandle
{
    /// <summary>The handle 0, which the library takes as no monitor.</summary>
    internal static readonly YarnballHandle None = new(0);

    internal YarnballHandle(ulong id) : base(0, ownsHandle: true) => SetHandle(unchecked((nint)id));

    public override bool IsInvalid => handle == 0;

    protected override bool ReleaseHandle() => YarnballNative.yb_free(unchecked((ulong)handle)) == RouteStatus.Ok;
}

internal static class NativeLibraries
{
    private static readonly Lock Gate = new();
    private static string? _failure;

#pragma warning disable CA2255
    [ModuleInitializer]
#pragma warning restore CA2255
    internal static void Init() => NativeLibrary.SetDllImportResolver(typeof(NativeLibraries).Assembly, Resolve);

    // From beside this assembly, like the solvers of the Conic assembly. A load that failed once is not tried again.
    private static IntPtr Resolve(string name, System.Reflection.Assembly assembly, DllImportSearchPath? search)
    {
        if (name != "yarnball")
            return IntPtr.Zero;
        string file = OperatingSystem.IsWindows() ? "yarnball.dll" : OperatingSystem.IsMacOS() ? "libyarnball.dylib" : "libyarnball.so";
        lock (Gate)
        {
            if (_failure != null)
                throw new DllNotFoundException(_failure);
            try
            {
                return NativeLibrary.Load(Path.Combine(Path.GetDirectoryName(assembly.Location) ?? ".", file));
            }
            catch (Exception e) when (e is DllNotFoundException or BadImageFormatException)
            {
                _failure = e.Message;
                throw new DllNotFoundException(e.Message, e);
            }
        }
    }
}
