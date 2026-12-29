using System;
using System.Collections.Generic;
using System.Linq;

namespace AdvancedFlightComputer.Features.Ui.Logic;

/// <summary>How a route ends: past the target, in a long ellipse, or in the lowest orbit.</summary>
internal enum RouteArrival { Flyby, Ellipse, Low }

/// <summary>How far a listed route is: as the search found it, being refined, or done.</summary>
internal enum RouteState { Found, Refining, Refined }

/// <summary>The words of the route search of the mission planner, as pure rules so they can be tested.</summary>
internal static class RouteText
{
    public static readonly string[] Arrivals = { "FLYBY", "ELLIPSE", "LOW ORBIT" };
    public static readonly string[] ArrivalCards =
    {
        "No arrival burn.",
        "Capture burn into an ellipse from the lowest safe periapsis to half of the sphere of influence.",
        "Capture burn into a circle at the lowest safe altitude.",
    };
    public static readonly string[] Orders = { "SEARCH", "FIXED" };
    public static readonly string[] OrderCards = { "Tries every order of bodies.", "Only the bodies picked below, in that order." };
    public static readonly string[] Heads = { "VIA", "DEPART", "FLIGHT", "DV" };

    public const string RefineVerb = "REFINE";
    public const string SolveTip = "Searches departure and flyby dates, then refines each route with deep-space burns. Runs in the background.";
    public const string RefineTip = "Improves every route not refined yet, the best first: free dates, and one burn on each leg in place of burns at the flybys. Runs in the background.";
    public const string CancelTip = "Stops the search.";
    public const string StopTip = "Stops the refinement. Routes refined so far stay.";
    public const string TimeCostTip = "The DV that one day less of flight is worth. 0 looks for the lowest DV.";
    public const string WindowTip = "Counts from now.";
    public const string LegTip = "The longest flight between two bodies.";
    public const string DvTip = "DV: departure from PARK ALT of E1, burns on the way, and arrival. A destination at another planet's moon counts as far as the moon, as an estimate. A start at a moon counts from its planet. Spheres of influence are points here, so expect corrections.";
    public const string Empty = "SOLVE lists routes here.";
    public const string None = "NO ROUTE IN THESE LIMITS";
    public const string Changed = "INPUTS CHANGED";
    public const string PlanOnly = "PLAN ONLY: NO BURN ADDED";
    public const string Departed = "PASSED";
    public const string LaunchVerb = "SET LAUNCH";
    public const string LaunchTip = "Sends this lift-off to LAUNCH: its time, INC, LAN and PARK ALT, and the target craft of a rendezvous. LAUNCH arms for that time. Replaces TARGET and THEN.";
    public const string DeparturePassed = "DEPARTURE PASSED. SET LAUNCH AGAIN OR CLEAR.";
    public const string NoWindow = "NO LAUNCH WINDOW FOR THIS PLAN. SET LAUNCH AGAIN OR CLEAR.";
    public const string LaunchTooLate = "LIFT-OFF MISSED. NEXT ONE IS AFTER THE DEPARTURE. SET LAUNCH AGAIN OR CLEAR.";
    public const string NoRoute = "SAME PLANET, OR NO CRAFT IN ORBIT AT THE START. USE SEQUENCE.";
    public const string Pick = "CLICK A ROUTE TO SHOW IT";
    /// <summary>An orbit this far off the departure direction costs more than the route says.</summary>
    public const double PlaneOffLimitDeg = 1.0;
    public const string PlaneOff = "ORBIT PLANE MISSES THE DEPARTURE DIRECTION. DV IS HIGHER THAN SHOWN.";
    public const string NoMore = "NONE";

    /// <summary>The bodies flown past, whole names while they fit in a column, else the first letters of each.</summary>
    public static string Via(IReadOnlyList<string> flybys, int room = 16)
    {
        if (flybys.Count == 0)
            return "DIRECT";
        string whole = string.Join(" ", flybys);
        return whole.Length <= room ? whole : string.Join("-", flybys.Select(name => name.Length <= 3 ? name : name[..3]));
    }

    public static string When(double secondsFromNow) => !double.IsFinite(secondsFromNow) ? "" : secondsFromNow < 0.0 ? Departed : "IN " + Fmt.Time(secondsFromNow);

    public static string[] Row(IReadOnlyList<string> flybys, double departIn, double flight, double dvMs, RouteState state)
        => new[] { Via(flybys) + (state switch { RouteState.Refined => " *", RouteState.Refining => " ...", _ => "" }), When(departIn), Fmt.Time(flight), Fmt.DvWhole(dvMs) };

    public static string After(double seconds) => "AFTER " + Fmt.Time(seconds);

    public static string Signed(double ms) => (ms >= 0.05 ? "+" : "") + Fmt.Dv(Math.Abs(ms) < 0.05 ? 0.0 : ms);

    public static string RefiningNow(int place, int count, double share, double bestMs)
        => string.Create(Fmt.Inv, $"REFINING {place} OF {count}  {Math.Clamp(share * 100.0, 0.0, 100.0):F0} %") + (double.IsFinite(bestMs) ? "  BEST " + Fmt.DvWhole(bestMs) : "");

    public static string Searching(double share, IReadOnlyList<string> now, double bestMs)
    {
        string text = "SEARCHING " + Math.Clamp(share * 100.0, 0.0, 100.0).ToString("F0", Fmt.Inv) + " %";
        if (double.IsFinite(bestMs))
            text += "  BEST " + Fmt.DvWhole(bestMs);
        return now.Count > 2 ? text + "  " + Via(now.Skip(1).Take(now.Count - 2).ToArray()) : text;
    }

    public static string Answer(double dvMs, double departIn) => Fmt.DvWhole(dvMs) + ", DEPART " + When(departIn);
}
