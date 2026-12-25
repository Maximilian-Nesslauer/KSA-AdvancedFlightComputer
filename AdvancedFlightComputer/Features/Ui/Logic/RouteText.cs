using System;
using System.Collections.Generic;
using System.Linq;

namespace AdvancedFlightComputer.Features.Ui.Logic;

/// <summary>How a route ends: past the target, in a long ellipse, or in the lowest orbit.</summary>
internal enum RouteArrival { Flyby, Ellipse, Low }

/// <summary>The words of the FLYBYS view of TRANSFER, as pure rules so they can be tested.</summary>
internal static class RouteText
{
    public static readonly string[] Views = { "DIRECT", "FLYBYS" };
    public static readonly string[] ViewCards = { "One transfer burn, from the porkchop.", "Routes past other bodies. A list to read: AFC adds no burn for them." };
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
    public const string SolveTip = "Searches departure and flyby dates. Runs in the background.";
    public const string RefineTip = "Improves the selected route: free dates, and one burn on each leg in place of burns at the flybys. Runs in the background.";
    public const string CancelTip = "Stops the search.";
    public const string TimeCostTip = "The DV that one day less of flight is worth. 0 looks for the lowest DV.";
    public const string WindowTip = "Counts from now.";
    public const string LegTip = "The longest flight between two bodies.";
    public const string DvTip = "DV: departure from the current orbit at its periapsis, burns on the way, and arrival. Spheres of influence are points here, so expect corrections.";
    public const string Empty = "SOLVE lists routes here.";
    public const string None = "NO ROUTE IN THESE LIMITS";
    public const string Changed = "INPUTS CHANGED";
    public const string PlanOnly = "PLAN ONLY: NO BURN ADDED";
    public const string Departed = "DEPARTED";
    public const string AddFlyby = "ADD";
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

    public static string[] Row(IReadOnlyList<string> flybys, double departIn, double flight, double dvMs, bool refined)
        => new[] { Via(flybys) + (refined ? " *" : ""), When(departIn), Fmt.Time(flight), Fmt.DvWhole(dvMs) };

    /// <summary>A flyby in the list of a route. A burn under half a metre per second is no burn.</summary>
    public static string Flyby(double secondsFromNow, double altitudeM, double dvMs)
        => When(secondsFromNow) + "  ALT " + Fmt.Distance(altitudeM) + (dvMs >= 0.5 ? "  DV " + Fmt.DvWhole(dvMs) : "");

    public static string Burn(double secondsFromNow, double dvMs) => When(secondsFromNow) + "  DV " + Fmt.DvWhole(dvMs);

    public static string Arrive(double secondsFromNow, double dvMs, double speedMs, bool capture)
        => When(secondsFromNow) + (capture ? "  DV " + Fmt.DvWhole(dvMs) : "  SPEED " + Fmt.DvWhole(speedMs));

    public static string Running(bool refining, double share, IReadOnlyList<string> now, double bestMs)
    {
        string text = (refining ? "REFINING " : "SEARCHING ") + Math.Clamp(share * 100.0, 0.0, 100.0).ToString("F0", Fmt.Inv) + " %";
        if (double.IsFinite(bestMs))
            text += "  BEST " + Fmt.DvWhole(bestMs);
        return now.Count > 2 ? text + "  " + Via(now.Skip(1).Take(now.Count - 2).ToArray()) : text;
    }

    public static string Answer(double dvMs, double departIn) => Fmt.DvWhole(dvMs) + ", DEPART " + When(departIn);
}
