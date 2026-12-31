using System;
using System.Collections.Generic;
using System.Linq;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Planner;
using AdvancedFlightComputer.Features.Ui.Console.Pages;
using AdvancedFlightComputer.Features.Ui.Logic;
using AdvancedFlightComputer.Planner.Engine;

namespace AdvancedFlightComputer.Features.Ui.Console;

/// <summary>The rows of text at the four corners of the frame about the body.</summary>
internal sealed class FrameText
{
    public readonly List<(string Key, string Value)> TopLeft = new(), TopRight = new(), BottomLeft = new(), BottomRight = new();
}

/// <summary>What the map says about a stage. Which values stand where is decided only here.</summary>
internal static class PlannerReadouts
{
    private static string Km(double km) => PlannerText.Far(km);
    private static string Speed(double kmPerS) => PlannerText.SpeedKm(kmPerS);

    public static FrameText Of(PlanSystem system, MissionPlan plan, PlanSolution? s, int e, int leg, PlanScene scene)
    {
        var text = new FrameText();
        if (s == null)
            text.TopLeft.Add(("PLAN", plan.Last == 0 ? "NO DESTINATION" : PlannerSession.Running ? "SOLVING" : "NO SOLUTION"));
        else if (e >= 0)
            Event(text, system, s, e, scene);
        else if (leg >= 0)
            Leg(text, s, leg);
        else
            Plan(text, s);
        return text;
    }

    private static void Plan(FrameText text, PlanSolution s)
    {
        if (PlannerSession.Refining)
            text.TopLeft.Add(("PLAN", PlannerText.Refining));
        text.TopLeft.Add(("DEPARTURE", PlannerView.When(s.Stops[0].T)));
        text.TopLeft.Add(("END", PlannerView.When(s.Stops[^1].T)));
        text.TopRight.Add(("TOTAL DV", Fmt.DvWhole(s.Dv)));
        text.TopRight.Add(("TOTAL TIME", Fmt.Time((s.Stops[^1].T - s.Stops[0].T) * PlannerFrame.DayS)));
        if (PlannerView.LegBurns(s) is { Length: > 0 } burns)
            text.TopRight.Add((PlannerText.LegBurns, burns));
    }

    private static void Leg(FrameText text, PlanSolution s, int index)
    {
        PlanLeg leg = s.Legs[index];
        (double angle, double lowest) = leg.Sweep();
        if (leg.Lead.Count > 0)
            text.TopLeft.Add(("FROM", PlannerView.When(leg.Begins)));
        text.TopLeft.Add((leg.Lead.Count > 0 ? "TRANSFER BURN" : "DEPART", PlannerView.When(leg.Depart)));
        text.TopLeft.Add((s.Stops[index + 1].Direct ? "SOI BOUNDARY" : "ARRIVE", PlannerView.When(s.Span(index).To)));
        text.TopLeft.Add(("FLIGHT TIME", PlannerView.Time(s, index)));
        if (leg.Leaving is { } leaving)
            text.TopRight.Add(("V INF OUT", Speed(leaving.Length)));
        if (leg.Arriving is { } arriving)
            text.TopRight.Add(("V INF IN", Speed(arriving.Length)));
        text.BottomLeft.Add(("TRANSFER ANGLE", Fmt.Deg(angle)));
        if (leg.Trim is { } trim)
        {
            text.BottomLeft.Add(("CORRECTION", PlannerView.When(trim.T)));
            text.BottomLeft.Add(("CORRECTION DV", Fmt.DvWhole(trim.Dv)));
        }
        if (leg.Burn is { } burn)
        {
            text.BottomLeft.Add(("BURN", PlannerView.When(burn.T)));
            text.BottomLeft.Add(("BURN DV", Fmt.DvWhole(burn.Dv)));
        }
        double down = leg.Centre?.Radius ?? 0.0;
        text.BottomRight.Add(("PERIAPSIS", Km(lowest - down)));
        if (leg.Apoapsis() is var ap && ap < 1e10)
            text.BottomRight.Add(("APOAPSIS", Km(ap - down)));
        if (leg.ApoapsisAfter() is { } after && after < 1e10)
            text.BottomRight.Add(("AP AFTER BURN", Km(after - down)));
    }

    private static void Event(FrameText text, PlanSystem system, PlanSolution s, int index, PlanScene scene)
    {
        PlanEvent e = s.Plan.Events[index];
        PlanBody b = system[e.Body];
        PlanStop at = s.Stops[index];
        PlanLeg? into = index > 0 ? s.Legs[index - 1] : null, away = index < s.Plan.Last ? s.Legs[index] : null;
        text.TopLeft.Add((PlannerText.Page(2 * index + 1, PlannerView.NameOf(e)), PlannerView.KindOf(s.Plan, index)));
        text.TopLeft.Add((index == 0 ? "DEPARTURE" : "ARRIVAL", PlannerView.When(index == 0 && scene.Burn is { } first ? first.T : at.T)));
        if (index > 0 && (scene.Burn?.T ?? at.DepartAt) is { } leaves)
            text.TopLeft.Add(("DEPARTURE", PlannerView.When(leaves)));
        text.TopLeft.Add(("STATUS", PlanStatus.Of(system, s, index, PlannerSession.Launch, PlannerSession.Breaches).Text));

        if (into?.Arriving is { } arriving)
            text.TopRight.Add((b.Craft ? "REL SPEED IN" : "V INF IN", Speed(arriving.Length)));
        // That of the real burn, as at the asymptote. The plan has the speed at the edge of the sphere.
        if (((scene.Burn != null ? scene.Passes.Find(p => !p.Inbound)?.Speed : null) ?? away?.Leaving) is { } leaving)
        {
            text.TopRight.Add((b.Craft ? "REL SPEED OUT" : "V INF OUT", Speed(leaving.Length)));
            if (index == 0 && !b.Craft)
                text.TopRight.Add(("C3", V3.Dot(leaving, leaving).ToString("F2", Fmt.Inv) + " km2/s2"));
        }
        PlanPass? pass = scene.Passes.Count > 0 ? scene.Passes[0] : null;
        if (pass != null)
        {
            (double ra, double dec) = pass.Asymptote;
            text.TopRight.Add(("ASYMPTOTE RA", Fmt.Deg(ra)));
            text.TopRight.Add(("ASYMPTOTE DEC", Fmt.Deg(dec)));
            if (b.Sphere > pass.PeRadius)
                text.TopRight.Add((pass.Inbound ? "SOI ENTRY" : "SOI EXIT", PlannerView.When((pass.Inbound ? at.T : scene.Burn?.T ?? at.T) + (pass.Inbound ? -1.0 : 1.0) * pass.DaysTo(b.Sphere))));
        }

        text.BottomLeft.Add(("DV", Fmt.DvWhole(at.Dv)));
        if (at.ArriveDv is { } arriveDv && at.DepartDv is { } departDv)
        {
            text.BottomLeft.Add(("ARRIVAL DV", Fmt.DvWhole(arriveDv)));
            text.BottomLeft.Add(("DEPARTURE DV", Fmt.DvWhole(departDv)));
        }
        if (at.TurnDeg > 0.0 && e.Then == Outcome.PassOn)
            text.BottomLeft.Add(("TURN", Fmt.Deg(at.TurnDeg)));
        if (at.Land is { } land)
        {
            if (land.Orbit is { } o)
            {
                text.BottomLeft.Add(("DEORBIT BURN", PlannerView.When(o.DeorbitAt)));
                text.BottomLeft.Add(("SITE PASS", PlannerView.When(o.PassAt)));
            }
            else if (land.EntrySpeed > 0.0)
                text.BottomLeft.Add(("ENTRY SPEED", Speed(land.EntrySpeed)));
            if (land.Site is { } site)
            {
                text.BottomLeft.Add(("FPA", Fmt.Deg(-site.Fpa)));
                text.BottomLeft.Add(("SOLAR TIME", PlannerText.Hour(site.Lst)));
                text.BottomLeft.Add(("SUN ELEVATION", Fmt.Deg(site.SunEl)));
            }
        }
        if (index == 0 && e.FromSite && PlannerSession.Launch?.Best is { } lift)
        {
            text.BottomLeft.Add(("LIFT-OFF", PlannerView.When(lift.T)));
            text.BottomLeft.Add(("AZIMUTH", Fmt.Deg(lift.AzimuthDeg)));
            text.BottomLeft.Add(("LAN", Fmt.Deg(lift.LanDeg)));
        }
        if (pass == null)
            return;
        text.BottomRight.Add(("PE ALT", Fmt.Km(pass.PeRadius - b.Radius)));
        text.BottomRight.Add(("INC", Fmt.Deg(pass.IncDeg)));
        text.BottomRight.Add(("B", Fmt.Km(pass.Miss)));
        text.BottomRight.Add(("B.T", Fmt.Km(pass.BT)));
        text.BottomRight.Add(("B.R", Fmt.Km(pass.BR)));
        text.BottomRight.Add(("B ANGLE", Fmt.Deg(pass.BAngle)));
    }

    /// <summary>The lines under a burn or a periapsis in the picture of an event.</summary>
    public static string[] Mark(PlanSystem system, PlanSolution s, int index, PlanScene scene, SceneMark mark)
    {
        PlanEvent e = s.Plan.Events[index];
        PlanStop at = s.Stops[index];
        PlanBody b = system[e.Body];
        var lines = new List<string>();
        (double lat, double lon) = PlanPass.Ground(mark.At, mark.Ground ?? scene.Spin);
        if (mark.Ink == SceneInk.Site)
        {
            lines.Add(Place(lat, lon));
            return lines.ToArray();
        }
        if (mark.Ink == SceneInk.Target)
            return Array.Empty<string>();
        // The burn of the craft itself, and not the one of the plan.
        if (mark.Burn is { } real)
        {
            // The scene has the spin of the arrival, and a stay turns the ground on under the burn after it.
            (lat, lon) = PlanPass.Ground(mark.At, b.Spin(real.T));
            return Leaving(real).Concat(new[] { "ALT " + Fmt.Km(mark.At.Length - b.Radius) + "  " + Speed((real.V + real.Change).Length), Place(lat, lon) }).ToArray();
        }
        bool capture = mark.Label.StartsWith("CAPTURE", StringComparison.Ordinal);
        double? dv = mark.Label.StartsWith("PLANE", StringComparison.Ordinal) ? at.Meet?.PlaneDv
            : at.Land != null ? at.Land.CaptureDv
            : at.Meet != null ? at.Meet.CaptureDv
            : capture ? at.CaptureDv ?? at.ArriveDv ?? at.Dv : at.Dv;
        double when = at.Land?.Orbit?.CaptureAt ?? at.T;
        if (dv is { } cost && cost >= 1.0)
            lines.Add("DV " + Fmt.DvWhole(cost));
        if (!mark.Label.StartsWith("PLANE", StringComparison.Ordinal))
            lines.Add(PlannerView.When(when));
        PlanPass? pass = scene.Passes.FirstOrDefault(p => (p.ToPeriapsis * p.PeRadius - mark.At).Length < 1e-3 * p.PeRadius);
        lines.Add("ALT " + Fmt.Km(mark.At.Length - b.Radius) + (pass != null ? "  " + Speed(pass.PeSpeed) : ""));
        lines.Add(Place(lat, lon));
        return lines.ToArray();
    }

    /// <summary>The lines under the burn that leaves a stop, as the craft makes it.</summary>
    public static string[] Leaving(CraftBurn burn) => new[] { "DV " + Fmt.DvWhole(burn.Dv), PlannerView.When(burn.T) };

    /// <summary>The lines under the craft: how far it is on the plan it flies, when that is the one shown.</summary>
    public static string[] Craft(KSA.Vehicle craft, PlanSolution? s)
    {
        if (s == null || PlannerBurns.Shown(craft) != PlanShown.Flown || PlannerBurns.Held(craft.Id) is not { } flight)
            return Array.Empty<string>();
        if (CraftSpot.Progress(s, flight.Leg, PlannerFrame.Now) is { } share)
            return new[] { PlannerText.OnLeg(flight.Leg + 1, s.Legs.Count, share) };
        return PlannerBurns.Next is { Ready: true } burn ? new[] { PlannerText.BurnName(burn.Kind.ToString(), burn.Target, "") + " " + PlannerView.When(burn.T) } : Array.Empty<string>();
    }

    /// <summary>The lines under a burn on a leg.</summary>
    public static string[] Burn(PlanLeg leg, PlanBurn burn)
        => new[] { "DV " + Fmt.DvWhole(burn.Dv), PlannerView.When(burn.T), Km(burn.Position.Length) + " FROM " + (leg.Centre?.Name ?? PlannerSession.System?.Star ?? "STAR").ToUpperInvariant() };

    /// <summary>The lines under an event on the map of the whole plan.</summary>
    public static string[] Stop(PlanSolution s, int index)
    {
        PlanEvent e = s.Plan.Events[index];
        PlanStop at = s.Stops[index];
        var lines = new List<string> { PlannerView.KindOf(s.Plan, index), PlannerView.When(at.T) };
        if (at.Dv >= 1.0)
            lines.Add("DV " + Fmt.DvWhole(at.Dv));
        if (index > 0 && s.Legs[index - 1].Arriving is { } into)
            lines.Add("V INF IN " + Speed(into.Length));
        if (index < s.Plan.Last && s.Legs[index].Leaving is { } away)
            lines.Add("V INF OUT " + Speed(away.Length));
        return lines.ToArray();
    }

    public static string Place(double lat, double lon)
        => string.Create(Fmt.Inv, $"{Math.Abs(lat):F1} {(lat < 0.0 ? "S" : "N")}  {Math.Abs(lon):F1} {(lon < 0.0 ? "W" : "E")}");
}
