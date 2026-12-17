#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System;
using System.Collections.Generic;
using System.Linq;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Features.Ui.Logic;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;

// The named landing sites of mods (LandingSiteRegistry) as a list beside PICK SITE: RETURN TO on each booster row of LAUNCH, LAND AT under the site row of LAND. A pick writes the same target that PICK SITE writes, so it is kept the same way.
public static partial class GuidanceWindow
{
    /// <summary>The RETURN TO list of the stage rooted at <paramref name="rootId"/>, measured from <paramref name="fromCcf"/> (body-fixed, m or any length). A site that another booster holds names that booster.</summary>
    internal static List<SiteChoice> StageSiteChoices(VehicleAutopilotState state, IParentBody parent, double3 fromCcf, uint rootId)
    {
        IReadOnlyList<LandingSite> sites = LandingSiteRegistry.On(parent);
        if (sites.Count == 0)
            return [];
        double3 lla = parent.GetLlaFromCcf(fromCcf);
        var points = StageTargetPoints(state).ToList();
        return LandingSiteRules.Order(sites, lla.X, lla.Y, parent.MeanRadius,
            site => LandingSiteRules.Owner(site, sites, points, rootId, parent.MeanRadius) is uint owner ? StageIdText(state, owner) : "");
    }

    /// <summary>The LAND AT list, measured from <paramref name="fromCcf"/>. With a known impact time and surface speed, each site carries the reach of the far-site rule of LAND.</summary>
    internal static List<SiteChoice> LandSiteChoices(IParentBody parent, double3 fromCcf, double impactS, double surfaceSpeedMs)
    {
        IReadOnlyList<LandingSite> sites = LandingSiteRegistry.On(parent);
        if (sites.Count == 0)
            return [];
        double3 lla = parent.GetLlaFromCcf(fromCcf);
        return LandingSiteRules.Order(sites, lla.X, lla.Y, parent.MeanRadius,
            inReach: m => LandingSiteRules.InReachOfFall(m, impactS, surfaceSpeedMs));
    }

    /// <summary>
    /// SET in the TARGETS window: makes the point the LAND AT site of <paramref name="vehicle"/>, as a pick from the LAND AT list does (RetargetVehicleSite).
    /// Returns empty when the site was set. Otherwise it says why not: the point is on a body the craft is not at, or a committed deorbit holds the site.
    /// </summary>
    internal static string SetLandSiteFromTargets(Vehicle vehicle, IParentBody body, double latDeg, double lonDeg)
    {
        if (vehicle == null)
            return "NO CRAFT";
        if (vehicle.Orbit?.Parent is not IParentBody parent || !ReferenceEquals(parent, body))
            return "CRAFT IS NOT AT " + body.Id.ToUpperInvariant();
        VehicleAutopilotState previous = _s;
        try
        {
            _s = VehicleAutopilotState.For(vehicle);
            if (DeorbitTargetLocked)
                return PageText.SiteLockedByDeorbit;
            RetargetVehicleSite(latDeg, lonDeg);
            return "";
        }
        finally
        {
            _s = previous;
        }
    }

    /// <summary>Whether the LAND AT site of <paramref name="vehicle"/> is this point, to mark the row the craft is set to.</summary>
    internal static bool LandSiteIs(Vehicle vehicle, double latDeg, double lonDeg)
        => vehicle != null && VehicleAutopilotState.TryGet(vehicle, out VehicleAutopilotState state)
           && Math.Abs(state.SiteLatDeg - latDeg) < 1e-7 && Math.Abs(LandingSiteFile.NormalizeLonDeg(state.SiteLonDeg - lonDeg)) < 1e-7;

    /// <summary>The point under <paramref name="vehicle"/> on its body, for HERE in the TARGETS window.</summary>
    internal static (double LatDeg, double LonDeg) CraftLatLon(Vehicle vehicle)
    {
        double3 lla = vehicle.Orbit.Parent.GetLlaFromCcf(CraftCcf(vehicle));
        return (lla.X, LandingSiteFile.NormalizeLonDeg(lla.Y));
    }

    internal static string StageIdText(VehicleAutopilotState state, uint rootId)
    {
        var list = state.ReturnableStages;
        int index = list.FindIndex(stage => stage.RootId == rootId);
        return index >= 0 ? ReturnableStageIdText(list, index) : PageText.AnotherBooster;
    }

    private static double3 CraftCcf(Vehicle vehicle)
        => vehicle.Orbit.StateVectors.PositionCci.Transform(vehicle.Orbit.Parent.GetCci2Ccf());

    // The launch site: the craft while it stands on it, and the start of the plan in flight.
    private static double3 LaunchOriginCcf(Vehicle vehicle)
        => _s.Running && _s.AscentPlan is { } plan && plan.StartCcf.LengthSquared() > 0.0 ? plan.StartCcf : CraftCcf(vehicle);

    /// <summary>
    /// RETURN TO under the name row of a booster: the towers that could catch it (TOWERS: the catch points of the body, nearest the launch site first, offered only
    /// to a booster whose own parts carry a catch fitting), then the named sites of the body by distance from the launch site.
    /// </summary>
    private static void DrawStageSiteRow(Vehicle vehicle, ReturnableStage stage)
    {
        IParentBody parent = vehicle.Orbit?.Parent;
        if (parent == null)
            return;
        bool canCatch = CatchPointRegistry.Count > 0 && CatchPointRegistry.StageHasFitting(vehicle.Parts.Find(stage.RootId));
        if (LandingSiteRegistry.On(parent).Count == 0 && !canCatch)
            return;
        _s.StageCatches.TryGetValue(stage.RootId, out StageCatch held);
        LandingSite on = stage.HasTarget && held == null ? LandingSiteRegistry.Holding(parent, stage.TargetLatDeg, stage.TargetLonDeg) : null;
        string preview = held != null ? PageText.CatchChoicePreview(held.Name) : on != null ? on.Name : stage.HasTarget ? PageText.SiteListPickedPoint : PageText.SiteListChoose;
        BeginKitRow(PageText.ReturnTo);
        bool rowHovered = ConsoleWidgets.RowHovered;
        bool open;
        using (CommsGate.Lock(_consoleVehicle, PageText.ReturnTo))
            open = ConsoleUi.BeginCombo($"AfcStageSites{stage.RootId}".AsSpan(), preview);
        if (!open && rowHovered)
            ConsoleUi.Card(PageText.ReturnTo, PageText.ReturnToTip);
        if (open)
        {
            double3 fromCcf = LaunchOriginCcf(vehicle);
            if (canCatch)
            {
                CatchTarget pickedCatch = DrawStageCatchChoices(vehicle, parent, fromCcf, stage.RootId, held);
                if (pickedCatch != null)
                    SetStageCatch(_s, stage.RootId, pickedCatch);
            }
            List<SiteChoice> choices = StageSiteChoices(_s, parent, fromCcf, stage.RootId);
            LandingSite picked = DrawSiteChoices(choices, on, $"AfcStageSite{stage.RootId}");
            if (picked != null)
                SetStageTarget(_s, stage.RootId, picked.LatDeg, picked.LonDeg, parent);
            ConsoleWidgets.EndComboControl();
        }
        ConsoleUi.EndRow();
    }

    /// <summary>The catch points a booster could be sent to: on this body, not on the craft itself, nearest the launch site first. A catch another booster aboard is sent to stands dim with its name.</summary>
    internal static List<(CatchTarget Target, double DistanceM, string TakenBy)> StageCatchChoices(VehicleAutopilotState state, Vehicle vehicle, IParentBody parent, double3 fromCcf, uint rootId)
    {
        var list = new List<(CatchTarget, double, string)>();
        foreach (CatchTarget target in CatchPointRegistry.InSession())
        {
            // The craft's own tower only when it stands on a launch clamp: it stays on the pad at lift-off (a stack built with its mount and tower).
            if (!ReferenceEquals(target.Body, parent) || ReferenceEquals(target.Vehicle, vehicle) && !CatchPointRegistry.OnLaunchClamp(target))
                continue;
            string takenBy = "";
            foreach (var held in state.StageCatches)
                if (held.Key != rootId && held.Value.Is(target) && state.ReturnableStages.Exists(stage => stage.RootId == held.Key))
                    takenBy = StageIdText(state, held.Key);
            list.Add((target, (target.PointCcf - fromCcf).Length(), takenBy));
        }
        list.Sort((a, b) => a.Item2.CompareTo(b.Item2));
        return list;
    }

    // TOWERS over the catches, each a line as a site's is.
    private static CatchTarget DrawStageCatchChoices(Vehicle vehicle, IParentBody parent, double3 fromCcf, uint rootId, StageCatch held)
    {
        var choices = StageCatchChoices(_s, vehicle, parent, fromCcf, rootId);
        if (choices.Count == 0)
            return null;
        ImGui.TextDisabled(PageText.TowersGroup);
        CatchTarget picked = null;
        foreach ((CatchTarget target, double distanceM, string takenBy) in choices)
        {
            bool taken = takenBy.Length > 0;
            string label = "  " + PageText.SiteChoice(target.Name.Replace("##", "#"), distanceM, takenBy, null)
                + FormattableString.Invariant($"##AfcStageCatch{rootId}.{target.Vehicle.Id}.{target.PartId}.{target.Spec.PointX},{target.Spec.PointY},{target.Spec.PointZ}");
            using (new ImGuiDisabledScope(taken))
            {
                if (ImGui.Selectable(label, held != null && held.Is(target)) && !taken)
                    picked = target;
            }
        }
        return picked;
    }

    /// <summary>LAND AT under the site row: the named sites of the body by distance from the craft, those in reach of a fall marked.</summary>
    private static void DrawLandSiteList(Vehicle vehicle, IParentBody parent, LandWay way)
    {
        if (LandingSiteRegistry.On(parent).Count == 0)
            return;
        LandingSite on = NoSitePicked(parent) ? null : LandingSiteRegistry.Holding(parent, _s.SiteLatDeg, _s.SiteLonDeg);
        BeginKitRow(PageText.LandAt);
        bool rowHovered = ConsoleWidgets.RowHovered;
        using (new ImGuiDisabledScope(DeorbitTargetLocked))
        {
            bool open;
            using (CommsGate.Lock(_consoleVehicle, PageText.LandAt))
                open = ConsoleUi.BeginCombo("AfcLandSites".AsSpan(), on != null ? on.Name : PageText.SiteListChoose);
            if (!open && rowHovered)
                ConsoleUi.Card(PageText.LandAt, DeorbitTargetLocked ? PageText.SiteLockedByDeorbit : PageText.LandAtTip);
            if (open)
            {
                bool falling = way == LandWay.FromHere && !vehicle.Situation.HasAnyContact();
                double impact = falling ? ImpactSeconds(vehicle, guidanceBound: true) : double.NaN;
                List<SiteChoice> choices = LandSiteChoices(parent, CraftCcf(vehicle), impact, vehicle.GetSurfaceSpeed());
                LandingSite picked = DrawSiteChoices(choices, on, "AfcLandSite");
                if (picked != null)
                    RetargetVehicleSite(picked.LatDeg, picked.LonDeg);
                ConsoleWidgets.EndComboControl();
            }
        }
        ConsoleUi.EndRow();
    }

    // A group name stands over its sites; a site that another booster holds stands dim with that booster's name.
    private static LandingSite DrawSiteChoices(List<SiteChoice> choices, LandingSite current, string idPrefix)
    {
        LandingSite picked = null;
        foreach (SiteChoice choice in choices)
        {
            if (choice.GroupStart)
                ImGui.TextDisabled(ConsoleUi.EscapeFormat(choice.Site.Group));
            bool taken = choice.TakenBy.Length > 0;
            string label = (choice.Site.Group.Length > 0 ? "  " : "") + PageText.SiteChoice(choice.Site.Name.Replace("##", "#"), choice.DistanceM, choice.TakenBy, choice.InReach)
                + "##" + idPrefix + choice.Site.Id;
            using (new ImGuiDisabledScope(taken))
            {
                if (ImGui.Selectable(label, ReferenceEquals(choice.Site, current)) && !taken)
                    picked = choice.Site;
            }
        }
        return picked;
    }
}
