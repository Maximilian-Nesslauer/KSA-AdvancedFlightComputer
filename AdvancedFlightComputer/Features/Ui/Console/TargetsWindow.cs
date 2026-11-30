#nullable disable

using System;
using System.Collections.Generic;
using System.Linq;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Guidance;
using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Features.Ui.Logic;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;

namespace AdvancedFlightComputer.Features.Ui.Console;

/// <summary>
/// AFC menu > TARGETS: an overview of the targets on each body, one heading per body that has any.
///  - PADS: the named sites the game's mods declare in AfcLandingSites.toml (built in, read-only).
///  - CATCHES: every vehicle of the session that carries a catch point a mod declares in AfcCatchPoints.toml.
///  - CUSTOM: the player's own targets, added here and saved at once to afc-custom-targets.toml in the AFC mod folder.
/// SET on any row makes that point the LAND AT site of the controlled craft, as a pick on the LAND page does. Custom
/// targets also join the LAND AT and RETURN TO site lists, so a booster can return to one.
/// </summary>
internal static class TargetsWindow
{
    private const string WindowId = "AFC TARGETS###AfcTargets";
    private const int NameCapacity = 64;

    internal static bool Shown;

    // The add row of each body has its own inputs, as several bodies can be open at once. NaN is a value not yet given.
    private sealed class AddRow
    {
        internal readonly ImInputString Name = new(NameCapacity, "");
        internal double Lat = double.NaN;
        internal double Lon = double.NaN;
    }

    private static readonly Dictionary<string, AddRow> _addRows = new(StringComparer.Ordinal);
    private static string _status = "";
    private static string _statusBody = "";

    internal static void Register() => AfcMenu.Register(20, "targets", DrawMenu);

    private static void DrawMenu()
    {
        bool shown = Shown;
        if (ImGui.MenuItem("TARGETS", "", ref shown, AfcConsole.Enabled && !Program.IsEditorOpen))
            Shown = shown;
        ImGui.TextDisabled("Pads, catches and your own targets.");
    }

    /// <summary>Called once per frame in flight, after the console.</summary>
    internal static void Draw()
    {
        if (!Shown)
            return;
        CelestialSystem system = Universe.CurrentSystem;
        if (system == null)
            return;
        Vehicle craft = Program.ControlledVehicle;
        IParentBody craftBody = craft?.Orbit?.Parent as IParentBody;

        float font = ImGui.GetFontSize();
        ImGui.SetNextWindowSize(new float2(font * 30f, font * 26f), ImGuiCond.FirstUseEver);
        bool open = true;
        bool drawn = ImGui.Begin(WindowId, ref open, ImGuiWindowFlags.None);
        try
        {
            if (!open)
            {
                Shown = false;
                return;
            }
            if (!drawn)
                return;
            List<CatchTarget> catches = CatchPointRegistry.InSession();
            List<IParentBody> bodies = Bodies(system, craftBody, catches);
            if (bodies.Count == 0)
            {
                ImGui.TextDisabled("No body has targets yet.");
                return;
            }
            foreach (IParentBody body in bodies)
                DrawBody(body, craft, craftBody, catches);
        }
        finally
        {
            ImGui.End();
        }
    }

    // The craft's body first, then every other body that has a pad, a catch or a custom target, by name.
    private static List<IParentBody> Bodies(CelestialSystem system, IParentBody craftBody, List<CatchTarget> catches)
    {
        var bodies = new List<IParentBody>();
        var seen = new HashSet<string>(StringComparer.Ordinal);
        void Add(IParentBody body)
        {
            if (body != null && seen.Add(body.Id))
                bodies.Add(body);
        }
        var others = new List<IParentBody>();
        foreach (LandingSite site in LandingSiteRegistry.All)
            if (system.Get(site.Body) is IParentBody body && LandingSiteRegistry.On(body).Count > 0)
                others.Add(body);
        foreach (CatchTarget target in catches)
            others.Add(target.Body);
        Add(craftBody);
        foreach (IParentBody body in others.OrderBy(b => b.Id, StringComparer.OrdinalIgnoreCase))
            Add(body);
        return bodies;
    }

    private static void DrawBody(IParentBody body, Vehicle craft, IParentBody craftBody, List<CatchTarget> catches)
    {
        bool here = ReferenceEquals(body, craftBody);
        string title = body.Id.ToUpperInvariant() + (here ? "  (CRAFT IS HERE)" : "");
        if (!ImGui.CollapsingHeader(title + "###AfcTargetsBody" + body.Id, here ? ImGuiTreeNodeFlags.DefaultOpen : ImGuiTreeNodeFlags.None))
            return;
        ImGui.PushID("AfcTargets" + body.Id);
        try
        {
            (double fromLat, double fromLon) = here && craft != null ? GuidanceWindow.CraftLatLon(craft) : (double.NaN, double.NaN);
            IReadOnlyList<LandingSite> sites = LandingSiteRegistry.On(body);
            List<LandingSite> pads = sites.Where(s => !LandingSiteRegistry.IsCustom(s)).ToList();
            List<LandingSite> custom = sites.Where(LandingSiteRegistry.IsCustom).ToList();
            List<CatchTarget> bodyCatches = catches.Where(c => ReferenceEquals(c.Body, body)).ToList();

            if (ImGui.TreeNodeEx($"PADS ({pads.Count})###pads", ImGuiTreeNodeFlags.DefaultOpen))
            {
                if (pads.Count == 0)
                    ImGui.TextDisabled("No mod declares a pad here.");
                string group = null;
                foreach (LandingSite pad in pads.OrderBy(p => p.Group, StringComparer.OrdinalIgnoreCase).ThenBy(p => p.Name, StringComparer.OrdinalIgnoreCase))
                {
                    if (pad.Group.Length > 0 && pad.Group != group)
                        ImGui.TextDisabled(ConsoleUi.EscapeFormat(pad.Group));
                    group = pad.Group;
                    DrawRow(pad.Id, pad.Name, "", pad.LatDeg, pad.LonDeg, body, craft, here, fromLat, fromLon, null);
                }
                ImGui.TreePop();
            }

            if (ImGui.TreeNodeEx($"CATCHES ({bodyCatches.Count})###catches", ImGuiTreeNodeFlags.DefaultOpen))
            {
                if (bodyCatches.Count == 0 && CatchPointRegistry.Count == 0)
                    ImGui.TextDisabled("No mod declares a catch point.");
                else if (bodyCatches.Count == 0)
                    ImGui.TextDisabled("No vehicle here has a catch point.");
                foreach (CatchTarget target in bodyCatches)
                {
                    string detail = double.IsFinite(target.Spec.HeightMinM)
                        ? FormattableString.Invariant($"{target.Vehicle.Id}, catch {target.Spec.HeightMinM:F0}-{target.Spec.HeightMaxM:F0} m up")
                        : target.Vehicle.Id;
                    DrawRow($"catch{target.Vehicle.Id}.{target.PartId}.{target.Spec.PointX},{target.Spec.PointY},{target.Spec.PointZ}", target.Name, detail,
                        target.LatDeg, target.LonDeg, body, craft, here, fromLat, fromLon, null, target);
                }
                ImGui.TreePop();
            }

            if (ImGui.TreeNodeEx($"CUSTOM ({custom.Count})###custom", ImGuiTreeNodeFlags.DefaultOpen))
            {
                foreach (LandingSite site in custom)
                    DrawRow(site.Id, site.Name, "", site.LatDeg, site.LonDeg, body, craft, here, fromLat, fromLon, site);
                DrawAdd(body, craft, here);
                ImGui.TreePop();
            }

            if (_status.Length > 0 && _statusBody == body.Id)
                ImGui.TextDisabled(ConsoleUi.EscapeFormat(_status));
        }
        finally
        {
            ImGui.PopID();
        }
    }

    // One target: SET (and DELETE for a custom one), its name, and where it is. The row the craft lands at is marked. SET on a catch aims the landing at the catch point (GuidanceWindow.SetCatchFromTargets).
    private static void DrawRow(string id, string name, string detail, double latDeg, double lonDeg, IParentBody body, Vehicle craft,
        bool here, double fromLat, double fromLon, LandingSite custom, CatchTarget catchTarget = null)
    {
        ImGui.PushID(id);
        try
        {
            ImGui.BeginDisabled(!here || craft == null);
            if (ImGui.SmallButton("SET"))
            {
                string why = catchTarget != null ? GuidanceWindow.SetCatchFromTargets(craft, catchTarget) : GuidanceWindow.SetLandSiteFromTargets(craft, body, latDeg, lonDeg);
                Report(body, why.Length > 0 ? why : $"{(catchTarget != null ? "CATCH" : "LAND AT")} SET: {name.ToUpperInvariant()}");
            }
            ImGui.EndDisabled();
            if (!here && ImGui.IsItemHovered(ImGuiHoveredFlags.AllowWhenDisabled))
                ImGui.SetTooltip(ConsoleUi.EscapeFormat("The craft is not at " + body.Id + ", so its LAND AT cannot be here."));
            else if (here && catchTarget != null && ImGui.IsItemHovered(ImGuiHoveredFlags.AllowWhenDisabled))
                ImGui.SetTooltip("Lands the craft on this catch point by its catch fitting: the plan ends with the fitting just above the point, lined up with the catch, braking gently at the end.");
            if (custom != null)
            {
                ImGui.SameLine();
                if (ImGui.SmallButton("DELETE"))
                    Report(body, LandingSiteRegistry.RemoveCustom(custom.Id) is { Length: > 0 } why ? why : $"DELETED: {custom.Name.ToUpperInvariant()}");
            }
            ImGui.SameLine();
            bool set = here && GuidanceWindow.LandSiteIs(craft, latDeg, lonDeg);
            string label = name + (set ? (catchTarget != null && GuidanceWindow.AimsAtCatch(craft) ? "  (CATCH)" : "  (LAND AT)") : "");
            if (set)
                ImGui.TextColored(in ConsoleStyle.Positive, ConsoleUi.EscapeFormat(label));
            else
                ImGui.Text(ConsoleUi.EscapeFormat(label));
            ImGui.SameLine();
            string where = Fmt.LatLon(latDeg, lonDeg);
            if (double.IsFinite(fromLat))
                where += ", " + Fmt.Distance(LandingSiteRules.DistanceM(fromLat, fromLon, latDeg, lonDeg, body.MeanRadius));
            if (detail.Length > 0)
                where = detail + ", " + where;
            ImGui.TextDisabled(ConsoleUi.EscapeFormat(where));
        }
        finally
        {
            ImGui.PopID();
        }
    }

    // Name, latitude and longitude, HERE to take the point under the craft, and ADD, which saves the file at once.
    private static void DrawAdd(IParentBody body, Vehicle craft, bool here)
    {
        if (!_addRows.TryGetValue(body.Id, out AddRow row))
            _addRows[body.Id] = row = new AddRow();
        float font = ImGui.GetFontSize();
        ImGui.SetNextItemWidth(font * 9f);
        ImGui.InputText("NAME##add", row.Name);
        ImGui.SameLine();
        ImGui.SetNextItemWidth(font * 6f);
        double lat = double.IsFinite(row.Lat) ? row.Lat : 0.0;
        if (ImGui.InputDouble("LAT##add", ref lat, 0.0, 0.0, "%.5f"))
            row.Lat = Math.Clamp(lat, -90.0, 90.0);
        ImGui.SameLine();
        ImGui.SetNextItemWidth(font * 6f);
        double lon = double.IsFinite(row.Lon) ? row.Lon : 0.0;
        if (ImGui.InputDouble("LON##add", ref lon, 0.0, 0.0, "%.5f"))
            row.Lon = LandingSiteFile.NormalizeLonDeg(lon);

        ImGui.BeginDisabled(!here || craft == null);
        if (ImGui.SmallButton("HERE"))
            (row.Lat, row.Lon) = GuidanceWindow.CraftLatLon(craft);
        ImGui.EndDisabled();
        if (ImGui.IsItemHovered(ImGuiHoveredFlags.AllowWhenDisabled))
            ImGui.SetTooltip("The point under the craft.");
        ImGui.SameLine();
        ImGui.BeginDisabled(!double.IsFinite(row.Lat) || !double.IsFinite(row.Lon));
        if (ImGui.SmallButton("ADD"))
        {
            LandingSite site = CustomTargetFile.Make(row.Name.ToString(), Universe.CurrentSystem?.Id ?? "", body.Id, row.Lat, row.Lon,
                LandingSiteRegistry.All, CustomTargetFile.FileName);
            string why = LandingSiteRegistry.AddCustom(site);
            Report(body, why.Length > 0 ? why : $"SAVED: {site.Name.ToUpperInvariant()}");
            row.Name.Clear();
            row.Lat = row.Lon = double.NaN;
        }
        ImGui.EndDisabled();
        if (ImGui.IsItemHovered(ImGuiHoveredFlags.AllowWhenDisabled))
            ImGui.SetTooltip(ConsoleUi.EscapeFormat("Adds the target and saves it to " + CustomTargetFile.FileName + " in the AFC mod folder."));
    }

    private static void Report(IParentBody body, string text)
    {
        _status = text;
        _statusBody = body.Id;
    }
}
