#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System;
using System.Collections.Generic;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Ui.Canvas;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// DRAW KEEP-OUTS (a debug overlay, 2026-12-12): the catch's keep-out boxes in the 3D view AS AFC SEES THEM, for the controlled craft.
///  - Once touchdown guidance has the catch corridor (Ksa6DofGuidance.Inputs.Catch), its boxes exactly as the planner was given them: each raw box as the catch
///    point file places it (solid: orange for structure, cyan for approach-only air such as the tower hat), and around it, faint, the box grown for each hull point
///    (KeepOutBox.FaceHalf: the hull's reach there plus the clearance, capped toward the catch) - the hull point, not the CoM, must stay outside its own grown box.
///  - Before that (no corridor yet), the raw boxes of the catch aim, or of a wave-off, in the same site frame (TouchdownSiteFrame).
///  - The hull points the planner checks (KeepOutBox.PointOf on the craft's measured state), joined along the thrust axis: green outside every box grown for
///    it, red inside one, with the depth.
/// Drawn from the loader's after-GUI hook on the background draw list, so it sits under the windows. Off by default; the switch is on the touchdown page's
/// diagnostics (TUNE > DIAGNOSTICS > TOUCHDOWN).
/// </summary>
public static partial class GuidanceWindow
{
    /// <summary>DRAW KEEP-OUTS: whether the overlay draws. Not saved.</summary>
    internal static bool KeepOutOverlayOn;

    private static readonly Rgb KeepOutStructureInk = new(255, 150, 40);
    private static readonly Rgb KeepOutApproachInk = new(60, 200, 255);
    private static readonly Rgb KeepOutClearInk = new(80, 230, 110);
    private static readonly Rgb KeepOutInsideInk = new(255, 60, 60);
    private static readonly Rgb FunnelInk = new(220, 90, 255);

    // The main viewport's place on the desktop this frame, added to every camera screen point (SiteToScreen).
    private static float2 _keepOutViewportPos;

    // Each edge is drawn in this many pieces, so an edge that runs behind the camera still shows the part in front of it.
    private const int KeepOutEdgePieces = 16;

    /// <summary>Draws the overlay for the controlled craft, when on (see the class). Catches its own faults: a debug overlay never takes the console down.</summary>
    internal static void DrawKeepOutOverlay()
    {
        if (!KeepOutOverlayOn)
            return;
        try
        {
            DrawKeepOutOverlayCore();
        }
        catch (Exception ex)
        {
            LogHelper.WarnOnce("afc-keepout-overlay:" + ex.GetType().Name, $"[AFC] Keep-out overlay failed (drawn no more this load until it stops failing): {ex.Message}");
        }
    }

    private static void DrawKeepOutOverlayCore()
    {
        Vehicle vehicle = Program.ControlledVehicle;
        if (vehicle?.Orbit?.Parent is not IParentBody parent)
            return;
        Camera camera = Program.GetMainCamera();
        if (camera == null)
            return;

        VehicleAutopilotState previous = _s;
        try
        {
            _s = VehicleAutopilotState.For(vehicle);
            KsaFrameBridge.SiteFrame frame = TouchdownSiteFrame(parent);
            doubleQuat cci2cce = parent.GetCci2Cce();
            // The camera's screen points are from the main viewport's corner; ImGui draws in desktop points, so stock adds the viewport's place (ColliderDebugDraw,
            // GetMainOverlayDrawList). Without it a windowed game drew every line off by the window's place on the desktop (2026-12-12).
            ImGuiViewportPtr main = ImGui.GetMainViewport();
            _keepOutViewportPos = main.Pos;
            ImDrawListPtr dl = ImGui.GetBackgroundDrawList(main);

            // The site frame's origin (the catch point, for a catch): a cross, so the boxes can be read against where AFC thinks the catch is.
            if (SiteToScreen(camera, parent, frame, cci2cce, new double3(0, 0, 0), out float2 origin))
            {
                uint white = new Rgb(255, 255, 255).U32At(0.9f);
                dl.AddLine(origin - new float2(7f, 0f), origin + new float2(7f, 0f), white, 1.5f);
                dl.AddLine(origin - new float2(0f, 7f), origin + new float2(0f, 7f), white, 1.5f);
                dl.AddText(origin + new float2(8f, 2f), white, "CATCH POINT (SITE ORIGIN)");
            }

            // Which names are approach-only air (the hat), from the raw boxes of the aim or the wave-off.
            CatchSiteBox[] raw = [];
            if (_s.Catch is { } aim && ReferenceEquals(parent, aim.Body))
                raw = SiteBoxes(parent, frame, aim.Target?.KeepOuts);
            else if (_s.CatchWaveOff is { } w && ReferenceEquals(parent, w.Body))
                raw = SiteBoxes(parent, frame, w.Boxes);
            var approachOnly = new HashSet<string>(StringComparer.Ordinal);
            foreach (CatchSiteBox b in raw)
                if (b.ApproachOnly)
                    approachOnly.Add(b.Name);

            // The funnel the planner holds the CoM to, around the plan's end (FunnelWall, opened on the catch's open side).
            if (_s.Guidance?.Inputs?.Catch is { Funnel: { } wall } values && _s.Guidance.Published is { } plan)
                DrawFunnel(dl, camera, parent, frame, cci2cce, wall, values.EtaOffsetM, plan, vehicle);

            KeepOutBox[] planned = _s.Guidance?.Inputs?.Catch?.Boxes;
            if (planned is { Length: > 0 })
            {
                var drawnRaw = new HashSet<string>(StringComparer.Ordinal);
                foreach (KeepOutBox b in planned)
                {
                    if (b.Repeats)
                        continue;
                    Rgb ink = approachOnly.Contains(b.Name) ? KeepOutApproachInk : KeepOutStructureInk;
                    // The grown box for this hull point, faint.
                    DrawSiteBox(dl, camera, parent, frame, cci2cce, b.Center, b.Along, b.Across, b.Up,
                        b.FaceHalf[0], b.FaceHalf[1], b.FaceHalf[2], b.FaceHalf[3], b.FaceHalf[4], b.FaceHalf[5], ink.U32At(0.3f), 1f, null);
                    // The raw box, once a name.
                    if (drawnRaw.Add(b.Name))
                        DrawSiteBox(dl, camera, parent, frame, cci2cce, b.Center, b.Along, b.Across, b.Up,
                            b.HalfAlong, b.HalfAlong, b.HalfAcross, b.HalfAcross, b.HalfUp, b.HalfUp, ink.U32At(0.9f), 2f, b.Name.ToUpperInvariant());
                }
                DrawHullPoints(dl, camera, parent, frame, cci2cce, vehicle, planned);
            }
            else
            {
                foreach (CatchSiteBox b in raw)
                {
                    Rgb ink = b.ApproachOnly ? KeepOutApproachInk : KeepOutStructureInk;
                    double[] across = b.Across;
                    DrawSiteBox(dl, camera, parent, frame, cci2cce, b.Center, b.Along, across, b.Up,
                        b.HalfAlong, b.HalfAlong, b.HalfAcross, b.HalfAcross, b.HalfUp, b.HalfUp, ink.U32At(0.9f), 2f, b.Name.ToUpperInvariant() + " (RAW, NO PLAN YET)");
                }
            }
        }
        finally
        {
            _s = previous;
        }
    }

    /// <summary>
    /// One box in the site frame: centre <paramref name="c"/>, unit axes along, across and up, and the six faces' distances from the centre
    /// (+along, -along, +across, -across, +up, -up), its twelve edges in <paramref name="ink"/>, and <paramref name="label"/> at its top centre when given.
    /// </summary>
    private static void DrawSiteBox(ImDrawListPtr dl, Camera camera, IParentBody parent, in KsaFrameBridge.SiteFrame frame, doubleQuat cci2cce,
        double[] c, double[] along, double[] across, double[] up, double pa, double na, double pc, double nc, double pu, double nu, uint ink, float thickness, string label)
    {
        Span<double3> corner = stackalloc double3[8];
        double3 cc = new(c[0], c[1], c[2]), a = new(along[0], along[1], along[2]), b = new(across[0], across[1], across[2]), u = new(up[0], up[1], up[2]);
        for (int i = 0; i < 8; i++)
            corner[i] = cc + a * ((i & 1) != 0 ? pa : -na) + b * ((i & 2) != 0 ? pc : -nc) + u * ((i & 4) != 0 ? pu : -nu);
        for (int i = 0; i < 8; i++)
            for (int bit = 1; bit < 8; bit <<= 1)
                if ((i & bit) == 0)
                    DrawSiteEdge(dl, camera, parent, frame, cci2cce, corner[i], corner[i | bit], ink, thickness);
        if (label != null)
        {
            double3 top = cc + u * pu + a * ((pa - na) * 0.5) + b * ((pc - nc) * 0.5);
            if (SiteToScreen(camera, parent, frame, cci2cce, top, out float2 s))
                dl.AddText(s + new float2(4f, -16f), ink, label);
        }
    }

    private static void DrawSiteEdge(ImDrawListPtr dl, Camera camera, IParentBody parent, in KsaFrameBridge.SiteFrame frame, doubleQuat cci2cce,
        double3 p, double3 q, uint ink, float thickness)
    {
        bool prevOk = SiteToScreen(camera, parent, frame, cci2cce, p, out float2 prev);
        for (int k = 1; k <= KeepOutEdgePieces; k++)
        {
            double3 at = p + (q - p) * ((double)k / KeepOutEdgePieces);
            bool ok = SiteToScreen(camera, parent, frame, cci2cce, at, out float2 s);
            if (ok && prevOk)
                dl.AddLine(prev, s, ink, thickness);
            prev = s;
            prevOk = ok;
        }
    }

    /// <summary>
    /// The funnel's wall as the planner holds it: rings every few metres of fitting height from the bottom to a little above the craft (or the wall's top), centred on
    /// the plan's end moved toward the open side by the bulge, and eight lines up its side. Its centre line, the catch's vertical through the plan's end, faint.
    /// </summary>
    private static void DrawFunnel(ImDrawListPtr dl, Camera camera, IParentBody parent, in KsaFrameBridge.SiteFrame frame, doubleQuat cci2cce,
        FunnelWall wall, double etaOffsetM, Ksa6DofPlan plan, Vehicle vehicle)
    {
        const int nx = 14, segments = 48;
        int last = plan.Nodes - 1;
        if (plan.X == null || last < 0 || plan.X.Length < (last + 1) * nx)
            return;
        double xf = plan.X[last * nx], yf = plan.X[last * nx + 1], zf = plan.X[last * nx + 2];
        double[] now = KsaFrameBridge.ToModelState(vehicle, frame);
        double etaTop = Math.Min(Math.Max(now[2] - zf + etaOffsetM + 30.0, 60.0), wall.TopM);
        uint ring = FunnelInk.U32At(0.55f), side = FunnelInk.U32At(0.35f);

        double3 At(double eta, double ang)
        {
            double d = wall.Bulge(eta), r = wall.F(eta) + d;
            return new double3(xf + d * wall.OpenX + r * Math.Cos(ang), yf + d * wall.OpenY + r * Math.Sin(ang), eta + zf - etaOffsetM);
        }

        var etas = new System.Collections.Generic.List<double>();
        for (double eta = 0.0; eta < etaTop; eta += eta < 60.0 ? 10.0 : 20.0)
            etas.Add(eta);
        etas.Add(etaTop);
        foreach (double eta in etas)
        {
            bool okPrev = SiteToScreen(camera, parent, frame, cci2cce, At(eta, 0.0), out float2 prev);
            for (int i = 1; i <= segments; i++)
            {
                bool ok = SiteToScreen(camera, parent, frame, cci2cce, At(eta, 2.0 * Math.PI * i / segments), out float2 s);
                if (ok && okPrev)
                    dl.AddLine(prev, s, ring, eta == etaTop ? 2f : 1.2f);
                prev = s;
                okPrev = ok;
            }
        }
        for (int j = 0; j < 8; j++)
        {
            double ang = 2.0 * Math.PI * j / 8;
            for (int i = 1; i < etas.Count; i++)
                DrawSiteEdge(dl, camera, parent, frame, cci2cce, At(etas[i - 1], ang), At(etas[i], ang), side, 1f);
        }
        DrawSiteEdge(dl, camera, parent, frame, cci2cce, new double3(xf, yf, zf), new double3(xf, yf, etaTop + zf - etaOffsetM), FunnelInk.U32At(0.3f), 1f);
        if (SiteToScreen(camera, parent, frame, cci2cce, At(etaTop, 0.0), out float2 label))
            dl.AddText(label + new float2(6f, -8f), FunnelInk.U32At(0.9f), wall.HasOpen
                ? FormattableString.Invariant($"FUNNEL (OPEN SIDE x{1.0 + 2.0 * wall.OpenK:0.#})")
                : "FUNNEL");
    }

    /// <summary>The hull points the planner keeps out (one per distinct KeepOutBox.AxisOffsetM), on the craft's measured state, with their depth inside when inside.</summary>
    private static void DrawHullPoints(ImDrawListPtr dl, Camera camera, IParentBody parent, in KsaFrameBridge.SiteFrame frame, doubleQuat cci2cce,
        Vehicle vehicle, KeepOutBox[] boxes)
    {
        double[] x = KsaFrameBridge.ToModelState(vehicle, frame);
        var clearance = new SortedDictionary<double, double>();
        var place = new Dictionary<double, double3>();
        foreach (KeepOutBox b in boxes)
        {
            if (b.Repeats)
                continue;
            b.PointOf(x, 0, out double px, out double py, out double pz);
            double d = b.PointClearance(px, py, pz);
            place[b.AxisOffsetM] = new double3(px, py, pz);
            clearance[b.AxisOffsetM] = clearance.TryGetValue(b.AxisOffsetM, out double was) ? Math.Min(was, d) : d;
        }
        if (clearance.Count == 0)
            return;
        // The axis through the points, faint.
        double3 lo = default, hi = default;
        bool first = true;
        foreach (double off in clearance.Keys)
        {
            if (first)
                lo = place[off];
            hi = place[off];
            first = false;
        }
        DrawSiteEdge(dl, camera, parent, frame, cci2cce, lo, hi, new Rgb(255, 255, 255).U32At(0.5f), 1.5f);
        foreach ((double off, double d) in clearance)
        {
            if (!SiteToScreen(camera, parent, frame, cci2cce, place[off], out float2 s))
                continue;
            bool inside = d < 0.0;
            uint ink = (inside ? KeepOutInsideInk : KeepOutClearInk).U32At(0.95f);
            dl.AddCircleFilled(s, inside ? 6f : 4.5f, ink);
            string text = inside
                ? FormattableString.Invariant($"{off:+0.0;-0.0} m: {-d:F1} m IN")
                : FormattableString.Invariant($"{off:+0.0;-0.0} m: {d:F1} m clear");
            dl.AddText(s + new float2(8f, -7f), ink, text);
        }
    }

    /// <summary>A site-frame point on screen through the main camera; false behind it.</summary>
    private static bool SiteToScreen(Camera camera, IParentBody parent, in KsaFrameBridge.SiteFrame frame, doubleQuat cci2cce, double3 local, out float2 screen)
    {
        double3 cce = frame.PosToCci(local).Transform(cci2cce);
        screen = _keepOutViewportPos + camera.EclToScreen(parent.GetPositionEclFromCce(cce));
        return float.IsFinite(screen.X) && float.IsFinite(screen.Y);
    }
}
