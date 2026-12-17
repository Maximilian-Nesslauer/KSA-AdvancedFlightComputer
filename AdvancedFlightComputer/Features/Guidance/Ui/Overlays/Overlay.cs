#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using System.Collections.Generic;
using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Guidance.Gfold;
using KSA;

// World-space debug overlay for the G-FOLD descent. Projects the committed plan and its constraints into the live game view so you can see exactly what the solver is working with: the planned path, the glideslope cone, the target, the commanded thrust at each node, the live vehicle state, and a numeric HUD.
//  The projection and drawing helpers it uses are shared with the ascent overlay - see Ui/Overlays/OverlayCore.cs.
public static partial class GuidanceWindow
{
    private static bool _showGfoldOverlay;
    private static bool _retargetArmed;

    // The SHOW IN MAP and SHOW IN WORLD switches of the guidance pages are preferences of the player for every craft, so they are kept in ui.toml.
    private const string KeyAscentInMap = "guidance_ascent_in_map";
    private const string KeyImpactInWorld = "guidance_impact_in_world";
    private const string KeyGfoldInWorld = "guidance_gfold_in_world";
    private const string KeySixDofInWorld = "guidance_touchdown_in_world";

    internal static void LoadOverlayPreferences()
    {
        _showAscentOverlay = Core.UiConfig.GetBool(KeyAscentInMap, true);
        _showImpactOverlay = Core.UiConfig.GetBool(KeyImpactInWorld, false);
        _showGfoldOverlay = Core.UiConfig.GetBool(KeyGfoldInWorld, false);
        _show6DofOverlay = Core.UiConfig.GetBool(KeySixDofInWorld, false);
    }

    // UiConfig writes the file at most once per second, and only after a value changed.
    private static void SaveOverlayPreferences()
    {
        Core.UiConfig.Set(KeyAscentInMap, _showAscentOverlay);
        Core.UiConfig.Set(KeyImpactInWorld, _showImpactOverlay);
        Core.UiConfig.Set(KeyGfoldInWorld, _showGfoldOverlay);
        Core.UiConfig.Set(KeySixDofInWorld, _show6DofOverlay);
    }

    /// <summary>
    /// When non-zero, the armed retarget click sets THAT returnable stage's own landing site rather than the vehicle's. The id is the detached subtree root's InstanceId - see VehicleAutopilotState.StageTargets for why that is the identity.
    ///  A UI mode rather than per-vehicle state, like _retargetArmed beside it: it lasts from pressing Set to the click that answers it, and there is one mouse.
    /// </summary>
    private static uint _retargetStageId;

    // Clickable retargeting: while armed, each frame we ray-cast the cursor onto the body, draw a live preview marker (projected back through the validated forward EclToScreen, so it should sit under the cursor), and commit the new site on a left-click. Right-click cancels.
    private static void HandleRetargetClick(IGameViewport vp, IParentBody parent)
    {
        if (!_retargetArmed)
            return;
        if (ImGui.IsMouseClicked(ImGuiMouseButton.Right))
        {
            _retargetArmed = false;
            _retargetStageId = 0;
            _s.LandingStatus = "PICK CANCELED";
            return;
        }
        Camera cam = Program.GetMainCamera();
        if (cam == null)
            return;

        bool overUi = ImGui.GetIO().WantCaptureMouse;
        double3 hitEcl = default;
        double latDeg = 0, lonDeg = 0;
        bool hit = !overUi && RaycastSurface(cam, vp, parent, out hitEcl, out latDeg, out lonDeg);
        DrawRetargetPreview(vp, cam, hit, hitEcl, latDeg, lonDeg);

        // The pick was armed at full control, but the click is the edit, and the signal may have gone since.
        if (hit && ImGui.IsMouseClicked(ImGuiMouseButton.Left))
        {
            string noControl = AdvancedFlightComputer.Core.CommsGate.Refusal(_consoleVehicle);
            if (noControl.Length > 0)
                _s.LandingStatus = "PICK REFUSED: " + noControl;
            else
                RetargetLandingSite(parent, latDeg, lonDeg);
            _retargetArmed = false;
        }
    }

    // Cast a ray from the camera through the cursor and intersect the body sphere.
    // Returns the hit (ECL) and its lat/lon (CCF), or false if the cursor misses.
    private static bool RaycastSurface(Camera cam, IGameViewport vp, IParentBody parent,
                                       out double3 hitEcl, out double latDeg, out double lonDeg)
    {
        hitEcl = default;
        latDeg = 0;
        lonDeg = 0;
        if (parent is not Celestial body)
            return false;

        // Cursor pixel -> NDC. ImGui's mouse is in DESKTOP pixels (multiple viewports are on), so take it relative to the game viewport's top-left first, as stock's Cursor.GetPosition does, then normalize by the camera's own screen size - the exact inverse of Camera.NdcToScreen behind EclToScreen. The old normalization by DisplaySize from the desktop origin held only in fullscreen; in a window it put the pick off by the window's position. Vulkan NDC has y pointing DOWN, so screen y maps straight through (no flip).
        float2 mp = ImGui.GetMousePos() - vp.Position;
        float2 size = cam.ScreenSize;
        if (size.X < 1f || size.Y < 1f)
            return false;
        double nx = 2.0 * mp.X / size.X - 1.0;
        double ny = 2.0 * mp.Y / size.Y - 1.0;

        // Ray through the cursor. Vulkan reverse-Z: the near plane is z=1, far is z=0, so the origin (camera side) is the z=1 unprojection and the ray runs toward z=0. Getting this backwards makes the near sphere root land on the BACK of the body (which still projects under the cursor, hence the camera-dependent, antipodal lat/lon).
        double3 origin = cam.EgoToEcl(cam.NdcToEgo(new double3(nx, ny, 1.0)));
        double3 farPt = cam.EgoToEcl(cam.NdcToEgo(new double3(nx, ny, 0.0)));
        double3 dir = double3.Normalize(farPt - origin);

        double3 center = body.GetPositionEcl();
        doubleQuat ecl2ccf = doubleQuat.Inverse(body.GetBodyFixed2Ecl());

        // First pass against the mean-radius sphere.
        if (!IntersectSphere(origin, dir, center, parent.MeanRadius, out double t))
            return false;
        // Hit direction from the body centre -> CCF -> lat/lon (inverse of SiteDirCcf: lat = asin(z), lon = atan2(y, x)).
        double3 ccf = double3.Normalize(origin + dir * t - center).Transform(ecl2ccf);

        // Refine once to the terrain height there: the visible surface sits at MeanRadius + terrain, so the mean sphere reads slightly off (worse at grazing angles) - this pulls the hit onto the surface actually under the cursor.
        double terrain = KsaSurfaceHeight.At(body, ccf);
        if (double.IsFinite(terrain) &&
            IntersectSphere(origin, dir, center, parent.MeanRadius + terrain, out double t2))
        {
            t = t2;
            ccf = double3.Normalize(origin + dir * t - center).Transform(ecl2ccf);
        }

        hitEcl = origin + dir * t;
        latDeg = Math.Asin(Math.Clamp(ccf.Z, -1.0, 1.0)) * 180.0 / Math.PI;
        lonDeg = Math.Atan2(ccf.Y, ccf.X) * 180.0 / Math.PI;
        return true;
    }

    // Nearest forward intersection of a ray with a sphere; false on a miss or if both roots are behind the origin.
    private static bool IntersectSphere(double3 origin, double3 dir, double3 center, double radius, out double t)
    {
        t = 0.0;
        double3 oc = origin - center;
        double b = double3.Dot(oc, dir);
        double c = double3.Dot(oc, oc) - radius * radius;
        double disc = b * b - c;
        if (disc < 0.0)
            return false;
        double sd = Math.Sqrt(disc);
        t = -b - sd;
        if (t < 0.0) t = -b + sd;
        return t >= 0.0;
    }

    // Live preview while armed: a marker at the projected hit (should track the cursor if the inverse projection is correct) plus the lat/lon it would set.
    private static void DrawRetargetPreview(IGameViewport vp, Camera cam, bool hit,
                                            double3 hitEcl, double latDeg, double lonDeg)
    {
        ImDrawListPtr dl = BeginOverlayWindow(vp, "##retarget_preview");
        using WindowEnd end = default;
        float2 m = ImGui.GetMousePos();
        var col = Ui.Canvas.Palette.Target.Solid;
        if (hit)
        {
            float2 s = vp.Position + cam.EclToScreen(hitEcl, false);
            dl.AddCircleFilled(s, 6f, col);
            dl.AddText(s + new float2(10f, 6f), col, FormattableString.Invariant($"RETARGET  LAT {latDeg:F3}  LON {lonDeg:F3}"));
            dl.AddText(m + new float2(12f, -16f), new ImColor8(150, 150, 150), "CURSOR");
        }
        else
        {
            dl.AddText(m + new float2(12f, 6f), new ImColor8(200, 200, 200), "AIM AT SURFACE TO RETARGET");
        }
    }

    /// <summary>The answer to an armed click: the target of the stage that armed it, or the landing site of the craft.</summary>
    private static void RetargetLandingSite(IParentBody parent, double latDeg, double lonDeg)
    {
        // BOUND TO A STAGE, when the click was armed from a stage's own Set button. It writes that stage's target and nothing else: the vehicle's site is what the craft being flown aims at, and a booster two separations away has no business moving it. Everything below is about the live guidance and is skipped.
        if (_retargetStageId != 0)
        {
            uint rootId = _retargetStageId;
            _retargetStageId = 0;
            SetStageTarget(_s, rootId, latDeg, lonDeg, parent);
            return;
        }
        RetargetVehicleSite(latDeg, lonDeg);
    }

    /// <summary>
    /// Gives the stage rooted at <paramref name="rootId"/> its landing site. A named site that another booster holds is refused, because one site takes one booster (LandingSiteRules.Owner).
    /// </summary>
    internal static bool SetStageTarget(VehicleAutopilotState state, uint rootId, double latDeg, double lonDeg, IParentBody parent)
    {
        IReadOnlyList<LandingSite> sites = LandingSiteRegistry.On(parent);
        LandingSite site = sites.Count > 0 ? LandingSiteRules.Holding(sites, latDeg, lonDeg, parent.MeanRadius) : null;
        if (site != null && LandingSiteRules.Owner(site, sites, StageTargetPoints(state), rootId, parent.MeanRadius) is uint owner)
        {
            state.WarnLanding($"STAGE TARGET REFUSED: {site.Name.ToUpperInvariant()} IS TAKEN BY {StageIdText(state, owner)}");
            return false;
        }
        state.StageTargets[rootId] = new double2(latDeg, lonDeg);
        state.StageCatches.Remove(rootId);
        // A site picked is the booster's way home: no longer an optimal return.
        state.StageOptimalReturn.Remove(rootId);
        state.OptimalReturnSites.Remove(rootId);
        string named = site != null ? site.Name.ToUpperInvariant() + ", " : "";
        state.LandingStatus = FormattableString.Invariant($"STAGE TARGET SET: {named}LAT {latDeg:F3}, LON {lonDeg:F3}");
        state.StageModelDirty = true;   // so the list picks the new target up at once
        return true;
    }

    /// <summary>
    /// Sends the stage rooted at <paramref name="rootId"/> to a catch (RETURN TO > TOWERS): its target is the catch point, for the reserve and the plan, and the catch
    /// itself is armed on the booster once it separates (StepBoosterHandover). A catch that another booster aboard is sent to is refused: one tower takes one booster.
    /// </summary>
    internal static bool SetStageCatch(VehicleAutopilotState state, uint rootId, CatchTarget target)
    {
        foreach (var held in state.StageCatches)
        {
            if (held.Key != rootId && held.Value.Is(target) && state.ReturnableStages.Exists(stage => stage.RootId == held.Key))
            {
                state.WarnLanding($"STAGE CATCH REFUSED: {target.Name.ToUpperInvariant()} IS TAKEN BY {StageIdText(state, held.Key)}");
                return false;
            }
        }
        state.StageTargets[rootId] = new double2(target.LatDeg, target.LonDeg);
        state.StageCatches[rootId] = new StageCatch(target.Vehicle, target.PartId, target.Spec, target.Name);
        state.StageOptimalReturn.Remove(rootId);
        state.OptimalReturnSites.Remove(rootId);
        state.LandingStatus = FormattableString.Invariant($"STAGE CATCH SET: {target.Name.ToUpperInvariant()}, LAT {target.LatDeg:F3}, LON {target.LonDeg:F3}");
        state.StageModelDirty = true;
        return true;
    }

    // The targets of the stages still aboard. A booster that has left keeps its entry in StageTargets, and its site is free again for a later stage.
    internal static IEnumerable<KeyValuePair<uint, (double LatDeg, double LonDeg)>> StageTargetPoints(VehicleAutopilotState state)
    {
        foreach (var target in state.StageTargets)
            if (state.ReturnableStages.Exists(stage => stage.RootId == target.Key))
                yield return new KeyValuePair<uint, (double, double)>(target.Key, (target.Value.X, target.Value.Y));
    }

    /// <summary>
    /// Moves the landing site of the craft, and makes whichever solver is flying notice. A committed deorbit holds its site.
    ///  Setting the lat/lon alone is not enough for either of them. Both rebuild the pad frame from the site every step, so the frame jumps - but each is running a plan that was solved against the OLD pad and will not revisit it until its own cadence says so. Until then the vehicle flies the previous target through a frame that no longer points at it.
    /// </summary>
    internal static void RetargetVehicleSite(double latDeg, double lonDeg)
    {
        if (DeorbitTargetLocked)
        {
            _s.WarnLanding("TRANSFER TARGET LOCKED. STOP TO EDIT.");
            return;
        }

        _s.SiteLatDeg = latDeg;
        _s.SiteLonDeg = lonDeg;
        _s.LandingStatus = FormattableString.Invariant($"RETARGETED: LAT {latDeg:F3}, LON {lonDeg:F3}");

        if (_s.LandingPhase == LandingPhase.GfoldDescent)
        {
            _s.CancelGfoldSolve();
            _s.GfoldForceSearch = true;
            _s.GfoldLastSolveTime = double.NegativeInfinity;
            _s.GfoldArrivalTime = SimNow() + 120.0; // out of the terminal-freeze window so it re-solves
            _s.GfoldFailStreak = 0;
            // A new site gets its search at once, even while the searches rest after a refusal for the old one.
            _s.GfoldSearchRetryTime = double.NegativeInfinity;
        }

        // 6-DOF had no path here at all, which is why a retarget never reached it: the frame moved under a warm-started plan and nothing asked for a new one. Force the next step to replan; SCvx re-anchors at the measured state every solve, so the stale warm start is a slower first solve rather than a wrong one.
        if (_s.Active)
        {
            _s.LastReplan = double.NegativeInfinity;
            _s.RefusalRun = 0;
        }
    }

    private static void DrawGfoldOverlay(IGameViewport vp, Vehicle vehicle, Orbit orbit, IParentBody parent)
    {
        if (!_showGfoldOverlay)
            return;

        GfoldTrajectory plan = _s.GfoldPlan;
        if (plan == null || _s.LandingPhase != LandingPhase.GfoldDescent)
            return;
        if (!SetupProjection(vp, parent))
            return;

        // Rebuild the site frame live (the plan is flown in the body-fixed, rotating pad frame, not the solve-time one), so the overlay sits on the real ground instead of drifting off it as the body turns.
        double3 siteCci = SiteDirCciAt(parent, 0) * (parent.MeanRadius + SiteTerrainHeight(parent));
        KsaGfold.Frame f = KsaGfold.BuildFrame(siteCci);
        int n = plan.Nodes;
        double now = SimNow();

        var trajCol = Ui.Canvas.Palette.Plan.Solid;
        var nodeCol = Ui.Canvas.Palette.Plan.Solid;
        var coneCol = Ui.Canvas.Palette.Dim.Solid;
        var tgtCol = Ui.Canvas.Palette.Target.Solid;
        var padCol = new ImColor8(235, 235, 235);
        var thrCol = Ui.Canvas.Palette.Text.Solid;
        var liveCol = Ui.Canvas.Palette.Flown.Solid;
        var velCol = Ui.Canvas.Palette.Flown.Solid;
        var devCol = new ImColor8(255, 80, 80);
        var hudCol = new ImColor8(205, 215, 225);

        ImDrawListPtr dl = BeginOverlayWindow(vp, "##gfold_overlay");
        using WindowEnd end = default;

        // --- Glideslope cone (drawn first so the path sits on top of it). The constraint is ||r_horizontal|| <= cot(gs) * height-above-target, i.e. a cone with apex at the target opening upward; rings + a few ribs show it.
        double tx = plan.Position[n - 1][0];                       // target altitude (local up)
        double topAlt = Math.Max(plan.Position[0][0], _s.GfoldAltM); // draw up to the start/current
        double cot = 1.0 / Math.Tan(Math.Max(GfoldActiveGlideSlopeDeg, 1.0) * Math.PI / 180.0);
        double3 apex = PlanCci(f, new double3(tx, 0, 0));
        const int rings = 4, seg = 28;
        for (int k = 1; k <= rings; k++)
        {
            double dx = (topAlt - tx) * k / rings;
            if (dx <= 0) continue;
            double rad = cot * dx, bx = tx + dx;
            double3 prev = default;
            for (int j = 0; j <= seg; j++)
            {
                double th = 2.0 * Math.PI * j / seg;
                double3 p = PlanCci(f, new double3(bx, rad * Math.Cos(th), rad * Math.Sin(th)));
                if (j > 0) OvLine(dl, prev, p, coneCol, 1.3f);
                prev = p;
            }
        }
        double topDx = topAlt - tx, topRad = cot * topDx;
        for (int a = 0; a < 4; a++)
        {
            double th = Math.PI / 2.0 * a;
            double3 rim = PlanCci(f, new double3(tx + topDx, topRad * Math.Cos(th), topRad * Math.Sin(th)));
            OvLine(dl, apex, rim, coneCol, 1.3f);
        }

        // --- Commanded thrust at each node (short ray along AccelCmd) ---
        const double thrustScale = 4.0; // metres drawn per m/s^2
        int tstep = Math.Max(1, n / 16);
        for (int i = 0; i < n; i += tstep)
        {
            double3 baseL = Node(plan.Position, i);
            double3 tipL = baseL + Node(plan.AccelCmd, i) * thrustScale;
            OvLine(dl, PlanCci(f, baseL), PlanCci(f, tipL), thrCol, 2.0f);
        }

        // --- Planned trajectory polyline ---
        for (int i = 0; i < n - 1; i++)
            OvLine(dl, PlanCci(f, Node(plan.Position, i)), PlanCci(f, Node(plan.Position, i + 1)), trajCol, 2.5f);

        // --- Node dots + altitude labels ---
        int nstep = Math.Max(1, n / 12);
        for (int i = 0; i < n; i += nstep)
            if (TryProjectCci(PlanCci(f, Node(plan.Position, i)), out float2 p))
            {
                dl.AddCircleFilled(p, 3f, nodeCol);
                dl.AddText(p + new float2(5f, -6f), nodeCol, FormattableString.Invariant($"{plan.Position[i][0]:F0}m"));
            }

        // --- Target + pad markers ---
        if (TryProjectCci(PlanCci(f, Node(plan.Position, n - 1)), out float2 tgt))
        {
            dl.AddCircleFilled(tgt, 6f, tgtCol);
            dl.AddText(tgt + new float2(8f, -6f), tgtCol, "TARGET");
        }
        if (TryProjectCci(f.Origin, out float2 pad))
        {
            dl.AddCircleFilled(pad, 5f, padCol);
            dl.AddText(pad + new float2(8f, -6f), padCol, "PAD");
        }

        // --- Live vehicle state: CoM (the flown reference), velocity, plan deviation ---
        double3 com = orbit.StateVectors.PositionCci;
        double3 vSrf = orbit.StateVectors.VelocityCci - double3.Cross(parent.GetAngularVelocityCci(), com);
        OvLine(dl, com, com + vSrf * 1.5, velCol, 2.0f); // velocity vector (~1.5 s lookahead)
        if (TryProjectCci(com, out float2 lp))
        {
            dl.AddCircleFilled(lp, 5f, liveCol);
            dl.AddText(lp + new float2(8f, -6f), liveCol, "CG");
        }

        // Deviation: current CoM vs. where the plan says it should be now.
        double elapsed = now - _s.GfoldPlanStart;
        double sf = Math.Clamp(elapsed / plan.Dt, 0.0, n - 1);
        int s0 = Math.Clamp((int)Math.Floor(sf), 0, n - 2);
        double sfrac = Math.Clamp(sf - s0, 0.0, 1.0);
        double3 refLocal = Lerp(Node(plan.Position, s0), Node(plan.Position, s0 + 1), sfrac);
        OvLine(dl, com, PlanCci(f, refLocal), devCol, 1.5f);
        double devM = (refLocal - f.PointToLocal(com)).Length();

        // --- Numeric HUD (top-right) ---
        double tgo = _s.GfoldArrivalTime - now;
        string[] hud =
        {
            $"G-FOLD   {_s.GfoldStatus}",
            $"PHASE    {_s.LandingPhase}",
            FormattableString.Invariant($"TGO     {tgo,6:F1} s   TF {plan.TimeOfFlight,5:F1} s"),
            FormattableString.Invariant($"ALT     {_s.GfoldAltM,7:F0} m"),
            FormattableString.Invariant($"SPEED   {_s.GfoldSpeedMs,6:F1} / {_s.GfoldVMaxMs,5:F0} m/s"),
            FormattableString.Invariant($"THROTTLE{_s.GfoldThrottle * 100,5:F0} %"),
            FormattableString.Invariant($"FUEL    {vehicle.PropellantMass,7:F0} kg"),
            FormattableString.Invariant($"DEVIATION{devM,6:F1} m"),
            FormattableString.Invariant($"LAND ERR{plan.LandingErrorNorm,6:F1} m"),
            $"NODES {plan.Nodes}  ITERS {plan.Iterations}",
        };
        float hx = vp.Position.X + vp.Width - 300f, hy = vp.Position.Y + 70f, lh = 16f;
        dl.AddRectFilled(new float2(hx - 8f, hy - 6f),
            new float2(hx + 292f, hy + hud.Length * lh + 6f), new ImColor8(10, 14, 20), 4f);
        for (int i = 0; i < hud.Length; i++)
            dl.AddText(new float2(hx, hy + i * lh), hudCol, hud[i]);
    }

    // The landing-site marker, drawn in the world whenever a landing or a boostback is watched or flown (independent of G-FOLD), so the target is visible for deorbit/UPFG planning too.
    private static void DrawLandingSiteMarker(IGameViewport vp, IParentBody parent)
    {
        if (!SetupProjection(vp, parent))
            return;
        double3 siteCci = SiteDirCciAt(parent, 0) * (parent.MeanRadius + SiteTerrainHeight(parent));
        if (!TryProjectCci(siteCci, out float2 s))
            return;

        ImDrawListPtr dl = BeginOverlayWindow(vp, "##landing_site");
        using WindowEnd end = default;
        var col = Ui.Canvas.Palette.Target.Solid;
        const float g = 5f, r = 13f;            // crosshair gap and reach
        ScreenLine(dl, s + new float2(g, 0f), s + new float2(r, 0f), col, 1.6f);
        ScreenLine(dl, s - new float2(r, 0f), s - new float2(g, 0f), col, 1.6f);
        ScreenLine(dl, s + new float2(0f, g), s + new float2(0f, r), col, 1.6f);
        ScreenLine(dl, s - new float2(0f, r), s - new float2(0f, g), col, 1.6f);
        dl.AddCircleFilled(s, 2.5f, col);
        dl.AddText(s + new float2(r + 4f, -6f), col, FormattableString.Invariant($"SITE  {_s.SiteLatDeg:F3}, {_s.SiteLonDeg:F3}"));
    }

    // A point in the plan's site-local frame (x = up) back to a CCI position.
    private static double3 PlanCci(KsaGfold.Frame f, double3 local) => f.Origin + f.VecToCci(local);
}
