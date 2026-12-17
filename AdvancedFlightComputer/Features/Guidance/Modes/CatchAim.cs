#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System;
using AdvancedFlightComputer.Api;
using AdvancedFlightComputer.Features.LandingSites;
using Brutal.Numerics;
using KSA;

/// <summary>
/// The catch a booster is sent to from RETURN TO > TOWERS: the catcher, the part that carries the point and its declaration. Lat/lon alone would not do: the
/// catch is found again by these when the booster separates (CatchPointRegistry.TryLocate).
/// </summary>
internal sealed record StageCatch(Vehicle Catcher, uint PartId, CatchPointSpec Spec, string Name)
{
    /// <summary>Whether this is the catch point <paramref name="target"/> stands for: the same part and declaration, on whichever craft holds the part now (a tower on the launch mount leaves the rocket's craft at lift-off).</summary>
    public bool Is(CatchTarget target)
        => target != null && PartId == target.PartId && ReferenceEquals(Spec, target.Spec);
}

/// <summary>
/// A landing aimed at a catch point: the catcher (a vehicle and the part that carries the point), where the point stands now, and what the craft's own fitting
/// gives the touchdown. Set by SET on a CATCHES row of the TARGETS window, kept by StepCatchAim every guidance step, dropped when the LAND AT site is moved,
/// the catcher is gone, or a wave-off diverts the craft.
/// </summary>
internal sealed class CatchAim
{
    public Vehicle Catcher;
    public uint PartId;
    public CatchPointSpec Spec;
    public IParentBody Body;
    public string Name = "";

    /// <summary>Where the catch point stands, refreshed every step: the site's latitude and longitude and its height above the mean radius.</summary>
    public double LatDeg, LonDeg, AltitudeM;

    /// <summary>The site this aim last wrote to the craft's LAND AT, to tell a site the player moved from one it moved itself.</summary>
    public double SetLatDeg, SetLonDeg;

    /// <summary>The fitting's height above the centre of mass along the thrust axis, m, NaN until measured.</summary>
    public double FittingAboveComM = double.NaN;

    /// <summary>The heading that lays the fitting line along the catch's line, modulo pi (CatchAimRules.LineBaseYaw), NaN when the catch takes any heading.</summary>
    public double YawBase = double.NaN;

    /// <summary>The heading the plan ends at, once one was chosen, so the plans of a descent keep the same one of the two (CatchAimRules.NearestLineYaw).</summary>
    public double YawTarget = double.NaN;

    /// <summary>The nose heading bellyflop flies so the fitting line lies along the catch's line (CatchFallRules.NoseHeading), chosen when bellyflop takes the craft and kept; NaN until then.</summary>
    public double BellyflopNose = double.NaN;

    /// <summary>
    /// The catch comes from a glide (entry guidance's retro burn, the booster's), not from bellyflop: the touchdown plan keeps to the approach band along the open
    /// side (ApproachBand). Set when entry guidance prepares the catch's touchdown, cleared when bellyflop takes the craft.
    /// </summary>
    public bool FromGlide;

    /// <summary>The heading (as YawTarget's) the craft will have once bellyflop's turn to BellyflopNose is done (CatchAimRules.TurnedHeading), refreshed every bellyflop step: the touchdown plan's end heading is chosen nearest it, so both choose the same of the two directions. NaN without one.</summary>
    public double BellyflopTurnedYaw = double.NaN;

    /// <summary>The craft's own height settings from before the catch, given back when it ends.</summary>
    public double KeptVehicleHeightM, KeptEarlyContactM;

    /// <summary>The catcher has reported the craft held at least once; the aim ends when that lapses (the craft released, or caught on a path that did not end it).</summary>
    public bool HeldSeen;

    /// <summary>The re-solves toward the axis this catch has had after a post-plan cut was held by the arms' gate (GuidanceModeGuards.CatchOffArmsReSolves).</summary>
    public int OffArmsReSolves;

    /// <summary>The wave-off's geometry for its budget (CatchWaveOffBudget): the least climb height over the catch point, the ground under it (site frame z), and when they were worked out.</summary>
    public double WaveOffLeastM = double.NaN, WaveOffGroundZ = double.NaN, WaveOffGeometryAt = double.NaN;

    /// <summary>The warning that the plan cannot hold the catch's heading (no roll authority) has been given.</summary>
    public bool RollFreeWarned;

    /// <summary>
    /// Where the plan ends across once the catcher has re-centred on the hull (Api.ExternalContact.Cradled), site frame (x, y), m: the craft's fitting (the pins,
    /// FittingAboveComM up the thrust axis from the centre of mass, where the pads meet the hull) at the first Cradled report, kept for the rest of the aim
    /// (GuidanceWindow.CatchCradle). The plan ends upright, so its centre of mass ends under that place and the hull stays where the pad touched it. Null until
    /// then: the plan ends on the catch's axis.
    /// </summary>
    public double[] CradleAt;

    /// <summary>The catch point where it last stood, with its open side and the keep-out boxes round it (CatchPointRegistry.TryLocate), refreshed every step.</summary>
    public CatchTarget Target;

    /// <summary>The craft's hull for the corridor (GuidanceWindow.RefreshCatchHull), measured twice a second.</summary>
    public AdvancedFlightComputer.Guidance.Scvx.SixDof.CatchHull Hull;
    public bool HullMeasured;
    public long HullNextMs;

    /// <summary>The corridor notes said for this aim, each once.</summary>
    public System.Collections.Generic.HashSet<string> NotesSaid = new(StringComparer.Ordinal);

    /// <summary>The corridor margin through the standby, for the hand-over (CatchMarginTracker).</summary>
    public CatchMarginTracker Margin = new();

    /// <summary>The standby plan last noted into Margin, so each counts once.</summary>
    public object MarginPlan;
}

// Landing on a catch point (AFC menu > TARGETS > CATCHES): the touchdown flown to a catch, and the wave-off (Api.ExternalContact.WaveOff).
public static partial class GuidanceWindow
{
    // The site follows the catch point when it moves this far sideways, m, and a flying plan is solved again past the second figure, or when the point's height moves by the third.
    private const double CatchFollowM = 0.05;
    private const double CatchReplanM = 1.0;
    private const double CatchReplanHeightM = 0.5;

    /// <summary>
    /// SET on a CATCHES row of the TARGETS window: makes the catch point the LAND AT site of <paramref name="vehicle"/>, and flies the landing as a catch: the
    /// plan ends with the craft's fitting just above the point, along the catch's line, braking gently at the end. Returns empty when set, else why not: the craft
    /// is not at the catch's body, has no fitting a mod declares, or a committed deorbit holds the site.
    /// </summary>
    internal static string SetCatchFromTargets(Vehicle vehicle, CatchTarget target)
    {
        if (vehicle == null)
            return "NO CRAFT";
        if (target == null || ReferenceEquals(target.Vehicle, vehicle))
            return "A CRAFT CANNOT CATCH ITSELF";
        if (vehicle.Orbit?.Parent is not IParentBody parent || !ReferenceEquals(parent, target.Body))
            return "CRAFT IS NOT AT " + target.Body.Id.ToUpperInvariant();
        if (!CatchPointRegistry.FittingOf(vehicle, out Part fittingPart, out CatchFittingSpec fittingSpec))
            return "THIS CRAFT HAS NO CATCH FITTING (" + CatchPointFile.FileName + ")";
        VehicleAutopilotState previous = _s;
        try
        {
            _s = VehicleAutopilotState.For(vehicle);
            if (DeorbitTargetLocked)
                return Ui.Logic.PageText.SiteLockedByDeorbit;
            // The catch point must leave the craft's plan end clear of the structure round it: a catch point too low for this craft over its launch mount is refused here.
            if (CatchPointRegistry.TryLocate(target.Vehicle, target.PartId, target.Spec, out CatchTarget located))
            {
                (double3 fittingPoint, _) = CatchPointRegistry.FittingInVehicle(fittingPart, fittingSpec);
                float3 comNow = vehicle.CenterOfMassAsmbF;
                KsaFrameBridge.BodyAxes(vehicle, out _, out _, out double3 mzNow);
                string tooLow = CatchSetCheck(vehicle, located, double3.Dot(fittingPoint - new double3(comNow.X, comNow.Y, comNow.Z), mzNow));
                if (tooLow.Length > 0)
                    return tooLow;
                target = located;
            }
            CatchAim kept = _s.Catch;
            var aim = new CatchAim
            {
                Catcher = target.Vehicle,
                PartId = target.PartId,
                Spec = target.Spec,
                Body = target.Body,
                Name = target.Name,
                LatDeg = target.LatDeg,
                LonDeg = target.LonDeg,
                AltitudeM = target.AltitudeM,
                // During a wave-off the heights flown are its climb's (HoverUpM), not the craft's: the record's kept ones are (CatchWaveOff.KeptVehicleHeightM, B3).
                KeptVehicleHeightM = kept?.KeptVehicleHeightM ?? (_s.CatchWaveOff is { KeptVehicleHeightM: var wh } && double.IsFinite(wh) ? wh : _s.VehicleHeightM),
                KeptEarlyContactM = kept?.KeptEarlyContactM ?? (_s.CatchWaveOff is { KeptEarlyContactM: var we } && double.IsFinite(we) ? we : _s.SiteEarlyContactM),
            };
            aim.Target = target;
            _s.Catch = aim;
            _s.CatchWaveOff = null;
            _s.CatchOffArmsSolving = _s.CatchOffArmsFlying = _s.CatchOffArmsColdPending = false;
            _s.CatchColdRestarts = 0;
            _s.CatchNoPlanDivertAt = double.NaN;
            RetargetVehicleSite(target.LatDeg, target.LonDeg);
            aim.SetLatDeg = _s.SiteLatDeg;
            aim.SetLonDeg = _s.SiteLonDeg;
            StepCatchAimHeights(vehicle, parent, aim);
            _s.LandingStatus = "CATCH SET: " + aim.Name.ToUpperInvariant();
            GuidanceLog.Info(vehicle, FormattableString.Invariant(
                $"LAND AT set to the catch point '{aim.Name}' on '{target.Vehicle.Id}' ({target.LatDeg:F6}, {target.LonDeg:F6}, {target.AltitudeM:F1} m)."));
            return "";
        }
        finally
        {
            _s = previous;
        }
    }

    /// <summary>Whether <paramref name="vehicle"/>'s landing is aimed at a catch point.</summary>
    internal static bool AimsAtCatch(Vehicle vehicle)
        => vehicle != null && VehicleAutopilotState.TryGet(vehicle, out VehicleAutopilotState state) && state.Catch != null;

    /// <summary>
    /// Every guidance step, before the modes: keeps the LAND AT site on the catch point as it stands, the touchdown's heights on the craft's fitting, and acts on a
    /// wave-off. The aim ends when the player moves the site, the catcher or the fitting is gone, or the craft is on another body.
    /// </summary>
    private static void StepCatchAim(Vehicle vehicle, IParentBody parent)
    {
        CatchAim aim = _s.Catch;
        if (aim == null)
        {
            // A wave-off with nothing aimed at a catch asks nothing of this craft.
            if (ExternalContact.IsWaveOff(vehicle))
                ExternalContact.ConsumeWaveOff(vehicle);
            // The legs of a wave-off already begun.
            StepCatchWaveOff(vehicle, parent);
            return;
        }
        if (Math.Abs(_s.SiteLatDeg - aim.SetLatDeg) > 1e-9 || Math.Abs(LandingSiteFile.NormalizeLonDeg(_s.SiteLonDeg - aim.SetLonDeg)) > 1e-9)
        {
            EndCatchAim(vehicle, "LAND AT WAS MOVED");
            return;
        }
        if (!ReferenceEquals(parent, aim.Body))
        {
            EndCatchAim(vehicle, "THE CRAFT LEFT THE CATCH'S BODY");
            return;
        }
        // Held (the tower: both strips bearing): the landing ends on this step (HasTouchedDown); the aim stays, so nothing about the site moves under it. Touchdown guidance ends the aim with the landing;
        // whatever else was flying, the aim ends once the hold lapses.
        if (ExternalContact.IsHeld(vehicle))
        {
            aim.HeldSeen = true;
            return;
        }
        if (aim.HeldSeen)
        {
            EndCatchAim(vehicle, "CAUGHT AND LET GO");
            return;
        }
        if (ExternalContact.IsWaveOff(vehicle))
        {
            ExternalContact.ConsumeWaveOff(vehicle);
            DivertFromCatch(vehicle, parent, aim, "WAVE-OFF");
            return;
        }
        if (!CatchPointRegistry.TryLocate(aim.Catcher, aim.PartId, aim.Spec, out CatchTarget target))
        {
            // A catcher that is gone cannot catch: the craft diverts as from a wave-off.
            DivertFromCatch(vehicle, parent, aim, "THE CATCH POINT IS GONE");
            return;
        }

        // Where the catch stands now, with its open side and the boxes round it: the corridor is built from this at every dispatch (CatchCorridorNow), so a carriage that moves changes only its numbers.
        aim.Target = target;
        double movedM = LandingSiteRules.DistanceM(aim.LatDeg, aim.LonDeg, target.LatDeg, target.LonDeg, parent.MeanRadius);
        double raisedM = Math.Abs(target.AltitudeM - aim.AltitudeM);
        aim.AltitudeM = target.AltitudeM;
        if (movedM > CatchFollowM)
        {
            aim.LatDeg = target.LatDeg;
            aim.LonDeg = target.LonDeg;
            _s.SiteLatDeg = aim.SetLatDeg = target.LatDeg;
            _s.SiteLonDeg = aim.SetLonDeg = target.LonDeg;
        }
        if (_s.Active && (movedM > CatchReplanM || raisedM > CatchReplanHeightM))
        {
            _s.LastReplan = double.NegativeInfinity;
            _s.RefusalRun = 0;
        }

        if (!StepCatchAimHeights(vehicle, parent, aim))
        {
            DivertFromCatch(vehicle, parent, aim, "THE CRAFT LOST ITS CATCH FITTING");
            return;
        }
        RefreshCatchHull(vehicle, aim);
        if (aim.Spec.OverflyM > 0.0 && !CatchApproachRules.CatchFromOpenSide && aim.NotesSaid.Add("overflyM"))
            GuidanceLog.Info(vehicle, FormattableString.Invariant(
                $"Catch: the file's overflyM {aim.Spec.OverflyM:F0} is ignored: falls are aimed on the tower's side (AFC_CATCH_OPEN_SIDE=1 flies it)."));

        // The catch's line in the landing frame, against the fitting's in the craft's model axes: the heading the plan ends at.
        aim.YawBase = double.NaN;
        if (target.Spec.HasLine && CatchPointRegistry.FittingOf(vehicle, out Part part, out CatchFittingSpec fitting) && fitting.HasLine)
        {
            (_, double3 lineVehicle) = CatchPointRegistry.FittingInVehicle(part, fitting);
            KsaFrameBridge.BodyAxes(vehicle, out double3 mx, out double3 my, out _);
            double3 siteCci = SiteDirCciAt(parent, 0) * (parent.MeanRadius + aim.AltitudeM);
            KsaFrameBridge.SiteFrame frame = KsaFrameBridge.BuildSiteFrame(siteCci);
            double3 catchLine = frame.VecToLocal(target.LineCcf.Transform(parent.GetCcf2Cci()));
            if (CatchAimRules.LineBaseYaw(double3.Dot(lineVehicle, mx), double3.Dot(lineVehicle, my), catchLine.X, catchLine.Y, out double baseYaw))
                aim.YawBase = baseYaw;
        }

        // A plan that leaves the roll free (Scvx6DofConfig.TerminalRollFree: too little roll torque to hold one) ends at whatever heading the roll leaves it, not the
        // catch's: the catcher may refuse the roll. Said once, in the status and the log.
        if (double.IsFinite(aim.YawBase) && !aim.RollFreeWarned && _s.Active && _s.Guidance?.TerminalRollFree == true)
        {
            aim.RollFreeWarned = true;
            const string text = "CATCH HEADING NOT HELD: NO ROLL AUTHORITY. THE CATCH MAY WAVE OFF.";
            _s.WarnLanding(text);
            GuidanceLog.Info(vehicle, "the touchdown plan leaves the roll free (too little roll torque to hold a heading), so it cannot end along the catch's line; the catcher may wave the craft off.");
        }
    }

    // The touchdown's heights for a catch: the centre of mass at the plan's end is the fitting's height under it, plus the clearance, and nothing of the ground counts. False when the craft has no fitting any more.
    private static bool StepCatchAimHeights(Vehicle vehicle, IParentBody parent, CatchAim aim)
    {
        if (!CatchPointRegistry.FittingOf(vehicle, out Part part, out CatchFittingSpec fitting))
            return false;
        (double3 point, _) = CatchPointRegistry.FittingInVehicle(part, fitting);
        float3 comF = vehicle.CenterOfMassAsmbF;
        KsaFrameBridge.BodyAxes(vehicle, out _, out _, out double3 mz);
        aim.FittingAboveComM = double3.Dot(point - new double3(comF.X, comF.Y, comF.Z), mz);
        _s.VehicleHeightM = CatchAimRules.VehicleHeightM(aim.FittingAboveComM);
        _s.SiteEarlyContactM = 0.0;
        _s.VehicleHeightStatus = FormattableString.Invariant($"CATCH: FITTING {aim.FittingAboveComM:F1} m ABOVE COM");
        return true;
    }

    /// <summary>
    /// A wave-off: the catch is given up and the craft lands on the catch's divert site, else the nearest pad within CatchAimRules.MaxDivertM, else the ground
    /// under the catch point. The craft's own heights come back, and whichever solver flies takes the new site as a pick from the LAND AT list does.
    /// </summary>
    private static void DivertFromCatch(Vehicle vehicle, IParentBody parent, CatchAim aim, string why)
    {
        // A catch that declares its open side: a late wave-off climbs off the structure first, and the divert lands from the catch point as it stands (BeginWaveOff).
        // Entry guidance's plan, if it holds one, is re-aimed at the divert either way (RetargetEntryAfterWaveOff).
        if (BeginWaveOff(vehicle, parent, aim, why))
        {
            RetargetEntryAfterWaveOff(vehicle);
            return;
        }
        LandingSite pad = CatchAimRules.DivertSite(LandingSiteRegistry.On(parent), aim.Spec?.DivertSiteId ?? "", site => !LandingSiteRegistry.IsCustom(site),
            aim.LatDeg, aim.LonDeg, parent.MeanRadius);
        double lat = pad?.LatDeg ?? aim.LatDeg, lon = pad?.LonDeg ?? aim.LonDeg;
        string where = pad != null ? pad.Name.ToUpperInvariant() : "THE GROUND UNDER THE CATCH";
        EndCatchAim(vehicle, why);
        // A wave-off is not a choice of site the deorbit lock is there to stop: it moves the site whatever holds it.
        if (DeorbitTargetLocked)
        {
            _s.SiteLatDeg = lat;
            _s.SiteLonDeg = lon;
        }
        else
            RetargetVehicleSite(lat, lon);
        // In the sink to contact after the plan's end nothing solves again by itself, and the sink comes straight down: the next 6-DOF step leaves it (Step6DofCore).
        if (_s.Active && _s.SixDofToContact)
            _s.SixDofDivertPending = true;
        string text = $"CATCH {why}: DIVERTING TO {where}";
        _s.WarnLanding(text);
        GuidanceLog.Info(vehicle, FormattableString.Invariant($"{text} ({lat:F6}, {lon:F6})."));
        if (_s.SixDofLogging && _s.Active)
            SixDofLog.Event(_s, SimNow(), text);
        RetargetEntryAfterWaveOff(vehicle);
    }

    // Ends the aim and gives the craft its own heights back: measured on the next refresh, or the typed ones. The site stays on the catch point, so a repeat catch is one SET away.
    private static void EndCatchAim(Vehicle vehicle, string why)
    {
        CatchAim aim = _s.Catch;
        if (aim == null)
            return;
        _s.Catch = null;
        _s.CatchOffArmsSolving = _s.CatchOffArmsFlying = _s.CatchOffArmsColdPending = false;
        if (!_s.VehicleHeightAuto)
        {
            _s.VehicleHeightM = aim.KeptVehicleHeightM;
            _s.SiteEarlyContactM = aim.KeptEarlyContactM;
        }
        _s.VehicleHeightNextMs = 0;
        GuidanceLog.Info(vehicle, $"the landing is no longer aimed at the catch point '{aim.Name}': {why.ToLowerInvariant()}.");
    }

    /// <summary>
    /// The heading the plan ends at for a catch, chosen once nearest the craft's heading and kept: true and the yaw when the catch takes the fitting line along a direction.
    /// Under bellyflop, nearest the heading its turn to the catch's line ends at (CatchAim.BellyflopTurnedYaw), so the two choose the same of the two directions.
    /// </summary>
    private static bool CatchTerminalYaw(double[] x, out double yaw)
    {
        yaw = double.NaN;
        CatchAim aim = _s.Catch;
        if (aim == null || !double.IsFinite(aim.YawBase))
            return false;
        double current = double.IsFinite(aim.YawTarget) ? aim.YawTarget
            : double.IsFinite(aim.BellyflopTurnedYaw) ? aim.BellyflopTurnedYaw
            : 2.0 * Math.Atan2(x[9], x[6]);
        yaw = CatchAimRules.NearestLineYaw(current, aim.YawBase);
        aim.YawTarget = yaw;
        return double.IsFinite(yaw);
    }

    /// <summary>
    /// THE CRADLE. Once a pad bears on the hull the catcher may take the hull's place as its new centre and close the other arm onto it (KSAStarbase's first-touch
    /// re-centre), and it says so every frame with Api.ExternalContact.Cradled. From the first such report the plan ends across where the craft's fitting was then
    /// (CatchAimRules.FittingAt: the pins, at the pads' height, not the centre of mass: the catcher closes about the hull it measured, and the plan ends upright, so
    /// a CoM latch would stand the hull up 12.8 sin(tilt) m off the touching pad, 0.9 m at the 4 deg of the 13:xx flights at pins 1 m), so each re-solve stops
    /// pulling it back to the axis the arms have left: 0.4 m in the last second is about 80 kN on a 100 t ship, against a pad spring
    /// capped at 15 kN, and AFC would drag the hull off the touching pad into the far one (Scvx --catch-approach; KSAStarbase CatchSim, rails 0.094/0.111 against
    /// 0.096/0.096 heeded). Heading, end sink and the corridor's rows are kept, and nothing is cut: the tower's Held still ends the landing. Kept for the rest of the
    /// aim, as the catcher keeps its new centre; a wave-off's climb latches nothing. Returns the end's place across, or null for the axis.
    /// </summary>
    private static double[] CatchCradle(Vehicle vehicle, double[] x, double now)
    {
        CatchAim aim = _s.Catch;
        if (aim == null || x == null || x.Length < 2)
            return null;
        if (aim.CradleAt == null && !CatchWaveOffClimbing && ExternalContact.IsCradled(vehicle) && double.IsFinite(x[0]) && double.IsFinite(x[1]))
        {
            // The pins' place; the centre of mass only when there is no attitude or fitting height to find them by.
            double px = x[0], py = x[1];
            if (x.Length >= 10 && CatchAimRules.FittingAt(x[0], x[1], x[2], x[6], x[7], x[8], x[9], aim.FittingAboveComM, out double fx, out double fy, out _)
                && double.IsFinite(fx) && double.IsFinite(fy))
            {
                px = fx;
                py = fy;
            }
            aim.CradleAt = [px, py];
            string text = FormattableString.Invariant(
                $"CATCH: CRADLED: THE CATCHER HAS TAKEN THE HULL AS ITS CENTRE; THE PLAN NOW ENDS UPRIGHT UNDER WHERE THE PINS ARE, {Math.Sqrt(px * px + py * py):F2} m OFF THE AXIS ({px:F2}, {py:F2}; the centre of mass {x[0]:F2}, {x[1]:F2}).");
            SixDofLog.Event(_s, now, text);
            GuidanceLog.Info(vehicle, "Touchdown guidance: " + text);
        }
        return aim.CradleAt;
    }
}
