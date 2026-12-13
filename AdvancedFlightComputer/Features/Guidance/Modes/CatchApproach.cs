#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using AdvancedFlightComputer.Guidance.Scvx.Bellyflop;
using System;
using System.Collections.Generic;
using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;
using Brutal.Numerics;
using KSA;

/// <summary>The legs of a catch's wave-off: a late one climbs to a hover off the structure first, then diverts; an early one diverts at once.</summary>
internal enum CatchWaveOffPhase
{
    Climb,
    Divert,
}

/// <summary>
/// A waved-off catch, kept after the aim has ended (EndCatchAim): every gate on VehicleAutopilotState.Catch reads the landing again (legs, the craft's heights,
/// the ground, G-FOLD), and this record carries only what the legs need: the structure's boxes where they stand, the hover point and the apron, both from the
/// catch point as it stood at the wave-off, and the leg flown. Ends at touchdown, when LAND AT is moved, or CatchWaveOffMaxS after it began.
/// </summary>
internal sealed class CatchWaveOff
{
    public Vehicle Catcher;
    public uint PartId;
    public CatchPointSpec Spec;
    public IParentBody Body;
    public string Name = "";
    public CatchWaveOffPhase Phase;
    public double StartTime;
    /// <summary>The catch point's height above the mean radius at the wave-off: the climb's "ground".</summary>
    public double CatchAltitudeM;
    /// <summary>The climb's hover point, latitude and longitude, and its CoM height above the catch point.</summary>
    public double HoverLatDeg, HoverLonDeg, HoverUpM;
    /// <summary>The divert's landing: latitude and longitude, and what to call it.</summary>
    public double ApronLatDeg, ApronLonDeg;
    public string ApronName = "";
    /// <summary>The structure's boxes where they stand now (re-located every step while the catcher stands).</summary>
    public IReadOnlyList<LocatedBox> Boxes = [];
    public CatchHull Hull;
    /// <summary>The site this record last wrote to LAND AT, to tell a site the player moved.</summary>
    public double SetLatDeg, SetLonDeg;
    /// <summary>
    /// The craft's own heights, as the aim kept them (CatchAim.KeptVehicleHeightM, KeptEarlyContactM): given back for the divert and when the record ends, and kept
    /// by a catch SET while it stands (SetCatchFromTargets). NaN for none.
    ///  WHY (2026-12-06 review, B3). The climb sets VehicleHeightM to HoverUpM and nothing gave the craft's back: with VEHICLE HEIGHT on manual the refresh never writes
    ///  it, so the divert planned its centre of mass HoverUpM (40 m) over the apron and the drop rule cut there; with auto, the divert engaged on it (or, early, on
    ///  the catch's own negative height) before the next measurement. A SET during the climb also kept HoverUpM as the craft's height.
    /// </summary>
    public double KeptVehicleHeightM = double.NaN, KeptEarlyContactM = double.NaN;
}

public static partial class GuidanceWindow
{
    /// <summary>A wave-off record ends this long after the wave-off, s, whatever has happened.</summary>
    private const double CatchWaveOffMaxS = 120.0;

    /// <summary>The climb is done within this of its hover point, m.</summary>
    private const double CatchWaveOffArrivedM = 5.0;

    /// <summary>The longest the climb leg flies before the divert begins anyway, s.</summary>
    private const double CatchWaveOffClimbMaxS = 30.0;

    /// <summary>A diverting craft's ground point keeps this clear of every box beyond its own radius, m (or the site's usable radius when larger).</summary>
    private const double CatchDivertClearM = 5.0;

    /// <summary>How often the craft's hull is measured for the corridor, ms, as the vehicle height is.</summary>
    private const long CatchHullRefreshMs = 500;

    /// <summary>Whether the wave-off's climb leg flies: the cut and plan-end rules are suspended and the craft's own heights wait (VehicleAutopilotState.CatchWaveOff).</summary>
    internal static bool CatchWaveOffClimbing => _s.CatchWaveOff is { Phase: CatchWaveOffPhase.Climb };

    // ------------------------------------------------------------------ the corridor

    /// <summary>The craft's hull for the corridor, measured twice a second: CoM to its lowest and highest points along the thrust axis and its reach off the axis (KsaVehicleHeight), with the fitting's height. Kept when a measure fails.</summary>
    private static void RefreshCatchHull(Vehicle vehicle, CatchAim aim)
    {
        long now = GuidanceClock.NowMs;
        if (aim.HullMeasured && now < aim.HullNextMs)
            return;
        aim.HullNextMs = now + CatchHullRefreshMs;
        if (KsaVehicleHeight.TryMeasure(vehicle, out KsaVehicleHeight.Result h) && h.TopM > 0.0 && h.RadiusM > 0.0)
        {
            var measured = new CatchHull(Math.Max(h.DeployedM, h.CurrentM), h.TopM, h.RadiusM, double.IsFinite(aim.FittingAboveComM) ? aim.FittingAboveComM : 0.0);
            aim.Hull = measured with { PointRadiiM = CatchCorridorBuilder.PointRadii(measured, h.Sections ?? []) };
            aim.HullMeasured = true;
        }
        else if (!aim.HullMeasured)
        {
            // Nothing to measure: a hull twice the fitting's height long and 5 m round, said once.
            double f = double.IsFinite(aim.FittingAboveComM) ? Math.Abs(aim.FittingAboveComM) : 10.0;
            aim.Hull = new CatchHull(2.0 * f + 5.0, f + 5.0, 5.0, double.IsFinite(aim.FittingAboveComM) ? aim.FittingAboveComM : 0.0);
            CatchNoteOnce(vehicle, aim.NotesSaid, "THE CRAFT'S HULL COULD NOT BE MEASURED: THE CATCH CORRIDOR ASSUMES " + FormattableString.Invariant($"{aim.Hull.LDownM:F0} m UNDER THE COM, {aim.Hull.LUpM:F0} m OVER IT, {aim.Hull.RadiusM:F0} m ROUND"));
        }
    }

    /// <summary>Says a corridor note once per aim, in the game log and the 6-DOF events.</summary>
    private static void CatchNoteOnce(Vehicle vehicle, HashSet<string> said, string note)
    {
        if (said == null || !said.Add(note))
            return;
        GuidanceLog.Info(vehicle, "Catch: " + note.ToLowerInvariant() + ".");
        if (_s.SixDofLogging && _s.Active)
            SixDofLog.Event(_s, SimNow(), "CATCH: " + note);
    }

    /// <summary>The touchdown's site frame: the one its plans are in, its origin the site at SiteTerrainHeight (the catch point, for a catch).</summary>
    private static KsaFrameBridge.SiteFrame TouchdownSiteFrame(IParentBody parent)
        => KsaFrameBridge.BuildSiteFrame(SiteDirCciAt(parent, 0) * (parent.MeanRadius + SiteTerrainHeight(parent)));

    /// <summary>The catch's open side in a site frame, horizontal and unit, or NaN for none (CatchTarget.OpenCcf): the side the funnel opens toward (FunnelWall.OpenK).</summary>
    private static (double X, double Y) SiteOpenSide(IParentBody parent, KsaFrameBridge.SiteFrame frame, CatchTarget target)
    {
        if (target == null || !double.IsFinite(target.OpenCcf.X))
            return (double.NaN, double.NaN);
        double3 o = frame.VecToLocal(target.OpenCcf.Transform(parent.GetCcf2Cci()));
        double l = Math.Sqrt(o.X * o.X + o.Y * o.Y);
        return l > 0.1 ? (o.X / l, o.Y / l) : (double.NaN, double.NaN);
    }

    /// <summary>The boxes in a site frame, raw, as the corridor's spec takes them.</summary>
    private static CatchSiteBox[] SiteBoxes(IParentBody parent, KsaFrameBridge.SiteFrame frame, IReadOnlyList<LocatedBox> boxes)
    {
        if (boxes == null || boxes.Count == 0)
            return [];
        doubleQuat toCci = parent.GetCcf2Cci();
        var result = new CatchSiteBox[boxes.Count];
        for (int i = 0; i < boxes.Count; i++)
        {
            LocatedBox b = boxes[i];
            double3 c = frame.PosToLocal(b.CenterCcf.Transform(toCci));
            double3 a = frame.VecToLocal(b.AlongCcf.Transform(toCci));
            double3 u = frame.VecToLocal(b.UpCcf.Transform(toCci));
            result[i] = new CatchSiteBox(b.Name, [c.X, c.Y, c.Z], [a.X, a.Y, a.Z], [u.X, u.Y, u.Z], b.HalfAlongM, b.HalfAcrossM, b.HalfUpM, b.MarginM) { ApproachOnly = b.ApproachOnly };
        }
        return result;
    }

    /// <summary>
    /// The corridor's spec in the touchdown's site frame: the catch's funnel, capture box, upright window and envelope, and the boxes where they stand now, for the
    /// approach; the boxes alone for a wave-off's legs. Null when there is nothing to keep to.
    /// </summary>
    private static CatchCorridorSpec CatchCorridorSpecNow(IParentBody parent, out CatchHull hull, out HashSet<string> notes)
    {
        hull = default;
        notes = null;
        KsaFrameBridge.SiteFrame frame = TouchdownSiteFrame(parent);
        if (_s.Catch is { } aim && ReferenceEquals(parent, aim.Body))
        {
            CatchPointSpec s = aim.Spec;
            CatchSiteBox[] boxes = SiteBoxes(parent, frame, aim.Target?.KeepOuts);
            (double openX, double openY) = SiteOpenSide(parent, frame, aim.Target);
            hull = aim.Hull;
            notes = aim.NotesSaid;
            // AFC_X_APPROACH_DECEL / _END_SPEED (harness experiments, TouchdownSwitches): the approach envelope in place of the file's; the file's while unset.
            double approachDecel = s == null ? 0.0 : double.IsNaN(TouchdownSwitches.ApproachDecelMs2) ? s.ApproachDecelMs2 : TouchdownSwitches.ApproachDecelMs2;
            double approachEnd = s == null ? 0.0 : TouchdownSwitches.ApproachEndSpeedMs > 0.0 ? TouchdownSwitches.ApproachEndSpeedMs : s.ApproachEndSpeedMs;
            if (s == null || (s.Funnel == null && !double.IsFinite(s.UprightTiltDeg) && !(approachDecel > 0.0) && boxes.Length == 0) || !aim.HullMeasured && hull.RadiusM <= 0.0)
                return null;
            // AFC's own late tilt price where the file declares no upright window (CatchAimRules.WithLateTilt).
            return CatchAimRules.WithLateTilt(new CatchCorridorSpec
            {
                FunnelR0 = s.Funnel?.RadiusM ?? double.NaN,
                FunnelS0 = s.Funnel == null ? double.NaN : TouchdownSwitches.FunnelSlope > 0.0 ? TouchdownSwitches.FunnelSlope : s.Funnel.Slope,
                FunnelNeckM = s.Funnel?.NeckM ?? 0.0,
                FunnelTopM = s.Funnel?.TopM ?? double.NaN,
                FunnelRTopM = s.Funnel?.RadiusTopM ?? double.NaN,
                FunnelOpenX = openX,
                FunnelOpenY = openY,
                FunnelOpenFlare = TouchdownSwitches.FunnelFlare > 0.0 ? TouchdownSwitches.FunnelFlare : s.Funnel?.OpenFlare ?? 1.0,
                CaptureAlongM = s.Capture?.AlongM ?? double.NaN,
                CaptureAcrossM = s.Capture?.AcrossM ?? double.NaN,
                CaptureBandBottomM = s.Capture?.BandBottomM ?? double.NaN,
                CaptureBandTopM = s.Capture?.BandTopM ?? double.NaN,
                UprightTiltDeg = s.UprightTiltDeg,
                UprightAboveM = s.UprightAboveM,
                UprightRampM = s.UprightRampM,
                ApproachDecelMs2 = approachDecel,
                ApproachEndSpeedMs = approachEnd,
                ApproachBand = aim.FromGlide,
                Boxes = boxes,
            });
        }
        if (_s.CatchWaveOff is { } w && ReferenceEquals(parent, w.Body) && w.Boxes.Count > 0)
        {
            hull = w.Hull;
            return new CatchCorridorSpec { Boxes = CatchApproachRules.Structure(SiteBoxes(parent, frame, w.Boxes)) };
        }
        return null;
    }

    /// <summary>
    /// The catch corridor's numbers for a dispatch (Ksa6DofInputs.Catch): <paramref name="tighten"/> 1 for the standby, 0 as flown. Null for a landing that is not a catch
    /// and has no wave-off boxes. The notes the build makes (a narrowed funnel, a capped box) are said once.
    /// </summary>
    internal static CatchCorridorValues CatchCorridorNow(Vehicle vehicle, IParentBody parent, double tighten)
    {
        if (vehicle == null || parent == null)
            return null;
        CatchCorridorSpec spec = CatchCorridorSpecNow(parent, out CatchHull hull, out HashSet<string> said);
        if (spec == null)
            return null;
        var notes = new List<string>();
        // The mass floor for the approach only: dry plus 1 % of the propellant.
        double floor = _s.Catch != null ? vehicle.TotalMass - vehicle.PropellantMass + 0.01 * vehicle.PropellantMass : 0.0;
        // The upright window at the lower end of each node's interval once touchdown guidance flies (tighten 0), at the node on the standby's (CatchCorridorValues.UprightAtIntervalLow).
        CatchCorridorValues values = CatchCorridorBuilder.Build(spec, hull, _s.SixDofTargetComAltM, _s.SixDofTiltDeg, tighten, floor, notes, CatchAimRules.ApproachClearanceM,
                                                                uprightAtIntervalLow: tighten <= 0.0);
        if (values.Band is { On: true } band)
            notes.Add(FormattableString.Invariant(
                $"APPROACH BAND ALONG THE OPEN SIDE: WITHIN {band.Half(0.0):F0} m OF THE LINE AT THE CATCH, {band.Half(100.0):F0} m AT 100 m, {band.Half(1000.0):F0} m AT 1000 m (SOFT)"));
        foreach (string note in notes)
            CatchNoteOnce(vehicle, said, note);
        return values;
    }

    /// <summary>
    /// The point boostback, its glide and entry guidance aim at, CCF, on the sphere of <paramref name="siteRadius"/>: the LAND AT site, or for a catch
    /// CatchApproachRules.RetroAimOutM out on the catch's open side. The site itself is never moved (StepCatchAim would take that for the player's and end the catch),
    /// and touchdown guidance still lands on the catch point.
    /// </summary>
    internal static double3 ReturnAimCcf(IParentBody parent, double siteRadius)
    {
        double3 up = SiteDirCcf();
        if (!CatchOpenCcf(parent, up, out double3 open))
            return up * siteRadius;
        return double3.Normalize(up * siteRadius + open * CatchApproachRules.RetroAimOutM) * siteRadius;
    }

    /// <summary>The aim offset of <see cref="ReturnAimCcf"/> in a site frame at the catch point, m (z is 0), or zero for a landing.</summary>
    internal static double2 ReturnAimLocal(IParentBody parent, KsaFrameBridge.SiteFrame frame)
        => CatchOpenLocal(parent, frame, out double3 open) ? new double2(open.X, open.Y) * CatchApproachRules.RetroAimOutM : default;

    // The catch's open side in CCF, horizontal at the site and unit; false without an aimed catch that declares one.
    private static bool CatchOpenCcf(IParentBody parent, double3 up, out double3 open)
    {
        open = default;
        if (_s.Catch?.Target is not { } target || !double.IsFinite(target.OpenCcf.X) || !ReferenceEquals(parent, target.Body))
            return false;
        double3 o = target.OpenCcf - up * double3.Dot(target.OpenCcf, up);
        if (o.Length() < 0.2)
            return false;
        open = double3.Normalize(o);
        return true;
    }

    /// <summary>The catch's open side in a site frame, horizontal and unit; false without an aimed catch that declares one.</summary>
    private static bool CatchOpenLocal(IParentBody parent, KsaFrameBridge.SiteFrame frame, out double3 open)
    {
        open = default;
        if (_s.Catch?.Target is not { } target || !double.IsFinite(target.OpenCcf.X) || !ReferenceEquals(parent, target.Body))
            return false;
        double3 o = frame.VecToLocal(target.OpenCcf.Transform(parent.GetCcf2Cci()));
        o = new double3(o.X, o.Y, 0.0);
        if (o.Length() < 0.2)
            return false;
        open = double3.Normalize(o);
        return true;
    }

    /// <summary>
    /// The offset bellyflop's planner state takes from the craft's (CatchApproachRules.BellyflopAimOffset), site frame: BELLYFLOP AIM SHORT along the bearing for a landing,
    /// on the tower's side of the catch point for a catch that declares its open side (CatchApproachRules.CatchFromOpenSide).
    /// </summary>
    private static double3 BellyflopAimOffset(IParentBody parent, KsaFrameBridge.SiteFrame frame, double3 bearing)
    {
        CatchOpenLocal(parent, frame, out double3 open);
        (double x, double y) = CatchApproachRules.BellyflopAimOffset(BellyflopAimShortM(), bearing.X, bearing.Y, open.X, open.Y, _s.Catch?.Spec?.OverflyM ?? 0.0,
            CatchApproachRules.CatchFromOpenSide);
        return new double3(x, y, 0.0);
    }

    /// <summary>
    /// The aim offset's part along an approach on <paramref name="bearing"/>, m: what the entry's range target adds to the predicted fall. BELLYFLOP AIM SHORT for a landing; for a
    /// catch's aim its share along the bearing, negative where the aim lies beyond the catch point. With no bearing yet (the deorbit's first aim, before there is a fall
    /// to predict) a catch's share is not known, either way round, and is left out.
    /// </summary>
    private static double BellyflopAimAlongM(IParentBody parent, KsaFrameBridge.SiteFrame frame, double3 bearing)
    {
        if (bearing.Length() < 0.5)
            return CatchOpenLocal(parent, frame, out _) ? 0.0 : BellyflopAimShortM();
        double3 offset = BellyflopAimOffset(parent, frame, bearing);
        return CatchApproachRules.AlongTrack((offset.X, offset.Y), bearing.X, bearing.Y);
    }

    /// <summary>
    /// What turns a catch's fall, for CatchFallRules, as it stands now: the open side and the line from the catch point, in the site frame; the craft's fitting line along its
    /// nose (KSA +X) and its span (belly x nose). All zero for a landing; a line only where the craft has a fitting line to lay on it.
    /// </summary>
    private static CatchFallSite CatchFallSiteNow(Vehicle vehicle, IParentBody parent, KsaFrameBridge.SiteFrame frame, double3 bellyBody)
    {
        if (_s.Catch is not { Target: { } target } aim)
            return default;
        CatchOpenLocal(parent, frame, out double3 open);
        double3 line = default;
        double fittingNose = 0.0, fittingSpan = 0.0;
        if (double.IsFinite(aim.YawBase) && target.Spec.HasLine && CatchPointRegistry.FittingOf(vehicle, out Part part, out CatchFittingSpec fitting) && fitting.HasLine)
        {
            (_, double3 fittingLine) = CatchPointRegistry.FittingInVehicle(part, fitting);
            var noseBody = new double3(1, 0, 0);
            (fittingNose, fittingSpan) = (double3.Dot(fittingLine, noseBody), double3.Dot(fittingLine, double3.Cross(bellyBody, noseBody)));
            line = frame.VecToLocal(target.LineCcf.Transform(parent.GetCcf2Cci()));
        }
        return new CatchFallSite(open.X, open.Y, line.X, line.Y, fittingNose, fittingSpan, CatchApproachRules.CatchFromOpenSide);
    }

    /// <summary>The nose's heading over the ground as flown, radians from east, site frame; NaN within about 12 deg of the vertical.</summary>
    private static double BellyflopNoseNow(Vehicle vehicle, KsaFrameBridge.SiteFrame frame)
    {
        double3 nose = frame.VecToLocal(double3.UnitX.Transform(KsaFrameBridge.BodyToCci(vehicle)));
        return Math.Sqrt(nose.X * nose.X + nose.Y * nose.Y) > 0.2 ? Math.Atan2(nose.Y, nose.X) : double.NaN;
    }

    /// <summary>
    /// THE WINGS ALONG THE CATCH'S LINE BEFORE THE FLIP. The heading the nose ends at (CatchFallRules.NoseHeading) is chosen at the take-over and kept (CatchAim.BellyflopNose), so
    /// the craft falls to the flip with its fitting line already along the catch's line, as a ground landing comes to the flip already at the heading it lands at, and
    /// the touchdown plan has no roll left to make upright. A Starship's pins are its wing line: held along the bearing they reached the hand-over 46 deg off the tower's
    /// rails, and the plan rolled them on only in its last 5-8 s (2026-11-29 10:46 and 10:50). The nose turns there once it may (StepCatchNoseTurn). The heading the craft
    /// will have once turned is left for the touchdown plan's end heading to choose nearest (CatchAim.BellyflopTurnedYaw). Says once where the fall is aimed and where
    /// the nose will point.
    /// </summary>
    private static void KeepCatchNose(Vehicle vehicle, IParentBody parent, KsaFrameBridge.SiteFrame frame, BellyflopState bf, in CatchFallSite fall, double[] x14,
                                      double noseTo, double noseNow)
    {
        CatchAim aim = _s.Catch;
        double bearing = Math.Atan2(bf.BearingLocal.Y, bf.BearingLocal.X);
        if (!double.IsFinite(aim.BellyflopNose))
        {
            double3 offset = BellyflopAimOffset(parent, frame, bf.BearingLocal);
            GuidanceLog.Info(vehicle, FormattableString.Invariant(
                $"Bellyflop, the catch: {CatchFallRules.AimText(fall, (offset.X, offset.Y))}; the nose turns to {noseTo * 180.0 / Math.PI:F0} deg from east once overhead, {CatchFallRules.NoseOffDeg(noseTo, bearing, noseNow):F0} deg from where it points now (the bearing is {bearing * 180.0 / Math.PI:F0} deg)."));
        }
        aim.BellyflopNose = noseTo;
        aim.FromGlide = false;
        // Where the craft's heading will be once the nose has turned there: its nose's heading now, and its heading as the touchdown plan reads it once upright, off
        // the model body +X itself (CatchAimRules.BodyXHeading), which bellyflop's bank does not move; 2 atan2(qz, qw) carries the bank in full while belly first.
        double headingNow = CatchAimRules.BodyXHeading(x14[6], x14[7], x14[8], x14[9]);
        if (!double.IsFinite(headingNow))
            headingNow = 2.0 * Math.Atan2(x14[9], x14[6]);
        if (double.IsFinite(noseNow))
            aim.BellyflopTurnedYaw = CatchAimRules.TurnedHeading(headingNow, noseNow, noseTo);
    }

    /// <summary>Latches the nose's turn to the catch's line once the craft is overhead, or at the latest (CatchDescent.NoseTurnDue), and says so once.</summary>
    private static void StepCatchNoseTurn(Vehicle vehicle, IParentBody parent, KsaFrameBridge.SiteFrame frame, BellyflopState bf, double[] x, double noseTo, double noseNow, double now)
    {
        if (bf.CatchNoseTurned)
            return;
        // The aim flown: the rule's, or where touchdown has moved it (BellyflopAimOffsetNow).
        double3 offset = double.IsFinite(bf.TouchdownAim.X) ? bf.TouchdownAim : BellyflopAimOffset(parent, frame, bf.BearingLocal);
        double[] fromAim = CatchFallRules.AimState(x, offset.X, offset.Y);
        double left = bf.Plan != null ? bf.Plan.EndTime - now : double.NaN;
        double turnDeg = CatchFallRules.NoseOffDeg(noseTo, Math.Atan2(bf.BearingLocal.Y, bf.BearingLocal.X), noseNow);
        if (!CatchDescent.NoseTurnDue(fromAim, left, _s.OrbitalEntryBellyflopTouchdown ? _s.OrbitalEntryBellyflopTouchdownS : 0.0, turnDeg, Math.Max(_s.OrbitalEntryRollRateDegS, 1.0)))
            return;
        bf.CatchNoseTurned = true;
        GuidanceLog.Info(vehicle, FormattableString.Invariant(
            $"Bellyflop: the nose turns {turnDeg:F0} deg to the catch's line at {x[2]:F0} m, {Math.Sqrt(fromAim[0] * fromAim[0] + fromAim[1] * fromAim[1]):F0} m from the aim at {Math.Sqrt(x[3] * x[3] + x[4] * x[4]):F1} m/s over the ground, {left:F0} s from bellyflop's ground."));
    }

    /// <summary>
    /// Says where a catch's fall is, from the catch point, and how far its nose is off the heading it is to point (<paramref name="when"/>: as touchdown guidance starts to
    /// plan, and as it takes the craft). With <paramref name="warn"/>, also in the LAND status for a nose more than CatchFallRules.NoseOffWarnDeg off. It holds nothing back.
    /// </summary>
    private static void SayCatchFallPlace(Vehicle vehicle, IParentBody parent, string when, bool warn)
    {
        if (_s.Catch is not { } aim)
            return;
        KsaFrameBridge.SiteFrame frame = BellyflopSiteFrame(parent, out _);
        double3 held = _s.OrbitalEntry.Bellyflop.BearingLocal;
        double noseNow = BellyflopNoseNow(vehicle, frame), bearing = Math.Atan2(held.Y, held.X);
        double offDeg = CatchFallRules.NoseOffDeg(aim.BellyflopNose, bearing, noseNow);
        GuidanceLog.Info(vehicle, $"Bellyflop, the catch, as {when}: {CatchFallRules.PlaceText(KsaFrameBridge.ToModelState(vehicle, frame), aim.BellyflopNose, bearing, noseNow)}.");
        if (warn && offDeg > CatchFallRules.NoseOffWarnDeg)
            _s.WarnLanding(FormattableString.Invariant($"CATCH: THE NOSE IS {offDeg:F0} deg OFF THE WAY TO THE CATCH AS TOUCHDOWN GUIDANCE STARTS TO PLAN THE FLIP."));
    }

    /// <summary>
    /// The standby's corridor margin for the hand-over: each standby plan published once into the aim's tracker (CatchMarginTracker), the first said when the corridor is
    /// not met from here at all. True when the margin runs low. False without a catch. The tracker reads the corridor's geometry alone (CatchApproachRules.MarginReading):
    /// a plan under the mass floor is a flag, not a margin, and hands nothing over by itself.
    /// </summary>
    private static bool NoteCatchMargin(Vehicle vehicle, Ksa6DofPlan plan, double heightM)
    {
        CatchAim aim = _s.Catch;
        if (aim == null || plan == null)
            return false;
        if (!ReferenceEquals(plan, aim.MarginPlan))
        {
            aim.MarginPlan = plan;
            CatchExcess e = plan.CatchExcess ?? CatchExcess.None;
            // The note reads the whole excess, the mass floor's flag with it, as it did before the margin read the geometry alone: a first plan short of propellant
            // only is still said (the 2026-11-29 04:24 flights', 403-1277 kg short).
            bool firstPlan = aim.Margin.Fresh;
            if (aim.Margin.Note(CatchApproachRules.MarginReading(e)) || (firstPlan && e.Worst >= CatchMarginTracker.NotMetAt))
                CatchNoteOnce(vehicle, aim.NotesSaid, FormattableString.Invariant(
                    $"THE CATCH CORRIDOR IS NOT MET FROM HERE ({heightM:F0} m): {e.Family} AT NODE {e.Node}, FUNNEL {e.FunnelM:F1} m, BOXES {e.KeepOutM:F1} m, TILT {e.UprightDeg:F1} deg, SPEED {e.EnvelopeMs:F1} m/s, PROPELLANT {e.MassKg:F0} kg SHORT"));
        }
        return aim.Margin.Low;
    }

    /// <summary>The hand-over's reason when the corridor margin ran low, for the log: the geometry's share used, and the mass floor's shortfall beside it.</summary>
    private static string CatchMarginText(Ksa6DofPlan plan)
    {
        CatchExcess e = plan?.CatchExcess ?? CatchExcess.None;
        return FormattableString.Invariant($"ITS CATCH MARGIN LOW ({e.GeometryWorst:F2} OF IT USED, {e.GeometryFamily} AT NODE {e.GeometryNode}: FUNNEL {e.FunnelM:F1} m, BOXES {e.KeepOutM:F1} m, TILT {e.UprightDeg:F1} deg, SPEED {e.EnvelopeMs:F1} m/s, PROPELLANT {e.MassKg:F0} kg SHORT).");
    }

    // ------------------------------------------------------------------ the hand-over, shared by every mode that hands a catch to touchdown before ignition

    // Bellyflop (the flip) and entry guidance's glide (the retro burn, CatchApproachRules.RetroCatchHandoverDue) both hand a catch to touchdown guidance before any
    // engine lights, from a standby that solves the catch's problem. What a catch adds to that hand-over is here once, so both fly it the same: the history and the
    // margin start afresh with each standby, every published plan is noted for its ignition's commitment, and the plan's own rules wait for a committed ignition.

    /// <summary>A catch standby's state for the hand-over starts afresh: the cold restarts, the corridor margin, the plans' ignition history, the hold said, the ignition search.</summary>
    private static void ResetCatchStandby()
    {
        _s.CatchColdRestarts = 0;
        ResetCatchHandoverHistory();
        ResetIgnitionSearch();
    }

    /// <summary>The margin and the ignition history go with a standby that is stopped, so a retry cannot hand over on a stale one.</summary>
    private static void ResetCatchHandoverHistory()
    {
        _s.Catch?.Margin.Reset();
        _s.CatchStandbyIgnitions.Reset();
        _s.CatchHandoverHeldWhy = CatchPlanHold.None;
    }

    /// <summary>
    /// A catch: every plan the standby publishes, once, for whether its ignition is committed (CatchIgnitionCommit), over CommitWindowLeads of the hand-over's lead
    /// <paramref name="beforeIgnitionS"/> (at least the ignition lock's: a lead set to nothing still needs plans to judge). Nothing without a catch.
    /// </summary>
    private static void NoteCatchStandbyIgnition(double beforeIgnitionS)
    {
        if (_s.Catch != null && _s.Guidance?.Published is { } published)
            _s.CatchStandbyIgnitions.Note(published, published.SolvedAt, published.HasCoast ? published.IgnitionTime : published.SolveTime,
                CatchApproachRules.CommitWindowLeads * Math.Max(beforeIgnitionS, _s.Guidance.IgnitionLockS));
    }

    /// <summary>
    /// A CATCH'S PLAN RULES (the ignition less the lead, the turn-away) only on a COMMITTED IGNITION: whether the standby plan's ignition is committed, the turn-away
    /// time the rule may use (<paramref name="turnAway"/>, or never while it is not), and what holds it. With the feasibility-first ignition (IgnitionSearchRules.On),
    /// committed while a search's ignition is locked on the plan (StepIgnitionSearch), so not from a standby restart, which drops the lock (DropIgnitionLock), to the next
    /// search's answer; without it, the plans' history (CatchIgnitionCommit)
    /// or a probe's NO LATER IGNITION, whose ignition cannot slide with the clock, its turn-away still waiting for the history.
    ///  WHY (2026-11-29 17:29-18:44): six of nine catches handed over 23-25 s before bellyflop's ground on plans lit about 5 s ahead with 35-56 s burns, their ignitions
    ///  moving with the clock; three crashed. Offline (--catch-flown --standby-probe) the probes' plans turned away at 953-1169 m, 200-450 m above the flown hand-overs.
    /// </summary>
    private static bool CatchHandoverCommitted(double turnAway, out double turnAwayRule, out CatchPlanHold hold)
    {
        bool history = _s.CatchStandbyIgnitions.Committed;
        bool committed = history || _s.Guidance?.IgnitionCapArmed == true;
        turnAwayRule = history ? turnAway : double.PositiveInfinity;
        if (IgnitionSearchRules.On)
        {
            committed = IgnitionSearchRules.Committed(_s.IgnitionSearchLockedAt);
            turnAwayRule = committed ? turnAway : double.PositiveInfinity;
        }
        hold = CatchApproachRules.CatchPlanHoldWhy(committed);
        return committed;
    }

    /// <summary>The corridor's pattern for a solver build (Ksa6DofSetup.TryBuild): null for none, which builds exactly a landing's problem.</summary>
    internal static CatchCorridorLayout CatchLayoutNow(Vehicle vehicle, IParentBody parent)
        => CatchCorridorNow(vehicle, parent, 0.0) is { } v && CatchCorridorLayout.Of(v) is { Any: true } layout ? layout : null;

    /// <summary>
    /// SET's check of a catch for this craft: with its hull measured, the plan's end (the CoM on the catch's vertical, upright) must be clear of every box grown for the
    /// craft, or the catch point is too low over that structure; empty when it is. Also says once when the catcher leans, which the corridor does not follow.
    /// </summary>
    private static string CatchSetCheck(Vehicle vehicle, CatchTarget target, double fittingAboveComM)
    {
        IParentBody body = target.Body;
        double3 siteCci = target.PointCcf.Transform(body.GetCcf2Cci());
        KsaFrameBridge.SiteFrame frame = KsaFrameBridge.BuildSiteFrame(siteCci);
        double lean = Math.Acos(Math.Clamp(double3.Dot(double3.Normalize(target.PointCcf), target.UpCcf), -1.0, 1.0)) * 180.0 / Math.PI;
        if (lean > 0.5)
            GuidanceLog.Info(vehicle, FormattableString.Invariant($"Catch: the catcher leans {lean:F1} deg; the catch may wave off on tilt (the corridor stands on the local vertical)."));
        if (target.KeepOuts.Count == 0 || !KsaVehicleHeight.TryMeasure(vehicle, out KsaVehicleHeight.Result h) || !(h.RadiusM > 0.0))
            return "";
        var hull = new CatchHull(Math.Max(h.DeployedM, h.CurrentM), h.TopM, h.RadiusM, fittingAboveComM);
        hull = hull with { PointRadiiM = CatchCorridorBuilder.PointRadii(hull, h.Sections ?? []) };
        var spec = new CatchCorridorSpec { Boxes = SiteBoxes(body, frame, target.KeepOuts), UprightTiltDeg = target.Spec.UprightTiltDeg,
            FunnelR0 = target.Spec.Funnel?.RadiusM ?? double.NaN, FunnelS0 = target.Spec.Funnel?.Slope ?? double.NaN, FunnelNeckM = target.Spec.Funnel?.NeckM ?? 0.0,
            FunnelTopM = target.Spec.Funnel?.TopM ?? double.NaN, FunnelRTopM = target.Spec.Funnel?.RadiusTopM ?? double.NaN };
        double zf = CatchAimRules.VehicleHeightM(fittingAboveComM);
        CatchCorridorValues values = CatchCorridorBuilder.Build(spec, hull, zf, _s.SixDofTiltDeg, 0.0, 0.0, null, CatchAimRules.ApproachClearanceM);
        KeepOutBox inside = CatchCorridorBuilder.EndInside(values, zf);
        if (inside != null)
            GuidanceLog.Info(vehicle, FormattableString.Invariant(
                $"Catch SET check: plan end over {inside.Name}: fitting {fittingAboveComM:F2} m above the CoM, hull {h.DeployedM:F2} m deployed / {h.CurrentM:F2} m now below it, top {h.TopM:F2} m, radius {h.RadiusM:F2} m, end CoM at {zf:F2} m in the site frame."));
        return inside != null ? "THE CATCH POINT IS TOO LOW FOR THIS CRAFT (OVER " + inside.Name.ToUpperInvariant() + ")" : "";
    }

    // ------------------------------------------------------------------ the wave-off

    /// <summary>
    /// A wave-off with the catch's open side declared: the aim ends as before (EndCatchAim), and a CatchWaveOff record carries the legs. A LATE one (touchdown flying with
    /// the engine lit, or the CoM under waveOffLateM above the catch point) climbs first to a hover off the structure on the open side, as high as the propellant
    /// allows after the divert, never lower than the tail clear of every box; then, or straight away when early, it lands on the first clear of: the apron the catch
    /// declares (waveOffM out on the open side, from the catch point as it stands), its divert site, the nearest pad, the ground under the catch point. False without an
    /// open side, for today's divert.
    /// </summary>
    private static bool BeginWaveOff(Vehicle vehicle, IParentBody parent, CatchAim aim, string why)
    {
        CatchTarget target = aim.Target;
        if (aim.Spec == null || !aim.Spec.HasOpen || target == null || !double.IsFinite(target.OpenCcf.X))
            return false;
        double now = SimNow();
        doubleQuat toCci = parent.GetCcf2Cci();
        double3 point = target.PointCcf, up = double3.Normalize(target.PointCcf), open = target.OpenCcf;
        double3 openFlat = double3.Normalize(open - double3.Dot(open, up) * up);
        double3 across = double3.Cross(up, openFlat);

        // The candidates' ground points, from the catch point as it stands.
        var candidates = new List<(double X, double Y, double GroundZ)>();
        var names = new List<string>();
        var latLon = new List<(double Lat, double Lon)>();
        KsaFrameBridge.SiteFrame frame = KsaFrameBridge.BuildSiteFrame(point.Transform(toCci));
        void Add(double lat, double lon, string name)
        {
            double3 dir = SiteDirCcf(lat, lon);
            double ground = SiteSurfaceHeight(parent, lat, lon);
            double3 local = frame.PosToLocal((dir * (parent.MeanRadius + ground)).Transform(toCci));
            candidates.Add((local.X, local.Y, local.Z));
            names.Add(name);
            latLon.Add((lat, lon));
        }
        if (double.IsFinite(aim.Spec.WaveOffM))
        {
            (double ax, double ay) = CatchApproachRules.ApronPoint(1.0, 0.0, aim.Spec.WaveOffM, aim.Spec.WaveOffAcrossM);
            double3 apron = point + ax * openFlat + ay * across;
            double3 lla = parent.GetLlaFromCcf(apron);
            Add(lla.X, LandingSiteFile.NormalizeLonDeg(lla.Y), FormattableString.Invariant($"{aim.Spec.WaveOffM:F0} m OUT ON THE OPEN SIDE"));
        }
        LandingSite pad = CatchAimRules.DivertSite(LandingSiteRegistry.On(parent), aim.Spec.DivertSiteId, site => !LandingSiteRegistry.IsCustom(site), aim.LatDeg, aim.LonDeg, parent.MeanRadius);
        if (pad != null)
            Add(pad.LatDeg, pad.LonDeg, pad.Name.ToUpperInvariant());
        Add(aim.LatDeg, aim.LonDeg, "THE GROUND UNDER THE CATCH");
        CatchSiteBox[] boxes = SiteBoxes(parent, frame, target.KeepOuts);
        CatchHull hull = aim.Hull;
        int pick = CatchApproachRules.FirstClearCandidate(candidates, boxes, Math.Max(hull.RadiusM, 1.0), hull.LDownM + hull.LUpM, CatchDivertClearM);
        if (pick < 0)
            pick = candidates.Count - 1;

        // Late or early.
        double comAbove = vehicle.Orbit.StateVectors.PositionCci.Length() - parent.MeanRadius - aim.AltitudeM;
        bool lit = ManualInputs(vehicle).EngineOn;
        bool late = CatchApproachRules.WaveOffIsLate(_s.Active, lit, comAbove, aim.Spec.WaveOffLateM);
        var record = new CatchWaveOff
        {
            Catcher = aim.Catcher, PartId = aim.PartId, Spec = aim.Spec, Body = parent, Name = aim.Name,
            Phase = late ? CatchWaveOffPhase.Climb : CatchWaveOffPhase.Divert, StartTime = now,
            CatchAltitudeM = aim.AltitudeM,
            ApronLatDeg = latLon[pick].Lat, ApronLonDeg = latLon[pick].Lon, ApronName = names[pick],
            Boxes = target.KeepOuts, Hull = hull,
            KeptVehicleHeightM = aim.KeptVehicleHeightM, KeptEarlyContactM = aim.KeptEarlyContactM,
        };
        string climbNote = "";
        if (late)
        {
            // The climb's height: what the propellant pays for after the divert's landing (a relight from there, with 20 % on it), never under the tail clear of every box.
            double least = CatchApproachRules.TailClearHeightM(boxes, hull.LDownM);
            WaveOffClimbCosts(vehicle, parent, aim, candidates[pick].GroundZ, hull, out double climbKgPerM, out double divertKg, out _, out _);
            double height = CatchApproachRules.ClimbHeightM(aim.Spec.WaveOffHoverUpM, least, comAbove, vehicle.PropellantMass, climbKgPerM, divertKg,
                out bool clipped, out bool unaffordable);
            if (unaffordable)
            {
                record.Phase = CatchWaveOffPhase.Divert;
                // The divert is checked too: a divert the propellant does not pay for either is said so, not flown as if it were (2026-11-29 r4 p4).
                climbNote = vehicle.PropellantMass >= divertKg
                    ? " (NO PROPELLANT FOR THE CLIMB)"
                    : FormattableString.Invariant($" (NO PROPELLANT FOR THE CLIMB, NOR FOR THE DIVERT'S LANDING: {vehicle.PropellantMass:F0} kg LEFT, {divertKg:F0} kg TO LAND)");
            }
            else
            {
                (double hx, double hy, _) = CatchApproachRules.HoverPoint(1.0, 0.0, aim.Spec.WaveOffHoverOutM, height);
                double3 hover = point + hx * openFlat + hy * across;
                double3 lla = parent.GetLlaFromCcf(hover);
                record.HoverLatDeg = lla.X;
                record.HoverLonDeg = LandingSiteFile.NormalizeLonDeg(lla.Y);
                record.HoverUpM = height;
                climbNote = FormattableString.Invariant($" CLIMBING TO {height:F0} m{(clipped ? " (AS HIGH AS THE PROPELLANT ALLOWS)" : "")}, {aim.Spec.WaveOffHoverOutM:F0} m OUT, THEN");
            }
        }

        EndCatchAim(vehicle, why);
        _s.CatchWaveOff = record;
        string text = FormattableString.Invariant($"CATCH {why} ({(late ? "LATE" : "EARLY")}, {comAbove:F0} m ABOVE THE CATCH):{climbNote} DIVERTING TO {record.ApronName}");
        _s.WarnLanding(text);
        GuidanceLog.Info(vehicle, FormattableString.Invariant($"{text} ({record.ApronLatDeg:F6}, {record.ApronLonDeg:F6})."));
        if (_s.SixDofLogging && _s.Active)
            SixDofLog.Event(_s, now, text);
        if (record.Phase == CatchWaveOffPhase.Climb)
            BeginWaveOffLeg(vehicle, record.HoverLatDeg, record.HoverLonDeg, record);
        else
            BeginWaveOffLeg(vehicle, record.ApronLatDeg, record.ApronLonDeg, record);
        return true;
    }

    /// <summary>The climb's target rate, m/s: what the climb's propellant is sized on.</summary>
    private const double CatchWaveOffClimbRateMs = 3.0;

    /// <summary>
    /// A late wave-off's propellant (BeginWaveOff): a metre of climb at the floor throttle at CatchWaveOffClimbRateMs, and the divert's landing from the climb's hover
    /// (WaveOffHoverUpM over the catch point) down to <paramref name="groundZ"/> (site frame of the catch point) under the hull: a fall from there and two seconds of
    /// hover, at the floor's specific impulse; and the floor's thrust and flow. One sizing for the wave-off and for its budget (CatchWaveOffBudget).
    /// </summary>
    private static void WaveOffClimbCosts(Vehicle vehicle, IParentBody parent, CatchAim aim, double groundZ, CatchHull hull,
                                          out double climbKgPerM, out double divertKg, out double floorThrustN, out double floorFlowKgS)
    {
        double gravity = parent.Mu / vehicle.Orbit.StateVectors.PositionCci.LengthSquared();
        (floorThrustN, floorFlowKgS) = KsaEnginePerf.AtThrottle(vehicle, _s.SixDofThrottleFloor, KsaEnginePerf.AmbientPressureAt(parent, aim.AltitudeM));
        climbKgPerM = floorFlowKgS > 0.0 ? floorFlowKgS / CatchWaveOffClimbRateMs : 0.0;
        double isp = floorThrustN > 0.0 && floorFlowKgS > 0.0 ? floorThrustN / (floorFlowKgS * 9.80665) : 300.0;
        double hoverUp = aim.Spec != null && double.IsFinite(aim.Spec.WaveOffHoverUpM) ? aim.Spec.WaveOffHoverUpM : 0.0;
        double dropM = Math.Max(hoverUp - (groundZ + hull.LDownM), 0.0);
        double divertDv = Math.Sqrt(2.0 * gravity * dropM) + 2.0 * gravity;
        divertKg = vehicle.TotalMass * (1.0 - Math.Exp(-divertDv / (isp * 9.80665)));
    }

    /// <summary>How long the wave-off's geometry (the least climb height and the ground under the catch) is kept before it is worked out again, s of game time.</summary>
    private const double CatchWaveOffGeometryEveryS = 1.0;

    /// <summary>
    /// THE WAVE-OFF'S BUDGET for this catch now, s (GuidanceModeGuards.CatchWaveOffBudgetS): what the late wave-off's climb and divert would cost from here
    /// (WaveOffClimbCosts, to the ground under the catch point, where a divert lands when nothing is clear), and the flow at the throttle that holds the craft's weight,
    /// never under the floor's. False for a catch without an open side (no late climb: its wave-off is today's divert). Also the floor's thrust, N.
    /// </summary>
    private static bool CatchWaveOffBudget(Vehicle vehicle, IParentBody parent, CatchAim aim, out double budgetS, out double floorThrustN)
    {
        budgetS = double.NaN;
        floorThrustN = double.NaN;
        CatchTarget target = aim?.Target;
        if (aim?.Spec == null || !aim.Spec.HasOpen || target == null || (aim.Hull.RadiusM <= 0.0 && aim.Hull.LDownM <= 0.0))
            return false;
        double now = SimNow();
        if (!(now - aim.WaveOffGeometryAt < CatchWaveOffGeometryEveryS) || !(now >= aim.WaveOffGeometryAt))
        {
            doubleQuat toCci = parent.GetCcf2Cci();
            KsaFrameBridge.SiteFrame frame = KsaFrameBridge.BuildSiteFrame(target.PointCcf.Transform(toCci));
            CatchSiteBox[] boxes = SiteBoxes(parent, frame, target.KeepOuts);
            aim.WaveOffLeastM = CatchApproachRules.TailClearHeightM(boxes, aim.Hull.LDownM);
            double ground = SiteSurfaceHeight(parent, aim.LatDeg, aim.LonDeg);
            aim.WaveOffGroundZ = frame.PosToLocal((SiteDirCcf(aim.LatDeg, aim.LonDeg) * (parent.MeanRadius + ground)).Transform(toCci)).Z;
            aim.WaveOffGeometryAt = now;
        }
        double comAbove = vehicle.Orbit.StateVectors.PositionCci.Length() - parent.MeanRadius - aim.AltitudeM;
        WaveOffClimbCosts(vehicle, parent, aim, aim.WaveOffGroundZ, aim.Hull, out double climbKgPerM, out double divertKg, out floorThrustN, out double floorFlow);
        double pressure = KsaEnginePerf.AmbientPressureAt(parent, aim.AltitudeM);
        double gravity = parent.Mu / vehicle.Orbit.StateVectors.PositionCci.LengthSquared();
        double holdThrottle = Math.Max(KsaEnginePerf.ThrottleForThrust(vehicle, vehicle.TotalMass * gravity, pressure), _s.SixDofThrottleFloor);
        (_, double holdFlow) = KsaEnginePerf.AtThrottle(vehicle, Math.Clamp(holdThrottle, 0.0, 1.0), pressure);
        budgetS = Ui.Logic.GuidanceModeGuards.CatchWaveOffBudgetS(vehicle.PropellantMass, comAbove, aim.WaveOffLeastM, climbKgPerM, divertKg, Math.Max(holdFlow, floorFlow));
        return double.IsFinite(budgetS) || double.IsInfinity(budgetS);
    }

    /// <summary>
    /// Starts a wave-off leg: LAND AT on the leg's point (through the deorbit lock, as a divert does), the heights for the leg, and touchdown guidance engaged again from
    /// the craft's state with a cold build for the new end (the climb's: keep-out boxes, climbs allowed; the divert's: a ground landing round the same boxes, and a
    /// craft that cannot hover coasts and relights). Nothing to restart when touchdown guidance does not fly.
    /// </summary>
    private static void BeginWaveOffLeg(Vehicle vehicle, double latDeg, double lonDeg, CatchWaveOff record)
    {
        if (DeorbitTargetLocked)
        {
            _s.SiteLatDeg = latDeg;
            _s.SiteLonDeg = lonDeg;
        }
        else
            RetargetVehicleSite(latDeg, lonDeg);
        record.SetLatDeg = _s.SiteLatDeg;
        record.SetLonDeg = _s.SiteLonDeg;
        if (record.Phase == CatchWaveOffPhase.Climb)
        {
            // The climb's ground is the catch point as it stood; the plan ends at rest, HoverUpM above it.
            _s.VehicleHeightM = record.HoverUpM;
            _s.SiteEarlyContactM = 0.0;
            _s.VehicleHeightStatus = FormattableString.Invariant($"CATCH WAVE-OFF: CLIMBING TO {record.HoverUpM:F0} m");
        }
        else
        {
            // The divert lands on the craft's own heights: the kept ones now, auto or not, for the engage below; measured again on the next refresh when auto is on.
            RestoreWaveOffHeights(record);
            _s.VehicleHeightNextMs = 0;
        }
        _s.SixDofSeenDescending = false;
        // A standby built for the catch (its layout, its end under the catch point) starts again for the new end, as after a refused hand-over.
        if (!_s.Active && _s.SixDofStandby)
        {
            StopSixDofStandby();
            _s.SixDofCoastPending = false;
            if (_s.OrbitalEntry?.Bellyflop is { } bf)
                bf.TouchdownStandby = false;
        }
        if (!_s.Active || HasTouchedDown(vehicle))
            return;
        bool took = _s.SixDofTookBurn || ManualInputs(vehicle).EngineOn;
        IParentBody parent = vehicle.Orbit?.Parent as IParentBody;
        double minTwr = parent != null ? TerminalMinThrottleTwr(vehicle, vehicle.Orbit, parent.Mu) : 0.0;
        Disengage6Dof(vehicle, cutEngine: false);
        Engage6Dof(vehicle, tookBurn: took);
        _s.SixDofNoPlanLaw = true;
        // The divert from a craft that cannot hover: the engine off and a coast to the relight its plan chooses, as touchdown takes a craft before ignition.
        if (record.Phase == CatchWaveOffPhase.Divert && minTwr > SixDofHoverMaxMinTwr)
        {
            ref ManualControlInputs manual = ref ManualInputs(vehicle);
            manual.EngineOn = false;
            manual.EngineThrottle = 0f;
            _s.LastThrottle = 0.0;
            _s.SixDofTookBurn = false;
            _s.SixDofCoastPending = true;
            _s.SixDofCoastSeedS = 2.0;
        }
    }

    /// <summary>The craft's own heights the wave-off kept (CatchWaveOff.KeptVehicleHeightM), put back in place of the climb's or the catch's; nothing when none was kept.</summary>
    private static void RestoreWaveOffHeights(CatchWaveOff record)
    {
        if (record == null || !double.IsFinite(record.KeptVehicleHeightM))
            return;
        _s.VehicleHeightM = record.KeptVehicleHeightM;
        _s.SiteEarlyContactM = double.IsFinite(record.KeptEarlyContactM) ? record.KeptEarlyContactM : 0.0;
        if (!_s.VehicleHeightAuto)
            _s.VehicleHeightStatus = "MANUAL";
    }

    /// <summary>
    /// Every guidance step while a wave-off record stands: the boxes re-located while the catcher stands, the climb ended when it has arrived (or risen past its plan, or
    /// run too long) and the divert begun, and the record ended at touchdown, when the player moves LAND AT, or CatchWaveOffMaxS on.
    /// </summary>
    private static void StepCatchWaveOff(Vehicle vehicle, IParentBody parent)
    {
        CatchWaveOff w = _s.CatchWaveOff;
        if (w == null)
            return;
        double now = SimNow();
        bool moved = Math.Abs(_s.SiteLatDeg - w.SetLatDeg) > 1e-9 || Math.Abs(LandingSiteFile.NormalizeLonDeg(_s.SiteLonDeg - w.SetLonDeg)) > 1e-9;
        if (moved || !ReferenceEquals(parent, w.Body) || now - w.StartTime > CatchWaveOffMaxS || HasTouchedDown(vehicle))
        {
            _s.CatchWaveOff = null;
            if (w.Phase == CatchWaveOffPhase.Climb)
            {
                RestoreWaveOffHeights(w);
                _s.VehicleHeightNextMs = 0;
            }
            return;
        }
        if (w.Catcher != null && CatchPointRegistry.TryLocate(w.Catcher, w.PartId, w.Spec, out CatchTarget target))
            w.Boxes = target.KeepOuts;
        if (w.Phase != CatchWaveOffPhase.Climb)
            return;
        double3 hover = SiteDirCcf(w.HoverLatDeg, w.HoverLonDeg).Transform(parent.GetCcf2Cci()) * (parent.MeanRadius + w.CatchAltitudeM + w.HoverUpM);
        double3 r = vehicle.Orbit.StateVectors.PositionCci;
        double offM = (r - hover).Length();
        double vz = double3.Dot(vehicle.Orbit.StateVectors.VelocityCci, double3.Normalize(r));
        Ksa6DofPlan plan = _s.Guidance?.Published;
        bool planPassed = plan != null && now - plan.SolveTime > plan.Duration;
        if (offM <= CatchWaveOffArrivedM || (vz > 0.0 && planPassed) || now - w.StartTime > CatchWaveOffClimbMaxS || !_s.Active)
        {
            w.Phase = CatchWaveOffPhase.Divert;
            string text = FormattableString.Invariant($"CATCH WAVE-OFF: CLIMB DONE {offM:F0} m FROM ITS HOVER POINT; DIVERTING TO {w.ApronName}");
            GuidanceLog.Info(vehicle, text + ".");
            if (_s.SixDofLogging && _s.Active)
                SixDofLog.Event(_s, now, text);
            BeginWaveOffLeg(vehicle, w.ApronLatDeg, w.ApronLonDeg, w);
        }
    }
}
