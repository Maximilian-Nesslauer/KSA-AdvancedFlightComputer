#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System;
using System.Threading;
using AdvancedFlightComputer.Guidance.Scvx.OrbitalEntry;
using AdvancedFlightComputer.Features.Ui.Logic;
using Brutal.Numerics;
using KSA;

/// <summary>
/// AIMING THE DEORBIT AT THE SITE, for an orbital entry (DEORBIT ONLY with AIM AT SITE on, whether ENTRY AFTER DEORBIT hands the craft to the entry or the player engages it).
///
/// A DEORBIT ONLY burn on its own goes at the next chance, so the entry starts wherever the orbit happens to be. On the first flight (2026-11-21) that put the site inside the shortest range the craft could still fly: it overbanked, flew past and turned back. Here the burn time is chosen so the site sits at a fraction of the corridor (AimFraction, half by default) when the craft reaches the air.
///  1. MEASURE. The belly-first sweep and its trim schedule, as the entry itself takes them, give the planner's model of the craft.
///  2. CORRIDOR. From one predicted entry state, the coast down to the start drag and the corridor there (EntryPlanner.Corridor): the shortest and longest range still reachable. Every burn time gives the same entry energy, so this is done once.
///  3. SEARCH. Departure times are scanned over the coming hours (AimHorizonH) for a pass whose ground track comes near enough the site for the craft to turn out (3c), and on it the burn time that puts the site at the aimed range ahead of the start of the air, refined by bisection. Burns are horizontal, down to the entry periapsis: they cannot turn the orbit plane, so the crossrange is the pass's.
///  3a. WHERE THE PLAN TAKES HOLD, IN 3-D. The range and the crossrange the search lines up are the site's from where the plan will take hold (StartOfAir: EntryPlanner.PredictStart3D, the coast flown in inertial axes with the air turning with the planet, the site where it will be by then), not from the top of the air. Measured at the top of the air along the great circle the craft heads down there, less a 2-D coast with the planet's turn frozen at that point (as it was to 2026-12-07), both were out by hundreds of km over a long shallow coast: the ground track bends under the Coriolis term and the coast's length moves with the latitude it crosses. Offline (--orbital-entry-cross, from 140 km at -0.6 deg) the site sat 500-760 km closer and 300-400 km further left where the plan took hold than aimed: an aim of 300 km of crossrange met the air with 600-700 km, which the entry spent its energy turning to fly out (a starship-like L/D 0.59 at the hand-over 190 km short and 290 km to the side). The scan still runs on the cheap measure from the top of the air, less the 3-D coast's own arc along the track (EntryPlanner.CoastArc, the same for every site), with a wide crossrange allowance, and each pass it lines up is refined on the 3-D one and judged on its crossrange there.
///  3c. THE CROSSRANGE SETS THE RANGE (2026-12-10). The downrange is free, the burn's timing sets it; the crossrange is the pass's. The corridor's long edge was flown at PLAN MIN BANK, 15 deg, as if the craft had nothing to turn, so a pass 351 km off the site was aimed at the middle of a corridor it could not fly and still turn (2026-12-10 10:43: lift-up for minutes, 92 km short and 92 km across at the hand-over). Now each pass's crossrange where the plan takes hold gives the least bank that turns the craft onto the site (EntryCrossrange.BankFor, CROSSRANGE MARGIN times over), the long edge is flown at that bank, and the site aimed at AimFraction of that shorter corridor. The long edge at each bank is worked out once, from the reference start, as the corridor is (AimCrossTable); the bank itself from each pass's own start, where the planet's turn helps or costs it by the latitude and heading it meets the air at. A pass is taken only if its crossrange, AIM CROSSRANGE MARGIN times over, is inside the craft's one-sided reach from its own start (EntryCrossrange.PeakReach): the craft's own limit, where it was a fixed AIM MAX CROSSRANGE (500 km) for every craft. One inside the reach but not CROSSRANGE MARGIN's is aimed at the bank of the most reach.
///  3b. AIM AT THE POINT. A horizontal burn cannot take out the pass's crossrange. With the departure and flight time the search found, Maxi's Lambert transfer of DEORBIT + LAND (DeorbitPlanner.TryLambert) aims at the entry point itself: at the top of the air, on the great circle to the site, the coast and the aimed corridor point short of it. It is taken when it costs little more than the horizontal burn and meets the air at the same flight path angle, for which the corridor was worked out (AimLambert); else the horizontal burn stands.
///  4. CHECK. The predicted start must be where the search aimed it, and one cold plan from there must reach the site: converged, with a small miss. A start off the aim moves the aim by that error, a miss moves it by the miss, and it searches again, up to three times; a plan that cannot be had refuses the burn. The start is judged first: a cold plan from outside the corridor meets the site by breaking its dynamics, miss 0, and (2026-12-06) one with a defect of 0.65, inside five gates, committed a burn that put the site 2550 km beyond the aim and the craft flew the whole entry LOW ENERGY. That start came from a different measure than the search's; now both use the 3-D start (3a), which is what closes that gap, and the start test only guards the search's own consistency. Neither sees the 3-D prediction's error against the game's air (30-48 km in the harness), which the flight's re-solves take out.
/// </summary>
public static partial class GuidanceWindow
{
    private const int AimMaxTries = 3;

    private static string AimTrimKeyNow()
        => FormattableString.Invariant($"{_s.OrbitalEntryTrimAoa}|{_s.OrbitalEntryAoaDeg:R}|{_s.OrbitalEntryAoaMinDeg:R}|{_s.OrbitalEntryAoaMaxDeg:R}|{_s.OrbitalEntryBellyAxis}|{_s.BellySideWanted()}");

    /// <summary>
    /// DEORBIT ONLY's burn for an orbital entry, aimed at the site. True when the burn is planned (DeorbitPlan set, as PlanEntryBurn sets it); false while it measures, searches or checks, with the request dropped so the next step comes back here, or when it refuses.
    /// </summary>
    private static bool PlanAimedEntryBurn(Vehicle vehicle, IParentBody parent, DeorbitRequest request)
    {
        var st = _s.OrbitalEntry;
        double now = SimNow();
        EntryConfig cfg = OrbitalEntryConfig();
        if (EntryRetro)
            cfg.TerminalRangeM = Math.Max(_s.OrbitalEntryRetroAimShortKm, 0.0) * 1000.0;
        else if (EntryFlips)
            cfg.TerminalRangeM = st.Bellyflop.TerminalRangeM > 0.0 ? st.Bellyflop.TerminalRangeM : BellyflopAimAlongM(parent, BellyflopSiteFrame(parent, out _), st.Bellyflop.BearingLocal);

        // ---- 1. measure ----
        int wantedSide = EntryBellySideWanted();
        string trimKey = AimTrimKeyNow();
        bool aeroStale = st.AimAero == null
                         || !ReferenceEquals(st.AimAero.Parent, parent)
                         || st.AimAero.MeshHash != KsaAeroSweep.LiveMeshHash(vehicle)
                         || (wantedSide >= 0 && st.AimAero.BellySide != wantedSide);
        if (aeroStale)
        {
            if (st.AimJob == null)
            {
                st.AimAero = null;
                st.AimTrim = null;
                st.AimTrimKey = "";
                if (!KsaAeroSweep.TryStart(vehicle, parent, now, out KsaAeroSweep.Job job, out string error, bellyFirst: true, bellySide: wantedSide))
                {
                    RefuseDeorbit(vehicle, "AIMED ENTRY: AERO SWEEP FAILED: " + error.ToUpperInvariant() + ".");
                    return false;
                }
                st.AimJob = job;
            }
            if (!st.AimJob.TryTake(out KsaAeroSweep.Result aero, out string sweepError))
                return AimWaits("AIMED ENTRY: MEASURING THE CRAFT BELLY FIRST.");
            st.AimJob = null;
            if (aero?.Belly == null || aero.Atmosphere == null || !TryBuildEntryTrim(aero, out EntryTrim trim, out int index, out string why))
            {
                RefuseDeorbit(vehicle, "AIMED ENTRY: NO BELLY-FIRST MODEL (" + (sweepError.Length > 0 ? sweepError.ToUpperInvariant() : "NO TRIM") + ").");
                return false;
            }
            st.AimAero = aero;
            st.AimTrim = trim;
            st.AimTrimKey = trimKey;
            st.AimStage = OrbitalEntryState.AimSteps.None;
        }
        else if (st.AimTrim == null || st.AimTrimKey != trimKey)
        {
            if (!TryBuildEntryTrim(st.AimAero, out EntryTrim trim, out _, out string why))
            {
                RefuseDeorbit(vehicle, "AIMED ENTRY: NO BELLY-FIRST MODEL (" + (why.Length > 0 ? why.ToUpperInvariant() : "NO TRIM") + ").");
                return false;
            }
            st.AimTrim = trim;
            st.AimTrimKey = trimKey;
            st.AimStage = OrbitalEntryState.AimSteps.None;
        }
        if (st.AimStage is OrbitalEntryState.AimSteps.None or OrbitalEntryState.AimSteps.Ready)
        {
            st.AimStage = OrbitalEntryState.AimSteps.Search;
            st.AimShiftM = 0.0;
            st.AimTries = 0;
        }

        // ---- 2 and 3. corridor and search ----
        if (st.AimStage == OrbitalEntryState.AimSteps.Search)
        {
            if (st.AimWorker is { Busy: true })
                return AimWaits("AIMED ENTRY: WAITING FOR PREVIOUS CHECK TO FINISH.");
            if (!SearchAimedDeparture(vehicle, parent, request, st, cfg, now, out string refusal))
            {
                RefuseDeorbit(vehicle, refusal);
                ClearAim(st);
                return false;
            }
            AimLambert(vehicle, parent, request, st, cfg);
            st.AimWorker ??= new Ksa3DofWorker();
            var slot = new OrbitalEntryState.AimCheckSlot();
            EntryModel model = st.AimModel;
            double e0 = st.AimStartE;
            double[] x0 = st.AimStartX;
            // The check has the iterations of two cold solves: it is solved once, not every two seconds.
            EntryConfig checkCfg = cfg.Clone();
            checkCfg.CrossrangeBankDeg = st.AimBankFloorDeg;
            checkCfg.ColdIterations = Math.Max(cfg.ColdIterations * 2, 50);
            if (!st.AimWorker.TryRun(st, ct =>
            {
                var solved = _entryPlanner.Solve(model, checkCfg, e0, x0, null);
                if (!ct.IsCancellationRequested)
                    Volatile.Write(ref slot.Result, solved);
            }))
            {
                return AimWaits("AIMED ENTRY: WAITING FOR PLANNER WORKER.");
            }
            st.AimCheck = slot;
            st.AimStage = OrbitalEntryState.AimSteps.Check;
        }

        // ---- 4. check ----
        if (st.AimStage == OrbitalEntryState.AimSteps.Check)
        {
            // Snapshot Busy before reading error/result because the worker publishes them before clearing _busy.
            bool workerBusy = st.AimWorker?.Busy ?? false;
            string workerError = st.AimWorker?.TakeError(st) ?? "";
            if (workerError.Length > 0)
            {
                GuidanceLog.Info(vehicle, "Aimed entry check failed on worker: " + workerError);
                RefuseDeorbit(vehicle, "AIMED ENTRY: PLANNER FAILED.");
                ClearAim(st);
                return false;
            }
            EntryPlanner.Result check = st.AimCheck != null ? Interlocked.Exchange(ref st.AimCheck.Result, null) : null;
            if (check == null)
            {
                if (!workerBusy)
                {
                    RefuseDeorbit(vehicle, "AIMED ENTRY: PLANNER ENDED WITHOUT A RESULT.");
                    ClearAim(st);
                    return false;
                }
                return AimWaits(FormattableString.Invariant($"AIMED ENTRY: CHECKING THE PLAN FROM {st.AimStartRangeM / 1000:F0} KM OUT."));
            }
            EntryPlan p = check.Plan;
            st.AimTries++;
            string result = p == null ? "no plan: " + check.Why : FormattableString.Invariant(
                $"{(p.Converged ? "converged" : "refused " + check.Why)}, miss {p.TerminalRangeErrorM / 1000:F1} km, {p.Iterations} it, {p.SolveMs:F0} ms");
            GuidanceLog.Info(vehicle, FormattableString.Invariant(
                $"Aimed entry check {st.AimTries}: departure in {st.AimDeparture - now:F0} s, site {st.AimStartRangeM / 1000:F0} km ahead at the start of the air (corridor {st.AimShortM / 1000:F0}-{st.AimLongM / 1000:F0} km, aimed {st.AimTargetM / 1000:F0}), crossrange {st.AimCrossM / 1000:F1} km, bank floor {st.AimBankFloorDeg:F1} deg: {result}."));
            if (p == null)
            {
                RefuseDeorbit(vehicle, "AIMED ENTRY: NO PLAN FROM THE AIMED ENTRY (" + check.Why.ToUpperInvariant() + ").");
                ClearAim(st);
                return false;
            }
            // Where the check starts against where the search aimed, first: a burn that does not put the site where the search meant to, by more than the gate, is moved by that error, whatever the plan says. A cold plan from outside the corridor meets the site by breaking its dynamics, miss 0 (2026-11-25: three identical tries, 220 km short each time; 2026-12-06: defect 0.65, under five gates, so it was taken as reaching, and the burn put the site 2550 km past the aim).
            // What this can and cannot see: the search, the Lambert and this check now take the start from the same 3-D prediction (StartOfAir), so the start is the aim by construction, and the 2026-12-06 gap (aimed 4900 km on one measure, checked from 7452 on another) is closed by that, not here. This catches only a search that bisected across a jump in the prediction (the coast's bank changing side as the site crosses the track) or a Lambert start that drifted; it cannot see the prediction's own error against the game's air (harness, 2026-12-07: flown starts 30-48 km off a 3-D aim the check had passed), which the flight's re-solves take out.
            double startErrorM = st.AimTargetM - st.AimStartRangeM;
            bool startOff = Math.Abs(startErrorM) > cfg.GateRangeM;
            // A plan that reaches the site from that start is enough to commit the burn: the flight's own re-solves refine it. A defect a few times the flight gate (2026-11-21: 0.084 against 0.05, miss 0 km, three times over) is not a reason to refuse.
            bool reaches = !startOff && Math.Abs(p.TerminalRangeErrorM) <= cfg.GateRangeM && p.MaxDefect <= 5.0 * cfg.GateDefect;
            if (!reaches)
            {
                if (st.AimTries >= AimMaxTries)
                {
                    RefuseDeorbit(vehicle, startOff
                        ? FormattableString.Invariant($"AIMED ENTRY: THE BURN DOES NOT PUT THE SITE WHERE AIMED ({startErrorM / 1000:F0} KM OFF AFTER {st.AimTries} TRIES).")
                        : FormattableString.Invariant($"AIMED ENTRY: NO PLAN REACHES THE SITE ({p.TerminalRangeErrorM / 1000:F0} KM MISS AFTER {st.AimTries} TRIES)."));
                    ClearAim(st);
                    return false;
                }
                // Off the aim: aim that much the other way. Otherwise, range left at the hand-over: start that much closer; overshot: that much further.
                st.AimShiftM += startOff ? startErrorM : -p.TerminalRangeErrorM;
                st.AimStage = OrbitalEntryState.AimSteps.Search;
                return AimWaits(startOff
                    ? FormattableString.Invariant($"AIMED ENTRY: THE BURN PUT THE SITE {Math.Abs(startErrorM) / 1000:F0} KM {(startErrorM > 0 ? "CLOSER" : "FURTHER")} THAN AIMED; MOVING IT.")
                    : "AIMED ENTRY: MOVING THE BURN BY THE PLAN'S MISS.");
            }

            // ---- commit ----
            DeorbitPlan plan = st.AimVelocity is { } aimed
                ? EntryDeorbitPlanner.PlanAtVelocity(request, st.AimDeparture, aimed, out string why, _s.DeorbitEntryMeasuredPreparation)
                : EntryDeorbitPlanner.PlanAt(request, st.AimDeparture, out why, _s.DeorbitEntryMeasuredPreparation);
            if (plan is not { } entry)
            {
                GuidanceLog.Info(vehicle, FormattableString.Invariant(
                    $"Aimed entry burn refused at commit: {why} Engines in the request {request.Engines.Length}, throttle control {KsaEnginePerf.GetThrottleControlStatus(vehicle)}, exhaust velocity {request.ExhaustVelocity:F0} m/s, bound {request.Source.IsBound()}, departure in {st.AimDeparture - now:F0} s."));
                RefuseDeorbit(vehicle, "AIMED ENTRY: " + why);
                ClearAim(st);
                return false;
            }
            _s.DeorbitPlan = entry;
            _s.BurnStartTime = entry.ArrivalTime;
            _s.LandingPhase = LandingPhase.DeorbitCoast;
            _s.LandingStatus = FormattableString.Invariant(
                $"ENTRY BURN AIMED: {entry.DeltaV.Length():F1} M/S IN {Fmt.TimeFine(entry.DepartureTime - now)}, SITE {st.AimStartRangeM / 1000:F0} KM AHEAD AT THE AIR (CORRIDOR {st.AimShortM / 1000:F0}-{st.AimLongM / 1000:F0}), {Math.Abs(st.AimCrossM) / 1000:F0} KM {(st.AimCrossM >= 0 ? "LEFT" : "RIGHT")}");
            GuidanceLog.Info(vehicle, FormattableString.Invariant(
                $"Aimed entry burn planned: departure in {entry.DepartureTime - now:F1} s, delta-v {entry.DeltaV.Length():F2} m/s ({(st.AimVelocity.HasValue ? "Lambert to the entry point" : "horizontal")}), entry interface in {entry.ArrivalTime - now:F1} s, plan miss {p.TerminalRangeErrorM / 1000:F2} km."));
            st.AimWorker?.Dispose();
            st.AimWorker = null;
            st.AimStage = OrbitalEntryState.AimSteps.Ready;
            return true;
        }
        return AimWaits("AIMED ENTRY: PLANNING.");
    }

    /// <summary>A step of the aim that is not done yet: the request is dropped, so the next step captures a fresh one and comes back.</summary>
    private static bool AimWaits(string status)
    {
        _s.DeorbitRequest = null;
        _s.LandingStatus = status;
        return false;
    }

    private static void ClearAim(OrbitalEntryState st)
    {
        st.AimWorker?.Dispose();
        st.AimWorker = null;
        st.AimVelocity = null;
        st.AimJob = null;
        st.AimStage = OrbitalEntryState.AimSteps.None;
        st.AimCheck = null;
        st.AimShiftM = 0;
        st.AimTries = 0;
    }

    /// <summary>The most the Lambert burn may cost over the horizontal one: this share of it, and at least <see cref="AimLambertExtraLeastMs"/>. Own choice: the entry's bank reversals take out a crossrange for free, so the burn should only pay for what is cheap.</summary>
    private const double AimLambertExtraShare = 0.25;
    private const double AimLambertExtraLeastMs = 10.0;

    /// <summary>The flight path angle at the top of the air may differ from the horizontal burn's by this much, deg: the corridor was worked out for that one.</summary>
    private const double AimLambertGammaToleranceDeg = 0.5;

    /// <summary>
    /// Step 3b: with the departure (AimDeparture) and flight time the search found, the Lambert transfer to the entry point on the great circle to the site, the coast and the aimed corridor point short of it. Taken, with the start of the air predicted again from where it arrives, when its delta-v is within <see cref="AimLambertExtraShare"/> of the horizontal burn's and its flight path angle at the top of the air within <see cref="AimLambertGammaToleranceDeg"/>; logged either way.
    /// </summary>
    private static void AimLambert(Vehicle vehicle, IParentBody parent, DeorbitRequest request, OrbitalEntryState st, EntryConfig cfg)
    {
        st.AimVelocity = null;
        double td = st.AimDeparture;
        if (!EntryDeorbitPlanner.TryArrival(request, td, out double arrival, out StateVectors arrived)
            || !EntryDeorbitPlanner.TryHorizontalBurn(request, td, out double3 dvHorizontal))
            return;
        double R0 = parent.MeanRadius;
        double rInterface = arrived.PositionCci.Length();
        // The aimed range ahead of the start of the air, plus the coast from the top of the air to it: the distance of the entry point short of the site, as the search measured it - over the ground, in the planet's turning frame (the coast's share now from the 3-D coast, StartOfAir). So it is laid back from where the site is when the craft arrives at the top of the air, where the two frames agree, as SiteGeometry and the check measure it. (Laid back from where the site is when the air starts, as it was, the entry point sat the planet's turn during the coast too far east: 2026-11-25, 855 s of coast put the site 220-240 km closer than aimed and every check refused.) The great circle through the top of the air is not the path the coast flies, so where the Lambert burn's own coast puts the start is predicted again below and the burn taken only if it lands where the search aimed.
        double shortM = st.AimTargetM + st.AimCoastRangeM;
        if (!double.IsFinite(shortM) || shortM <= 0.0)
            return;
        double3 site = double3.Normalize(SiteDirCciAt(parent, arrival - SimNow()));
        StateVectors source = request.Source.GetStateVectorsAt(new UniverseTime(td));
        double3 orbitNormal = double3.Normalize(double3.Cross(source.PositionCci, source.VelocityCci));
        double3 normal = double3.Cross(arrived.PositionCci, site);
        if (normal.Length() < 1.0)
            return;
        normal = double3.Normalize(normal);
        if (double3.Dot(normal, orbitNormal) < 0.0)
            normal = -normal;
        double3 endpoint = RotateAbout(site, normal, -shortM / R0) * rInterface;
        if (!DeorbitPlanner.TryLambert(parent.Mu, source.PositionCci, endpoint, arrival - td, orbitNormal, out double3 v1, out double3 v2))
        {
            GuidanceLog.Info(vehicle, "Aimed entry: no Lambert transfer to the entry point; the horizontal burn stands.");
            return;
        }
        double3 dvLambert = v1 - source.VelocityCci;
        double extra = dvLambert.Length() - dvHorizontal.Length();
        double allowed = Math.Max(AimLambertExtraLeastMs, AimLambertExtraShare * dvHorizontal.Length());
        double Gamma(double3 r, double3 v) => Math.Asin(Math.Clamp(double3.Dot(double3.Normalize(r), v.NormalizeOrZero()), -1.0, 1.0)) * 180.0 / Math.PI;
        double gammaHorizontal = Gamma(arrived.PositionCci, arrived.VelocityCci - double3.Cross(parent.GetAngularVelocityCci(), arrived.PositionCci));
        double gammaLambert = Gamma(endpoint, v2 - double3.Cross(parent.GetAngularVelocityCci(), endpoint));
        bool take = extra <= allowed && Math.Abs(gammaLambert - gammaHorizontal) <= AimLambertGammaToleranceDeg;
        string verdict = FormattableString.Invariant(
            $"Aimed entry Lambert to the entry point {shortM / 1000:F0} km short of the site: delta-v {dvLambert.Length():F1} m/s against {dvHorizontal.Length():F1} horizontal (allowed +{allowed:F1}), flight path angle {gammaLambert:F2} against {gammaHorizontal:F2} deg");
        if (!take)
        {
            GuidanceLog.Info(vehicle, verdict + "; the horizontal burn stands.");
            return;
        }
        // The start of the air again, from where the Lambert burn arrives, in 3-D as the search predicts it.
        if (!StartOfAir(parent, st.AimModel, cfg, endpoint, v2, arrival, CoastSide(parent, endpoint, v2, arrival), out EntryPlanner.Start3D start, out double down, out double cross, out EntryModel model))
        {
            GuidanceLog.Info(vehicle, verdict + "; its entry does not reach the start drag, the horizontal burn stands.");
            return;
        }
        double startM = down * R0;
        if (Math.Abs(startM - st.AimTargetM) > cfg.GateRangeM)
        {
            GuidanceLog.Info(vehicle, verdict + FormattableString.Invariant($"; its coast puts the site {startM / 1000:F0} km ahead where the plan takes hold, not the aimed {st.AimTargetM / 1000:F0}: the horizontal burn stands."));
            return;
        }
        // The crossrange it leaves sets the bank floor again; the aim stays where the search put it, inside the corridor either way.
        double floor = cfg.CrossrangeMargin > 0.0 ? EntryCrossrange.BankFor(model, cfg, start.E, start.X, cross * R0).BankDeg : 0.0;
        GuidanceLog.Info(vehicle, verdict + FormattableString.Invariant($"; taken, crossrange where the plan takes hold {st.AimCrossM / 1000:F1} -> {cross * R0 / 1000:F1} km, bank floor {st.AimBankFloorDeg:F1} -> {floor:F1} deg."));
        st.AimVelocity = v1;
        st.AimModel = model;
        st.AimStartE = start.E;
        st.AimStartX = start.X;
        st.AimStartRangeM = startM;
        st.AimCrossM = cross * R0;
        st.AimBankFloorDeg = floor;
    }

    /// <summary>The site's range along the ground track and its crossrange (+ left), rad, from a state (CCI, inertial) at sim time <paramref name="atSeconds"/>.</summary>
    private static void SiteGeometry(IParentBody parent, double3 r, double3 vInertial, double atSeconds, out double downRad, out double crossRad, out double3 vRel)
    {
        vRel = vInertial - double3.Cross(parent.GetAngularVelocityCci(), r);
        double3 rHat = double3.Normalize(r);
        double3 vHat = vRel.NormalizeOrZero();
        double3 site = double3.Normalize(SiteDirCciAt(parent, atSeconds - SimNow()));
        double3 head = (vHat - double3.Dot(vHat, rHat) * rHat).NormalizeOrZero();
        downRad = Math.Atan2(double3.Dot(site, head), double3.Dot(site, rHat));
        crossRad = Math.Asin(Math.Clamp(double3.Dot(double3.Cross(r, vRel).NormalizeOrZero(), site), -1.0, 1.0));
    }

    /// <summary>The side the tracker will bank to in the coast (EntryTracker, +1 right, -1 left): towards the site as it lies at the first touch of the air, the top of the air, and held to the plan's start.</summary>
    private static int CoastSide(IParentBody parent, double3 r, double3 vInertial, double atSeconds)
    {
        SiteGeometry(parent, r, vInertial, atSeconds, out _, out double crossRad, out _);
        return crossRad > 0.0 ? -1 : 1;
    }

    /// <summary>
    /// WHERE THE PLAN TAKES HOLD, from a state (CCI, inertial) at sim time <paramref name="atSeconds"/>: the coast down to the plan start drag in three dimensions (EntryPlanner.PredictStart3D), with the lift at the coast's bank to <paramref name="side"/> as the tracker flies it, and the site's range along the ground track and crossrange from there, where the site will be by then. <paramref name="start"/> is the planner's start state with that range in it, <paramref name="startModel"/> the model with the planet's turn at that place and heading. False if the coast never meets the air.
    ///
    /// The coast's bank matters: 100 deg of it to one side through 15-25 minutes of thin air moved the start of the air ~125 km sideways offline (--orbital-entry-cross), so the side is the one the tracker will choose.
    /// </summary>
    internal static bool StartOfAir(IParentBody parent, EntryModel model, EntryConfig cfg, double3 r, double3 vInertial, double atSeconds, int side,
                                    out EntryPlanner.Start3D start, out double downRad, out double crossRad, out EntryModel startModel)
    {
        downRad = crossRad = double.NaN;
        startModel = model;
        double3 w = parent.GetAngularVelocityCci();
        var s3 = EntryPlanner.PredictStart3D(model, cfg, [r.X, r.Y, r.Z], [vInertial.X, vInertial.Y, vInertial.Z], [w.X, w.Y, w.Z], side);
        if (s3 is not { } found)
        {
            start = default;
            return false;
        }
        var p = new double3(found.Position[0], found.Position[1], found.Position[2]);
        var v = new double3(found.Velocity[0], found.Velocity[1], found.Velocity[2]);
        SiteGeometry(parent, p, v, atSeconds + found.SecondsAhead, out downRad, out crossRad, out double3 rel);
        // As the flight measures it (OrbitalEntry): a site more than half the globe ahead reads as behind on the atan2.
        if (downRad < -0.5 * Math.PI)
            downRad += 2.0 * Math.PI;
        found.X[EntryDynamics.IS] = downRad;
        startModel = model.WithRotationAt(parent, p, rel);
        start = found;
        return true;
    }

    /// <summary>The most the cheap measure moves in one scan step along a pass, m: a bigger jump is its wrap at the far side of the globe, not a pass crossing the aim (a step is at most 60 s, ~450 km).</summary>
    private const double AimPassJumpM = 5_000_000.0;

    /// <summary>The crossrange allowance of the scan, m, over the craft's reach: the scan measures the crossrange at the top of the air, which can sit this far off the crossrange where the plan takes hold (3a), so a pass is only judged on the latter.</summary>
    private const double AimScanCrossSlackM = 1_000_000.0;

    /// <summary>How far, s, the refinement of a pass on the 3-D measure walks from the burn time the scan lined up before it gives the pass up: the old 2-D measure was 500-760 km out offline, about 100 s of burn time, and 2550 km in the 2026-12-06 flight; the scan's measure with the 3-D coast's arc is within 13 km offline for sites up to 500 km off the track, so this is a wide margin for the coast's bend and the game's air.</summary>
    private const double AimRefineSpanS = 900.0;

    /// <summary>
    /// Steps 2 and 3: the corridor from one predicted entry, then the first burn time over the horizon whose pass comes within the crossrange limit and puts the site at the aimed range ahead of the start of the air. The scan lines passes up on the cheap measure from the top of the air; each is then refined on the 3-D one (3a, StartOfAir) and taken if its crossrange where the plan takes hold is within the limit.
    /// </summary>
    private static bool SearchAimedDeparture(Vehicle vehicle, IParentBody parent, DeorbitRequest request, OrbitalEntryState st, EntryConfig cfg, double now, out string refusal)
    {
        refusal = "";
        double R0 = parent.MeanRadius;
        double lead = 120.0;
        double t0 = now + lead;
        double period = request.Source.IsBound() ? request.Source.Period : 5400.0;
        if (!double.IsFinite(period) || period <= 0) period = 5400.0;

        // The mass after the burn, from the first burn that can be had.
        double mass = request.Mass;
        for (double t = t0; t < t0 + period; t += 30.0)
        {
            if (EntryDeorbitPlanner.PlanAt(request, t, out _, _s.DeorbitEntryMeasuredPreparation) is { } first)
            {
                mass = first.CutoffMass;
                t0 = t;
                break;
            }
        }
        EntryModel model = OrbitalEntryModel(parent, st.AimAero, st.AimTrim, mass, 1.0, 1.0);
        st.AimModel = model;

        // The coast from the entry interface to the start drag, and the corridor there: the same for every burn time to within the orbit's own variation.
        if (!EntryDeorbitPlanner.TryArrival(request, t0, out double refArrival, out StateVectors refState))
        {
            refusal = "AIMED ENTRY: THE ENTRY BURN DOES NOT MEET THE AIR.";
            return false;
        }
        if (!StartOfAir(parent, model, cfg, refState.PositionCci, refState.VelocityCci, refArrival, CoastSide(parent, refState.PositionCci, refState.VelocityCci, refArrival),
                        out EntryPlanner.Start3D coast, out _, out _, out EntryModel refModel))
        {
            refusal = "AIMED ENTRY: THE ENTRY DOES NOT REACH THE START DRAG.";
            return false;
        }
        // The scan's measure: the range at the top of the air less the coast's share of it, the arc the 3-D coast from this burn covers along its track over the turning ground (EntryPlanner.CoastArc). It is the coast's alone, as main's 2-D coast arc was, not the site's: taken as the difference of the site's along-track angles at the top of the air and at the start of this reference burn, as the first version of 3a did, it depended on where the site sat against this one pass (the first burn that can be had, not one near the site). A site near the pole of that pass's great circle reads ill-conditioned at both ends, the planet's turn during the coast enters divided by the cosine of the crossrange, and the coast came out thousands of km off, or one globe short past half a globe (harness, a 400 km orbit: -36817 km, and no pass lined up).
        double3 wRef = parent.GetAngularVelocityCci();
        double coastRad = EntryPlanner.CoastArc([refState.PositionCci.X, refState.PositionCci.Y, refState.PositionCci.Z],
                                                [refState.VelocityCci.X, refState.VelocityCci.Y, refState.VelocityCci.Z], [wRef.X, wRef.Y, wRef.Z], coast);
        if (!double.IsFinite(coastRad))
        {
            refusal = "AIMED ENTRY: THE ENTRY DOES NOT REACH THE START DRAG.";
            return false;
        }
        double coastRangeM = coastRad * R0;
        double coastS = coast.SecondsAhead;
        // Flown from the predicted start of the air itself, as the plans' own corridor is (EntryPlanner.ReachBand).
        (double shortM, double longM) = EntryPlanner.Corridor(refModel, cfg, coast.E, coast.X);
        shortM += cfg.TerminalRangeM;
        longM += cfg.TerminalRangeM;
        double fraction = Math.Clamp(_s.OrbitalEntryAimFraction, 0.0, 1.0);
        // The scan's target: the corridor as if there were nothing to turn (3c); each pass is refined on its own crossrange's.
        double target = shortM + fraction * (longM - shortM) + st.AimShiftM;
        st.AimShortM = shortM;
        st.AimLongM = longM;
        st.AimCoastRangeM = coastRangeM;
        st.AimCoastS = coastS;
        st.AimTargetM = target;
        st.AimBankFloorDeg = 0.0;
        // The craft's own crossrange limit, not a fixed one: a pass is taken only if its crossrange, AIM CROSSRANGE MARGIN times over, is inside the craft's one-sided reach from that pass's start (TargetFor). The scan's cut, on the cheap measure, is the larger reach either side from the reference start.
        double aimMargin = Math.Max(_s.OrbitalEntryAimCrossMargin, 1.0);
        double maxCross = Math.Max(EntryCrossrange.PeakReach(refModel, cfg, coast.E, coast.X, 1.0).ReachM,
                                   EntryCrossrange.PeakReach(refModel, cfg, coast.E, coast.X, -1.0).ReachM) / aimMargin;
        AimCrossTable table = AimCrossTable.Build(refModel, cfg, coast.E, coast.X, longM - cfg.TerminalRangeM);
        // Passes whose crossrange the craft cannot turn out at any bank, and the closest of them, signed.
        int beyondReach = 0;
        double beyondCross = double.PositiveInfinity, beyondPeakM = double.NaN, beyondPeakBank = double.NaN;
        // The last pass TargetFor judged, for its log line: the craft's reach that side and whether it fell short.
        double lastPeakM = double.NaN, lastPeakBank = double.NaN;
        bool lastBeyond = false;

        // The target for a pass with this crossrange where the plan takes hold (3c), from that pass's own start of the air: the planet's turn helps or costs the craft by the latitude and heading it meets the air at, so the reach is the pass's (EntryCrossrange.BankFor), and only the long edge at a bank is read from the table. NaN past the craft's reach.
        double TargetFor(double crossM, EntryModel passModel, double e0, double[] x0, out double bankDeg, out double longAtM)
        {
            longAtM = longM;
            bankDeg = 0.0;
            var (peakM, peakBank) = EntryCrossrange.PeakReach(passModel, cfg, e0, x0, crossM);
            (lastPeakM, lastPeakBank) = (peakM, peakBank);
            lastBeyond = !(peakM >= Math.Abs(crossM) * aimMargin);
            if (lastBeyond)
            {
                beyondReach++;
                if (Math.Abs(crossM) < beyondCross)
                    (beyondCross, beyondPeakM, beyondPeakBank) = (Math.Abs(crossM), peakM, peakBank);
                return double.NaN;
            }
            if (!(cfg.CrossrangeMargin > 0.0))
                return target;
            // Inside the craft's reach but not CROSSRANGE MARGIN's: BankFor gives the bank of the most reach, as the flight takes it.
            bankDeg = EntryCrossrange.BankFor(passModel, cfg, e0, x0, crossM).BankDeg;
            longAtM = Math.Min(table.LongAtM(bankDeg) + cfg.TerminalRangeM, longM);
            return shortM + fraction * (longAtM - shortM) + st.AimShiftM;
        }

        // f(t) = range ahead at the start of the air less the aim: falls as the burn moves later along a pass. The cheap measure, from the top of the air.
        bool Eval(double t, out double f, out double crossM)
        {
            f = crossM = double.NaN;
            if (!EntryDeorbitPlanner.TryArrival(request, t, out double arrival, out StateVectors s))
                return false;
            // The site where it is at the arrival, as the coast range is measured: over the ground, in the turning frame (see AimLambert).
            SiteGeometry(parent, s.PositionCci, s.VelocityCci, arrival, out double down, out double cross, out _);
            crossM = cross * R0;
            f = down * R0 - coastRangeM - target;
            return down > 0.0;
        }

        // The same from where the plan takes hold (3a), against the pass's own target.
        bool Eval3(double t, double aim, out double f, out double crossM)
        {
            f = crossM = double.NaN;
            if (!EntryDeorbitPlanner.TryArrival(request, t, out double arrival, out StateVectors s))
                return false;
            if (!StartOfAir(parent, model, cfg, s.PositionCci, s.VelocityCci, arrival, CoastSide(parent, s.PositionCci, s.VelocityCci, arrival),
                            out _, out double down, out double cross, out _))
                return false;
            crossM = cross * R0;
            f = down * R0 - aim;
            return down > 0.0;
        }

        double horizon = Math.Max(_s.OrbitalEntryAimHorizonH, 0.1) * 3600.0;
        double step = Math.Clamp(period / 180.0, 10.0, 60.0);

        // A pass the scan lined up near tc, refined on the 3-D measure: walk from tc the way f says until it changes sign, then bisect. NaN if it never does within AimRefineSpanS.
        double Refine(double tc, out double crossM, out double aim, out double bankDeg, out double longAtM)
        {
            crossM = aim = bankDeg = longAtM = double.NaN;
            // The pass's target, once, from where the plan takes hold at tc: over the refinement the crossrange moves a few km.
            if (!EntryDeorbitPlanner.TryArrival(request, tc, out double arrival, out StateVectors s)
                || !StartOfAir(parent, model, cfg, s.PositionCci, s.VelocityCci, arrival, CoastSide(parent, s.PositionCci, s.VelocityCci, arrival),
                               out EntryPlanner.Start3D start, out _, out double crossC, out EntryModel passModel))
                return double.NaN;
            crossM = crossC * R0;
            aim = TargetFor(crossM, passModel, start.E, start.X, out bankDeg, out longAtM);
            if (!double.IsFinite(aim))
                return double.NaN;
            double passAim = aim;
            if (!Eval3(tc, passAim, out double fc, out _))
                return double.NaN;
            // Site still beyond the aim: burn later.
            double dir = fc > 0 ? 1.0 : -1.0;
            double a = tc, fa = fc, b = double.NaN;
            for (double walked = step; walked <= AimRefineSpanS + 1e-9; walked += step)
            {
                double t = tc + dir * walked;
                if (t < t0 || t > t0 + horizon || !Eval3(t, passAim, out double ft, out _))
                    return double.NaN;
                if (Math.Sign(ft) != Math.Sign(fa))
                {
                    b = t;
                    break;
                }
                a = t;
                fa = ft;
            }
            if (double.IsNaN(b))
                return double.NaN;
            double lo = Math.Min(a, b), hi = Math.Max(a, b);
            for (int i = 0; i < 40 && hi - lo > 0.05; i++)
            {
                double mid = 0.5 * (lo + hi);
                if (Eval3(mid, passAim, out double fm, out _) && fm > 0) lo = mid; else hi = mid;
            }
            double td = 0.5 * (lo + hi);
            return Eval3(td, passAim, out _, out crossM) ? td : double.NaN;
        }

        double bestCross = double.PositiveInfinity;
        // Over the passes close enough to the track: the most and least range ahead the site ever sat at the start of the air, to say why none lined up.
        double aheadMax = double.NegativeInfinity, aheadMin = double.PositiveInfinity;
        bool havePrev = false;
        double tPrev = 0, fPrev = 0;
        // Every pass the scan sees, logged with why it was taken or not: the search takes the first good one, so the passes before it are the ones worth seeing.
        bool haveAll = false;
        double fAll = 0;
        int passNo = 0;
        void LogPass(double tBurn, string what) => GuidanceLog.Info(vehicle, FormattableString.Invariant(
            $"Aimed entry pass {++passNo}: burn in {tBurn - now:F0} s ({(tBurn - now) / 3600:F1} h), {what}."));
        for (double t = t0; t <= t0 + horizon; t += step)
        {
            bool ok = Eval(t, out double f, out double crossM);
            if (ok && Math.Abs(crossM) < Math.Abs(bestCross)) bestCross = crossM;
            // A pass crossing the aim on the cheap measure, not the measure's wrap at the far side of the globe.
            bool crossing = ok && haveAll && fAll > 0 && f <= 0 && fAll - f < AimPassJumpM;
            haveAll = ok;
            fAll = f;
            if (crossing && Math.Abs(crossM) > maxCross + AimScanCrossSlackM)
                LogPass(t, FormattableString.Invariant($"{crossM / 1000:F0} km across at the top of the air: skipped, more than the scan's cut ({(maxCross + AimScanCrossSlackM) / 1000:F0} km: the craft's reach over AIM CROSSRANGE MARGIN, plus {AimScanCrossSlackM / 1000:F0} km for the coast)"));
            if (!ok || Math.Abs(crossM) > maxCross + AimScanCrossSlackM)
            {
                havePrev = false;
                continue;
            }
            aheadMax = Math.Max(aheadMax, f + target);
            aheadMin = Math.Min(aheadMin, f + target);
            if (havePrev && fPrev > 0 && f <= 0)
            {
                double lo = tPrev, hi = t;
                for (int i = 0; i < 40 && hi - lo > 0.05; i++)
                {
                    double mid = 0.5 * (lo + hi);
                    if (Eval(mid, out double fm, out _) && fm > 0) lo = mid; else hi = mid;
                }
                lastPeakM = lastPeakBank = double.NaN;
                lastBeyond = false;
                double td = Refine(0.5 * (lo + hi), out double cross3M, out double passTarget, out double passBank, out double passLong);
                string passAt = FormattableString.Invariant($"{crossM / 1000:F0} km across at the top of the air, {cross3M / 1000:F0} where the plan takes hold, the craft's reach that side {lastPeakM / 1000:F0} km at {lastPeakBank:F0} deg");
                if (double.IsNaN(td))
                    LogPass(0.5 * (lo + hi), passAt + (lastBeyond
                        ? FormattableString.Invariant($": skipped, more than the reach over AIM CROSSRANGE MARGIN {aimMargin:F2} ({lastPeakM / aimMargin / 1000:F0} km)")
                        : double.IsFinite(lastPeakM)
                            ? FormattableString.Invariant($": skipped, the site never sits at the aim ({passTarget / 1000:F0} km ahead) within {AimRefineSpanS:F0} s of burn time")
                            : ": skipped, no start of the air from it"));
                if (double.IsFinite(td)
                    && EntryDeorbitPlanner.TryArrival(request, td, out double arrival, out StateVectors s)
                    && StartOfAir(parent, model, cfg, s.PositionCci, s.VelocityCci, arrival, CoastSide(parent, s.PositionCci, s.VelocityCci, arrival),
                                  out EntryPlanner.Start3D start, out double down, out double cross, out EntryModel startModel))
                {
                    SiteGeometry(parent, s.PositionCci, s.VelocityCci, arrival, out double downTop, out double crossTop, out _);
                    LogPass(td, passAt + FormattableString.Invariant($": taken, bank floor {passBank:F1} deg"));
                    st.AimTargetM = passTarget;
                    st.AimLongM = passLong;
                    st.AimBankFloorDeg = passBank;
                    st.AimModel = startModel;
                    st.AimDeparture = td;
                    st.AimStartE = start.E;
                    st.AimStartX = start.X;
                    st.AimStartRangeM = down * R0;
                    st.AimCrossM = cross * R0;
                    // The coast's share of the range for this burn, for the Lambert's entry point.
                    st.AimCoastRangeM = Upfg.UpfgTarget.WrapPi(downTop - down) * R0;
                    st.AimCoastS = start.SecondsAhead;
                    GuidanceLog.Info(vehicle, FormattableString.Invariant(
                        $"Aimed entry search: corridor {shortM / 1000:F0}-{passLong / 1000:F0} km at the start of the air (long edge {longM / 1000:F0} km at {cfg.BankMinDeg:F0} deg, {passLong / 1000:F0} at the crossrange's {Math.Max(passBank, cfg.BankMinDeg):F1} deg; coast {start.SecondsAhead:F0} s, {st.AimCoastRangeM / 1000:F0} km from the interface, in 3-D), aimed {passTarget / 1000:F0} km (fraction {fraction:F2}, shift {st.AimShiftM / 1000:F0} km); burn in {td - now:F0} s, site {st.AimStartRangeM / 1000:F0} km ahead and {st.AimCrossM / 1000:F1} km across where the plan takes hold ({crossTop * R0 / 1000:F1} km across at the top of the air)."));
                    return true;
                }
            }
            havePrev = true;
            tPrev = t;
            fPrev = f;
        }
        if (!double.IsFinite(bestCross))
            refusal = "AIMED ENTRY: NO BURN IN THE HORIZON MEETS THE AIR.";
        else if (beyondReach > 0)
            refusal = FormattableString.Invariant($"AIMED ENTRY: PASSES COME NEAR THE SITE, BUT THE CLOSEST, {beyondCross / 1000:F0} KM ACROSS WHERE THE PLAN TAKES HOLD, IS MORE THAN THE CRAFT CAN TURN OUT WITH AIM CROSSRANGE MARGIN {aimMargin:F2} ({beyondPeakM / 1000:F0} KM AT MOST, AT {beyondPeakBank:F0} deg BANK THAT SIDE).");
        else if (Math.Abs(bestCross) > maxCross + AimScanCrossSlackM)
            refusal = FormattableString.Invariant($"AIMED ENTRY: NO PASS IN {_s.OrbitalEntryAimHorizonH:F0} H COMES NEAR ENOUGH THE SITE FOR THE CRAFT TO TURN OUT (CLOSEST {Math.Abs(bestCross) / 1000:F0} KM AT THE TOP OF THE AIR).");
        else
            refusal = FormattableString.Invariant(
                $"AIMED ENTRY: PASSES COME NEAR THE SITE, BUT ON THEM IT IS {aheadMin / 1000:F0}-{aheadMax / 1000:F0} KM AHEAD AT THE AIR, NEVER THE AIMED {target / 1000:F0} KM (CORRIDOR {shortM / 1000:F0}-{longM / 1000:F0}, COAST {coastRangeM / 1000:F0} KM).");
        GuidanceLog.Info(vehicle, FormattableString.Invariant(
            $"Aimed entry search failed: corridor {shortM / 1000:F0}-{longM / 1000:F0} km, aimed {target / 1000:F0} km, coast {coastS:F0} s and {coastRangeM / 1000:F0} km, closest crossrange at the top of the air {Math.Abs(bestCross) / 1000:F1} km, {beyondReach} refinement step(s) past the craft's crossrange reach (closest {(double.IsFinite(beyondCross) ? beyondCross / 1000 : double.NaN):F0} km, the most one-sided turning covers that side {beyondPeakM / 1000:F0} km at {beyondPeakBank:F0} deg), the craft's reach from the reference start {maxCross * aimMargin / 1000:F0} km at most (AIM CROSSRANGE MARGIN {aimMargin:F2}), site ahead {aheadMin / 1000:F0}-{aheadMax / 1000:F0} km on passes scanned."));
        return false;
    }

    /// <summary>
    /// 3c's long edges, worked out once from the reference start of the air, as the corridor is: for banks from 0 to 60 deg in 2.5 deg steps, the corridor's long edge flown at that bank as the floor (the planner's LONG, EntryPlanner.Corridor), rad. The reach itself is each pass's own (TargetFor): it moves with the latitude and heading the pass meets the air at, the long edge hardly does.
    /// </summary>
    private sealed class AimCrossTable
    {
        private const double StepDeg = 2.5, MaxDeg = 60.0;
        private readonly double[] _bank, _long;
        private readonly double _r0;

        private AimCrossTable(double[] bank, double[] lng, double r0) => (_bank, _long, _r0) = (bank, lng, r0);

        public static AimCrossTable Build(EntryModel model, EntryConfig cfg, double e0, double[] x0, double longAtMinM)
        {
            double R0 = model.BodyRadius;
            var bank = new System.Collections.Generic.List<double>();
            var lng = new System.Collections.Generic.List<double>();
            double top = Math.Min(MaxDeg, cfg.BankMaxDeg - 20.0);
            for (double b = 0.0; b <= top + 1e-9; b += StepDeg)
            {
                double longRad;
                if (b <= cfg.BankMinDeg)
                    longRad = longAtMinM / R0;
                else
                {
                    EntryConfig at = cfg.Clone();
                    at.CrossrangeBankDeg = b;
                    longRad = EntryPlanner.Corridor(model, at, e0, x0).LongM / R0;
                }
                bank.Add(b);
                lng.Add(longRad);
            }
            return new AimCrossTable(bank.ToArray(), lng.ToArray(), R0);
        }

        /// <summary>The long edge flown at a floor of <paramref name="bankDeg"/>, m of range (the terminal range not added).</summary>
        public double LongAtM(double bankDeg)
        {
            if (_bank.Length == 0)
                return double.NaN;
            if (bankDeg <= _bank[0])
                return _long[0] * _r0;
            for (int i = 1; i < _bank.Length; i++)
                if (bankDeg <= _bank[i])
                {
                    double f = (bankDeg - _bank[i - 1]) / (_bank[i] - _bank[i - 1]);
                    return (_long[i - 1] + f * (_long[i] - _long[i - 1])) * _r0;
                }
            return _long[^1] * _r0;
        }
    }
}
