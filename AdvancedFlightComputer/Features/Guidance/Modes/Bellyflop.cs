#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System;
using System.Threading;
using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Guidance.Scvx.Bellyflop;
using AdvancedFlightComputer.Guidance.Scvx.OrbitalEntry;
using AdvancedFlightComputer.Guidance.Numerics.Flight;
using Brutal.Numerics;
using KSA;

/// <summary>
/// BELLYFLOP: the belly-first terminal descent from the orbital entry's hand-over to the flip (docs/guidance/bellyflop-design.md).
///
///  AIM. Before each entry re-plan, the range the entry leaves at the hand-over is set to bellyflop's predicted fall from the plan's own hand-over state (BellyflopPlanner.FallRange), held at 20 deg of pitch, so the entry aims at the ground through it; and its reach band, the falls held nose down and nose up, outside which alone the entry prices the range (EntryConfig.TerminalRangeShortM).
///  PLAN. From OrbitalEntryBellyflopArmMach the planner (Scvx/Bellyflop) solves in the background on its own worker, warm from its last plan: pitch and bank (the airflow's angles on the belly) and yaw over a free flight time, falling onto the site.
///  TAKE-OVER. At its first converged plan, from OrbitalEntryBellyflopArmMach (the entry's hand-over at OrbitalEntryHandoverMach is only the latest), bellyflop flies the craft: the yaw reference is held from then, and the plan's angles become the nose and belly the attitude controller is given, as the entry's are.
/// </summary>
public static partial class GuidanceWindow
{
    private static BellyflopConfig BellyflopConfigNow()
    {
        BellyflopConfig cfg = BellyflopSettings();
        // A catch comes down strictly overhead (CatchDescent); a landing keeps its wider cone.
        return BellyflopExperiment.Apply(_s.Catch != null ? CatchDescent.Apply(cfg) : cfg);
    }

    private static BellyflopConfig BellyflopSettings() => new()
    {
        AngleMaxDeg = _s.OrbitalEntryBellyflopAngleMaxDeg,
        PitchUpMaxDeg = _s.OrbitalEntryBellyflopPitchUpDeg,
        BankMaxDeg = _s.OrbitalEntryBellyflopBankMaxDeg,
        AngleRateDegS = Math.Max(_s.OrbitalEntryRollRateDegS, 1.0),
        YawRateDegS = Math.Max(_s.OrbitalEntryRollRateDegS, 1.0),
    };

    /// <summary>The landing-site frame at the site's ground, and the site's distance from the body's centre.</summary>
    private static KsaFrameBridge.SiteFrame BellyflopSiteFrame(IParentBody parent, out double siteRadius)
    {
        siteRadius = parent.MeanRadius + SiteTerrainHeight(parent);
        return KsaFrameBridge.BuildSiteFrame(SiteDirCciAt(parent, 0) * siteRadius);
    }

    /// <summary>
    /// The range the entry should leave at its hand-over: bellyflop's predicted belly-first fall from the plan's own hand-over state, easing from the entry's angle of attack there. Kept as it was where there is nothing to predict from yet.
    /// </summary>
    private static void UpdateBellyflopRangeTarget(Vehicle vehicle, IParentBody parent, OrbitalEntryState st)
    {
        var bf = st.Bellyflop;
        if (!EntryFlips || !st.TablesReady || st.Aero?.BellyBodyAero == null || st.Plan == null)
            return;
        var frame = BellyflopSiteFrame(parent, out double siteRadius);
        // THE FALL ALONG THE APPROACH: the bearing from the craft to the site, the way the entry flies in, not site +x (east): the model turns with the body, so its
        // Coriolis terms, the vertical one above all, change the fall's time and range with the heading (review, 2026-12-06). Build falls back to +x where the craft
        // is over the site.
        double[] xNow = KsaFrameBridge.ToModelState(vehicle, frame);
        BellyflopModel model = KsaBellyflopSetup.Build(vehicle, parent, frame, siteRadius, st.Aero, new double3(-xNow[0], -xNow[1], 0), BellyflopForceScale(st), out _);
        if (model == null)
            return;
        var p = st.Plan;
        int last = p.E.Length - 1;
        double handMach = _s.OrbitalEntryHandoverMach;
        // The entry's angle of attack there is from nose-first; the belly's is 90 deg less.
        double alphaBelly = (90.0 - st.Trim.AlphaAt(handMach)) * Math.PI / 180.0;
        double altitude = p.AltitudeM[last] - (siteRadius - parent.MeanRadius);
        // Holding BellyflopAimPitchDeg rather than falling flat: bellyflop can glide far beyond its flat fall and go only a little short of it, so the site is aimed inside its reach, not at the short edge.
        BellyflopConfig bcfg = BellyflopConfigNow();
        List<(double CoveredM, double Mach)> aimTrack = [], shortTrack = [], longTrack = [];
        double range = BellyflopPlanner.FallRange(model, bcfg, altitude, p.SpeedMs[last], p.Gamma[last], alphaBelly, BellyflopAimPitchDeg * Math.PI / 180.0, aimTrack);
        // The fall ends BELLYFLOP AIM SHORT before the site, so the entry leaves that much more; a catch's aim on the tower's side, its share along the approach.
        double aimShort = BellyflopAimAlongM(parent, frame, new double3(-xNow[0], -xNow[1], 0).NormalizeOrZero());
        if (double.IsFinite(range) && range > 0)
            bf.TerminalRangeM = range + aimShort;
        // The reach band: the fall held at the reserve's share of the pitch limits each way, nose down (short) and nose up (long). Turns and sideslip reach a little shorter still, so the short edge is a safe one.
        double share = Math.Clamp(bcfg.LimitMargin, 0.1, 1.0);
        double shortM = BellyflopPlanner.FallRange(model, bcfg, altitude, p.SpeedMs[last], p.Gamma[last], alphaBelly, -share * bcfg.AngleMaxDeg * Math.PI / 180.0, shortTrack);
        double longM = BellyflopPlanner.FallRange(model, bcfg, altitude, p.SpeedMs[last], p.Gamma[last], alphaBelly, share * bcfg.PitchUpMaxDeg * Math.PI / 180.0, longTrack);
        if (double.IsFinite(shortM) && double.IsFinite(longM) && longM > shortM && shortM > 0)
        {
            (bf.TerminalShortM, bf.TerminalLongM) = (Math.Min(shortM + aimShort, bf.TerminalRangeM), Math.Max(longM + aimShort, bf.TerminalRangeM));
            if (double.IsFinite(range) && range > 0)
                bf.Falls = new(ToGo(shortTrack, shortM + aimShort), ToGo(longTrack, longM + aimShort), ToGo(aimTrack, range + aimShort));
        }

        // Range to go from the ground covered, never under zero: a fall held nose down passes the site and glides back to it, so from there down no range is too short.
        static (double RangeM, double Mach)[] ToGo(List<(double CoveredM, double Mach)> track, double totalM)
        {
            var curve = new (double RangeM, double Mach)[track.Count];
            for (int i = 0; i < curve.Length; i++)
                curve[i] = (Math.Max(totalM - track[i].CoveredM, 0.0), track[i].Mach);
            return curve;
        }
    }

    /// <summary>
    /// The offset bellyflop's next solve aims with: the rule's (BellyflopAimOffset: BELLYFLOP AIM SHORT along the bearing, a catch's on the tower's side) until touchdown
    /// guidance's standby has a plan, then, with BELLYFLOP FOLLOWS TOUCHDOWN on, moved toward where that plan lights (HandoverAimRules). A catch's too (the user,
    /// 2026-12-11: "add the new logic to a catch, that was the whole point"), kept on the tower's side (HandoverAimRules.KeepTowerSide; the user's earlier call: the fall
    /// out on the tower's side, facing the tower). A moved site starts again from the rule.
    /// </summary>
    private static double3 BellyflopAimOffsetNow(Vehicle vehicle, IParentBody parent, KsaFrameBridge.SiteFrame frame, BellyflopState bf, bool siteMoved, double now)
    {
        double3 rule = BellyflopAimOffset(parent, frame, bf.BearingLocal);
        if (!_s.BellyflopFollowsTouchdown || siteMoved)
        {
            bf.TouchdownAim = new double3(double.NaN, double.NaN, 0.0);
            bf.TouchdownAimAt = double.NaN;
            bf.TouchdownGap = new double3(double.NaN, double.NaN, 0.0);
            return rule;
        }
        var plan = StandbyPlanForBellyflopAim(now);
        if (!double.IsFinite(bf.TouchdownAim.X))
        {
            if (plan == null)
                return rule;
            bf.TouchdownAim = rule;
            bf.TouchdownAimAt = now;
            GuidanceLog.Info(vehicle, FormattableString.Invariant(
                $"Bellyflop follows touchdown: the aim moves from {Math.Sqrt(rule.X * rule.X + rule.Y * rule.Y):F0} m short of the site toward where touchdown's plans light, smoothed over {HandoverAimRules.GapSmoothS:F0} s and past a {HandoverAimRules.DeadbandM:F0} m dead band, at most {HandoverAimRules.MaxRateMs:F0} m/s and {HandoverAimRules.MaxOffsetM:F0} m from the site{(_s.Catch != null ? FormattableString.Invariant($", at least {HandoverAimRules.CatchTowerSideMinM:F0} m out on the tower's side") : "")}, held from {HandoverAimRules.FreezeBeforeIgnitionS:F0} s before its ignition."));
        }
        double dt = now - bf.TouchdownAimAt;
        bf.TouchdownAimAt = now;
        BellyflopPlan own = bf.Plan;
        int k = plan?.CoastIntervals ?? 0;
        if (plan == null || own == null || plan.X == null || plan.X.Length < (k + 1) * 14
            || !HandoverAimRules.PlanMovesAim(now - plan.SolvedAt, plan.IgnitionTime - now))
            return bf.TouchdownAim;
        // Where bellyflop's plan has the craft at touchdown's ignition. Its states are about the aim it was solved for, the offset it was last given: back to the site.
        Span<double> b = stackalloc double[6];
        own.StateAt(Math.Clamp(plan.IgnitionTime, own.StartTime, own.EndTime), b);
        double gapX = plan.X[k * 14] - (b[0] - bf.AimOffsetLocal.X);
        double gapY = plan.X[k * 14 + 1] - (b[1] - bf.AimOffsetLocal.Y);
        // The aim follows the gap smoothed, not each plan's: where the standby lights jumps tens of metres from one plan to the next (HandoverAimRules.GapSmoothS).
        (double fx, double fy) = HandoverAimRules.FilterGap(bf.TouchdownGap.X, bf.TouchdownGap.Y, gapX, gapY, dt);
        bf.TouchdownGap = new double3(fx, fy, 0.0);
        (double nx, double ny) = HandoverAimRules.Step(bf.TouchdownAim.X, bf.TouchdownAim.Y, fx, fy, dt);
        if (_s.Catch != null && CatchOpenLocal(parent, frame, out double3 open)
            && CatchApproachRules.TowardCatch(open.X, open.Y, CatchApproachRules.CatchFromOpenSide, out double towardX, out double towardY))
            (nx, ny) = HandoverAimRules.KeepTowerSide(nx, ny, towardX, towardY, TouchdownSwitches.FollowTowerMinM > 0.0 ? TouchdownSwitches.FollowTowerMinM : HandoverAimRules.CatchTowerSideMinM);
        bf.TouchdownAim = new double3(nx, ny, 0.0);
        if (now >= bf.TouchdownAimLogAt)
        {
            bf.TouchdownAimLogAt = now + 5.0;
            GuidanceLog.Debug(vehicle, FormattableString.Invariant(
                $"Bellyflop follows touchdown: touchdown lights {Math.Sqrt(gapX * gapX + gapY * gapY):F0} m from bellyflop's path ({gapX:F0}, {gapY:F0}) in {plan.IgnitionTime - now:F1} s, smoothed ({fx:F0}, {fy:F0}); the aim is now x {-nx:F0}, y {-ny:F0} m from the site (the rule's x {-rule.X:F0}, y {-rule.Y:F0})."));
        }
        return bf.TouchdownAim;
    }

    /// <summary>Touchdown guidance's standby plan, for BellyflopAimOffsetNow: a two-phase plan published by the standby and fresh (HandoverAimRules.PlanStaleS); null otherwise.</summary>
    private static Ksa6DofPlan StandbyPlanForBellyflopAim(double now)
        => _s.SixDofStandby && !_s.Converging && _s.Guidance?.Published is { HasCoast: true } p && now - p.SolvedAt <= HandoverAimRules.PlanStaleS ? p : null;

    /// <summary>BELLYFLOP AIM SHORT, m, never negative.</summary>
    private static double BellyflopAimShortM() => Math.Max(_s.OrbitalEntryBellyflopAimUprangeM, 0.0);

    /// <summary>The pitch the entry's aim assumes bellyflop holds after the hand-over, deg: a fall a little longer than flat, so the site sits inside bellyflop's reach with room to go short.</summary>
    private const double BellyflopAimPitchDeg = 20.0;

    /// <summary>Bellyflop's force scale: its own measurement once it has one, else the entry's density scale, measured against the entry's model before the craft turns belly first.</summary>
    private static double BellyflopForceScale(OrbitalEntryState st) => st.Bellyflop.ForceScaleKnown ? st.Bellyflop.ForceScale : st.DensityScale;

    /// <summary>Refusals in a row after which the next solve starts cold.</summary>
    private const int BellyflopColdAfterRefusals = 3;

    /// <summary>Time constant of bellyflop's force-scale low-pass, s, as the entry's.</summary>
    private const double BellyflopScaleSmoothS = 5.0;

    /// <summary>Default bellyflop configuration cached to avoid per-step allocations when reading default gates; through the AFC_XBF_ overrides as BellyflopConfigNow is, so the warm-seed gate and the catch yaw clamp read what the planner gates on (review, 2026-12-06: an A/B on GateDefect or YawMaxDeg moved the planner's and not these).</summary>
    private static readonly BellyflopConfig DefaultBellyflopConfig = BellyflopExperiment.Apply(new());

    /// <summary>
    /// Bellyflop's force scale from this step's measured aero force against its own model's at the angles flown, with scale 1: the air and the tables together, as the craft flies now. The entry's density scale cannot stand in once the craft is belly first, because it compares the drag with the entry's model at its own angle of attack (it read 1.9 in the first flight, doubling the force bellyflop planned with).
    /// </summary>
    private static void MeasureBellyflopForceScale(OrbitalEntryState st, BellyflopModel unit,
                                                   ReadOnlySpan<double> x, double alpha, double beta, double psi, double dt)
    {
        var bf = st.Bellyflop;
        if (!st.AeroAccelKnown || unit == null)
            return;
        if (!unit.AirForce(x, alpha, beta, psi, out double fx, out double fy, out double fz))
            return;
        double modelAccel = Math.Sqrt(fx * fx + fy * fy + fz * fz) / unit.Mass;
        double measured = st.AeroAccelCci.Length();
        if (!(modelAccel > 0.3) || !(measured > 0.3))
            return;
        double ratio = Math.Clamp(measured / modelAccel, 0.5, 2.0);
        if (!bf.ForceScaleKnown)
        {
            bf.ForceScale = ratio;
            bf.ForceScaleKnown = true;
            return;
        }
        bf.ForceScale += Math.Clamp(dt / BellyflopScaleSmoothS, 0.0, 1.0) * (ratio - bf.ForceScale);
    }

    /// <summary>
    /// One step of bellyflop under an orbital entry: take what the worker published, solve again in the background from BELLYFLOP FROM MACH, and take over at the hand-over once a plan has converged.
    /// </summary>
    private static void StepBellyflop(Vehicle vehicle, IParentBody parent, OrbitalEntryState st, double mach, double now, double dt)
    {
        var bf = st.Bellyflop;
        if (!EntryFlips || !st.TablesReady || st.Aero?.BellyBodyAero == null || st.BellyIndex < 0)
            return;
        bool flying = st.Phase == OrbitalEntryPhase.Bellyflop;
        if (!flying && mach > _s.OrbitalEntryBellyflopArmMach)
            return;

        var frame = BellyflopSiteFrame(parent, out double siteRadius);
        double[] x14 = KsaFrameBridge.ToModelState(vehicle, frame);
        double[] x = [x14[0], x14[1], x14[2], x14[3], x14[4], x14[5]];
        // The yaw reference: the bearing to the site, followed until the take-over and held from then; a catch's comes round with its nose (CatchFallRules.BearingToSite,
        // BearingHeld).
        // A SITE MOVED UNDER A FLYING BELLYFLOP (a catch diverted or waved off, a LAND AT pick: BellyflopSiteMoved): the bearing is followed to the new site again,
        // as before the take-over, until a plan solved for it is flown, and the solves start cold. Held, the old bearing went on setting the cone, the crossrange
        // axis, the yaw limit and BELLYFLOP AIM SHORT about the old site (review, 2026-12-06).
        bool siteMoved = flying && BellyflopSiteMoved(parent, bf.Model);
        double3 bellyBody = KsaBellyflopSetup.BellyAxisBody(st.Aero.BellyBodyAero);
        CatchFallSite fall = CatchFallSiteNow(vehicle, parent, frame, bellyBody);
        double noseNow = BellyflopNoseNow(vehicle, frame), keptNose = flying && _s.Catch != null ? _s.Catch.BellyflopNose : double.NaN;
        double bearing = Math.Atan2(bf.BearingLocal.Y, bf.BearingLocal.X);
        double heldBearing = bearing;
        bearing = !flying || siteMoved ? CatchFallRules.BearingToSite(fall, x, bearing, noseNow, keptNose) : CatchFallRules.BearingHeld(fall, bearing, noseNow, keptNose, bf.CatchNoseTurned);
        // A bearing held keeps its vector to the last bit: BellyflopModel.SameYawReference compares it exactly.
        if (bearing != heldBearing || bf.BearingLocal.Length() < 0.5)
            bf.BearingLocal = new double3(Math.Cos(bearing), Math.Sin(bearing), 0.0);
        BellyflopModel model = KsaBellyflopSetup.Build(vehicle, parent, frame, siteRadius, st.Aero, bf.BearingLocal, 1.0, out string why);
        if (model == null)
            return;
        var (aNow, bNow, pNow) = KsaBellyflopSetup.AnglesNow(vehicle, frame, model, bellyBody, x);
        bf.PitchDeg = aNow * 180.0 / Math.PI; bf.BankDeg = bNow * 180.0 / Math.PI; bf.YawDeg = pNow * 180.0 / Math.PI;
        MeasureBellyflopForceScale(st, model, x, aNow, bNow, pNow, dt);
        model = model with { ForceScale = BellyflopForceScale(st), SiteLatDeg = _s.SiteLatDeg, SiteLonDeg = _s.SiteLonDeg };
        // A catch: the yaw the plan's yaw prices pull to, so the fitting line lies along the catch's line before the flip (CatchFallRules.YawRefDeg); 0 for a landing, and until
        // the nose turns (StepCatchNoseTurn).
        double noseTo = CatchFallRules.NoseHeading(fall, bearing, keptNose);
        if (flying && _s.Catch != null && double.IsFinite(noseTo))
            KeepCatchNose(vehicle, parent, frame, bf, fall, x14, noseTo, noseNow);
        // A catch point moved under it is closed nose first again, but not from where the nose has to be round anyway: there it stays turned.
        if (_s.Catch == null || (siteMoved && x[2] > CatchDescent.TurnByHeightM))
            bf.CatchNoseTurned = false;
        else if (flying)
            StepCatchNoseTurn(vehicle, parent, frame, bf, x, noseTo, noseNow, now);
        double catchYawRefDeg = CatchFallRules.YawRefDeg(noseTo, bearing, bf.CatchNoseTurned, DefaultBellyflopConfig.YawMaxDeg);

        // ---- plans: take what the worker published, ask for the next ----
        // A STALE RESULT IS DROPPED: one from a worker since disposed (BellyflopState.Reset: a stop, a re-engage, a vehicle switch) whose solve was still running
        // and published into the state afresh; Source is set on the worker before it publishes, so this test on the main thread has no window (review, 2026-12-06).
        if (Interlocked.Exchange(ref bf.Pending, null) is { } res && res.Source != null && ReferenceEquals(res.Source, bf.Worker))
        {
            bf.Solves++;
            var p = res.Plan;
            string text = p == null ? "no plan: " + res.Why : FormattableString.Invariant(
                $"{(p.Converged ? "converged" : "REFUSED " + res.Why)}, {p.Iterations} it, {p.SolveMs:F0} ms, lands {p.MissM:F0} m from the site after {p.Sigma:F0} s, defect {p.MaxDefect:F3}{(p.Cold ? ", cold" : "")}");
            // A plan whose dynamics closed seeds the next solve, also one refused only for its miss.
            if (p != null && p.MaxDefect <= DefaultBellyflopConfig.GateDefect)
                bf.Warm = p;
            if (p != null && p.Converged)
            {
                bf.RefusedInRow = 0;
                bf.Plan = p;
                bf.PlanAimOffset = new double3(res.AimOffsetX, res.AimOffsetY, 0.0);
                AdoptBellyflopModel(bf, res.Model, x);
                GuidanceLog.Debug(vehicle, $"Bellyflop solve {bf.Solves}: {text}.");
            }
            else
            {
                bf.Refusals++;
                bf.RefusedInRow++;
                bf.LastRefusal = res.Why.Length > 0 ? res.Why : "no plan";
                // Before the take-over the entry is still flying to the hand-over, so a site out of reach from here is expected: said once in the game log, then in the debug log.
                // Under bellyflop a refused plan is still shot from the craft's state, so its landing is what flying it gives: flown when nearer than the plan flown now would land from the same state. Flying the last converged plan on through a run of refusals (2026-11-24, from 15 km down) held its schedule from a state long gone: a 70 deg turn at 13 km, past the site, 1.4 km off.
                bool better = flying && p != null && res.Model != null && p.MissM < res.FlownMissM;
                if (better)
                {
                    bf.Plan = p;
                    bf.PlanAimOffset = new double3(res.AimOffsetX, res.AimOffsetY, 0.0);
                    AdoptBellyflopModel(bf, res.Model, x);
                }
                string flown = better ? FormattableString.Invariant($"; flown, the plan before would land {res.FlownMissM:F0} m off") : "";
                if (flying || bf.Refusals == 1)
                    GuidanceLog.Info(vehicle, $"Bellyflop solve {bf.Solves}: {text}{flown}{(flying ? "" : " (the entry still flies to the hand-over)")}.");
                else
                    GuidanceLog.Debug(vehicle, $"Bellyflop solve {bf.Solves}: {text}.");
            }
        }
        if (now >= bf.NextSolveAt && (bf.Worker == null || !bf.Worker.Busy))
        {
            bf.Worker ??= new Ksa3DofWorker();
            BellyflopConfig cfg = BellyflopConfigNow();
            cfg.YawRefDeg = catchYawRefDeg;
            LimitBellyflopBankToRollTrim(vehicle, st, cfg, mach, aNow);
            // A run of refusals means the warm start no longer leads anywhere from the real state (2026-11-23: 40 in a row, each seeded from the same stale plan): start cold.
            // So does a plan for a site since moved (siteMoved): it leads to the old one.
            bool cold = bf.RefusedInRow >= BellyflopColdAfterRefusals || siteMoved;
            if (siteMoved)
                GuidanceLog.Debug(vehicle, "Bellyflop: the site moved under the plan flown; the bearing follows the new site and the solve starts cold.");
            // THE PLAN FLOWN IN THIS SOLVE'S YAW REFERENCE (BellyflopPlan.YawIn): its yaw is measured from the bearing of the model it was solved with, which a catch's
            // nose turn (CatchFallRules.BearingHeld) or a moved site turns since; re-measured at its nodes, it seeds and is shot (ShotMiss) as the attitudes it flies.
            BellyflopModel flownModel = bf.Model;
            BellyflopPlan planNow = bf.Plan != null && flownModel != null ? bf.Plan.YawIn(flownModel, model) : bf.Plan;
            BellyflopPlan warm = cold ? null : planNow ?? bf.Warm;
            if (cold)
            {
                bf.RefusedInRow = 0;
                bf.Warm = null;
            }
            BellyflopModel solveModel = model;
            bf.AimOffsetLocal = BellyflopAimOffsetNow(vehicle, parent, frame, bf, siteMoved, now);
            double[] xAim = CatchFallRules.AimState(x, bf.AimOffsetLocal.X, bf.AimOffsetLocal.Y);
            BellyflopPlan flownPlan = flying ? planNow : null;
            double aimX = bf.AimOffsetLocal.X, aimY = bf.AimOffsetLocal.Y;
            double a0 = aNow, b0 = bNow, p0 = pNow;
            bf.NextSolveAt = now + Math.Max(_s.OrbitalEntryBellyflopResolveS, 0.25);
            Ksa3DofWorker worker = bf.Worker;
            worker.TryRun(bf, ct =>
            {
                var r = bf.Planner.Solve(solveModel, cfg, xAim, now, a0, b0, p0, warm);
                // Nothing is published once the worker is disposed (BellyflopState.Reset), as the aim worker's (OrbitalEntryAim); the step also drops a result whose
                // Source is not its worker, for one that gets past this test as the reset comes.
                if (ct.IsCancellationRequested)
                    return;
                double flownMiss = flownPlan != null ? BellyflopPlanner.ShotMiss(solveModel, cfg, xAim, now, a0, b0, p0, flownPlan) : double.PositiveInfinity;
                bf.Pending = new BellyflopPlanner.Result { Plan = r.Plan, Why = r.Why, Model = solveModel, FlownMissM = flownMiss, Source = worker, AimOffsetX = aimX, AimOffsetY = aimY };
            });
        }

        // ---- take-over: at the first plan that reaches the site, solved in the background from BELLYFLOP FROM MACH; HAND-OVER MACH is only the latest, where the entry holds its attitude until one comes. Waiting for Mach 5 with a plan in hand (2026-11-24) left the entry to fly on against a point it could no longer reach. ----
        if (!flying && (st.Phase is OrbitalEntryPhase.Entry or OrbitalEntryPhase.Holding)
            && bf.Plan != null && bf.Plan.Converged && bf.Model != null)
        {
            st.Phase = OrbitalEntryPhase.Bellyflop;
            st.Tracker.Reset();
            if (BellyflopExperiment.Text.Length > 0)
                GuidanceLog.Info(vehicle, "Bellyflop experiment: " + BellyflopExperiment.Text + ".");
            GuidanceLog.Info(vehicle, FormattableString.Invariant(
                $"BELLYFLOP TAKES OVER at Mach {mach:F2}, {st.AltitudeM / 1000:F1} km: {Math.Sqrt(x[0] * x[0] + x[1] * x[1]) / 1000:F1} km from the site, the plan landing {bf.Plan.MissM:F0} m from it after {bf.Plan.EndTime - now:F0} s; pitch {bf.PitchDeg:F0}, bank {bf.BankDeg:F0}, yaw {bf.YawDeg:F0} deg."));
            // The nose's heading is chosen here, not on the next step: the standby below may start in this one and says how far the nose is off it. A heading kept from an
            // earlier engage on the same catch goes first (this step chose its own, with nothing kept).
            if (_s.Catch != null)
            {
                _s.Catch.BellyflopNose = double.NaN;
                if (double.IsFinite(noseTo))
                    KeepCatchNose(vehicle, parent, frame, bf, fall, x14, noseTo, noseNow);
            }
        }
        if (st.Phase == OrbitalEntryPhase.Bellyflop)
        {
            var plan = bf.Plan;
            double toGo = Math.Sqrt(x[0] * x[0] + x[1] * x[1]);
            string warn = bf.Refusals > 0 && bf.LastRefusal.Length > 0 ? " (LAST SOLVE REFUSED: " + bf.LastRefusal.ToUpperInvariant() + ")" : "";
            string touchdown = bf.TouchdownStandby ? " TOUCHDOWN " + SixDofStandbyText(now).ToUpperInvariant() + "." : "";
            st.SetStatus(FormattableString.Invariant(
                $"BELLYFLOP: {toGo / 1000:F1} KM TO GO AT {x14[2] / 1000:F1} KM, PLAN LANDS {plan?.MissM ?? double.NaN:F0} M FROM ITS AIM IN {(plan != null ? plan.EndTime - now : double.NaN):F0} s. PITCH {bf.PitchDeg:F0}, BANK {bf.BankDeg:F0}, YAW {bf.YawDeg:F0} DEG.") + touchdown + warn,
                warn: plan == null || warn.Length > 0);
            StepBellyflopTouchdown(vehicle, parent, st, x14, now);
        }
    }

    /// <summary>
    /// The model a newly flown plan was solved with, taken as bf.Model; RE-BASING THE YAW COMMAND on it. The command filter's yaw (BellyflopAttitude) is measured from
    /// the bearing of the model flown, and a catch's nose turn (CatchFallRules.BearingHeld) or a moved site turns that bearing between plans: kept as a number, the
    /// commanded nose stepped by the turn since the last plan at every new one, the step the filter is there to prevent (review, 2026-12-06). So the command's attitude
    /// at the craft's state is re-measured in the new model's reference (BellyflopModel.PsiIn): the same nose and belly, the filter's rate kept. Unchanged where the bearing is (a landing, held from the take-over) or before the filter has started.
    /// </summary>
    private static void AdoptBellyflopModel(BellyflopState bf, BellyflopModel next, double[] x)
    {
        if (next == null)
            return;
        BellyflopModel was = bf.Model;
        if (was != null && double.IsFinite(bf.CmdAt) && double.IsFinite(bf.CmdAlpha) && double.IsFinite(bf.CmdBeta) && double.IsFinite(bf.CmdPsi))
            bf.CmdPsi = Math.IEEERemainder(was.PsiIn(next, x, bf.CmdAlpha, bf.CmdBeta, bf.CmdPsi), 2.0 * Math.PI);
        bf.Model = next;
    }

    /// <summary>How far the site may move under a flying bellyflop before its bearing is taken again, m (BellyflopSiteMoved): over a catch carriage's few metres of follow (CatchAim, CatchFollowM), under the hundreds of metres to km of a divert or a wave-off leg.</summary>
    private const double BellyflopSiteMovedM = 100.0;

    /// <summary>The site has moved more than BellyflopSiteMovedM from the one the plan flown was solved for (BellyflopModel.SiteLatDeg); false where that is unknown.</summary>
    private static bool BellyflopSiteMoved(IParentBody parent, BellyflopModel flown)
        => flown != null && double.IsFinite(flown.SiteLatDeg) && double.IsFinite(flown.SiteLonDeg)
           && LandingSiteRules.DistanceM(flown.SiteLatDeg, flown.SiteLonDeg, _s.SiteLatDeg, _s.SiteLonDeg, parent.MeanRadius) > BellyflopSiteMovedM;

    /// <summary>Natural frequency of the critically damped filter on bellyflop's commanded angles, rad/s (BellyflopAttitude): a step settles in about 2 s, and a turn the plan starts at 7 deg/s asks at most about 5 deg/s^2, inside what the flaps spare at Mach 5.</summary>
    private const double BellyflopCommandOmega = 2.0;

    /// <summary>
    /// THE BANK THE FLAPS CAN HOLD. Bellyflop's bank is the airflow's sideslip on the belly, and the air rolls the craft harder the more of it there is; past a bank the flaps cannot hold that roll, and the attitude is held on the RCS or not at all. A Starship banked to 48 deg 10 km up, its flaps at their stops against 480 kN m of roll and the RCS firing at 98 kg/s; the RCS ran dry, the bank passed the belly-first tables' 45 deg, and it tumbled (2026-11-24). So each plan's bank limit is held to the largest bank, either way, at which the flaps can hold the body's rolling moment with RollTrimShare of their reach, read off the belly-first tables at the Mach and pitch flown now: the same tables and rule the entry trims its pitch on (RetrimWithFlaps), on the roll axis. Never under BankHoldFloorDeg; unchanged where the tables have no flaps.
    /// </summary>
    private static void LimitBellyflopBankToRollTrim(Vehicle vehicle, OrbitalEntryState st, BellyflopConfig cfg, double mach, double pitchRad)
    {
        var bf = st.Bellyflop;
        double hold = BellyflopRollTrimBankDeg(st.Aero, mach, pitchRad);
        if (!double.IsFinite(hold))
            return;
        double limit = Math.Clamp(hold, BankHoldFloorDeg, cfg.BankMaxDeg);
        if (!double.IsFinite(bf.BankHoldDeg) || Math.Abs(limit - bf.BankHoldDeg) >= 5.0)
        {
            GuidanceLog.Info(vehicle, FormattableString.Invariant(
                $"Bellyflop: the flaps hold the roll to {hold:F1} deg of bank at Mach {mach:F2}, pitch {pitchRad * 180.0 / Math.PI:F0} deg; plans bank to {limit:F1} (BELLYFLOP BANK {cfg.BankMaxDeg:F0})."));
            bf.BankHoldDeg = limit;
        }
        cfg.BankMaxDeg = limit;
    }

    /// <summary>The largest bank, deg, at which the flaps hold the body's rolling moment both ways with RollTrimShare of their reach (belly-first tables, BankHoldStepDeg apart); NaN without flap tables.</summary>
    internal static double BellyflopRollTrimBankDeg(KsaAeroSweep.Result aero, double mach, double pitchRad)
    {
        BodyAeroTable body = aero?.BellyBodyMoment;
        var surfaces = aero?.Surfaces;
        if (body == null || surfaces == null || surfaces.Length == 0)
            return double.NaN;
        foreach (var t in surfaces)
            if (t.BellyMoment.Length != t.DeflectionDeg.Length || t.BellyMoment.Length == 0)
                return double.NaN;
        const double deg = Math.PI / 180.0;
        double m = Math.Clamp(mach, body.MachMin, body.MachMax);
        double a = Math.Clamp(pitchRad, KsaAeroSweep.BellyAlphaTableMinDeg * deg, KsaAeroSweep.BellyAlphaTableMaxDeg * deg);
        double held = 0.0;
        for (double b = BankHoldStepDeg; b <= KsaAeroSweep.BellyBetaTableMaxDeg + 1e-9; b += BankHoldStepDeg)
        {
            foreach (double sign in new[] { 1.0, -1.0 })
            {
                double beta = sign * b * deg;
                body.Coefficients(m, a, beta, out double roll, out _, out _);
                double down = 0.0, up = 0.0;
                foreach (var t in surfaces)
                {
                    double lo = 0.0, hi = 0.0;
                    foreach (BodyAeroTable table in t.BellyMoment)
                    {
                        table.Coefficients(m, a, beta, out double r, out _, out _);
                        lo = Math.Min(lo, r);
                        hi = Math.Max(hi, r);
                    }
                    down += lo;
                    up += hi;
                }
                // Held: the flaps' share of their reach brings the body's roll to zero.
                if (!(roll + RollTrimShare * down <= 0.0 && 0.0 <= roll + RollTrimShare * up))
                    return held;
            }
            held = b;
        }
        return held;
    }

    /// <summary>The share of the flaps' rolling reach a plan's bank may use (LimitBellyflopBankToRollTrim): the rest is for the pitch they trim at the same time and for the attitude feedback.</summary>
    private const double RollTrimShare = 0.6;
    private const double BankHoldStepDeg = 2.5;
    private const double BankHoldFloorDeg = 5.0;

    /// <summary>
    /// The oldest standby plan the hand-over from bellyflop takes, s: under the 3 s after which the standby starts again (SixDofStandbyStaleRestartS), over the 0.5 s the glide's takes. While bellyflop flies the craft, touchdown's standby re-solves are refused now and then on small rate and attitude errors at their first node (1.1 to 8 times the gate), so its plan is seldom under 0.5 s old: in the 2026-11-24 15:48 flight it converged three times and was never handed the craft. Once it flies, touchdown re-solves from the craft's state at once.
    /// </summary>
    private const double BellyflopHandoverPlanAgeS = IgnitionSearchRules.HandoverPlanAgeS;

    /// <summary>The flip's share of touchdown's burn-time seed, s: 90 deg at the gimbal's few deg/s^2 at the landing burn's throttle, rest to rest (a Starship's 8 deg/s^2 takes 6.7 s). Only a seed; the plan chooses its own.</summary>
    private const double BellyflopFlipSeedS = 6.0;

    /// <summary>
    /// Bellyflop's plan as a path for touchdown guidance's cold seed (ColdSeed6Dof.BuildAlongPath), as the glide's is (EntrySeedPath): the coast from now to the ignition touchdown seeds (SixDofCoastSeedS) along bellyflop's plan, its position and velocity in the site frame and its nose as the body z axis wanted, so touchdown's coast holds the attitude bellyflop flies; the burn a straight braking burn from the coast's end, thrust against the velocity, slowing evenly to rest over the burn's seed, which the seed's own end correction lays onto the target. Without it touchdown planned a coast of its own, belly first but wandering 60 to 106 deg off vertical; while bellyflop flew the craft every standby re-solve was refused on the attitude at its first node, and the standby never had a plan when the hand-over came due (harness, Starship, 2026-11-24). Null while bellyflop has no plan. The plan and model are immutable, so the worker can sample them.
    /// </summary>
    internal static AdvancedFlightComputer.Guidance.Scvx.SixDof.SeedPath BellyflopSeedPath(double now, double coastS = double.NaN)
    {
        var st = _s.OrbitalEntry;
        var bf = st.Bellyflop;
        BellyflopPlan plan = bf.Plan;
        BellyflopModel model = bf.Model;
        if (st.Phase != OrbitalEntryPhase.Bellyflop || plan == null || model == null)
            return null;
        // From a forecast start (BellyflopForecastOrigin) the caller's coast, from there.
        double coast = Math.Max(double.IsFinite(coastS) ? coastS : _s.SixDofCoastSeedS, 0.0);
        double burn = Math.Max(_s.SixDofEntrySigmaSeed, SixDofStandbyMinSeedS);
        // The aim point's offset (BellyflopAimOffset): BELLYFLOP AIM SHORT along the bearing, or on the tower's side of a catch.
        double3 offset = bf.AimOffsetLocal;
        double ignitionTime = Math.Min(now + coast, plan.EndTime);
        // The plan's states are about its aim point (BellyflopAimOffset): back to the site.
        void Sample(double t, Span<double> x)
        {
            plan.StateAt(Math.Clamp(t, plan.StartTime, plan.EndTime), x);
            x[0] -= offset.X;
            x[1] -= offset.Y;
        }
        var xi = new double[6];
        Sample(ignitionTime, xi);
        double vi = Math.Sqrt(xi[3] * xi[3] + xi[4] * xi[4] + xi[5] * xi[5]);
        return (int phase, double f, Span<double> rv, Span<double> axis, out double thrustN) =>
        {
            thrustN = 0.0;
            if (phase == 0)
            {
                Span<double> x = stackalloc double[6];
                double t = now + f * coast;
                Sample(t, x);
                x.CopyTo(rv);
                var (a, b, p) = plan.ControlAt(Math.Min(t, plan.EndTime));
                Span<double> xa = stackalloc double[6];
                plan.StateAt(Math.Clamp(t, plan.StartTime, plan.EndTime), xa);
                if (!model.Axes(xa, a, b, p, out V3 nose, out _, out _, out _))
                    return false;
                axis[0] = nose.X; axis[1] = nose.Y; axis[2] = nose.Z;
                return true;
            }
            // The braking burn: v(f) = v_i (1 - f), r(f) = r_i + v_i burn (f - f^2 / 2), the thrust against the velocity.
            double g = 1.0 - f, s = burn * (f - 0.5 * f * f);
            for (int i = 0; i < 3; i++)
            {
                rv[i] = xi[i] + xi[3 + i] * s;
                rv[3 + i] = xi[3 + i] * g;
            }
            if (vi > 1e-3)
                for (int i = 0; i < 3; i++) axis[i] = -xi[3 + i] / vi;
            else
            {
                axis[0] = 0; axis[1] = 0; axis[2] = 1;
            }
            // Per unit of mass: the builder clamps it into the engines' range and corrects it for the end; the craft's weight and the braking.
            double gSurface = model.BodyRadius > 0.0 && model.Mu > 0.0 ? model.Mu / (model.BodyRadius * model.BodyRadius) : 9.81;
            thrustN = Math.Max(model.Mass, 1.0) * (vi / burn + gSurface);
            return true;
        };
    }

    /// <summary>The hand-over start's time before the hand-over the ignition-lead rule makes due, s: the standby solves from the craft as measured for the last of it.</summary>
    private const double ForecastBeforeHandoverS = 2.0;

    /// <summary>The forecasts end once their start is this close, s; from then on, for the rest of the approach, every solve starts from the craft as measured.</summary>
    private const double ForecastEndLeadS = 1.0;

    /// <summary>A forecast start is kept until the time wanted for it moves by more than this, s, so the plan's start does not jitter with each ignition.</summary>
    private const double ForecastMoveS = 0.3;

    /// <summary>
    /// THE HAND-OVER START for a catch's touchdown standby under bellyflop (the user's choice, 2026-12-12): the standby solves from where BELLYFLOP'S PLAN puts the craft
    /// ForecastBeforeHandoverS before the ignition-lead hand-over (THREE-DOF TAKEOVER BEFORE IGNITION before the standby's ignition: its search's lock, else its
    /// plan's, else the seed's), at that time, not from the craft as it is now; set into the state for this step (SixDofForecastX/At/SetAt), read by the standby
    /// (StandbyOrigin) and its ignition search. Once that start is ForecastEndLeadS away the forecasts end for the approach, and the standby solves from the craft as
    /// measured, as before, for the last seconds before the hand-over; a plan from a forecast is never handed the craft (SixDofStandbyReady).
    ///  The forecast: the craft's position and velocity now, moved on by what bellyflop's plan does between now and then (so the plan's own offset from the craft
    ///  cancels); the attitude turned the shortest way from the craft's thrust axis now onto bellyflop's nose there; no body rates; the mass as it is.
    ///  WHY (2026-12-12 20:06 catch, caught after a swing, a hold at 18 m and a slow sink): planning from now, the standby's coast glided sideways on the air toward where
    ///  its flip wanted to light, but bellyflop flew straight on until the hand-over, so each ignition search 2 s later found the same ignition worse (0.19, 1.13, 1.21,
    ///  then 1.83 m/s off the catch and "no physical ignition"), the lock stood on the edge, and the flip's throw had no room left. Offline on 2026-12-11 a rough start at
    ///  the predicted hand-over stopped the ignition creeping. AFC_XBF_ForecastStart=0 turns it off.
    /// </summary>
    private static void BellyflopForecastOrigin(Vehicle vehicle, BellyflopState bf, BellyflopPlan plan, double[] x14, double now)
    {
        _s.SixDofForecastX = null;
        _s.SixDofForecastAt = double.NaN;
        _s.SixDofForecastSetAt = double.NaN;
        BellyflopModel model = bf.Model;
        if (bf.ForecastEnded || !IgnitionSearchApplies || BellyflopExperiment.Number("ForecastStart", 1.0) <= 0.0 || model == null || x14 == null || x14.Length < 14)
            return;
        double ignition = double.IsFinite(_s.IgnitionSearchLockedAt) ? _s.IgnitionSearchLockedAt
            : _s.SixDofStandby && _s.Guidance?.Published is { HasCoast: true } td ? td.IgnitionTime
            : now + _s.SixDofCoastSeedS;
        double beforeIgnition = BellyflopExperiment.Number("HandoverBeforeIgnitionS", _s.ThreeDofTakeoverBeforeIgnitionS);
        double wanted = ignition - beforeIgnition - BellyflopExperiment.Number("ForecastBeforeHandoverS", ForecastBeforeHandoverS);
        double at = double.IsFinite(bf.ForecastAt) && Math.Abs(wanted - bf.ForecastAt) <= ForecastMoveS ? bf.ForecastAt : wanted;
        if (!double.IsFinite(at) || at - now < ForecastEndLeadS || at >= plan.EndTime)
        {
            // Ended for good once it had begun: the forecasts run out as the hand-over nears, and never start again from a later ignition.
            if (double.IsFinite(bf.ForecastAt))
            {
                bf.ForecastEnded = true;
                bf.ForecastAt = double.NaN;
                string end = FormattableString.Invariant($"HAND-OVER START ENDS at {x14[2]:F0} m: touchdown's standby solves from the craft as measured, ignition {ignition - now:F1} s from now");
                GuidanceLog.Info(vehicle, "Touchdown guidance: " + end.ToLowerInvariant() + ".");
                SixDofLog.Event(_s, now, end);
            }
            return;
        }
        // Bellyflop's plan now and then; the plan's states are about its aim point, which the difference takes off.
        Span<double> p0 = stackalloc double[6], p1 = stackalloc double[6];
        plan.StateAt(Math.Clamp(now, plan.StartTime, plan.EndTime), p0);
        plan.StateAt(Math.Clamp(at, plan.StartTime, plan.EndTime), p1);
        var (a, b, psi) = plan.ControlAt(Math.Min(at, plan.EndTime));
        if (!model.Axes(p1, a, b, psi, out V3 nose, out _, out _, out _))
            return;
        var xo = (double[])x14.Clone();
        for (int i = 0; i < 6; i++)
            xo[i] = x14[i] + (p1[i] - p0[i]);
        double qw = x14[6], qx = x14[7], qy = x14[8], qz = x14[9];
        var axis = new double3(2.0 * (qx * qz + qw * qy), 2.0 * (qy * qz - qw * qx), 1.0 - 2.0 * (qx * qx + qy * qy));
        var target = new double3(nose.X, nose.Y, nose.Z);
        double targetLen = target.Length();
        if (!(targetLen > 1e-9))
            return;
        target /= targetLen;
        double3 turn = double3.Cross(axis, target);
        double sin = turn.Length(), cos = double3.Dot(axis, target);
        if (sin > 1e-9)
        {
            double half = 0.5 * Math.Atan2(sin, cos);
            double3 n = turn / sin * Math.Sin(half);
            double dw = Math.Cos(half);
            // q_then = q_turn (x) q_now, both taking body axes to the site frame (as StepEntryTouchdownPrepare's forecast).
            xo[6] = dw * qw - n.X * qx - n.Y * qy - n.Z * qz;
            xo[7] = dw * qx + n.X * qw + n.Y * qz - n.Z * qy;
            xo[8] = dw * qy - n.X * qz + n.Y * qw + n.Z * qx;
            xo[9] = dw * qz + n.X * qy - n.Y * qx + n.Z * qw;
        }
        xo[10] = xo[11] = xo[12] = 0.0;
        if (!double.IsFinite(bf.ForecastAt))
        {
            string begin = FormattableString.Invariant(
                $"HAND-OVER START at {x14[2]:F0} m: touchdown's standby solves from bellyflop's forecast {at - now:F1} s ahead ({xo[2]:F0} m, {Math.Sqrt(xo[3] * xo[3] + xo[4] * xo[4] + xo[5] * xo[5]):F0} m/s), {ignition - at:F1} s before ignition {ignition - now:F1} s from now");
            GuidanceLog.Info(vehicle, "Touchdown guidance: " + begin.ToLowerInvariant() + ".");
            SixDofLog.Event(_s, now, begin);
        }
        bf.ForecastAt = at;
        _s.SixDofForecastX = xo;
        _s.SixDofForecastAt = at;
        _s.SixDofForecastSetAt = now;
    }

    /// <summary>Share of the engines' full thrust the burn-time seed assumes on average, less gravity.</summary>
    private const double BellyflopBurnSeedThrottle = 0.7;

    /// <summary>
    /// The flip-and-burn seed from state <paramref name="x"/> (site frame), with <paramref name="accel"/> of full thrust per unit mass and <paramref name="gravity"/>:
    /// a burn that stops the craft at BellyflopBurnSeedThrottle of its thrust less gravity, or for a catch with a speed envelope at the envelope's rate, the flip in it;
    /// and the coast to it at the speed it sinks now, to <paramref name="endZ"/> (0: the site). For a catch, the coast is how long the craft can still fall before a
    /// burn at the corridor's own rate must light (CatchIgnitionHeld).
    /// </summary>
    private static (double Burn, double Coast) BellyflopBurnSeed(double[] x, double accel, double gravity, double endZ)
    {
        double speed = Math.Sqrt(x[3] * x[3] + x[4] * x[4] + x[5] * x[5]);
        double decel = Math.Max(BellyflopBurnSeedThrottle * accel - gravity, 0.3 * (accel - gravity));
        // The burn has the flip in it: the coast's seed holds the craft belly first, so the burn must turn it 90 deg as well as stop it. Seeded with the stop alone (2 s for the Starship at 51 m/s), every cold solve had to turn the craft in the burn's last intervals at 2 rad/s, lengthened the burn 0.2 s an iteration, and was restarted as stalled before it got there (2026-11-24).
        double burn = Math.Max(speed / decel, SixDofStandbyMinSeedS) + BellyflopFlipSeedS;
        // A catch with a speed envelope brakes at the envelope's rate from the fall to the floor's speed, so the cold seed already lights near the height the corridor asks for: the coast's duration moves only a little each iteration, and a seed lit at the minimum-fuel height left the burn too late to bring back (CatchCorridor.cs).
        // Never shorter than the craft's own full thrust less gravity can stop it in: a craft that cannot brake at the envelope's rate needs the longer burn, and its
        // coast to it is the shorter (CatchIgnitionHeld).
        // THE BURN'S HEIGHT AT THE SPEED IT ENDS AT: an envelope's burn brakes to its end speed, not to rest, so it covers 0.5 (v + v_end) t; read as a stop to rest
        // it came out short by 0.5 v_end t and the coast long (review, 2026-12-06). A burn the craft's own full thrust sets stops it, and ends at rest.
        double endSpeed = 0.0;
        if (_s.Catch?.Spec is { ApproachDecelMs2: > 0.0 } catchSpec)
        {
            double envelope = Math.Max(Math.Max(speed - catchSpec.ApproachEndSpeedMs, 0.0) / catchSpec.ApproachDecelMs2, SixDofStandbyMinSeedS);
            double stop = accel > gravity ? speed / (accel - gravity) : 0.0;
            burn = Math.Max(envelope, stop) + BellyflopFlipSeedS;
            if (envelope >= stop)
                endSpeed = Math.Clamp(catchSpec.ApproachEndSpeedMs, 0.0, speed);
        }
        double sink = Math.Max(-x[5], 1.0);
        double coast = Math.Max((x[2] - endZ - sink * BellyflopFlipSeedS - 0.5 * (speed + endSpeed) * (burn - BellyflopFlipSeedS)) / sink, 0.0);
        return (burn, coast);
    }

    /// <summary>
    /// THE HAND-OVER TO TOUCHDOWN, as entry guidance's glide hands over before its ignition (StepEntryTouchdownOwn): from TOUCHDOWN FROM seconds before bellyflop's plan reaches the ground, touchdown guidance solves on standby from the measured state, with a coast to the ignition it chooses, the flip on the craft's whole-sphere aero (KsaAeroSweep.Result.SphereBodyAero) and the landing burn; at its first plan the hand-over is asked for, and taken on the next step ahead of the claim (CheckPendingBellyflopTouchdownHandoff). The engine is off until touchdown's plan lights it.
    /// </summary>
    private static void StepBellyflopTouchdown(Vehicle vehicle, IParentBody parent, OrbitalEntryState st, double[] x14, double now)
    {
        var bf = st.Bellyflop;
        BellyflopPlan plan = bf.Plan;
        if (!_s.OrbitalEntryBellyflopTouchdown || plan == null || now < bf.TouchdownHandoffRetryAt)
            return;
        // TOUCHDOWN FROM STARTS THE STANDBY ONLY: once it runs it is stepped every frame. Gated on every frame, a re-solve whose plan put bellyflop's ground back over
        // TOUCHDOWN FROM left the standby running unstepped, its solve stalled and restarted cold after SixDofStandbyStaleRestartS (review, 2026-12-06).
        if (!bf.TouchdownStandby && !(plan.EndTime - now <= _s.OrbitalEntryBellyflopTouchdownS))
            return;
        double3 siteCci = SiteDirCciAt(parent, 0) * (parent.MeanRadius + SiteTerrainHeight(parent));
        // THE LANDING GROUP chosen on LAND, switched on before touchdown's standby builds its model, as RETRO BURN does at its engage (PrepareSelectedLandingEngines): ORBITAL ENTRY never applied it, so bellyflop handed touchdown every engine that was active, a Starship's three sea-level Raptors whose 39 % floor is more than twice its weight (2026-11-24). Bellyflop flies on while the engines are switched; a group that cannot be confirmed is said once, and touchdown plans on the engines active then.
        if (!bf.TouchdownStandby && SelectedLandingEngines != null && !bf.LandingGroupSettled)
        {
            LandingEnginePreparation engines = PrepareSelectedLandingEngines(vehicle, now, false, out string groupWhy);
            if (engines == LandingEnginePreparation.Waiting)
                return;
            if (engines == LandingEnginePreparation.Refused)
                GuidanceLog.Info(vehicle, $"Touchdown guidance: the landing group was not switched on ({groupWhy}); it plans on the engines active now.");
            bf.LandingGroupSettled = true;
        }
        // The seeds: a burn that stops the craft at BellyflopBurnSeedThrottle of its thrust less gravity, and a coast to it at the speed it falls now.
        double speed = Math.Sqrt(x14[3] * x14[3] + x14[4] * x14[4] + x14[5] * x14[5]);
        double radius = siteCci.Length() + x14[2];
        double ambientPa = KsaEnginePerf.AmbientPressureAt(parent, radius - parent.MeanRadius);
        double thrust = KsaEnginePerf.ActiveThrustCapability(vehicle, ambientPa);
        double gravity = parent.Mu / (radius * radius), accel = thrust / Math.Max(vehicle.TotalMass, 1.0);
        // Refused only where full thrust cannot hold the craft up; whether it can stop in time is touchdown's to plan. At 70 % of it, the flopper's 753 kN were refused all the way down (harness, 2026-11-24).
        if (!(accel - gravity > 0.5))
        {
            LogSixDofStandbyRefusal(vehicle, FormattableString.Invariant($"Touchdown guidance cannot take the flip: {thrust / 1000:F0} kN of active engines cannot stop the craft."));
            return;
        }
        // Not before the flaps' tables are in (TouchdownWaitsForSurfaces): bellyflop flies on meanwhile.
        if (!bf.TouchdownStandby)
        {
            EnsureBoostbackAero(vehicle, parent);
            if (TouchdownWaitsForSurfaces(vehicle, out string waitWhy))
            {
                if (!bf.SurfaceWaitLogged)
                {
                    GuidanceLog.Info(vehicle, "Touchdown guidance: " + waitWhy.ToLowerInvariant() + " before it plans the flip; bellyflop flies on.");
                    bf.SurfaceWaitLogged = true;
                }
                return;
            }
        }
        (double burn, double coast) = BellyflopBurnSeed(x14, accel, gravity, 0.0);
        if (!bf.TouchdownStandby)
        {
            GuidanceLog.Info(vehicle, FormattableString.Invariant(
                $"Touchdown guidance preparing for the flip {plan.EndTime - now:F0} s before bellyflop's ground: planning the coast and the burn from {x14[2]:F0} m at {speed:F0} m/s, a {coast:F0} s coast and a {burn:F1} s burn to seed."));
            SayCatchFallPlace(vehicle, parent, "touchdown guidance starts to plan", warn: true);
            StopSixDofStandby();
            _s.SixDofStandbyRetryAt = now;
            _s.SixDofStandbyPredicted = false;
            _s.SixDofCoastPending = true;
            bf.TouchdownStandby = true;
            bf.TouchdownStandbyAt = now;
            ResetCatchStandby();
        }
        _s.SixDofCoastSeedS = coast;
        // THE HAND-OVER START: the standby solves from where bellyflop's plan puts the craft shortly before the hand-over, while that is still ahead.
        BellyflopForecastOrigin(vehicle, bf, plan, x14, now);
        StepSixDofStandby(vehicle, parent, siteCci, x14, now, burn);
        // BellyflopHandoverAgeS: BellyflopHandoverPlanAgeS, or longer for a plan AFC_X_STANDBY_KEEP kept (an experiment; unset, as before).
        // A plan from the hand-over start counts here (the no-plan backstop asks only whether the standby has a plan), never for the hand-over itself.
        if (SixDofStandbyReady(now, BellyflopHandoverAgeS(), forecastCounts: true))
            bf.StandbyReadyAt = now;
        // The hand-over's lead before the ignition (BellyflopExperiment, AFC_XBF_HandoverBeforeIgnitionS, for an experiment; unset, the setting).
        double beforeIgnition = BellyflopExperiment.Number("HandoverBeforeIgnitionS", _s.ThreeDofTakeoverBeforeIgnitionS);
        // A catch: every plan the standby publishes, once, for whether its ignition is committed (NoteCatchStandbyIgnition).
        NoteCatchStandbyIgnition(beforeIgnition);
        // DUE BEFORE TOUCHDOWN'S PLAN TURNS AWAY from the attitude bellyflop flies (SixDofTurnAwayDue: 1 s before it is 15 deg off), or at the latest THREE-DOF TAKEOVER BEFORE IGNITION before touchdown's ignition or THREE-DOF TAKEOVER BEFORE IMPACT before bellyflop's ground. With the craft's whole-sphere aero, touchdown's plans turn the craft for the flip early, on the air and the flaps; held to the ignition rule alone, its re-solves from the craft bellyflop held belly first drifted off and were refused from 750 m, and it never took the craft (harness, Starship, 2026-11-24). Before that, handed the craft at its first plan with no air moment in its model, it lost the belly-first attitude in the coast (harness, 2026-11-24).
        if (bf.TouchdownHandoff == null && SixDofStandbyReady(now, BellyflopHandoverAgeS()) && _s.Guidance?.Published is { } td)
        {
            double ignition = td.HasCoast ? td.IgnitionTime : now;
            double turnAway = SixDofTurnAwayDue(x14, now);
            // NO FIXED GATE FOR A CATCH: its standby plans inside the corridor (tightened), so its ignition, and with it this rule, comes as early as the corridor needs; and it is due at once when the plans use up the corridor's margin while bellyflop flies on (CatchMarginTracker).
            // The impact lead can be overridden for an experiment (BellyflopExperiment, AFC_XBF_ variables) as the ignition's can; unset, it is the setting.
            double beforeImpact = BellyflopExperiment.Number("HandoverBeforeImpactS", _s.ThreeDofTakeoverBeforeImpactS);
            bool marginLow = NoteCatchMargin(vehicle, td, x14[2]);
            // The margin's hand-over no earlier than CatchMarginHandoverLeadMaxS before the ignition (AFC_XBF_CatchMarginHandoverLeadMaxS for an A/B).
            double marginLeadMax = BellyflopExperiment.Number("CatchMarginHandoverLeadMaxS", CatchApproachRules.CatchMarginHandoverLeadMaxS);
            // A CATCH'S PLAN RULES (the ignition less the lead, the turn-away) only on a COMMITTED IGNITION: its plans' time to the ignition falling at about a second
            // a second (CatchIgnitionCommit, CatchApproachRules.CatchPlanHoldWhy), not one that slides along a constant lead; the margin and bellyflop's ground less the
            // lead still hand it over. 2026-11-29 17:29-18:44: six of nine handed over 23-25 s before bellyflop's ground on plans lit about 5 s ahead with 35-56 s
            // burns, their ignitions moving with the clock; three crashed.
            bool isCatch = _s.Catch != null, committed = true;
            CatchPlanHold hold = CatchPlanHold.None;
            double turnAwayRule = turnAway;
            // A plan a catch probe on the standby put in carries NO LATER IGNITION (FinishStandbyCatchProbe; on a standby nothing else arms it): its ignition cannot
            // slide later with the clock, so its ignition rule is committed by construction; with the feasibility-first ignition (IgnitionSearchRules.On), once a
            // search has found and locked it. The rule is the retro glide's too (CatchHandoverCommitted).
            if (isCatch)
                committed = CatchHandoverCommitted(turnAway, out turnAwayRule, out hold);
            (double due, HandoverReason reason) = CatchApproachRules.HandoverDue(now, ignition, beforeIgnition, plan.EndTime, beforeImpact, turnAwayRule,
                isCatch, marginLow, marginLeadMax, committed);
            // AFC_X_LOCK_SETTLE (an experiment): a hand-over the ignition-lead rule made due on a lock the last search moved 2 s or more earlier waits for it to settle
            // (LockSettleHoldsHandover; never past the point the plan is still fresh enough to hand over); the other rules are asked again without it, and the hold is
            // said only when none of them is due. Unset, never.
            if (now >= due && reason == HandoverReason.Ignition && isCatch && committed && LockSettleHoldsHandover(now, ignition, td))
            {
                (due, reason) = CatchApproachRules.HandoverDue(now, ignition, beforeIgnition, plan.EndTime, beforeImpact, turnAwayRule,
                    isCatch, marginLow, marginLeadMax, committed, ignitionRuleHeld: true);
                if (now < due)
                    SayLockSettleHeld(vehicle, now, x14[2], ignition);
            }
            if (now >= due)
            {
                _s.CatchHandoverHeldWhy = CatchPlanHold.None;
                bf.TouchdownHandoff = FormattableString.Invariant($"HANDOVER FROM BELLYFLOP: TOUCHDOWN AT {x14[2]:F0} m, IGNITION IN {ignition - now:F1} s, {plan.EndTime - now:F0} s FROM BELLYFLOP'S GROUND, ")
                    + (reason == HandoverReason.CatchMargin ? CatchMarginText(td)
                        : isCatch ? (reason == HandoverReason.TurnAway ? "ITS PLAN TURNING AWAY." : reason == HandoverReason.Impact ? "BELLYFLOP'S GROUND LESS THE LEAD." : "AT THE LATEST.")
                        : now >= turnAway ? "ITS PLAN TURNING AWAY." : "AT THE LATEST.");
            }
            else if (isCatch)
                SayCatchHandoverHeld(vehicle, td, hold, now, ignition, beforeIgnition, plan.EndTime, beforeImpact, turnAway, marginLow, marginLeadMax, x14[2]);
        }
        else if (bf.TouchdownHandoff == null)
            StepBellyflopNoPlanBackstop(vehicle, parent, bf, plan, x14, now);
    }

    /// <summary>
    /// Says, once for each change, what holds a catch's hand-over that its standby plan's rules alone would have made due now (CatchApproachRules.CatchPlanHoldWhy),
    /// in the game log and the 6-DOF events, at most once a second (a commitment can come and go with each re-solve). <paramref name="fliesOn"/> is the mode that
    /// flies on meanwhile: bellyflop, or entry guidance's glide for a catch from a retro burn.
    /// </summary>
    private static void SayCatchHandoverHeld(Vehicle vehicle, Ksa6DofPlan td, CatchPlanHold hold, double now, double ignition, double beforeIgnition, double modeEnd,
                                             double beforeImpact, double turnAway, bool marginLow, double marginLeadMax, double heightM, string fliesOn = "bellyflop")
    {
        (double asWas, _) = CatchApproachRules.HandoverDue(now, ignition, beforeIgnition, modeEnd, beforeImpact, turnAway, true, marginLow, marginLeadMax);
        CatchPlanHold held = now >= asWas ? hold : CatchPlanHold.None;
        if (held == _s.CatchHandoverHeldWhy || (held != CatchPlanHold.None && now - _s.CatchHandoverHeldSaidAt < 1.0))
            return;
        _s.CatchHandoverHeldWhy = held;
        if (held == CatchPlanHold.None)
            return;
        _s.CatchHandoverHeldSaidAt = now;
        string why = IgnitionSearchRules.On
            ? IgnitionSearchRules.UncommittedText(_s.IgnitionSearches, _s.IgnitionSearchLast)
            : CatchApproachRules.CatchPlanHoldText(held, _s.CatchStandbyIgnitions);
        string line = FormattableString.Invariant(
            $"CATCH HAND-OVER HELD AT {heightM:F0} m: touchdown's plan (lit in {ignition - now:F1} s, {td.Sigma:F1} s burn, whole-plan defect {td.WholeDefect:F2}x) held by {why}; {fliesOn} flies on");
        GuidanceLog.Info(vehicle, line + ".");
        if (_s.SixDofLogging)
            SixDofLog.Event(_s, now, line.ToUpperInvariant());
    }

    /// <summary>
    /// A CATCH WITH NO TOUCHDOWN PLAN, outside the published plan's rules above, which a standby that never publishes never reaches (CatchApproachRules.NoPlanBackstop):
    /// NoPlanWaveOffLeadS before bellyflop's ground the catch is waved off (DivertFromCatch, "NO TOUCHDOWN PLAN"), and its standby starts again for the ground off the
    /// structure; THREE-DOF TAKEOVER BEFORE IMPACT before it, still with no plan, touchdown guidance takes the craft with its cold solve running (PromoteSixDofStandby),
    /// so the solve flies on as a cold engage's would. The wave-off only where guidance may wave a catch off (GuidanceModeGuards.CatchWavesOff, off); the forced
    /// hand-over always. A landing that is not a catch is unchanged: it never comes here with neither a catch nor a catch's wave-off.
    ///  WHY: harness 2026-11-29 03:58 p6 and 04:08 p2, where no standby plan ever published and bellyflop flew the ship into the tower belly first at 41 m/s.
    /// </summary>
    private static void StepBellyflopNoPlanBackstop(Vehicle vehicle, IParentBody parent, BellyflopState bf, BellyflopPlan plan, double[] x14, double now)
    {
        if (_s.Catch == null && !bf.NoPlanWavedOff)
            return;
        bool ready = SixDofStandbyReady(now, BellyflopHandoverAgeS(), forecastCounts: true);
        double noPlanFor = now - Math.Max(double.IsFinite(bf.StandbyReadyAt) ? bf.StandbyReadyAt : double.NegativeInfinity,
                                          double.IsFinite(bf.TouchdownStandbyAt) ? bf.TouchdownStandbyAt : now);
        double beforeImpact = BellyflopExperiment.Number("HandoverBeforeImpactS", _s.ThreeDofTakeoverBeforeImpactS);
        double waveOffLead = BellyflopExperiment.Number("NoPlanWaveOffLeadS", CatchApproachRules.NoPlanWaveOffLeadS);
        // A cold solve still falling toward its gate, or near it, holds the wave-off: the forced hand-over takes it on (2026-11-29 review).
        bool worthWaiting = _s.Converging && _s.Guidance != null && ReferenceEquals(_s.CatchColdWaitOf, _s.Guidance) && _s.CatchColdWait;
        NoPlanAction action = CatchApproachRules.NoPlanBackstop(now, plan.EndTime, ready, noPlanFor, _s.SixDofStandby && _s.Guidance != null,
            bf.NoPlanWavedOff || _s.Catch == null || !Ui.Logic.GuidanceModeGuards.CatchWavesOff, waveOffLead, beforeImpact, worthWaiting);
        if (action == NoPlanAction.WaveOff && _s.Catch is { } aim)
        {
            bf.NoPlanWavedOff = true;
            _s.CatchNoPlanDivertAt = now;
            GuidanceLog.Info(vehicle, FormattableString.Invariant(
                $"Touchdown guidance has no plan {plan.EndTime - now:F0} s before bellyflop's ground at {x14[2]:F0} m ({SixDofStandbyText(now)}): the catch is waved off."));
            if (_s.SixDofLogging)
                SixDofLog.Event(_s, now, FormattableString.Invariant($"NO TOUCHDOWN PLAN {plan.EndTime - now:F0} s BEFORE BELLYFLOP'S GROUND AT {x14[2]:F0} m: CATCH WAVED OFF"));
            DivertFromCatch(vehicle, parent, aim, "NO TOUCHDOWN PLAN");
            // A divert with no open side moves the site and leaves the standby on the catch's problem: it starts again here for the new end, as BeginWaveOffLeg's does.
            if (_s.SixDofStandby && !_s.Active)
            {
                StopSixDofStandby();
                _s.SixDofCoastPending = false;
                bf.TouchdownStandby = false;
            }
        }
        else if (action == NoPlanAction.ForceHandover)
        {
            bf.TouchdownHandoffForced = true;
            bf.TouchdownHandoff = FormattableString.Invariant($"HANDOVER FROM BELLYFLOP: TOUCHDOWN AT {x14[2]:F0} m WITH NO PLAN, {plan.EndTime - now:F0} s FROM BELLYFLOP'S GROUND ({SixDofStandbyText(now)}): ITS COLD SOLVE FLIES ON.");
        }
    }

    /// <summary>
    /// The hand-over to touchdown asked for by the last bellyflop step, taken here ahead of the claim, as the glide's (CheckPendingEntryTouchdownHandoff): touchdown guidance engages from its standby, which then claims the craft from orbital entry. A craft it cannot take stays with bellyflop.
    /// </summary>
    private static void CheckPendingBellyflopTouchdownHandoff(Vehicle vehicle)
    {
        var st = _s.OrbitalEntry;
        string handoff = st.Bellyflop.TouchdownHandoff;
        bool forced = st.Bellyflop.TouchdownHandoffForced;
        st.Bellyflop.TouchdownHandoff = null;
        st.Bellyflop.TouchdownHandoffForced = false;
        if (handoff == null || st.Phase != OrbitalEntryPhase.Bellyflop || !_s.SixDofCoastPending || HasTouchedDown(vehicle))
            return;
        if (!Can6DofTake(vehicle, out string why) || !StandbyEnginesStillMatch(vehicle))
        {
            GuidanceLog.Info(vehicle, "Touchdown guidance cannot take the flip: " + (why ?? "ENGINE CONFIGURATION CHANGED.") + " Bellyflop keeps it.");
            StopSixDofStandby();
            _s.SixDofCoastPending = false;
            st.Bellyflop.TouchdownStandby = false;
            // The margin history goes with the standby, so the retry cannot hand over on a stale one.
            ResetCatchHandoverHistory();
            st.Bellyflop.TouchdownHandoffRetryAt = SimNow() + 5.0;
            return;
        }
        // The no-plan backstop's hand-over (StepBellyflopNoPlanBackstop) takes the standby as it is, its cold solve running (PromoteSixDofStandby), so it needs the guidance only.
        if (forced ? _s.Guidance == null : !SixDofStandbyReady(SimNow(), BellyflopHandoverAgeS()))
            return;
        GuidanceLog.Info(vehicle, handoff);
        if (vehicle.Parent is { } body)
            SayCatchFallPlace(vehicle, body, "handed over", warn: false);
        Engage6Dof(vehicle, fromBrakingBurn: true, tookBurn: false);
        // The forced hand-over takes no burn: bellyflop's engines are off and the craft belly first, so touchdown guidance flies nothing until its first plan (the
        // attitude bellyflop held stays held), not the no-plan law's stopping burn below 100 m (FlyLastPlanWhileConverging), which lights for an upright craft.
        if (forced)
            _s.SixDofTookBurn = false;
    }

    /// <summary>
    /// Bellyflop's attitude now, CCI: the nose and belly its plan flies at the craft's state. False where there is no plan or no airflow to build it on.
    /// </summary>
    private static bool BellyflopAttitude(Vehicle vehicle, IParentBody parent, OrbitalEntryState st, double now, out double3 noseCci, out double3 bellyCci)
    {
        noseCci = bellyCci = default;
        var bf = st.Bellyflop;
        BellyflopPlan plan = bf.Plan;
        BellyflopModel model = bf.Model;
        if (plan == null || model == null)
            return false;
        var frame = BellyflopSiteFrame(parent, out _);
        double[] x14 = KsaFrameBridge.ToModelState(vehicle, frame);
        // THE COMMAND IS SMOOTH BY CONSTRUCTION, as entry guidance's glide learned (ThreeDof.cs): a critically damped second-order filter over the plans (BellyflopCommandOmega), from the angles flown at the take-over and at rest, so the command, its rate and its acceleration are all continuous: a new plan each second does not step the target, and a turn the plan starts does not step its rate. Read 2/omega ahead, the filter's lag on a ramp, so the plan's own turns come through on time. Flown straight off the newest plan, the fins stood at 13-32 deg and saturated 27-38 % of the time, against 3-5 deg and 3-6 % in the entry; through a first-order filter the plan's first turn, a 90 deg yaw at the take-over, still stepped the rate to 7 deg/s, and the craft rocked 33 deg in bank for 15 s with the flaps at their stops and the RCS at 80-116 kg/s (2026-11-24).
        double lead = 2.0 / BellyflopCommandOmega;
        var (ta, tb, tp) = plan.ControlAt(now + lead);
        if (!double.IsFinite(bf.CmdAt))
        {
            const double toRad = Math.PI / 180.0;
            bool measured = double.IsFinite(bf.PitchDeg) && double.IsFinite(bf.BankDeg) && double.IsFinite(bf.YawDeg);
            (bf.CmdAlpha, bf.CmdBeta, bf.CmdPsi) = measured ? (bf.PitchDeg * toRad, bf.BankDeg * toRad, bf.YawDeg * toRad) : (ta, tb, tp);
            // The yaw flown, measured in the reference of the model flown (bf.Model, the plan's), not the step's: before the take-over the bearing follows the
            // site, so the plan's was taken a solve earlier (AdoptBellyflopModel).
            if (measured && st.Aero?.BellyBodyAero is { } bellyTable)
            {
                var (_, _, psiFlown) = KsaBellyflopSetup.AnglesNow(vehicle, frame, model, KsaBellyflopSetup.BellyAxisBody(bellyTable), x14.AsSpan(0, 6));
                if (double.IsFinite(psiFlown))
                    bf.CmdPsi = psiFlown;
            }
            bf.CmdAlphaRate = bf.CmdBetaRate = bf.CmdPsiRate = 0.0;
            bf.CmdAt = now;
        }
        double span = Math.Clamp(now - bf.CmdAt, 0.0, 1.0);
        bf.CmdAt = now;
        const double maxStep = 0.02;
        double w = BellyflopCommandOmega;
        for (double done = 0.0; done < span - 1e-9;)
        {
            double h = Math.Min(maxStep, span - done);
            done += h;
            // Semi-implicit: the rate first, then the angle with the new rate. Wrap yaw across +-pi so a heading crossing 180 deg takes the short turn.
            double dPsi = Math.IEEERemainder(tp - bf.CmdPsi, 2.0 * Math.PI);
            bf.CmdAlphaRate += h * (w * w * (ta - bf.CmdAlpha) - 2.0 * w * bf.CmdAlphaRate);
            bf.CmdBetaRate += h * (w * w * (tb - bf.CmdBeta) - 2.0 * w * bf.CmdBetaRate);
            bf.CmdPsiRate += h * (w * w * dPsi - 2.0 * w * bf.CmdPsiRate);
            bf.CmdAlpha += h * bf.CmdAlphaRate;
            bf.CmdBeta += h * bf.CmdBetaRate;
            bf.CmdPsi = Math.IEEERemainder(bf.CmdPsi + h * bf.CmdPsiRate, 2.0 * Math.PI);
        }
        double a = bf.CmdAlpha, b = bf.CmdBeta, p = bf.CmdPsi;
        if (!model.Axes(x14.AsSpan(0, 6), a, b, p, out V3 nose, out _, out V3 belly, out _))
            return false;
        noseCci = frame.VecToCci(KsaBellyflopSetup.ToDouble3(nose)).NormalizeOrZero();
        bellyCci = frame.VecToCci(KsaBellyflopSetup.ToDouble3(belly)).NormalizeOrZero();
        return noseCci.Length() > 0.5 && bellyCci.Length() > 0.5;
    }
}
