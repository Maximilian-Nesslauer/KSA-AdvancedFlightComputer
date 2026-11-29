using System.Globalization;
using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Guidance.Numerics;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// --catch-late-tilt: THIS BUILD'S CATCH APPROACH against the one flown on 2026-11-29 13:20-13:36, closed loop from those flights' four hand-overs and two states of 13:36's
/// hold (pins 10 and 5 m up, 2.5 m off the axis across the arms), as --catch-approach flies them (a cold solve, a warm re-solve every 0.2 s through the flight's gate,
/// the craft on its published plan plus an unmodelled 0.1 m/s^2 push across the arms).
/// <para>
/// THIS BUILD: the corridor exactly as CatchApproach builds it from KSAStarship's catch file (the fixture, the arms where the file poses them): the funnel as declared
/// (no narrowing to the capture box), AFC's late tilt price (CatchAimRules.WithLateTilt: 1 deg under 30 m, opening over 20 m, 1e4, soft), no final braking cap.
/// NO TILT: this build with the tilt price taken out, so the price's own effect is told apart from the corridor's.
/// AS FLOWN: the 13:xx file (the arms at 8.6 m, the funnel 2 m narrowed to the capture box at the arms; tests/fixtures/ksastarship/AfcCatchPoints.arms86.toml), no
/// tilt price, the braking cap g + 5 m/s^2 over the last 4 s.
/// </para>
/// Each in two regimes: A, 150 kN m of roll RCS on the plans' floor (0.3965); B, 30 kN m on the engines' own floor (0.3653), where the hold and creep over the arms
/// reproduces. Held:
///  - every flight of this build's cold solves through the gate with no re-solve refused, and every accepted plan's WHOLE-PLAN defect under the gate's tolerance;
///  - THE CORRIDOR (open funnel, wide arms, no braking cap; this build against as flown) on the hand-overs: the flip done higher, the pins nearer the axis at pins
///    10 and 5 m (means), no more hold and creep (lit, sinking under 1 m/s, pins over 2 m) in either regime and less in B, every flight ending within 0.15 m of
///    the catch point, upright; and from the hold's states the pins nearer the axis at pins 1 m;
///  - THE TILT PRICE (this build against no tilt), from the hold's states only: the pins nearer the axis at pins 1 m (mean) in both regimes, and no more creep in B.
///    On the hand-overs the price is reported, not held: offline it changes neither the flip height nor the pins' offsets there (2026-11-29 review: the same
///    flip, offsets, creep and propellant with it and without), so the hand-overs' gains are the corridor's.
/// WHAT THIS CANNOT SHOW. The flight is the published plan's own states plus the push (TrueAt), the controls never integrated through the dynamics, and the gate
/// reads only the plan's first second: a plan carrying phantom velocity (the failure of the earlier HARD 3 deg window with a 0.5 m funnel in game) is flown here
/// as real motion and can never show as a slide. The whole-plan defect line is the only evidence about it. Offline a hard 3 deg window over the same band does as
/// well as the soft price (review probe: pins 0.1-0.5 m at 1 m from the hold's states, defects 0.01-0.07x), so this model gives no evidence that soft is safer
/// than hard; soft stays for the in-game history. Knobs: --file-now, --file-flown, --starts, --verbose.
/// </summary>
internal static partial class CatchCorridorCheck
{
    /// <summary>The 13:xx catch file the flights flew (KSAStarship's mod/AfcCatchPoints.toml at 13:00 on 2026-11-29: the arms posed at 8.6 m, funnel 2 m), next to the binary.</summary>
    private const string FlownCatchFileName = "AfcCatchPoints.ksastarship-arms86.toml";

    internal static int LateTilt(bool verbose)
    {
        _verbose = verbose;
        string[] argv = Environment.GetCommandLineArgs();
        string? Text(string flag) { int at = Array.IndexOf(argv, flag); return at >= 0 && at + 1 < argv.Length ? argv[at + 1] : null; }
        string fileNow = Text("--file-now") ?? Path.Combine(AppContext.BaseDirectory, "fixtures", KsaStarshipCatchFixture.FileName);
        string fileFlown = Text("--file-flown") ?? Path.Combine(AppContext.BaseDirectory, "fixtures", FlownCatchFileName);
        HashSet<string> starts = (Text("--starts") ?? "h1,h2,h3,h4,m4c,m4d").Split(',').ToHashSet();
        const double dist = 0.1, dt = 0.2, bias = 0.3;

        KsaStarshipCatchFixture.Placed now = KsaStarshipCatchFixture.Place(KsaStarshipCatchFixture.Load(fileNow));
        KsaStarshipCatchFixture.Placed flown = KsaStarshipCatchFixture.Place(KsaStarshipCatchFixture.Load(fileFlown));
        var asFlown = new ApproachVariant("flown", "8.6", flown.Spec.FunnelR0, true, 0, 0, 0, CatchAimRules.FinalDecelMs2, CatchAimRules.FinalWindowS);
        var build = new ApproachVariant("build", "file", now.Spec.FunnelR0, false, 0, 0, 0, 0, 0, Prod: true);
        CatchCorridorSpec specFlown = ApproachSpec(asFlown, flown.Spec, flown.Spec.Boxes);
        CatchCorridorSpec specBuild = ApproachSpec(build, now.Spec, now.Spec.Boxes);
        var notesB = new List<string>();
        CatchCorridorValues builtFlown = CatchCorridorBuilder.Build(specFlown, Hull, ApproachZf, 120.0, 0.0, 0.0, null, CatchAimRules.ApproachClearanceM, uprightAtIntervalLow: true);
        CatchCorridorValues builtBuild = CatchCorridorBuilder.Build(specBuild, Hull, ApproachZf, 120.0, 0.0, 0.0, notesB, CatchAimRules.ApproachClearanceM, uprightAtIntervalLow: true);
        // No tilt: this build's corridor with the tilt price taken out (the price's own effect, review 2026-11-29).
        CatchCorridorSpec specNoTilt = specBuild with { UprightTiltDeg = double.NaN, UprightSoft = false, UprightWeight = double.NaN };
        CatchCorridorValues builtNoTilt = CatchCorridorBuilder.Build(specNoTilt, Hull, ApproachZf, 120.0, 0.0, 0.0, null, CatchAimRules.ApproachClearanceM, uprightAtIntervalLow: true);
        double ArmGap(CatchCorridorValues v) => v.Boxes.Where(b => b.Name.Contains("arm", StringComparison.Ordinal) && !b.Name.StartsWith("QD", StringComparison.Ordinal))
                                                        .Select(b => b.Clearance(0, 0, 0)).DefaultIfEmpty(double.NaN).Min();
        Console.WriteLine("CATCH LATE TILT AND BRAKING: this build's catch approach against the one flown on 2026-11-29 13:20-13:36, closed loop");
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"  as flown: {Path.GetFileName(fileFlown)}, funnel {builtFlown.Funnel!.F(0):F2} m at the catch point and {builtFlown.Funnel.F(36.8):F2} m at the arms' band (narrowed), the grown arm boxes {ArmGap(builtFlown):F2} m off the CoM, no tilt price, braking g + {CatchAimRules.FinalDecelMs2:F0} m/s^2 over {CatchAimRules.FinalWindowS:F0} s"));
        string up = builtBuild.Upright is { } u
            ? string.Create(CultureInfo.InvariantCulture, $"tilt price {u.TiltDeg(0):F1} deg under {u.HuM:F0} m{(builtBuild.UprightSoft ? " (soft)" : " (THE FILE'S, NOT SOFT)")} at {CatchCorridorLayout.Of(builtBuild).UprightWeight:G3}")
            : "NO TILT PRICE";
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"  this build: {Path.GetFileName(fileNow)}, funnel {builtBuild.Funnel!.F(0):F2} m at the catch point and {builtBuild.Funnel.F(36.8):F2} m at the arms' band, the grown arm boxes {ArmGap(builtBuild):F2} m off the CoM, {up}, no braking cap"));
        if (verbose)
            foreach (string n in notesB.Distinct()) Console.WriteLine("    note: " + n);

        bool ok = builtBuild.Upright != null && builtBuild.UprightSoft && builtNoTilt.Upright == null;
        if (builtNoTilt.Upright != null)
            Console.WriteLine("  FAIL the no-tilt variant still carries an upright window");
        ApproachStart[] all = ApproachStarts().Where(s => starts.Contains(s.Key)).ToArray();
        foreach ((string regime, double roll, double floor) in new[] { ("A", TwistRcsRollNm, FlownFloorBuilt), ("B", 3.0e4, FlownFloorEngine) })
        {
            ApproachFloor = floor;
            ApproachRollNm = roll;
            ApproachTwistW = CatchAimRules.TwistPricePerDeg2S;
            Dynamics6Dof.Params dyn = Params(roll);
            dyn.Isp = FlownIsp;
            dyn.MassFlowOffset = FlownMdot0;
            dyn.Gz = -G + bias;
            Console.WriteLine();
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture, $"  regime {regime}: roll RCS {roll / 1e3:F0} kN m, floor {floor:F4}, bias up {bias:F1} m/s^2, push {dist:F1} m/s^2 across the arms, re-solve every {dt:F1} s"));
            var mF = new Dictionary<string, ApproachMetrics>();
            var mB = new Dictionary<string, ApproachMetrics>();
            var mN = new Dictionary<string, ApproachMetrics>();
            var wholeB = new List<double>();
            var wholeN = new List<double>();
            foreach (ApproachStart st in all)
            {
                ApproachFlight fF = FlyApproach(dyn, asFlown, st, builtFlown, specFlown, dist, dt);
                ApproachFlight fB = FlyApproach(dyn, build, st, builtBuild, specBuild, dist, dt);
                ApproachFlight fN = FlyApproach(dyn, build, st, builtNoTilt, specNoTilt, dist, dt);
                mF[st.Key] = ApproachMetricsOf(fF, builtFlown, specFlown);
                mB[st.Key] = ApproachMetricsOf(fB, builtBuild, specBuild);
                mN[st.Key] = ApproachMetricsOf(fN, builtNoTilt, specNoTilt);
                wholeB.AddRange(fB.WholeDefect);
                wholeN.AddRange(fN.WholeDefect);
                Console.WriteLine($"    {st.Key,-4} as flown   {ApproachRow(fF, builtFlown, specFlown)}");
                Console.WriteLine($"    {st.Key,-4} this build {ApproachRow(fB, builtBuild, specBuild)}");
                Console.WriteLine($"    {st.Key,-4} no tilt    {ApproachRow(fN, builtNoTilt, specNoTilt)}");
            }
            string[] hand = mB.Keys.Where(k => k.StartsWith('h')).ToArray(), hold = mB.Keys.Where(k => k.StartsWith("m4", StringComparison.Ordinal)).ToArray();
            static double Mean(IEnumerable<double> v) { double[] a = v.Where(double.IsFinite).ToArray(); return a.Length > 0 ? a.Average() : double.NaN; }
            static double Max(IEnumerable<double> v) { double[] a = v.Where(double.IsFinite).ToArray(); return a.Length > 0 ? a.Max() : double.NaN; }
            static double M(Dictionary<string, ApproachMetrics> d, IEnumerable<string> keys, Func<ApproachMetrics, double> f) => Mean(keys.Select(k => f(d[k])));
            double flipF = M(mF, hand, m => m.FlipH), flipB = M(mB, hand, m => m.FlipH), flipN = M(mN, hand, m => m.FlipH);
            double r10F = M(mF, hand, m => m.R10), r10B = M(mB, hand, m => m.R10), r10N = M(mN, hand, m => m.R10);
            double r5F = M(mF, hand, m => m.R5), r5B = M(mB, hand, m => m.R5), r5N = M(mN, hand, m => m.R5);
            double r1F = M(mF, hold, m => m.R1), r1B = M(mB, hold, m => m.R1), r1N = M(mN, hold, m => m.R1);
            double creepF = hand.Sum(k => mF[k].CreepS), creepB = hand.Sum(k => mB[k].CreepS), creepN = hand.Sum(k => mN[k].CreepS);
            double holdCreepF = hold.Sum(k => mF[k].CreepS), holdCreepB = hold.Sum(k => mB[k].CreepS), holdCreepN = hold.Sum(k => mN[k].CreepS);
            double propF = M(mF, hand, m => m.PropKg), propB = M(mB, hand, m => m.PropKg), propN = M(mN, hand, m => m.PropKg);
            int refused = mB.Values.Sum(m => m.Refused);
            bool cold = mB.Values.All(m => m.ColdOk);
            bool ends = hand.All(k => mB[k].EndR <= 0.15 && mB[k].EndTilt <= 1.0);
            double wMaxB = Max(wholeB), wMaxN = Max(wholeN);
            bool Say(bool pass, string what)
            {
                Console.WriteLine((pass ? "      PASS " : "      FAIL ") + what);
                return pass;
            }
            string I(FormattableString s) => s.ToString(CultureInfo.InvariantCulture);
            ok &= Say(cold && refused == 0, I($"this build's cold solves all through the gate ({mB.Values.Count(m => m.ColdOk)} of {mB.Count}), {refused} re-solves refused of {mB.Values.Sum(m => m.Solves)}"));
            ok &= Say(wholeB.Count > 0 && wMaxB <= 1.0, I($"every accepted plan of this build under the gate's tolerance over the WHOLE plan: worst {wMaxB:F2}x, mean {Mean(wholeB):F2}x of {wholeB.Count} (no tilt: worst {wMaxN:F2}x); the only phantom-velocity evidence here, as the flight is the plans' own states"));
            Console.WriteLine("      the corridor (open funnel, wide arms, no braking cap), this build against as flown:");
            ok &= Say(flipB > flipF, I($"the flip is done higher on the hand-overs: {flipB:F0} m against {flipF:F0} m (mean)"));
            ok &= Say(r10B < r10F && r5B < r5F, I($"the pins nearer the axis on the hand-overs at pins 10 / 5 m: {r10B:F2} / {r5B:F2} m against {r10F:F2} / {r5F:F2} m (mean)"));
            if (hold.Length > 0)
                ok &= Say(r1B < r1F, I($"from 13:36's hold the pins nearer the axis at pins 1 m: {r1B:F2} m against {r1F:F2} m (mean of {string.Join(", ", hold)})"));
            ok &= Say(creepB <= creepF + 0.05 && (regime == "A" || creepB < creepF), I($"hold and creep over the arms from the hand-overs (lit, under 1 m/s, pins over 2 m): {creepB:F1} s against {creepF:F1} s (sum)"));
            ok &= Say(ends, I($"every hand-over ends within 0.15 m of the catch point and 1 deg of upright: worst {hand.Max(k => mB[k].EndR):F2} m, {hand.Max(k => mB[k].EndTilt):F1} deg"));
            Console.WriteLine("      the tilt price, this build against no tilt:");
            Console.WriteLine(I($"      (not held) on the hand-overs: flip {flipB:F0} against {flipN:F0} m, pins at 10 / 5 m {r10B:F2} / {r5B:F2} against {r10N:F2} / {r5N:F2} m, creep {creepB:F1} against {creepN:F1} s, propellant {propB:F0} against {propN:F0} kg"));
            if (hold.Length > 0)
            {
                ok &= Say(r1B < r1N, I($"from 13:36's hold the pins nearer the axis at pins 1 m: {r1B:F2} m against {r1N:F2} m (mean of {string.Join(", ", hold)})"));
                if (regime == "B")
                    ok &= Say(holdCreepB <= holdCreepN + 0.05, I($"from the hold's own states, already 2.5 m off and slow, no more creep: {holdCreepB:F1} s against {holdCreepN:F1} s (sum; as flown {holdCreepF:F1} s)"));
                else
                    Console.WriteLine(I($"      (not held) from the hold's own states the creep is {holdCreepB:F1} s against {holdCreepN:F1} s (sum; as flown {holdCreepF:F1} s)"));
            }
            Console.WriteLine(I($"      propellant on the hand-overs {propB:F0} kg against {propF:F0} kg as flown (mean); re-solves {Mean(mB.Values.Select(m => m.MeanMs)):F0} ms mean, {mB.Values.Max(m => m.MaxMs):F0} ms worst (as flown {Mean(mF.Values.Select(m => m.MeanMs)):F0} / {mF.Values.Max(m => m.MaxMs):F0}); hull to the raw boxes {mB.Values.Min(m => m.HullM):F2} m worst (as flown {mF.Values.Min(m => m.HullM):F2})"));
        }
        Console.WriteLine();
        Console.WriteLine(ok ? "PASS - the catch's open funnel and no braking cap, and the late tilt price from the hold" : "FAIL - see above");
        return ok ? 0 : 1;
    }
}
