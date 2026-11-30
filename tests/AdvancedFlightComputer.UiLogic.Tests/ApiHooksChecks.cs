using AdvancedFlightComputer.Api;

// The hooks other mods use: the published trajectory's layout and packing (Api.PlannedTrajectoryLayout) and the inbound contact
// reports (Api.ContactBook behind Api.ExternalContact).
internal static partial class Program
{
    private static readonly PlannedTrajectoryLayout.Header TestHeader = new(
        PlanId: 7, Source: PlannedTrajectoryLayout.SourceTouchdown, Flags: PlannedTrajectoryLayout.FlagEndsOnAim | PlannedTrajectoryLayout.FlagOpenLoop,
        AdoptedAt: 99.5, IgnitionTime: double.NaN, BodyMeanRadius: 6.371e6, SiteLatDeg: 26.0, SiteLonDeg: -97.0, OriginHeight: 130.0,
        OriginCcf: (1.0, 2.0, 3.0), EastCcf: (1.0, 0.0, 0.0), NorthCcf: (0.0, 1.0, 0.0), UpCcf: (0.0, 0.0, 1.0), AimEnu: (0.0, 0.0, -20.7));

    private static void PlannedTrajectoryLayoutRules()
    {
        // A straight descent at constant deceleration on uneven node spacing: r = r0 + v0 t + a t^2 / 2, so v is linear and the difference exact.
        double[] tau = [0.0, 0.4, 1.0, 1.7, 2.5];
        int n = tau.Length;
        double t0 = 100.0, a = 3.0, v0 = -12.0, z0 = 50.0;
        var t = new double[n];
        var r = new double[3 * n];
        var v = new double[3 * n];
        var nose = new double[3 * n];
        var bodyY = new double[3 * n];
        var mass = new double[n];
        for (int k = 0; k < n; k++)
        {
            t[k] = t0 + tau[k];
            r[3 * k] = 1.0 + 0.5 * tau[k];
            r[3 * k + 2] = z0 + v0 * tau[k] + 0.5 * a * tau[k] * tau[k];
            v[3 * k] = 0.5;
            v[3 * k + 2] = v0 + a * tau[k];
            nose[3 * k + 2] = 1.0;
            bodyY[3 * k + 1] = 1.0;
            mass[k] = 1000.0 - 10.0 * k;
        }
        double[]? b = PlannedTrajectoryLayout.Pack(TestHeader, t, r, v, null, nose, bodyY, mass);
        Check("a plan packs", b != null);
        if (b == null)
            return;
        const int H = PlannedTrajectoryLayout.HeaderLength, S = PlannedTrajectoryLayout.Stride;
        Check("the buffer is the header and the samples", b.Length == H + S * n, $"{b.Length}");
        Check("the buffer is readable as v1", PlannedTrajectoryLayout.IsReadable(b));
        Check("the header gives version, lengths and count", b[0] == 1 && b[1] == 32 && b[2] == 17 && b[3] == n, $"{b[0]} {b[1]} {b[2]} {b[3]}");
        Check("the header carries id, source and adoption", b[PlannedTrajectoryLayout.HPlanId] == 7 && b[PlannedTrajectoryLayout.HSource] == 1 && b[PlannedTrajectoryLayout.HAdoptedAt] == 99.5);
        int flags = (int)b[PlannedTrajectoryLayout.HFlags];
        Check("the flags say nose and body Y, a difference acceleration, and keep the planner's",
            (flags & PlannedTrajectoryLayout.FlagNose) != 0 && (flags & PlannedTrajectoryLayout.FlagBodyY) != 0
            && (flags & PlannedTrajectoryLayout.FlagPlannerAcceleration) == 0 && (flags & PlannedTrajectoryLayout.FlagOpenLoop) != 0
            && (flags & PlannedTrajectoryLayout.FlagEndsOnAim) != 0, $"{flags}");
        Check("valid from and until are the first and last sample times", b[PlannedTrajectoryLayout.HValidFrom] == t[0] && b[PlannedTrajectoryLayout.HValidUntil] == t[^1]);
        Check("the header carries the site, origin, axes and aim",
            b[PlannedTrajectoryLayout.HSiteLatDeg] == 26.0 && b[PlannedTrajectoryLayout.HSiteLonDeg] == -97.0 && b[PlannedTrajectoryLayout.HOriginHeight] == 130.0
            && b[PlannedTrajectoryLayout.HOriginCcf + 2] == 3.0 && b[PlannedTrajectoryLayout.HUpCcf + 2] == 1.0 && b[PlannedTrajectoryLayout.HAimEnu + 2] == -20.7
            && double.IsNaN(b[PlannedTrajectoryLayout.HIgnitionTime]) && double.IsNaN(b[30]) && double.IsNaN(b[31]));
        double worstA = 0.0;
        bool samplesOk = true;
        for (int k = 0; k < n; k++)
        {
            int o = H + S * k;
            samplesOk &= b[o + PlannedTrajectoryLayout.SimTime] == t[k] && b[o + PlannedTrajectoryLayout.SPosition + 2] == r[3 * k + 2]
                && b[o + PlannedTrajectoryLayout.SVelocity] == 0.5 && b[o + PlannedTrajectoryLayout.SNose + 2] == 1.0
                && b[o + PlannedTrajectoryLayout.SBodyY + 1] == 1.0 && b[o + PlannedTrajectoryLayout.SMass] == mass[k];
            worstA = Math.Max(worstA, Math.Abs(b[o + PlannedTrajectoryLayout.SAcceleration + 2] - a));
            worstA = Math.Max(worstA, Math.Abs(b[o + PlannedTrajectoryLayout.SAcceleration]));
        }
        Check("each sample carries its time, position, velocity, attitude and mass", samplesOk);
        Check("the finite-difference acceleration is exact for a constant deceleration on uneven nodes", worstA < 1e-9, $"worst {worstA:E2}");

        double[]? noAttitude = PlannedTrajectoryLayout.Pack(TestHeader, t, r, v, null, null, bodyY, mass);
        Check("body Y without a nose is not published", noAttitude != null && ((int)noAttitude[PlannedTrajectoryLayout.HFlags] & (PlannedTrajectoryLayout.FlagNose | PlannedTrajectoryLayout.FlagBodyY)) == 0
            && double.IsNaN(noAttitude[H + PlannedTrajectoryLayout.SBodyY]) && double.IsNaN(noAttitude[H + PlannedTrajectoryLayout.SNose]));
        var given = new double[3 * n];
        double[]? own = PlannedTrajectoryLayout.Pack(TestHeader, t, r, v, given, nose, null, mass);
        Check("a planner's own acceleration is kept and flagged", own != null && own[H + PlannedTrajectoryLayout.SAcceleration + 2] == 0.0
            && ((int)own[PlannedTrajectoryLayout.HFlags] & PlannedTrajectoryLayout.FlagPlannerAcceleration) != 0);

        // A coast at constant velocity, then a burn at constant acceleration from sample 2: the difference must not blend the two.
        double[] tc = [0.0, 1.0, 2.0, 3.0, 4.0];
        var vc = new double[3 * tc.Length];
        for (int k = 0; k < tc.Length; k++)
            vc[3 * k + 2] = k <= 2 ? -10.0 : -10.0 + 4.0 * (tc[k] - 2.0);
        double[] split = PlannedTrajectoryLayout.FiniteDifference(tc, vc, phaseStart: 2);
        double[] blended = PlannedTrajectoryLayout.FiniteDifference(tc, vc);
        Check("the coast keeps no acceleration up to ignition", split[2] == 0.0 && split[5] == 0.0, $"{split[2]} {split[5]}");
        Check("the ignition sample takes the burn's side", Math.Abs(split[8] - 4.0) < 1e-12 && Math.Abs(split[11] - 4.0) < 1e-12, $"{split[8]} {split[11]}");
        Check("without the split the difference would blend at ignition", Math.Abs(blended[8] - 2.0) < 1e-12, $"{blended[8]}");

        Check("one sample is not a plan", PlannedTrajectoryLayout.Pack(TestHeader, [1.0], [0, 0, 0], [0, 0, 0], null, null, null, [1.0]) == null);
        double[] tBad = (double[])t.Clone();
        tBad[2] = tBad[1];
        Check("times that do not increase are refused", PlannedTrajectoryLayout.Pack(TestHeader, tBad, r, v, null, nose, bodyY, mass) == null);
        double[] rBad = (double[])r.Clone();
        rBad[4] = double.NaN;
        Check("a position that is not finite is refused", PlannedTrajectoryLayout.Pack(TestHeader, t, rBad, v, null, nose, bodyY, mass) == null);
        Check("a short array is refused", PlannedTrajectoryLayout.Pack(TestHeader, t, r, v[..5], null, nose, bodyY, mass) == null);

        double[] longer = new double[H + 4 + (S + 3) * n];
        longer[0] = 1; longer[1] = H + 4; longer[2] = S + 3; longer[3] = n;
        Check("a longer header and stride stay readable", PlannedTrajectoryLayout.IsReadable(longer));
        double[] wrong = (double[])b.Clone();
        wrong[0] = 2;
        Check("another schema version is not read as v1", !PlannedTrajectoryLayout.IsReadable(wrong));
        Check("a count past the buffer is not readable", !PlannedTrajectoryLayout.IsReadable(b.AsSpan(0, b.Length - 1)));

        Check("a plan confirmed just now is handed out", PlannedTrajectoryLayout.Fresh(10.0, 10.4));
        Check("a plan not confirmed for over half a second is stale", !PlannedTrajectoryLayout.Fresh(10.0, 10.51));
        Check("a clock that went back (a load) ends the plan", !PlannedTrajectoryLayout.Fresh(10.0, 8.5));
        Check("a plan never confirmed is not handed out", !PlannedTrajectoryLayout.Fresh(double.NaN, 1.0));
    }

    private static void ExternalContactRules()
    {
        var book = new ContactBook<object>();
        var craft = new object();
        var other = new object();
        const int held = 1, waveOff = 2, cradled = 3;
        Check("a held report is taken", book.Report(craft, held, 100.0, 0.5));
        Check("a held report holds while it is valid", book.Holds(craft, held, 100.3));
        Check("a held report says nothing of a wave-off", !book.Holds(craft, waveOff, 100.3));
        Check("a report about one craft says nothing of another", !book.Holds(other, held, 100.3));
        Check("a report not renewed lapses", !book.Holds(craft, held, 100.51));
        book.Report(craft, held, 101.0, 0.5);
        Check("a renewed report holds again", book.Holds(craft, held, 101.2));
        book.Report(craft, held, 102.0, 1e6);
        Check("a long validity is cut to the most one report holds",
            book.Holds(craft, held, 102.0 + ContactBook<object>.MaxValidForS - 0.01) && !book.Holds(craft, held, 102.0 + ContactBook<object>.MaxValidForS + 0.01));
        Check("a clock that went back ends a report", !book.Holds(craft, held, 101.5));
        Check("an unknown kind is refused", !book.Report(craft, 4, 100.0, 1.0) && !book.Report(craft, 0, 100.0, 1.0) && !book.Holds(craft, 4, 100.0));
        // Cradled (kind 3): a catcher re-centred on the hull, reported every frame as Held is, and on its own: it says nothing of Held.
        var cradle = new object();
        Check("a cradled report is taken, holds while valid and lapses", book.Report(cradle, cradled, 300.0, 0.5) && book.Holds(cradle, cradled, 300.4) && !book.Holds(cradle, cradled, 300.51));
        Check("a cradled report says nothing of held or a wave-off", book.Report(cradle, cradled, 301.0, 0.5) && !book.Holds(cradle, held, 301.1) && !book.Holds(cradle, waveOff, 301.1));
        Check("a validity that is not positive is refused", !book.Report(other, held, 100.0, 0.0) && !book.Report(other, held, 100.0, -1.0)
            && !book.Report(other, held, 100.0, double.NaN) && !book.Holds(other, held, 100.0));
        Check("a null craft is refused", !book.Report(null, held, 100.0, 1.0) && !book.Holds(null, held, 100.0));
        book.Report(other, waveOff, 200.0, 0.5);
        Check("a wave-off holds", book.Holds(other, waveOff, 200.1));
        book.Consume(other, waveOff);
        Check("a wave-off handled once is not raised again by the same report", !book.Holds(other, waveOff, 200.2));
        book.Report(other, waveOff, 200.3, 0.5);
        Check("a new wave-off report raises it again", book.Holds(other, waveOff, 200.4));
        book.Clear(other);
        Check("clearing a craft forgets its reports", !book.Holds(other, waveOff, 200.4));
        Check("the public constants match the book", ExternalContactKinds());
    }

    // ExternalContact itself needs the game, so its constants are checked as the book's kinds by value (KindsKnown = MaxKind: Held 1, WaveOff 2, Cradled 3).
    private static bool ExternalContactKinds() => ContactBook<object>.MaxKind == 3 && ContactBook<object>.MaxValidForS == 5.0;
}
