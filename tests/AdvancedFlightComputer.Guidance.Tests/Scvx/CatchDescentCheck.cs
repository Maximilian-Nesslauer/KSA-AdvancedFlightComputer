using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Guidance.Scvx.Bellyflop;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// --catch-descent: how a craft comes down on a catch (CatchDescent, CatchFallRules): overhead early, the nose turned to the catch's line only then, the same from a take-over
/// low down, and a touchdown seed the plan's own thrust ceiling allows. The falls call the rules bellyflop flies (CatchFallRules), not a copy of them. From the 2026-12-10 20:30 flight: 235-325 m out until 6 km, 50-80 m past the aim, and 40 touchdown solves refused for a seed at 80-83 %
/// thrust under a 70 % ceiling.
/// </summary>
internal static class CatchDescentCheck
{
    const double Deg = Math.PI / 180.0;

    public static int Run()
    {
        int bad = 0;
        void Say(bool ok, string text) { if (!ok) bad++; Console.WriteLine($"  {(ok ? "ok  " : "FAIL")} {text}"); }

        // ---- when the nose turns ----
        double[] At(double z, double off, double side) => [off, 0, z, 0, side, -80];
        const double standby = 45.0;
        Say(CatchDescent.NoseTurnDue(At(11_000, 20, 1), 170, standby, 70, 5), "overhead and still: the nose turns");
        Say(!CatchDescent.NoseTurnDue(At(11_000, 300, 1), 170, standby, 70, 5), "300 m out at 11 km: it stays on the bearing");
        Say(!CatchDescent.NoseTurnDue(At(11_000, 20, 30), 170, standby, 70, 5), "passing over at 30 m/s: it stays on the bearing");
        Say(!CatchDescent.NoseTurnDue(At(20_000, 20, 1), 250, standby, 70, 5), "above the cone: it stays on the bearing");
        Say(CatchDescent.NoseTurnDue(At(5_000, 300, 10), 90, standby, 70, 5), "at 5 km it turns whatever is left to close");
        Say(CatchDescent.NoseTurnDue(At(9_000, 300, 10), 70, standby, 70, 5), "25 s before the standby starts it turns whatever is left to close");
        Say(!CatchDescent.NoseTurnDue(At(9_000, 300, 10), double.NaN, standby, 70, 5), "no plan's end to count from: the height decides");
        Say(CatchDescent.NoseTurnDue(At(9_000, 300, 10), 90, standby, 180, 5) && !CatchDescent.NoseTurnDue(At(9_000, 300, 10), 90, standby, 70, 5),
            "half a turn starts 90 s out, in time to be round before the standby; 70 deg waits");

        var falls = new List<Func<(bool Ok, string Text)>>();
        falls.Add(() => Loop("2 km of range to spare", 2_000, 1.0, 1.0, 60, 30));
        falls.Add(() => Loop("3 km to spare", 3_000, 1.0, 1.0, 60, 30));
        falls.Add(() => Loop("2 km to spare, air 10 % denser, drag 5 % weaker", 2_000, 1.10, 0.95, 60, 30));
        // Too near to stop short of the aim under any settings (605 m past it; the landing's cone 600 m, and 1055 m off at 8 km): it must still come back over the aim.
        falls.Add(() => Loop("only 300 m to spare", 300, 1.0, 1.0, 100, 700));
        // THE NOSE OVER THE TOWER (2026-12-11): the approach's heading over the ground, deg from east, to a catch open to the east: whatever it is, the nose points east when
        // the standby starts. -62 deg is the 2026-12-10 23:55 approach to OLIT-1; 180 comes in from the open side, where the way out over the tower is half a turn.
        falls.Add(() => Loop("coming in on -62 deg", 2_000, 1.0, 1.0, 60, 30, -62));
        falls.Add(() => Loop("coming in on 44 deg", 2_000, 1.0, 1.0, 60, 30, 44));
        falls.Add(() => Loop("coming in on 118 deg", 2_000, 1.0, 1.0, 60, 30, 118));
        falls.Add(() => Loop("coming in on 180 deg, from the open side", 2_000, 1.0, 1.0, 60, 30, 180));
        falls.Add(() => Loop("coming in on -118 deg, air 10 % denser, drag 5 % weaker", 2_000, 1.10, 0.95, 60, 30, -118));
        falls.Add(() => Loop("coming in on -62 deg with only 300 m to spare", 300, 1.0, 1.0, 100, 700, -62));
        // The turn starts at its latest here, 90 s from the ground: its last few degrees are still coming off as the standby starts.
        falls.Add(() => Loop("coming in on -90 deg with only 300 m to spare", 300, 1.0, 1.0, 100, 700, -90, 8));
        falls.Add(() => Loop("coming in on 180 deg with only 300 m to spare", 300, 1.0, 1.0, 100, 700, 180));
        // TAKEN OVER LOW, 3 m from the catch point, the nose east already: the direction to the site is any direction, and the nose must stay where it is.
        foreach (double b in new double[] { 0, 44, 90, 118, 150, 180, -150, -118, -62 })
            falls.Add(() => Low(FormattableString.Invariant($"taken over at 2350 m, the site 3 m off on {b:F0} deg, the nose east"), 2_350, 3, b, 1, 48, 0, 0, 10, 2));
        // Lower than the 17 km the turn has time from: round by 30 s before the ground, also where the craft answers its command 2 s late.
        foreach (double b in new double[] { 0, 90, 180, -118 })
            falls.Add(() => Low(FormattableString.Invariant($"taken over at 7 km, 1.8 km out on {b:F0} deg, the nose along it"), 7_000, 1_800, b, 18, 63, b, 0, double.NaN, 10));
        falls.Add(() => Low("the same on -118 deg, the craft 2 s late", 7_000, 1_800, -118, 18, 63, -118, 2.0, double.NaN, 15));
        var fell = new (bool Ok, string Text)[falls.Count];
        Parallel.For(0, falls.Count, new ParallelOptions { MaxDegreeOfParallelism = 4 }, i => fell[i] = falls[i]());
        foreach ((bool ok, string text) in fell)
            Say(ok, text);
        bad += Seeds();
        Console.WriteLine(bad == 0 ? "PASS catch descent" : $"FAIL catch descent ({bad})");
        return bad == 0 ? 0 : 1;
    }

    /// <summary>BELLYFLOP AIM SHORT in the falls, m.</summary>
    const double AimShortM = 50.0;

    /// <summary>The catch the falls come down on: OLIT-1's, open to the east, its rails north-south, the craft's pins along its span.</summary>
    static readonly CatchFallSite Tower = new(1, 0, 0, 1, 0, 1, CatchApproachRules.CatchFromOpenSide);

    /// <summary>
    /// From 20 km: near the vertical over the aim by 8 km, never far past it, the nose round before the standby. With <paramref name="approachDeg"/>, the approach's heading
    /// from east, onto the Tower: the nose must end east and the fall on the tower's side. Without, a catch with no open side whose line lays the nose 70 deg off the approach.
    /// </summary>
    static (bool, string) Loop(string name, double spareM, double density, double force, double off8Max, double pastMax, double approachDeg = double.NaN, double noseMax = 5)
    {
        bool side = double.IsFinite(approachDeg);
        double h = side ? approachDeg * Deg : 0.0;
        double v = 0.75 * 340.0, gamma = -55 * Deg;
        double[] x = [0, 0, 20_000, v * Math.Cos(gamma) * Math.Cos(h), v * Math.Cos(gamma) * Math.Sin(h), v * Math.Sin(gamma)];
        var fall = new BellyflopPlanner().Solve(BellyflopCheck.Model(bearingX: Math.Cos(h), bearingY: Math.Sin(h)), new BellyflopConfig { MissWeight = 0.0, ColdIterations = 1 }, x, 0.0, 20 * Deg, 0, 0, null).Plan;
        double reach = fall != null ? fall.X[fall.Nodes - 1, 0] * Math.Cos(h) + fall.X[fall.Nodes - 1, 1] * Math.Sin(h) : 3_000.0;
        (x[0], x[1]) = (-(reach + spareM) * Math.Cos(h) - 150.0 * Math.Sin(h), -(reach + spareM) * Math.Sin(h) + 150.0 * Math.Cos(h));
        Fallen f = Fall(side ? Tower : new CatchFallSite(0, 0, Math.Cos(-20 * Deg), Math.Sin(-20 * Deg), 0, 1, false), x, 20 * Deg, h, density, force, 0.0);
        double want = side ? 0.0 : 70.0;
        bool ok = f.Off8 <= off8Max && f.Past <= pastMax && f.MissM <= 10 && Math.Abs(Math.IEEERemainder(f.NoseStandby - want, 360.0)) <= noseMax && f.Refused == 0
            && f.YawMost <= 90 && (!side || Math.Abs(f.EndX + AimShortM) + Math.Abs(f.EndY) <= 15);
        return (ok, FormattableString.Invariant(
            $"{name}: {f.Off8:F0} m off the vertical at 8 km, {f.Past:F0} m past the aim at most, lands {f.MissM:F1} m off it at x {f.EndX:F0} y {f.EndY:F0}; the nose turns at {f.TurnedAt:F0} m, is within 5 deg {f.RoundS:F0} s later, and is {Math.IEEERemainder(f.NoseStandby - want, 360.0):F0} deg off {(side ? "east" : "the catch's line")} when the standby starts; yaw {f.YawMost:F0} deg at most, {f.Refused} of {f.Solves} solves refused"));
    }

    /// <summary>A take-over low down onto the Tower, from <paramref name="outM"/> off on the bearing <paramref name="bearingDeg"/>: the nose east 30 s before the ground (<paramref name="off30Max"/>), and, where it starts there, never <paramref name="widestMax"/> off it.</summary>
    static (bool, string) Low(string name, double z, double outM, double bearingDeg, double overGround, double sink, double noseDeg, double lagS, double widestMax, double off30Max)
    {
        double b = bearingDeg * Deg;
        double[] x = [-outM * Math.Cos(b), -outM * Math.Sin(b), z, overGround * Math.Cos(b), overGround * Math.Sin(b), -sink];
        Fallen f = Fall(Tower, x, 0.0, noseDeg * Deg, 1.0, 1.0, lagS);
        double off30 = Math.Abs(Math.IEEERemainder(f.Nose30, 360.0));
        bool ok = f.Refused == 0 && off30 <= off30Max && (double.IsNaN(widestMax) || f.WidestOff <= widestMax) && Math.Abs(f.EndX + AimShortM) + Math.Abs(f.EndY) <= 15;
        return (ok, FormattableString.Invariant(
            $"{name}: the nose at most {f.WidestOff:F0} deg off east, {off30:F0} deg 30 s before the ground at x {f.X30:F0} y {f.Y30:F0}, lands at x {f.EndX:F0} y {f.EndY:F0}, {f.Refused} of {f.Solves} solves refused"));
    }

    readonly record struct Fallen(double Off8, double Past, double MissM, double NoseStandby, double Nose30, double X30, double Y30, double WidestOff, double TurnedAt, double RoundS,
                                  double YawMost, double EndX, double EndY, int Refused, int Solves);

    /// <summary>
    /// One fall in closed loop, site frame (x east, y north), the catch point at the origin, in the order GuidanceWindow.StepBellyflop calls the rules: the bearing, the nose's
    /// heading, its turn, the yaw reference, and once a second the plan from the aim, with the plan and the yaw flown re-measured in the new bearing. Angles off east, deg.
    /// </summary>
    static Fallen Fall(CatchFallSite site, double[] start, double alpha, double noseHeading, double density, double force, double lagS)
    {
        double[] x = (double[])start.Clone(), k1 = new double[6], k2 = new double[6], xm = new double[6];
        var c = CatchDescent.Apply(new BellyflopConfig());
        var planner = new BellyflopPlanner();
        BellyflopPlan? plan = null;
        double held = Math.Atan2(-x[1], -x[0]), vh = Math.Atan2(x[4], x[3]);
        BellyflopModel model = BellyflopCheck.Model(bearingX: Math.Cos(held), bearingY: Math.Sin(held)), truth = BellyflopCheck.Model(density, force, Math.Cos(held), Math.Sin(held));
        double a = alpha, b = 0, y = CatchAimRules.Wrap(held - noseHeading), kept = double.NaN;
        bool turned = false;
        int solves = 0, refused = 0;
        double off8 = double.NaN, past = 0, standby = double.NaN, nose30 = double.NaN, x30 = double.NaN, y30 = double.NaN, widest = 0, turnedAt = double.NaN, turnAt = double.NaN, round = double.NaN, yawMost = 0;
        const double dt = 0.05;
        int step = 0;
        double[] fromAim = x;
        for (double t = 0; truth.Altitude(x) > 0 && t < 900; t += dt, step++)
        {
            double noseNow = truth.Axes(x, a, b, y, out V3 n, out _, out _, out _) ? Math.Atan2(n.Y, n.X) : double.NaN;
            bool flying = plan != null;
            held = flying ? CatchFallRules.BearingHeld(site, held, noseNow, kept, turned) : CatchFallRules.BearingToSite(site, x, held, noseNow, kept);
            double noseTo = CatchFallRules.NoseHeading(site, held, kept), left = flying ? plan!.EndTime - t : double.NaN;
            (double ox, double oy) = CatchApproachRules.BellyflopAimOffset(AimShortM, Math.Cos(held), Math.Sin(held), site.OpenX, site.OpenY, 0, site.FromOpenSide);
            fromAim = CatchFallRules.AimState(x, ox, oy);
            if (flying)
            {
                kept = noseTo;
                if (!turned && CatchDescent.NoseTurnDue(fromAim, left, 45.0, CatchFallRules.NoseOffDeg(noseTo, held, noseNow), c.YawRateDegS)) { turned = true; turnedAt = x[2]; turnAt = t; }
            }
            if (step % 20 == 0)
            {
                BellyflopModel now = model with { BearingX = Math.Cos(held), BearingY = Math.Sin(held) };
                c.YawRefDeg = CatchFallRules.YawRefDeg(noseTo, held, turned, c.YawMaxDeg);
                double yNow = model.SameYawReference(now) ? y : model.PsiIn(now, x, a, b, y);
                var r = planner.Solve(now, c, fromAim, t, a, b, yNow, plan?.YawIn(model, now));
                solves++;
                if (r.Plan is { Converged: true })
                {
                    plan = r.Plan;
                    y = yNow;
                    model = now;
                    truth = truth with { BearingX = now.BearingX, BearingY = now.BearingY };
                }
                else refused++;
            }
            yawMost = Math.Max(yawMost, Math.Abs(Math.IEEERemainder(y, 2 * Math.PI)) / Deg);
            if (plan != null)
            {
                // Late by lagS, the plan read a second ahead, as the command filter's lead makes up for part of the lag.
                var (pa, pb, py) = plan.ControlAt(t + (lagS > 0 ? 1.0 : 0.0));
                double s = c.AngleRateDegS * Deg * dt, sy = c.YawRateDegS * Deg * dt, gain = lagS > 0 ? dt / lagS : 1.0;
                a += Math.Clamp((pa - a) * gain, -s, s); b += Math.Clamp((pb - b) * gain, -s, s); y += Math.Clamp((py - y) * gain, -sy, sy);
            }
            double offEast = CatchFallRules.NoseOffDeg(0.0, held, noseNow), offWant = CatchFallRules.NoseOffDeg(noseTo, held, noseNow);
            widest = Math.Max(widest, offEast);
            if (turned && double.IsNaN(round) && offWant <= 5) round = t - turnAt;
            if (double.IsNaN(off8) && x[2] <= 8_000) off8 = Math.Sqrt(fromAim[0] * fromAim[0] + fromAim[1] * fromAim[1]);
            past = Math.Max(past, fromAim[0] * Math.Cos(vh) + fromAim[1] * Math.Sin(vh));
            if (double.IsNaN(standby) && left <= 45.0) standby = noseNow / Deg;
            if (double.IsNaN(nose30) && left <= 30.0) (nose30, x30, y30) = (noseNow / Deg, x[0], x[1]);
            truth.Derivative(x, a, b, y, k1);
            for (int j = 0; j < 6; j++) xm[j] = x[j] + 0.5 * dt * k1[j];
            truth.Derivative(xm, a, b, y, k2);
            for (int j = 0; j < 6; j++) x[j] += dt * k2[j];
        }
        return new Fallen(off8, past, Math.Sqrt(fromAim[0] * fromAim[0] + fromAim[1] * fromAim[1]), standby, nose30, x30, y30, widest, turnedAt, round, yawMost, x[0], x[1], refused, solves);
    }

    /// <summary>Every cold seed stays under the plan's ceiling, and a landing, whose ceiling is full thrust, still seeds up to it.</summary>
    static int Seeds()
    {
        int bad = 0;
        const int n = 20, coast = 6, nx = Dynamics6Dof.NX;
        double[] x0 = new double[nx], xf = new double[nx];
        x0[0] = 40; x0[2] = 1_500; x0[5] = -90; x0[Dynamics6Dof.IQ] = 1; x0[Dynamics6Dof.IM] = 130_000;
        xf[2] = 50; xf[Dynamics6Dof.IQ] = 1; xf[Dynamics6Dof.IM] = 120_000;
        var dyn = new Dynamics6Dof.Params { Gz = -9.81, Isp = 350 };
        // A path that brakes at full thrust, as entry guidance's and bellyflop's do.
        bool Path(int phase, double f, Span<double> rv, Span<double> axis, out double thrust)
        {
            rv.Clear(); axis.Clear(); axis[2] = 1;
            rv[2] = phase == 0 ? 1_500 - 900 * f : 600 - 550 * f;
            rv[5] = phase == 0 ? -90 : -90 * (1 - f);
            thrust = phase == 0 ? 0 : 2.4e6;
            return true;
        }
        foreach (double share in new[] { 0.7, 1.0 })
        {
            var cfg = new Scvx6DofConfig { Nodes = n, CoastIntervals = coast, Tmax = 2.4e6, ThrottleFloor = 0.4, PlanThrustShare = share };
            double Peak(double[] u) => Enumerable.Range(0, n).Max(k => u[k * cfg.NU + Dynamics6Dof.IT]) / cfg.Tmax;
            ColdSeed6Dof.BuildAlongPath(x0, xf, 10, 12, n, coast, cfg, dyn, Path, out _, out double[] along);
            ColdSeed6Dof.BuildWithCoast(x0, xf, 10, 8, n, coast, cfg, dyn, out _, out double[] free);
            bool ok = Peak(along) <= share + 1e-9 && Peak(free) <= share + 1e-9 && Peak(along) > share - 0.01;
            if (!ok) bad++;
            Console.WriteLine(FormattableString.Invariant($"  {(ok ? "ok  " : "FAIL")} ceiling {share:P0}: the seed along a path peaks at {Peak(along):P0}, the free-fall one at {Peak(free):P0}"));
        }
        return bad;
    }
}
