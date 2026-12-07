#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using Brutal.Numerics;
using KSA;
using KSA.Aero;
using AdvancedFlightComputer.Features.AeroControl;
using AdvancedFlightComputer.Guidance.Numerics.Flight;

/// <summary>
/// THE SWEEP IN TWO PASSES, and the sampler under them (2026-12-07).
///
/// COARSE, THEN FINE. A craft is swept first on the coarse grids (AeroSweepGrids.Coarse), and that result is handed over as soon as it is fitted: a SOLVE, a boostback engaged at separation or an ascent's controller goes on with it. The fine grids follow on the same thread, and their result replaces the coarse one where it was handed (Result.Refined, KsaAeroSweep.Latest). The control surfaces are swept last, on the fine result's rows, and attached to both.
///
/// THE SAMPLER. Every force the sweep reads goes through one <see cref="Sampler"/>, which keeps each sample by its air direction and Mach number. The fine pass asks for every fine node, and the sampler asks the game only for those the coarse pass did not take, so the coarse pass costs the whole sweep little more than its flow preparations. The same goes for any two tables that fly the same direction (the flip band's nodes every 15 deg are the whole sphere's). A control surface turned to a deflection is another geometry, and starts the sampler afresh.
///
/// THE PLAN. Before any game call the same loops run on a dry sampler, which counts the flow preparations and force calls each pass will make without making them: the work the time estimate is worked out from (SweepProgress, AeroSweepEta).
/// </summary>
public static partial class KsaAeroSweep
{
    /// <summary>Which pass of a sweep measured a result (Result.Pass).</summary>
    public enum SweepPass { Coarse, Fine }

    /// <summary>The Mach rows a control surface is swept on where the body's measured Mach variation lets so few rows carry it (see SurfaceRows); else SurfaceMachRows.</summary>
    private static readonly double[] SparseSurfaceMach = { 0.0, 0.6, 1.05, 2.5, 8.0 };

    /// <summary>What every pass of one sweep reads of its setup: the craft's properties, the probe air and the frames. Built once per sweep, on its thread.</summary>
    private sealed class SweepSetup
    {
        public Prepared P;
        public PartTree Parts;
        public VehicleProperties Props;
        public double RefArea, MomentLength;
        public double3 Extents;
        public PhysicalAtmosphere Physical;
        public AtmosphericConditions Sea;
        public double SeaTemperature, SpeedOfSound;
        public int BellySide = -1;
        public BodyAeroFrame BellyFrame, SphereFrame;
        public string Name = "";
    }

    /// <summary>One body pass's raw measurements, on its grids (AeroSweepGrids), before the tables are fitted.</summary>
    private sealed class BodySamples
    {
        public AeroSweepGrids Grids;
        public double[] DragSums, LiftSums, SignedLiftSums, MomentSums, ArmSums, LowRowLo, LowRowHi;
        public double[] Body, BodyM, Nose, NoseM, Belly, BellyM, Sphere, SphereM, Band, BandM;
        public BellySweep[] Trim;
        /// <summary>The trim rows' drag, lift and moment on every fine Mach row, series-major (cd, cl, cm per direction): what the refined pass's Mach rows are chosen from (AeroSweepGrids.MachRowsError).</summary>
        public double[] MachProbe;
        public int MachProbeSeries;
        public double Millis;
        public long Prepares, Calls;
    }

    /// <summary>
    /// Every game call of one sweep (see the type summary): samples kept by air direction and Mach row, so a node asked for twice is flown once; each call counted and timed for the estimate. A dry sampler (no probe) counts the calls a pass would make and makes none.
    /// </summary>
    private sealed class Sampler
    {
        private readonly ForceProbe _probe;
        private readonly SamplingFlow _flow;
        private readonly double _speedOfSound;
        private readonly SweepProgress _progress;
        private Dictionary<(long, long, long, long), (double3 F, double3 T)> _samples = new();
        private Dictionary<(long, long, long), (double3 F, double3 T)> _baselines = new();

        /// <summary>Calls made (or, dry, that would be made) so far.</summary>
        public long Prepares, Calls;

        public Sampler(ForceProbe probe, SamplingFlow flow, double speedOfSound, SweepProgress progress)
        {
            _probe = probe;
            _flow = flow;
            _speedOfSound = speedOfSound;
            _progress = progress;
        }

        /// <summary>A sampler that counts and asks nothing.</summary>
        public static Sampler DryRun() => new(null, null, 340.0, null);

        public bool Dry => _probe == null;

        /// <summary>The craft's geometry changed (a surface turned): nothing kept so far describes it.</summary>
        public void NewGeometry()
        {
            _samples = new();
            _baselines = new();
        }

        /// <summary>The airspeed a Mach row is probed at, m/s: the Mach 0 row at MinProbeMach.</summary>
        public double SpeedOf(double mach) => ProbeMach(mach) * _speedOfSound;

        private static double ProbeMach(double mach) => Math.Max(mach, MinProbeMach);

        private static long Bits(double v) => BitConverter.DoubleToInt64Bits(v == 0.0 ? 0.0 : v);

        /// <summary>
        /// The force and torque the game applies in body air direction <paramref name="u"/> (unit) on each of <paramref name="machs"/>, less the same at a crawl, which takes out buoyancy: into <paramref name="force"/> and <paramref name="torque"/> by row. Rows already sampled in this direction are not flown again; where none is missing the flow is not even prepared. The order of the calls is the old sweep's: the crawl, then the flow turned to the direction, then the rows.
        /// </summary>
        public void Fly(double3 u, double[] machs, double3[] force, double3[] torque)
        {
            var dir = (Bits(u.X), Bits(u.Y), Bits(u.Z));
            bool missing = false;
            for (int i = 0; i < machs.Length; i++)
            {
                if (_samples.TryGetValue((dir.Item1, dir.Item2, dir.Item3, Bits(ProbeMach(machs[i]))), out var known))
                {
                    force[i] = known.F;
                    torque[i] = known.T;
                }
                else
                    missing = true;
            }
            if (!missing)
                return;
            if (!_baselines.TryGetValue(dir, out var baseline))
            {
                Wrench(BaselineSpeed * u, out baseline.F, out baseline.T);
                _baselines[dir] = baseline;
            }
            Prepare(u);
            for (int i = 0; i < machs.Length; i++)
            {
                var key = (dir.Item1, dir.Item2, dir.Item3, Bits(ProbeMach(machs[i])));
                if (_samples.ContainsKey(key))
                    continue;
                Wrench(SpeedOf(machs[i]) * u, out double3 rawForce, out double3 rawTorque);
                force[i] = rawForce - baseline.F;
                torque[i] = rawTorque - baseline.T;
                _samples[key] = (force[i], torque[i]);
            }
        }

        /// <summary>The surface flow turned to an air direction, counted and timed: for the measurements that read the flow itself.</summary>
        public void Prepare(double3 u)
        {
            Prepares++;
            if (Dry)
                return;
            long t0 = Stopwatch.GetTimestamp();
            _flow.Prepare(u);
            _progress?.Metered(prepare: true, Stopwatch.GetTimestamp() - t0);
        }

        /// <summary>One force call, counted and timed. Dry: zero.</summary>
        public void Wrench(double3 airVelocityBody, out double3 force, out double3 torque)
        {
            Calls++;
            if (Dry)
            {
                force = torque = double3.Zero;
                return;
            }
            long t0 = Stopwatch.GetTimestamp();
            _probe.Wrench(airVelocityBody, out force, out torque);
            _progress?.Metered(prepare: false, Stopwatch.GetTimestamp() - t0);
        }

        /// <summary>One force call at a body rate, counted and timed. Dry: zero.</summary>
        public void WrenchWithRates(double3 airVelocityBody, double3 rates, out double3 force, out double3 torque)
        {
            Calls++;
            if (Dry)
            {
                force = torque = double3.Zero;
                return;
            }
            long t0 = Stopwatch.GetTimestamp();
            _probe.WrenchWithRates(airVelocityBody, rates, out force, out torque);
            _progress?.Metered(prepare: false, Stopwatch.GetTimestamp() - t0);
        }

        /// <summary>The flow told the mesh moved (a surface turned), so its next preparation recomputes the shielding.</summary>
        public void Invalidate() => _flow?.Invalidate();
    }

    /// <summary>Scratch rows for one direction, long enough for any grid's Mach rows.</summary>
    private static (double3[] F, double3[] T) RowBuffers() => (new double3[64], new double3[64]);

    /// <summary>One grid of directions about a frame, flown on <paramref name="rows"/>: per alpha and beta, the force and moment coefficients as BodyAeroTable lays them out.</summary>
    private static void FlyFrame(Sampler s, SweepSetup su, double[] alphaDeg, double[] betaDeg, BodyAeroFrame frame, double[] rows,
                                 double[] coefficients, double[] moments)
    {
        int nr = rows.Length, na = alphaDeg.Length, nb = betaDeg.Length;
        (double3[] f, double3[] t) = RowBuffers();
        for (int ja = 0; ja < na; ja++)
        {
            for (int jb = 0; jb < nb; jb++)
            {
                (double ux, double uy, double uz) = BodyAeroTable.AirDirection(alphaDeg[ja] * Math.PI / 180.0, betaDeg[jb] * Math.PI / 180.0, frame);
                s.Fly(new double3(ux, uy, uz), rows, f, t);
                if (s.Dry)
                    continue;
                for (int i = 0; i < nr; i++)
                    Store(su, s.SpeedOf(rows[i]), f[i], t[i], ((i * na + ja) * nb + jb) * 3, coefficients, moments);
            }
        }
    }

    /// <summary>The same over a longitude and latitude grid about a frame (BodyAeroTable.Sphere): each distinct direction flown once (the wrapped longitudes and the poles repeat), its rows copied to every node that points there.</summary>
    private static void FlySphere(Sampler s, SweepSetup su, double[] lambdaDeg, double[] muDeg, BodyAeroFrame frame, double[] rows,
                                  double[] coefficients, double[] moments)
    {
        int nr = rows.Length, nl = lambdaDeg.Length, nmu = muDeg.Length;
        (double3[] f, double3[] t) = RowBuffers();
        var seen = new Dictionary<(int, int), (int L, int M)>();
        for (int jl = 0; jl < nl; jl++)
        {
            for (int jm = 0; jm < nmu; jm++)
            {
                bool pole = Math.Abs(Math.Abs(muDeg[jm]) - 90.0) < 1e-9;
                int lon = pole ? 0 : (int)Math.Round((((lambdaDeg[jl] % 360.0) + 540.0) % 360.0 - 180.0) * 100.0);
                var key = (lon, (int)Math.Round(muDeg[jm] * 100.0));
                if (seen.TryGetValue(key, out var from))
                {
                    if (s.Dry)
                        continue;
                    for (int i = 0; i < nr; i++)
                    {
                        int src = ((i * nl + from.L) * nmu + from.M) * 3, dst = ((i * nl + jl) * nmu + jm) * 3;
                        for (int c = 0; c < 3; c++) { coefficients[dst + c] = coefficients[src + c]; moments[dst + c] = moments[src + c]; }
                    }
                    continue;
                }
                seen[key] = (jl, jm);
                (double ux, double uy, double uz) = BodyAeroTable.SphereDirection(lambdaDeg[jl] * Math.PI / 180.0, muDeg[jm] * Math.PI / 180.0, frame);
                s.Fly(new double3(ux, uy, uz), rows, f, t);
                if (s.Dry)
                    continue;
                for (int i = 0; i < nr; i++)
                    Store(su, s.SpeedOf(rows[i]), f[i], t[i], ((i * nl + jl) * nmu + jm) * 3, coefficients, moments);
            }
        }
    }

    /// <summary>A sample's force per q S and moment per q S L at a node; a torque the game did not report reads as none.</summary>
    private static void Store(SweepSetup su, double speed, double3 force, double3 torque, int node, double[] coefficients, double[] moments)
    {
        double qa = 0.5 * su.Sea.Density * speed * speed * su.RefArea;
        coefficients[node] = force.X / qa;
        coefficients[node + 1] = force.Y / qa;
        coefficients[node + 2] = force.Z / qa;
        if (su.MomentLength > 0.0)
        {
            moments[node] = double.IsFinite(torque.X) ? torque.X / (qa * su.MomentLength) : 0.0;
            moments[node + 1] = double.IsFinite(torque.Y) ? torque.Y / (qa * su.MomentLength) : 0.0;
            moments[node + 2] = double.IsFinite(torque.Z) ? torque.Z / (qa * su.MomentLength) : 0.0;
        }
    }

    /// <summary>
    /// One body pass on grids <paramref name="g"/>: the roll-averaged table, the engine-first body-axis table, and as the sweep asks the nose-first, belly-first, whole-sphere and flip-band tables, then the belly-first trim rows (on every fine Mach row: they are what the refined pass's rows are chosen from). Dry, only counts.
    /// </summary>
    private static BodySamples FlyBody(Sampler s, SweepSetup su, AeroSweepGrids g)
    {
        Prepared p = su.P;
        var clock = Stopwatch.StartNew();
        long prepares0 = s.Prepares, calls0 = s.Calls;
        double[] mach = g.Mach, alphaDeg = g.Alpha, bodyMach = g.BodyMach;
        int nm = mach.Length, na = alphaDeg.Length, rolls = g.RollDeg.Length, nbm = bodyMach.Length;
        var b = new BodySamples
        {
            Grids = g,
            DragSums = new double[nm * na], LiftSums = new double[nm * na], SignedLiftSums = new double[nm * na],
            MomentSums = new double[nm * na], ArmSums = new double[nm * na], LowRowLo = new double[na], LowRowHi = new double[na],
        };
        (double3[] f, double3[] t) = RowBuffers();

        // THE ROLL-AVERAGED TABLE. RETROGRADE-FIRST: alpha = 0 means the wind comes at the TAIL, so the velocity in body axes points along -x. Beside each direction, the direction the ENGINE END (-x) is tilted off the airflow, -(sin a, cos a cos phi, cos a sin phi), zero at alpha 0 and 180 where there is no lift to sign. The moment is resolved about the axis that turns the engine end further off the airflow, so positive is destabilising, and beside it the moment the force across the axis would make at one metre, which locates the centre of pressure.
        for (int j = 0; j < na; j++)
        {
            double alpha = alphaDeg[j] * Math.PI / 180.0;
            double sa = Math.Sin(alpha), ca = Math.Cos(alpha);
            b.LowRowLo[j] = double.MaxValue;
            b.LowRowHi[j] = double.MinValue;
            for (int k = 0; k < rolls; k++)
            {
                double phi = g.RollDeg[k] * Math.PI / 180.0;
                var u = new double3(-ca, sa * Math.Cos(phi), sa * Math.Sin(phi));
                double3 tilt = sa > 1e-9 ? new double3(-sa, -ca * Math.Cos(phi), -ca * Math.Sin(phi)) : double3.Zero;
                double3 offAxis = sa > 1e-9 ? double3.Cross(new double3(-1.0, 0.0, 0.0), tilt).NormalizeOrZero() : double3.Zero;
                s.Fly(u, mach, f, t);
                if (s.Dry)
                    continue;
                for (int i = 0; i < nm; i++)
                {
                    double3 force = f[i], torque = t[i];
                    double drag = -double3.Dot(force, u);
                    double3 across = force + drag * u;
                    int cell = i * na + j;
                    b.DragSums[cell] += drag;
                    b.LiftSums[cell] += across.Length();
                    b.SignedLiftSums[cell] += double3.Dot(across, tilt);
                    b.MomentSums[cell] += double3.Dot(torque, offAxis);
                    var normal = new double3(0.0, force.Y, force.Z);
                    b.ArmSums[cell] += double3.Dot(double3.Cross(new double3(1.0, 0.0, 0.0), normal), offAxis);
                    if (i == 0)
                    {
                        b.LowRowLo[j] = Math.Min(b.LowRowLo[j], drag);
                        b.LowRowHi[j] = Math.Max(b.LowRowHi[j], drag);
                    }
                }
            }
        }

        // THE BODY-AXIS TABLES, kept whole - axial, and across the body in y and z - with no averaging over roll.
        int nt = g.Tail.Length;
        b.Body = new double[nbm * nt * nt * 3];
        b.BodyM = new double[b.Body.Length];
        FlyFrame(s, su, g.Tail, g.Tail, BodyAeroFrame.TailFirst, bodyMach, b.Body, b.BodyM);
        if (p.NoseFirst)
        {
            int nn = g.Nose.Length;
            b.Nose = new double[nbm * nn * nn * 3];
            b.NoseM = new double[b.Nose.Length];
            FlyFrame(s, su, g.Nose, g.Nose, BodyAeroFrame.NoseFirst, bodyMach, b.Nose, b.NoseM);
        }
        if (su.BellySide >= 0)
        {
            b.Belly = new double[nbm * g.BellyAlpha.Length * g.BellyBeta.Length * 3];
            b.BellyM = new double[b.Belly.Length];
            FlyFrame(s, su, g.BellyAlpha, g.BellyBeta, su.BellyFrame, bodyMach, b.Belly, b.BellyM);
            b.Sphere = new double[nbm * g.SphereLambda.Length * g.SphereMu.Length * 3];
            b.SphereM = new double[b.Sphere.Length];
            FlySphere(s, su, g.SphereLambda, g.SphereMu, su.SphereFrame, bodyMach, b.Sphere, b.SphereM);
            b.Band = new double[nbm * g.BandLambda.Length * g.BandMu.Length * 3];
            b.BandM = new double[b.Band.Length];
            FlySphere(s, su, g.BandLambda, g.BandMu, su.SphereFrame, bodyMach, b.Band, b.BandM);
        }

        // THE BELLY-FIRST TRIM ROWS, on every fine Mach row: per candidate belly axis b, the air at angle of attack a comes from cos(a) x + sin(a) b, so 0 is nose-first and 90 is belly-first. Drag is along that direction, lift along sin(a) x - cos(a) b, and the pitch moment about b x x, positive when it raises a. They are the Mach decision's data too (ChooseRows).
        // A SWEEP THAT KEEPS NO TRIM ROWS FLIES NONE (2026-12-07 review). A booster reserve's sweep flew two axes of them on all 32 rows (about 26 flow preparations and 800 force calls before its first table) only to decide the fine pass's rows - and on KSA, stock or KSAero, the coarse rows never reproduce them (skin friction goes with the Reynolds number, so every Mach row moves the drag a little): every fine row was kept anyway. Without them it keeps every fine row at once.
        if (!p.BellyFirst)
        {
            b.Millis = clock.Elapsed.TotalMilliseconds;
            b.Prepares = s.Prepares - prepares0;
            b.Calls = s.Calls - calls0;
            return b;
        }
        double[] fineMach = AeroSweepGrids.Fine.Mach;
        int nf = fineMach.Length;
        double[] trimAlpha = g.TrimAlpha;
        int[] axes = Enumerable.Range(0, BellyAxes.Length).ToArray();
        int nba = trimAlpha.Length;
        b.MachProbeSeries = axes.Length * nba * 3;
        b.MachProbe = new double[b.MachProbeSeries * nf];
        var sweeps = new BellySweep[axes.Length];
        for (int ai = 0; ai < axes.Length; ai++)
        {
            double3 axis = BellyAxes[axes[ai]];
            var cd = new double[nf * nba];
            var cl = new double[nf * nba];
            var cm = new double[nf * nba];
            double3 pitchAxis = double3.Cross(axis, new double3(1, 0, 0));
            for (int j = 0; j < nba; j++)
            {
                double a = trimAlpha[j] * Math.PI / 180.0;
                double3 u = new double3(Math.Cos(a), 0, 0) + Math.Sin(a) * axis;
                double3 lift = new double3(Math.Sin(a), 0, 0) - Math.Cos(a) * axis;
                s.Fly(u, fineMach, f, t);
                if (s.Dry)
                    continue;
                int series = (ai * nba + j) * 3;
                for (int i = 0; i < nf; i++)
                {
                    double speed = s.SpeedOf(fineMach[i]);
                    double qa = 0.5 * su.Sea.Density * speed * speed * su.RefArea;
                    int cell = i * nba + j;
                    cd[cell] = -double3.Dot(f[i], u) / qa;
                    cl[cell] = double3.Dot(f[i], lift) / qa;
                    cm[cell] = su.MomentLength > 0.0 && double.IsFinite(t[i].X)
                        ? double3.Dot(t[i], pitchAxis) / (qa * su.MomentLength) : 0.0;
                    b.MachProbe[series * nf + i] = cd[cell];
                    b.MachProbe[(series + 1) * nf + i] = cl[cell];
                    b.MachProbe[(series + 2) * nf + i] = cm[cell];
                }
            }
            sweeps[ai] = new BellySweep
            {
                Axis = axis, MachGrid = fineMach, AlphaDeg = trimAlpha, Cd = cd, Cl = cl, Cm = cm,
                ReferenceArea = su.RefArea, ReferenceLength = su.MomentLength,
            };
        }
        b.Trim = sweeps;
        b.Millis = clock.Elapsed.TotalMilliseconds;
        b.Prepares = s.Prepares - prepares0;
        b.Calls = s.Calls - calls0;
        return b;
    }

    /// <summary>The game's moment-limiter geometry bounds (K_sub, C_sub) and the rotational damping coefficients (C_lp, C_mq, C_nr), measured once per sweep into <paramref name="res"/>. Dry, only counts.</summary>
    private static void MeasureDamping(Sampler s, SweepSetup su, Result res)
    {
        AeroSurfaceFlow surfFlow = s.Dry ? null : su.Parts?.AwaitAerodynamics()?.GetSurfaceFlow();
        if (s.Dry || (surfFlow != null && su.Sea.Density > 0.0 && su.SpeedOfSound > 0.0))
        {
            (double ux5, double uy5, double uz5) = BodyAeroTable.AirDirection(5.0 * Math.PI / 180.0, 0.0, noseFirst: false);
            var u5 = new double3(ux5, uy5, uz5);
            s.Prepare(u5);
            if (!s.Dry)
            {
                double gamma = su.Physical.Mixture.ComputeGamma(su.SeaTemperature);
                var lawSub = new LocalInclinationLaw((float)(150.0 / su.SpeedOfSound), (float)gamma);
                var fricSub = new SkinFrictionLaw(su.Physical.Mixture, su.SeaTemperature, su.Sea.Density, 150.0, null);
                SurfaceLoads loadsSub = lawSub.ComputeLoads(surfFlow, in fricSub, (-u5).ToBepu(), Vector3.Zero, su.Props.CenterOfMassAsmb.ToBepu());
                if (double.IsFinite(loadsSub.MomentStiffnessBound) && loadsSub.MomentStiffnessBound >= 0.0)
                    res.MomentStiffnessBoundSub = loadsSub.MomentStiffnessBound;
                if (double.IsFinite(loadsSub.MomentDampingBound) && loadsSub.MomentDampingBound >= 0.0)
                    res.MomentDampingBoundSub = loadsSub.MomentDampingBound;
            }
        }
        if (s.Dry || su.Sea.Density > 0.0)
        {
            var uRetro = new double3(-1.0, 0.0, 0.0);
            const double vDamp = 100.0, wDamp = 0.10;
            s.Prepare(uRetro);
            s.WrenchWithRates(vDamp * uRetro, double3.Zero, out _, out double3 m0);
            s.WrenchWithRates(vDamp * uRetro, new double3(wDamp, 0.0, 0.0), out _, out double3 mx);
            s.WrenchWithRates(vDamp * uRetro, new double3(0.0, wDamp, 0.0), out _, out double3 my);
            s.WrenchWithRates(vDamp * uRetro, new double3(0.0, 0.0, wDamp), out _, out double3 mz);
            if (s.Dry)
                return;
            double denom = 0.5 * su.Sea.Density * vDamp * wDamp;
            res.RotDampCoeff = new double3(
                double.IsFinite(mx.X - m0.X) ? Math.Max(0.0, -(mx.X - m0.X) / denom) : 0.0,
                double.IsFinite(my.Y - m0.Y) ? Math.Max(0.0, -(my.Y - m0.Y) / denom) : 0.0,
                double.IsFinite(mz.Z - m0.Z) ? Math.Max(0.0, -(mz.Z - m0.Z) / denom) : 0.0);
        }
    }

    /// <summary>
    /// One body pass's samples fitted into a Result: the roll-averaged drag, lift and moment with their headline figures, every body-axis table the pass flew, and the trim rows. <paramref name="damping"/> carries the once-a-sweep limiter and damping figures across. False, with why, where the game gave a non-finite force or no drag at all.
    /// </summary>
    private static bool Assemble(SweepSetup su, BodySamples b, Result damping, out Result result, out string error)
    {
        result = null;
        error = "";
        AeroSweepGrids g = b.Grids;
        double[] machGrid = g.Mach, alphaDeg = g.Alpha, bodyMach = g.BodyMach;
        int nm = machGrid.Length, na = alphaDeg.Length, rolls = g.RollDeg.Length;
        double refArea = su.RefArea, refLength = su.Extents.X;
        VehicleProperties props = su.Props;
        var res = new Result
        {
            ReferenceArea = refArea,
            BoxExtents = su.Extents,
            SampledExtents = su.Extents,
            Mass = su.P.Mass,
            SampledAt = su.P.SimTime,
            Atmosphere = damping.Atmosphere,
            AtmosphereMirrorError = damping.AtmosphereMirrorError,
            BodyName = damping.BodyName,
            MomentStiffnessBoundSub = damping.MomentStiffnessBoundSub,
            MomentDampingBoundSub = damping.MomentDampingBoundSub,
            RotDampCoeff = damping.RotDampCoeff,
            MeshHash = su.P.MeshHash,
            Parent = su.P.Parent,
            Grids = g.Name,
        };
        var speeds = new double[nm];
        for (int i = 0; i < nm; i++)
            speeds[i] = Math.Max(machGrid[i], MinProbeMach) * su.SpeedOfSound;

        var cdTable = new double[nm * na];
        var clTable = new double[nm * na];
        double rollSpread = 0.0, liftToDrag = 0.0;
        for (int i = 0; i < nm; i++)
        {
            double qa = 0.5 * su.Sea.Density * speeds[i] * speeds[i] * refArea;
            for (int j = 0; j < na; j++)
            {
                int cell = i * na + j;
                double dragSum = b.DragSums[cell];
                double cd = dragSum / rolls / qa;
                double cl = b.SignedLiftSums[cell] / rolls / qa;
                if (!double.IsFinite(cd) || !double.IsFinite(cl))
                {
                    error = $"the game's force function gave a non-finite force at Mach {machGrid[i]:0.##}, alpha {alphaDeg[j]:0}";
                    return false;
                }
                cdTable[cell] = cd;
                clTable[cell] = cl;
                if (dragSum > 0.0)
                {
                    liftToDrag = Math.Max(liftToDrag, b.LiftSums[cell] / dragSum);
                    if (i == 0)
                        rollSpread = Math.Max(rollSpread, (b.LowRowHi[j] - b.LowRowLo[j]) / (dragSum / rolls));
                }
            }
        }

        // The one thing every drag model has: drag. A probe that measured none was not exercising the game's atmosphere branch, and a table of zeros would plan through vacuum without saying so.
        double[] lowRow = new double[na];
        Array.Copy(cdTable, 0, lowRow, 0, na);
        if (!(lowRow[0] > 0.0) || !(lowRow[na - 1] > 0.0))
        {
            error = "the game applied no drag to the probe";
            return false;
        }

        double machSpread = 0.0;
        for (int j = 0; j < na; j++)
        {
            double mn = double.MaxValue, mx = double.MinValue;
            for (int i = 0; i < nm; i++)
            {
                mn = Math.Min(mn, cdTable[i * na + j]);
                mx = Math.Max(mx, cdTable[i * na + j]);
            }
            if (mn > 0.0)
                machSpread = Math.Max(machSpread, (mx - mn) / mn);
        }

        res.MachGrid = machGrid;
        res.AlphaGridDeg = alphaDeg;
        res.CdTable = cdTable;
        res.CdTailFirst = lowRow[0];
        res.CdNoseFirst = lowRow[na - 1];
        res.CdBroadside = InterpolateAt(alphaDeg, lowRow, 90.0);
        res.AttitudeSensitivity = res.CdBroadside / res.CdTailFirst;
        res.PointingSensitivity = InterpolateAt(alphaDeg, lowRow, PointingAlphaDeg) / res.CdTailFirst - 1.0;
        res.RollSpread = rollSpread;
        res.MachSpread = machSpread;
        res.LiftToDragMax = liftToDrag;
        res.LiftTable = clTable;

        // The moment coefficient, and the centre of pressure at the balance alpha per Mach row. A torque the game did not report leaves the coefficients at zero and every centre of pressure at the centre of mass, which reads as neutral rather than as stable.
        var cmTable = new double[nm * na];
        var armTable = new double[nm * na];
        var centreOfPressure = new double[nm];
        int balanceColumn = Array.IndexOf(alphaDeg, BalanceAlphaDeg);
        double worstCp = double.NaN, worstMach = double.NaN;
        for (int i = 0; i < nm; i++)
        {
            double qal = 0.5 * su.Sea.Density * speeds[i] * speeds[i] * refArea * refLength;
            for (int j = 0; j < na; j++)
            {
                int cell = i * na + j;
                double cm = b.MomentSums[cell] / rolls / qal;
                cmTable[cell] = double.IsFinite(cm) ? cm : 0.0;
                double arm = b.ArmSums[cell] / rolls / (qal / refLength);
                armTable[cell] = double.IsFinite(arm) ? arm : 0.0;
            }
            centreOfPressure[i] = double.NaN;
            if (balanceColumn >= 0)
            {
                int cell = i * na + balanceColumn;
                if (Math.Abs(b.ArmSums[cell]) > 1e-9 * Math.Max(b.DragSums[cell], 1e-9))
                    centreOfPressure[i] = b.MomentSums[cell] / b.ArmSums[cell];
            }
            // The verdict is taken over the Mach range a returning booster flies: a far-forward centre of pressure at Mach 25 says nothing about the glide.
            if (machGrid[i] <= BalanceMaxMach && double.IsFinite(centreOfPressure[i]) && !(centreOfPressure[i] >= worstCp))
            {
                worstCp = centreOfPressure[i];
                worstMach = machGrid[i];
            }
        }
        res.ReferenceLength = refLength;
        res.MomentTable = cmTable;
        res.ArmTable = refLength > 0.0 ? armTable : null;
        res.CentreOfPressureM = centreOfPressure;
        res.BalanceWorstM = worstCp;
        res.BalanceWorstMach = worstMach;

        double momentLength = su.MomentLength;
        try
        {
            res.Table = new AeroTable(machGrid, alphaDeg, cdTable);
            res.Lift = new AeroTable(machGrid, alphaDeg, clTable);
            res.Moment = refLength > 0.0 ? new AeroTable(machGrid, alphaDeg, cmTable) : null;
            res.BodyAero = new BodyAeroTable(bodyMach, g.Tail, g.Tail, b.Body);
            res.BodyMoment = momentLength > 0.0 ? new BodyAeroTable(bodyMach, g.Tail, g.Tail, b.BodyM) : null;
            res.BodyMomentComAsmb = new double3(props.CenterOfMassAsmb.X, props.CenterOfMassAsmb.Y, props.CenterOfMassAsmb.Z);
            if (b.Nose != null)
            {
                res.NoseBodyAero = new BodyAeroTable(bodyMach, g.Nose, g.Nose, b.Nose, noseFirst: true);
                res.NoseBodyMoment = momentLength > 0.0 ? new BodyAeroTable(bodyMach, g.Nose, g.Nose, b.NoseM, noseFirst: true) : null;
            }
            if (b.Belly != null)
            {
                res.BellyBodyAero = new BodyAeroTable(bodyMach, g.BellyAlpha, g.BellyBeta, b.Belly, su.BellyFrame);
                res.BellyBodyMoment = momentLength > 0.0 ? new BodyAeroTable(bodyMach, g.BellyAlpha, g.BellyBeta, b.BellyM, su.BellyFrame) : null;
                res.BellySide = su.BellySide;
            }
            if (b.Sphere != null)
            {
                res.SphereBodyAero = new BodyAeroTable(bodyMach, g.SphereLambda, g.SphereMu, b.Sphere, su.SphereFrame, sphere: true);
                res.SphereBodyMoment = momentLength > 0.0 ? new BodyAeroTable(bodyMach, g.SphereLambda, g.SphereMu, b.SphereM, su.SphereFrame, sphere: true) : null;
            }
            if (b.Band != null)
            {
                res.BandBodyAero = new BodyAeroTable(bodyMach, g.BandLambda, g.BandMu, b.Band, su.SphereFrame, sphere: true);
                res.BandBodyMoment = momentLength > 0.0 ? new BodyAeroTable(bodyMach, g.BandLambda, g.BandMu, b.BandM, su.SphereFrame, sphere: true) : null;
            }
            res.Belly = b.Trim;
        }
        catch (Exception ex)
        {
            error = "table fit failed: " + ex.Message;
            return false;
        }
        result = res;
        return true;
    }

    /// <summary>The work one sweep will do, pass by pass, counted by dry runs of its own loops (see the type summary): flow preparations and force calls of the coarse pass, the refined pass on <paramref name="fine"/>, and the control surfaces on <paramref name="surfaceMach"/>.</summary>
    private static SweepProgress.Plan PlanSweep(SweepSetup su, AeroSweepGrids fine, double[] surfaceMach)
    {
        Sampler dry = Sampler.DryRun();
        var unused = new Result();
        MeasureDamping(dry, su, unused);
        FlyBody(dry, su, AeroSweepGrids.Coarse);
        long coarseP = dry.Prepares, coarseC = dry.Calls;
        FlyBody(dry, su, fine);
        long fineP = dry.Prepares - coarseP, fineC = dry.Calls - coarseC;
        long surfP = 0, surfC = 0;
        if (su.P.Surfaces.Count > 0 && su.MomentLength > 0.0)
        {
            // Each deflection is a geometry of its own: one counted on a fresh sampler stands for every one.
            Sampler one = Sampler.DryRun();
            FlySurfaceDeflection(one, su, null, surfaceMach, null, 0, deflected: true);
            int deflections = 0;
            foreach ((ControlSurface surface, _) in su.P.Surfaces)
                deflections += SurfaceDeflections(surface.MinDeg, surface.MaxDeg).Count(d => d != 0.0);
            surfP = one.Prepares * deflections;
            surfC = one.Calls * deflections;
            if (su.BellySide >= 0)
            {
                // The fins' sphere at rest, on the sampler the body passes filled: most of its directions are the whole sphere's, already flown.
                long p0 = dry.Prepares, c0 = dry.Calls;
                var scratch = new double[surfaceMach.Length * FinSphereLambdaDeg.Length * FinSphereMuDeg.Length * 3];
                FlySphere(dry, su, FinSphereLambdaDeg, FinSphereMuDeg, su.SphereFrame, surfaceMach, scratch, scratch);
                surfP += dry.Prepares - p0;
                surfC += dry.Calls - c0;
            }
        }
        return new SweepProgress.Plan(coarseP, coarseC, fineP, fineC, surfP, surfC);
    }

    /// <summary>
    /// The Mach rows of the refined pass, from what the coarse pass measured (AeroSweepGrids, MachRowsError): the coarse rows where a spline through them reproduces the trim rows on every fine row to MachRowTolerance, else every fine row. With the surfaces' rows: the sparse ones where they pass the same test, else SurfaceMachRows.
    /// </summary>
    private static (AeroSweepGrids Fine, double[] SurfaceMach, double CoarseError, double SparseError) ChooseRows(BodySamples coarse)
    {
        double[] fineMach = AeroSweepGrids.Fine.Mach;
        double coarseError = double.NaN, sparseError = double.NaN;
        AeroSweepGrids fine = AeroSweepGrids.Fine;
        if (coarse?.MachProbe != null && coarse.MachProbeSeries > 0)
        {
            try
            {
                coarseError = AeroSweepGrids.MachRowsError(fineMach, coarse.MachProbe, coarse.MachProbeSeries, s => s % 3, AeroSweepGrids.CoarseMach);
                sparseError = AeroSweepGrids.MachRowsError(fineMach, coarse.MachProbe, coarse.MachProbeSeries, s => s % 3, SparseSurfaceMach);
            }
            catch (ArgumentException)
            {
                coarseError = sparseError = double.NaN;
            }
        }
        if (coarseError <= AeroSweepGrids.MachRowTolerance)
            fine = AeroSweepGrids.Fine.WithMach(AeroSweepGrids.CoarseMach, "FINE ANGLES");
        double[] surfaceMach = sparseError <= AeroSweepGrids.MachRowTolerance && SparseSurfaceMach.All(m => fine.BodyMach.Contains(m))
            ? SparseSurfaceMach
            : SurfaceMachRows(fine.BodyMach);
        return (fine, surfaceMach, coarseError, sparseError);
    }

    /// <summary>The refined pass's rows the last sweep chose, this game session: the plan's guess before the coarse pass has measured (null: every fine row).</summary>
    private static volatile AeroSweepGrids _lastFine;
    private static volatile double[] _lastSurfaceMach;

    /// <summary>
    /// The sweep of one prepared craft or booster, flown through its private mesh <paramref name="parts"/> (null where there is no air), in two passes (see the type summary). <paramref name="published"/> takes each result as it is fitted - the coarse one, then the fine one - before the surfaces are swept into the fine one (and the coarse one with it); null runs everything before returning. <paramref name="result"/> is the fine result.
    /// </summary>
    private static bool Sweep(Prepared p, PartTree parts, Action<string> log, out Result result, out string error,
                              Action<Result> published = null)
    {
        result = null;
        error = "";
        SweepProgress progress = p.Progress;
        double3 extents = p.Extents;
        double refArea = Math.PI / 4.0 * extents.Y * extents.Z;
        if (!(refArea > 0.0) || !double.IsFinite(refArea))
        {
            error = "vehicle has no bounding box yet";
            return false;
        }
        IParentBody parent = p.Parent;
        var air = new Result();
        BuildAtmosphere(parent, air);

        // PhysicsStates.ComputeAerodynamicLoads applies no force without the parent's PhysicalAtmosphere, so on an airless body there is nothing to measure. Zero tables keep every reader that takes the table as given working, and with no atmosphere they never meet any air.
        PhysicalAtmosphere physical = parent?.GetPhysicalAtmosphere();
        if (physical == null || !(physical.Height > 0.0))
        {
            double[] machGrid = AeroSweepGrids.Fine.Mach, alphaDeg = AeroSweepGrids.Fine.Alpha;
            var res = new Result
            {
                ReferenceArea = refArea, BoxExtents = extents, SampledExtents = extents, Mass = p.Mass, SampledAt = p.SimTime,
                MachGrid = machGrid, AlphaGridDeg = alphaDeg,
                CdTable = new double[machGrid.Length * alphaDeg.Length], LiftTable = new double[machGrid.Length * alphaDeg.Length],
                MeshHash = p.MeshHash, Parent = parent, Grids = AeroSweepGrids.Fine.Name,
            };
            res.Table = new AeroTable(machGrid, alphaDeg, res.CdTable);
            res.Lift = new AeroTable(machGrid, alphaDeg, res.LiftTable);
            result = res;
            published?.Invoke(res);
            return true;
        }

        var su = new SweepSetup
        {
            P = p, Parts = parts, Props = p.Props, Extents = extents, RefArea = refArea, MomentLength = extents.X,
            Physical = physical, Name = p.Name ?? "",
        };
        // The air the probe flies through: sea level of this body's own atmosphere. The Mach axis is airspeed over the sea level speed of sound, the same scaling the solvers use.
        su.SeaTemperature = physical.ComputeTemperatureAtAltitude(0.0);
        su.Sea = physical.ComputeConditionsAtAltitude(0.0);
        su.SpeedOfSound = physical.Mixture.ComputeSpeedOfSound(su.SeaTemperature);
        su.BellySide = p.BellySide >= 0 && p.BellySide < BellyAxes.Length ? p.BellySide : -1;
        if (su.BellySide >= 0)
        {
            su.BellyFrame = BellyFrame(su.BellySide);
            su.SphereFrame = SphereFrame(su.BellySide);
        }
        if (!ForceProbe.TryCreate(p.Origin, p.Kinematic, p.Environment, p.Props, parts, parent, su.Sea.Density, su.Sea.Pressure, su.SeaTemperature, su.SpeedOfSound, out ForceProbe probe, out error))
            return false;
        var s = new Sampler(probe, new SamplingFlow(parts), su.SpeedOfSound, progress);

        // THE PLAN, before any call: the refined pass on the rows the last sweep chose until the coarse pass has measured its own.
        AeroSweepGrids guessFine = _lastFine ?? AeroSweepGrids.Fine;
        progress?.SetPlan(PlanSweep(su, guessFine, _lastSurfaceMach ?? SurfaceMachRows(guessFine.BodyMach)), parts?.Aerodynamics?.Mesh?.Surface.FaceCount ?? 0);

        // PASS 1, COARSE: published as soon as it is fitted.
        progress?.Enter(SweepProgress.Stage.Body);
        MeasureDamping(s, su, air);
        BodySamples coarse = FlyBody(s, su, AeroSweepGrids.Coarse);
        if (!Assemble(su, coarse, air, out Result coarseResult, out error))
            return false;
        coarseResult.Pass = SweepPass.Coarse;
        coarseResult.SweepMillis = coarse.Millis;
        published?.Invoke(coarseResult);

        // PASS 2, FINE, on the rows the coarse pass measured enough of.
        (AeroSweepGrids fineGrids, double[] surfaceMach, double coarseError, double sparseError) = ChooseRows(coarse);
        _lastFine = fineGrids;
        _lastSurfaceMach = surfaceMach;
        progress?.SetPlan(PlanSweep(su, fineGrids, surfaceMach), -1);
        progress?.Enter(SweepProgress.Stage.Refine);
        BodySamples fine = FlyBody(s, su, fineGrids);
        if (!Assemble(su, fine, air, out Result res2, out error))
            return false;
        res2.Pass = SweepPass.Fine;
        res2.SweepMillis = coarse.Millis + fine.Millis;
        string machText = fineGrids.Mach.Length < AeroSweepGrids.Fine.Mach.Length
            ? FormattableString.Invariant($"{fineGrids.Mach.Length} of {AeroSweepGrids.Fine.Mach.Length} Mach rows (the coarse rows' spline within {coarseError * 100.0:0.###} % of every fine row)")
            : double.IsNaN(coarseError) ? "every Mach row (no trim rows to choose them by)"
            : FormattableString.Invariant($"every Mach row (the coarse rows' spline off by {coarseError * 100.0:0.###} %)");
        log(FormattableString.Invariant(
            $"[AFC] Aero sweep of '{su.Name}' over {(parent as Astronomical)?.Id}: coarse {coarse.Prepares} directions, {coarse.Calls} samples, {coarse.Millis:F0} ms; fine on {machText}, {fine.Prepares} more directions, {fine.Calls} more samples, {fine.Millis:F0} ms{(p.NoseFirst ? ", nose first" : "")}{(su.BellySide >= 0 ? ", belly first" : "")}; {progress?.MeterText() ?? ""}."));
        LogTables(su.Name, res2, log);
        // The coarse result's readers follow to the fine one from here (Latest).
        System.Threading.Volatile.Write(ref coarseResult.Refined, res2);
        result = res2;
        published?.Invoke(res2);

        // PASS 3, THE CONTROL SURFACES, on the fine result's rows; attached to both results when all are done.
        if (p.Surfaces.Count == 0)
            return true;
        progress?.Enter(SweepProgress.Stage.Surfaces);
        try
        {
            SurfaceTable[] tables = SweepSurfaces(s, su, fine, surfaceMach, log);
            System.Threading.Volatile.Write(ref res2.Surfaces, tables);
            System.Threading.Volatile.Write(ref coarseResult.Surfaces, tables);
        }
        catch (Exception ex)
        {
            // The body tables stand; only the surfaces are missing.
            log($"[AFC] Control surfaces of '{su.Name}' could not be swept ({ex.GetType().Name}: {ex.Message}); the craft's body table stands.");
            progress?.Note($"surfaces not swept ({ex.GetType().Name}: {ex.Message})");
        }
        return true;
    }

    /// <summary>The measured lift near alpha 0, the body-axis force and moment at Mach 0.4 and the balance, for the game log: once a sweep, of its fine result.</summary>
    private static void LogTables(string name, Result res, Action<string> log)
    {
        log(FormattableString.Invariant($"[AFC] Lift near alpha 0 of '{name}' (C_L, roll-averaged, + towards the engine end's tilt): {NearZeroLiftText(res)}."));
        if (res.BodyAero != null)
            log(FormattableString.Invariant($"[AFC] Body-axis force of '{name}' near retrograde at Mach 0.4 (C_x, C_y, C_z): {BodyAeroText(res.BodyAero, 0.4)}."));
        if (res.BodyMoment != null)
            log(FormattableString.Invariant($"[AFC] Body-axis moment of '{name}' near retrograde at Mach 0.4 (C_l, C_m, C_n about the centre of mass, L {res.ReferenceLength:F1} m): {BodyAeroText(res.BodyMoment, 0.4)}."));
        if (res.NoseBodyAero != null)
            log(FormattableString.Invariant($"[AFC] Body-axis force of '{name}' nose first at Mach 0.4 (C_x, C_y, C_z): {BodyAeroText(res.NoseBodyAero, 0.4)}."));
        if (res.NoseBodyMoment != null)
            log(FormattableString.Invariant($"[AFC] Body-axis moment of '{name}' nose first at Mach 0.4 (C_l, C_m, C_n): {BodyAeroText(res.NoseBodyMoment, 0.4)}."));
        if (double.IsFinite(res.BalanceWorstM))
            log(FormattableString.Invariant(
                $"[AFC] Aero balance of '{name}': {BalanceText(res)}; centre of pressure at {BalanceAlphaDeg:0} deg by Mach: {CentreOfPressureText(res)}."));
    }

    /// <summary>A fine body table's rows at the surfaces' Mach rows (SurfaceMachRows): every row of <paramref name="surfaceMach"/> is one of <paramref name="bodyMach"/>.</summary>
    private static double[] RowsOf(double[] full, double[] bodyMach, double[] surfaceMach, int perRow)
    {
        var rowsOut = new double[surfaceMach.Length * perRow];
        for (int i = 0; i < surfaceMach.Length; i++)
            Array.Copy(full, Array.IndexOf(bodyMach, surfaceMach[i]) * perRow, rowsOut, i * perRow, perRow);
        return rowsOut;
    }

    /// <summary>The tables of one surface deflection: each body-axis set flown with the surface turned, before the rest values are taken off. Shared by the plan (dry, <paramref name="fine"/> null) and the sweep.</summary>
    private sealed class DeflectionTables
    {
        public double[] Tail, TailM, Nose, NoseM, Belly, BellyM, Sphere, SphereM, Band, BandM;
    }

    /// <summary>One deflection flown on every set the sweep has (the fine angle grids, the surfaces' Mach rows, the fins' coarser sphere): see SweepSurfaces. With <paramref name="deflected"/> false nothing is flown - a surface at rest changes nothing.</summary>
    private static DeflectionTables FlySurfaceDeflection(Sampler s, SweepSetup su, AeroSweepGrids g, double[] surfaceMach, BodySamples fine, int unused, bool deflected)
    {
        g ??= AeroSweepGrids.Fine;
        int nsm = surfaceMach.Length;
        var d = new DeflectionTables();
        int nt = g.Tail.Length;
        d.Tail = new double[nsm * nt * nt * 3];
        d.TailM = new double[d.Tail.Length];
        if (deflected)
            FlyFrame(s, su, g.Tail, g.Tail, BodyAeroFrame.TailFirst, surfaceMach, d.Tail, d.TailM);
        if (su.P.NoseFirst)
        {
            int nn = g.Nose.Length;
            d.Nose = new double[nsm * nn * nn * 3];
            d.NoseM = new double[d.Nose.Length];
            if (deflected)
                FlyFrame(s, su, g.Nose, g.Nose, BodyAeroFrame.NoseFirst, surfaceMach, d.Nose, d.NoseM);
        }
        if (su.BellySide >= 0)
        {
            d.Belly = new double[nsm * g.BellyAlpha.Length * g.BellyBeta.Length * 3];
            d.BellyM = new double[d.Belly.Length];
            d.Sphere = new double[nsm * FinSphereLambdaDeg.Length * FinSphereMuDeg.Length * 3];
            d.SphereM = new double[d.Sphere.Length];
            d.Band = new double[nsm * g.BandLambda.Length * g.BandMu.Length * 3];
            d.BandM = new double[d.Band.Length];
            if (deflected)
            {
                FlyFrame(s, su, g.BellyAlpha, g.BellyBeta, su.BellyFrame, surfaceMach, d.Belly, d.BellyM);
                FlySphere(s, su, FinSphereLambdaDeg, FinSphereMuDeg, su.SphereFrame, surfaceMach, d.Sphere, d.SphereM);
                FlySphere(s, su, g.BandLambda, g.BandMu, su.SphereFrame, surfaceMach, d.Band, d.BandM);
            }
        }
        return d;
    }

    /// <summary>
    /// THE CONTROL SURFACES (SurfaceTable): each turned alone to every deflection of its grid, and the fine pass's body-axis sets flown again on the surfaces' Mach rows (the fins' own coarser sphere for the whole sphere), less the body at rest. Turned back to rest whatever happens, so the next one is swept against the rest of the craft as built.
    /// </summary>
    private static SurfaceTable[] SweepSurfaces(Sampler s, SweepSetup su, BodySamples fine, double[] surfaceMach, Action<string> log)
    {
        Prepared p = su.P;
        AeroSweepGrids g = fine.Grids;
        double[] bodyMach = g.BodyMach;
        int nsm = surfaceMach.Length;
        var surfaceTables = new List<SurfaceTable>();
        Aerodynamics surfaceMesh = su.MomentLength > 0.0 ? su.Parts?.AwaitAerodynamics() : null;
        if (surfaceMesh == null)
            return [];
        // The body at rest on the surfaces' rows: sliced from the fine pass where it flew them, the fins' coarser sphere flown once at rest.
        int perTail = g.Tail.Length * g.Tail.Length * 3;
        double[] restTail = RowsOf(fine.Body, bodyMach, surfaceMach, perTail), restTailM = RowsOf(fine.BodyM, bodyMach, surfaceMach, perTail);
        double[] restNose = null, restNoseM = null, restBelly = null, restBellyM = null, restBand = null, restBandM = null, restSphere = null, restSphereM = null;
        if (fine.Nose != null)
        {
            int per = g.Nose.Length * g.Nose.Length * 3;
            restNose = RowsOf(fine.Nose, bodyMach, surfaceMach, per);
            restNoseM = RowsOf(fine.NoseM, bodyMach, surfaceMach, per);
        }
        if (su.BellySide >= 0)
        {
            int perBelly = g.BellyAlpha.Length * g.BellyBeta.Length * 3, perBand = g.BandLambda.Length * g.BandMu.Length * 3;
            restBelly = RowsOf(fine.Belly, bodyMach, surfaceMach, perBelly);
            restBellyM = RowsOf(fine.BellyM, bodyMach, surfaceMach, perBelly);
            restBand = RowsOf(fine.Band, bodyMach, surfaceMach, perBand);
            restBandM = RowsOf(fine.BandM, bodyMach, surfaceMach, perBand);
            restSphere = new double[nsm * FinSphereLambdaDeg.Length * FinSphereMuDeg.Length * 3];
            restSphereM = new double[restSphere.Length];
            FlySphere(s, su, FinSphereLambdaDeg, FinSphereMuDeg, su.SphereFrame, surfaceMach, restSphere, restSphereM);
        }
        static double[] Less(double[] turned, double[] rest)
        {
            var delta = new double[turned.Length];
            for (int k = 0; k < delta.Length; k++)
                delta[k] = turned[k] - rest[k];
            return delta;
        }

        int surfaceIndex = -1;
        foreach ((ControlSurface surface, Func<Aerodynamics, Action<double>> binder) in p.Surfaces)
        {
            surfaceIndex++;
            var surfaceClock = Stopwatch.StartNew();
            p.Progress?.SurfaceStarted(surface.Name);
            Action<double> pose = binder(surfaceMesh);
            if (pose == null)
            {
                log($"[AFC] Control surface '{surface.Name}' of '{su.Name}' is not in its aero mesh; not swept.");
                p.Progress?.SurfaceEnded(missing: true, deflections: SurfaceDeflections(surface.MinDeg, surface.MaxDeg).Count(x => x != 0.0));
                continue;
            }
            double[] grid = SurfaceDeflections(surface.MinDeg, surface.MaxDeg);
            int nd = grid.Length;
            var table = new SurfaceTable
            {
                Part = surface.Part, Name = surface.Name, MinDeg = surface.MinDeg, MaxDeg = surface.MaxDeg, DeflectionDeg = grid,
                Force = new BodyAeroTable[nd], Moment = new BodyAeroTable[nd],
                NoseForce = p.NoseFirst ? new BodyAeroTable[nd] : [], NoseMoment = p.NoseFirst ? new BodyAeroTable[nd] : [],
                BellyForce = su.BellySide >= 0 ? new BodyAeroTable[nd] : [], BellyMoment = su.BellySide >= 0 ? new BodyAeroTable[nd] : [],
                SphereForce = su.BellySide >= 0 ? new BodyAeroTable[nd] : [], SphereMoment = su.BellySide >= 0 ? new BodyAeroTable[nd] : [],
                BandForce = su.BellySide >= 0 ? new BodyAeroTable[nd] : [], BandMoment = su.BellySide >= 0 ? new BodyAeroTable[nd] : [],
                PartKey = surfaceIndex < p.SurfaceKeys.Count ? p.SurfaceKeys[surfaceIndex] : "",
            };
            try
            {
                for (int d = 0; d < nd; d++)
                {
                    bool deflected = grid[d] != 0.0;
                    if (deflected)
                    {
                        pose(grid[d]);
                        s.Invalidate();
                        s.NewGeometry();
                    }
                    DeflectionTables t = FlySurfaceDeflection(s, su, g, surfaceMach, fine, d, deflected);
                    // The change from the body's own: the grid flown with the surface turned, less the body at rest. Zero at rest.
                    double[] Delta(double[] turned, double[] rest) => deflected ? Less(turned, rest) : new double[turned.Length];
                    table.Force[d] = new BodyAeroTable(surfaceMach, g.Tail, g.Tail, Delta(t.Tail, restTail), BodyAeroFrame.TailFirst);
                    table.Moment[d] = new BodyAeroTable(surfaceMach, g.Tail, g.Tail, Delta(t.TailM, restTailM), BodyAeroFrame.TailFirst);
                    if (p.NoseFirst)
                    {
                        table.NoseForce[d] = new BodyAeroTable(surfaceMach, g.Nose, g.Nose, Delta(t.Nose, restNose), BodyAeroFrame.NoseFirst);
                        table.NoseMoment[d] = new BodyAeroTable(surfaceMach, g.Nose, g.Nose, Delta(t.NoseM, restNoseM), BodyAeroFrame.NoseFirst);
                    }
                    if (su.BellySide >= 0)
                    {
                        table.BellyForce[d] = new BodyAeroTable(surfaceMach, g.BellyAlpha, g.BellyBeta, Delta(t.Belly, restBelly), su.BellyFrame);
                        table.BellyMoment[d] = new BodyAeroTable(surfaceMach, g.BellyAlpha, g.BellyBeta, Delta(t.BellyM, restBellyM), su.BellyFrame);
                        table.SphereForce[d] = new BodyAeroTable(surfaceMach, FinSphereLambdaDeg, FinSphereMuDeg, Delta(t.Sphere, restSphere), su.SphereFrame, sphere: true);
                        table.SphereMoment[d] = new BodyAeroTable(surfaceMach, FinSphereLambdaDeg, FinSphereMuDeg, Delta(t.SphereM, restSphereM), su.SphereFrame, sphere: true);
                        table.BandForce[d] = new BodyAeroTable(surfaceMach, g.BandLambda, g.BandMu, Delta(t.Band, restBand), su.SphereFrame, sphere: true);
                        table.BandMoment[d] = new BodyAeroTable(surfaceMach, g.BandLambda, g.BandMu, Delta(t.BandM, restBandM), su.SphereFrame, sphere: true);
                    }
                }
            }
            finally
            {
                pose(0.0);
                s.Invalidate();
                s.NewGeometry();
            }
            table.SweepMillis = surfaceClock.Elapsed.TotalMilliseconds;
            surfaceTables.Add(table);
            p.Progress?.SurfaceEnded(missing: false, deflections: 0);
            log(FormattableString.Invariant($"[AFC] Control surface '{surface.Name}' of '{su.Name}': {grid.Length - 1} deflections from {grid[0]:0} to {grid[^1]:0} deg on {nsm} Mach rows, {table.SweepMillis:F0} ms; {SurfaceText(table, 0.4)}."));
        }
        return surfaceTables.ToArray();
    }
}
