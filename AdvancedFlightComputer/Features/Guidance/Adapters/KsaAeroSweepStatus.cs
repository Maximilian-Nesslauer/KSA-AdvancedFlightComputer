#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;
using AdvancedFlightComputer.Features.Ui.Logic;
using KSA;
using AdvancedFlightComputer.Features.AeroControl;

public static partial class KsaAeroSweep
{
    /// <summary>
    /// What one sweep on its own thread (<see cref="Job"/>) is doing, for TUNE &gt; DIAG &gt; AERO and the aero data band. Its thread writes it, the UI reads it.
    /// A sweep hands its coarse table over first, then the fine one, then sweeps its control surfaces (KsaAeroSweepPasses): a mode that starts on the coarse table flies it until the fine one is fitted, and without surfaces until the surface stage is DONE.
    ///
    /// THE ESTIMATE (2026-12-07). The work of each pass is counted before the sweep starts, by a dry run of its own loops (KsaAeroSweepPasses.PlanSweep): flow preparations and force calls. The sweep's sampler times every one (<see cref="Metered"/>). The time left is the work left at the pace measured (AeroSweepEta) - not, as before, the last sweep's whole body pass, whichever craft that was.
    /// </summary>
    public sealed class SweepProgress
    {
        /// <summary>Body is the coarse pass, Refine the fine one.</summary>
        public enum Stage { Mesh, Body, Refine, Surfaces, Done, Failed }

        /// <summary>The work of one sweep, pass by pass: flow preparations and force calls (KsaAeroSweepPasses.PlanSweep).</summary>
        public readonly record struct Plan(long CoarsePrepares, long CoarseCalls, long FinePrepares, long FineCalls, long SurfacePrepares, long SurfaceCalls);

        /// <summary>The craft's vehicle id, as the sweep's log lines name it.</summary>
        public string Craft = "";

        /// <summary>The tables swept: TAIL, NOSE, BELLY TRIM, BELLY +Z and the like, or BOOSTER and its name.</summary>
        public string Tables = "";

        public int SurfacesTotal;

        /// <summary>A cache hit or a saved sweep handed over (KsaAeroSweepCache), not a sweep: seconds, not minutes.</summary>
        public bool Cached;

        /// <summary>The live craft's mesh hash when the sweep was asked for (Prepared.OwnerHash); 0 for none known. The band counts the row only while the craft still has it.</summary>
        public ulong OwnerHash;

        /// <summary>A sweep of a configuration the craft has not got yet (KsaAeroSweepLookAhead): DIAG shows it, the band does not.</summary>
        public bool LookAhead;

        /// <summary>A craft's own sweep behind tables it already flies (Prepared.Backed): the band reads it as sweeping surfaces.</summary>
        public bool Backed;

        /// <summary>A booster's sweep, or a cached or look-ahead one handed to a booster reserve (TryStartBooster): filed under the stack's id, as its log lines name it, but none of the stack's own tables. DIAG shows it, the band does not.</summary>
        public bool Booster;

        /// <summary>For a cache row that follows a sweep still running (Job.Follow): that sweep's row, whose stage and time left this one mirrors.</summary>
        public SweepProgress Source;

        private int _surfacesDone;
        private long _surfaceStarted;
        private int _surfacesMissing;
        private int _stage;
        private string _surface = "";
        private string _error = "";
        private readonly long _started = Stopwatch.GetTimestamp();
        private long _bodyReady, _refined, _finished;

        // THE METER: written by the sweep's thread under the lock, read by the UI under it.
        private readonly object _meterGate = new();
        private Plan _plan;
        private bool _planned;
        private long _meterStart;
        private long _prepares, _calls, _prepareTicks, _callTicks;
        private long _stagePrepares, _stageCalls;
        private int _faces;
        private readonly AeroSweepEta.Reading[] _ring = new AeroSweepEta.Reading[16];
        private int _ringCount, _ringHead;
        private long _lastSnapshot;

        public Stage Now => (Stage)Volatile.Read(ref _stage);
        public int SurfacesDone => Volatile.Read(ref _surfacesDone);
        /// <summary>Surfaces the private mesh did not have (their pose binder found no panels): skipped, so the craft flies without them.</summary>
        public int SurfacesMissing => Volatile.Read(ref _surfacesMissing);
        /// <summary>The surface being swept now.</summary>
        public string Surface => Volatile.Read(ref _surface);
        public string Error => Volatile.Read(ref _error);
        /// <summary>Seconds since the sweep started, to its end once it has ended.</summary>
        public double ElapsedS => Seconds(_started, Volatile.Read(ref _finished) is long f && f != 0 ? f : Stopwatch.GetTimestamp());
        /// <summary>Seconds from the start to the first usable table (the coarse one), NaN before it.</summary>
        public double BodyS => Volatile.Read(ref _bodyReady) is long b && b != 0 ? Seconds(_started, b) : double.NaN;
        /// <summary>Seconds from the start to the fine table, NaN before it.</summary>
        public double RefinedS => Volatile.Read(ref _refined) is long r && r != 0 ? Seconds(_started, r) : double.NaN;
        /// <summary>Seconds since the sweep ended, NaN while it runs.</summary>
        public double AgoS => Volatile.Read(ref _finished) is long f && f != 0 ? Seconds(f, Stopwatch.GetTimestamp()) : double.NaN;
        public bool Running => Now is not (Stage.Done or Stage.Failed);

        private static double Seconds(long from, long to) => (to - from) / (double)Stopwatch.Frequency;

        // THE ESTIMATE'S PRIOR: seconds per flow preparation and per force call, from the last sweep that timed any, this game session, with its mesh's faces to scale them by (AeroSweepEta.PriorFrom).
        private static readonly object PriorGate = new();
        private static AeroSweepEta.Reading _priorReading;
        private static int _priorFaces;

        /// <summary>The work and pace so far: the plan, and a reading now and one from the start of the recent window. Under the lock.</summary>
        private (Plan Plan, bool Planned, AeroSweepEta.Reading Now, AeroSweepEta.Reading Window, long StagePrepares, long StageCalls, int Faces) Snapshot()
        {
            lock (_meterGate)
            {
                AeroSweepEta.Reading now = ReadingAt(Stopwatch.GetTimestamp());
                AeroSweepEta.Reading window = now;
                for (int k = 0; k < _ringCount; k++)
                {
                    AeroSweepEta.Reading r = _ring[(_ringHead - 1 - k + _ring.Length * 2) % _ring.Length];
                    if (now.ElapsedS - r.ElapsedS > AeroSweepEta.WindowS)
                        break;
                    window = r;
                }
                return (_plan, _planned, now, window, _prepares - _stagePrepares, _calls - _stageCalls, _faces);
            }
        }

        private AeroSweepEta.Reading ReadingAt(long now)
            => new(_meterStart != 0 ? Seconds(_meterStart, now) : 0.0, _prepares, _prepareTicks / (double)Stopwatch.Frequency, _calls, _callTicks / (double)Stopwatch.Frequency);

        private static AeroSweepEta.Prior PriorFor(int faces)
        {
            lock (PriorGate)
                return _priorReading.Calls > 0 ? AeroSweepEta.PriorFrom(_priorReading, _priorFaces, faces) : AeroSweepEta.Prior.None;
        }

        /// <summary>
        /// Seconds of work left until each milestone: the coarse table, the fine one, every table. From the plan of the passes left, less what the current one has done, at the pace measured (AeroSweepEta). NaN for each before the sweep is planned.
        /// </summary>
        public (double Coarse, double Refined, double All) Remaining()
        {
            if (!Running)
                return (0.0, 0.0, 0.0);
            if (Source != null && Source.Running)
                return Source.Remaining();
            if (Cached)
            {
                double s = Math.Max(2.0 - ElapsedS, 1.0);
                return (s, s, s);
            }
            (Plan plan, bool planned, AeroSweepEta.Reading now, AeroSweepEta.Reading window, long stageP, long stageC, int faces) = Snapshot();
            if (!planned)
                return (double.NaN, double.NaN, double.NaN);
            AeroSweepEta.Prior prior = PriorFor(faces);
            Stage stage = Now;
            long coarseP = 0, coarseC = 0, fineP = 0, fineC = 0, surfP = 0, surfC = 0;
            switch (stage)
            {
                case Stage.Mesh:
                    (coarseP, coarseC, fineP, fineC, surfP, surfC) = (plan.CoarsePrepares, plan.CoarseCalls, plan.FinePrepares, plan.FineCalls, plan.SurfacePrepares, plan.SurfaceCalls);
                    break;
                case Stage.Body:
                    (coarseP, coarseC) = (plan.CoarsePrepares - stageP, plan.CoarseCalls - stageC);
                    (fineP, fineC, surfP, surfC) = (plan.FinePrepares, plan.FineCalls, plan.SurfacePrepares, plan.SurfaceCalls);
                    break;
                case Stage.Refine:
                    (fineP, fineC) = (plan.FinePrepares - stageP, plan.FineCalls - stageC);
                    (surfP, surfC) = (plan.SurfacePrepares, plan.SurfaceCalls);
                    break;
                case Stage.Surfaces:
                    (surfP, surfC) = (plan.SurfacePrepares - stageP, plan.SurfaceCalls - stageC);
                    break;
            }
            // A pass that runs past its plan is not done until it says so: a tenth of a second of work stands for whatever is left.
            double coarse = Math.Max(AeroSweepEta.SecondsFor(Math.Max(coarseP, 0), Math.Max(coarseC, 0), now, window, prior), stage <= Stage.Body ? 0.1 : 0.0);
            double fine = Math.Max(AeroSweepEta.SecondsFor(Math.Max(fineP, 0), Math.Max(fineC, 0), now, window, prior), stage <= Stage.Refine ? 0.1 : 0.0);
            double surfaces = Math.Max(AeroSweepEta.SecondsFor(Math.Max(surfP, 0), Math.Max(surfC, 0), now, window, prior), plan.SurfaceCalls > 0 ? 0.1 : 0.0);
            return (coarse, coarse + fine, coarse + fine + surfaces);
        }

        /// <summary>Seconds until this sweep has every table, an estimate (<see cref="Remaining"/>); zero once it has ended.</summary>
        public double RemainingS => Remaining().All is double all && double.IsFinite(all) ? all : (Running ? 1.0 : 0.0);

        /// <summary>The stage a reader of the band sees: a following cache row's source's while that runs.</summary>
        public Stage Shown => Source != null && Source.Running ? Source.Now : Now;

        /// <summary>The work of the passes (KsaAeroSweepPasses.PlanSweep); planned again when the coarse pass has chosen the fine pass's rows. <paramref name="faces"/> scales the prior (the mesh's faces); -1 keeps it.</summary>
        internal void SetPlan(Plan plan, int faces)
        {
            lock (_meterGate)
            {
                _plan = plan;
                _planned = true;
                if (faces >= 0)
                    _faces = faces;
                if (_meterStart == 0)
                    _meterStart = Stopwatch.GetTimestamp();
            }
        }

        /// <summary>One flow preparation or force call, and the ticks it took. The sweep's thread.</summary>
        internal void Metered(bool prepare, long ticks)
        {
            lock (_meterGate)
            {
                if (prepare)
                {
                    _prepares++;
                    _prepareTicks += ticks;
                }
                else
                {
                    _calls++;
                    _callTicks += ticks;
                }
                long now = Stopwatch.GetTimestamp();
                if (_meterStart == 0)
                    _meterStart = now;
                if (now - _lastSnapshot > Stopwatch.Frequency / 2)
                {
                    _lastSnapshot = now;
                    _ring[_ringHead] = ReadingAt(now);
                    _ringHead = (_ringHead + 1) % _ring.Length;
                    _ringCount = Math.Min(_ringCount + 1, _ring.Length);
                }
            }
        }

        /// <summary>The calls made and the time inside them, for the sweep's log line.</summary>
        internal string MeterText()
        {
            lock (_meterGate)
            {
                double pS = _prepareTicks / (double)Stopwatch.Frequency, cS = _callTicks / (double)Stopwatch.Frequency;
                return FormattableString.Invariant(
                    $"{_prepares} flow preparations {pS * 1000.0:F0} ms ({(_prepares > 0 ? pS / _prepares * 1000.0 : 0.0):F2} ms each), {_calls} force calls {cS * 1000.0:F0} ms ({(_calls > 0 ? cS / _calls * 1e6 : 0.0):F0} us each), {_faces} faces");
            }
        }

        internal void Enter(Stage stage)
        {
            long now = Stopwatch.GetTimestamp();
            if (stage is Stage.Refine or Stage.Surfaces or Stage.Done)
                Interlocked.CompareExchange(ref _bodyReady, now, 0);
            if (stage is Stage.Surfaces or Stage.Done)
                Interlocked.CompareExchange(ref _refined, now, 0);
            if (stage is Stage.Done or Stage.Failed)
                Interlocked.CompareExchange(ref _finished, now, 0);
            lock (_meterGate)
            {
                _stagePrepares = _prepares;
                _stageCalls = _calls;
                // A sweep that timed its calls is the next one's prior.
                if (stage == Stage.Done && !Cached && _calls > 0)
                {
                    AeroSweepEta.Reading reading = ReadingAt(now);
                    lock (PriorGate)
                    {
                        _priorReading = reading;
                        _priorFaces = _faces;
                    }
                }
            }
            Volatile.Write(ref _stage, (int)stage);
        }

        internal void SurfaceStarted(string name)
        {
            Volatile.Write(ref _surface, name ?? "");
            Volatile.Write(ref _surfaceStarted, Stopwatch.GetTimestamp());
        }

        /// <summary>A surface done, or skipped: a skipped one's planned deflections (<paramref name="deflections"/>) come off the plan.</summary>
        internal void SurfaceEnded(bool missing, int deflections = 0)
        {
            if (missing)
            {
                Interlocked.Increment(ref _surfacesMissing);
                lock (_meterGate)
                {
                    if (_planned && deflections > 0 && SurfacesTotal > 0)
                    {
                        // The plan counted every surface's deflections alike (KsaAeroSweepPasses.PlanSweep): one share less per deflection skipped.
                        long perP = _plan.SurfacePrepares / Math.Max(TotalDeflections, 1), perC = _plan.SurfaceCalls / Math.Max(TotalDeflections, 1);
                        _plan = _plan with { SurfacePrepares = Math.Max(_plan.SurfacePrepares - perP * deflections, 0), SurfaceCalls = Math.Max(_plan.SurfaceCalls - perC * deflections, 0) };
                    }
                }
            }
            Interlocked.Increment(ref _surfacesDone);
        }

        /// <summary>The deflections every surface of the sweep has between them, for the plan's share of one.</summary>
        public int TotalDeflections;

        /// <summary>A cache hit's row: the surface tables it handed over, of those the sweep had; the rest found no part on the craft now.</summary>
        internal void Handed(int swept, int kept)
        {
            SurfacesTotal = swept;
            Volatile.Write(ref _surfacesMissing, Math.Max(swept - kept, 0));
            Volatile.Write(ref _surfacesDone, swept);
        }

        /// <summary>Why part of the sweep is missing, the sweep itself going on.</summary>
        internal void Note(string error) => Volatile.Write(ref _error, error ?? "");

        internal void Fail(string error)
        {
            Volatile.Write(ref _error, error ?? "");
            Enter(Stage.Failed);
        }
    }

    /// <summary>How many ended sweeps the status keeps, newest first, beside every one still running.</summary>
    private const int EndedSweepsKept = 6;

    private static readonly object SweepsGate = new();
    private static readonly List<SweepProgress> Sweeps = new();

    private static SweepProgress Track(Prepared p)
    {
        SweepProgress row = TrackCached(p.Name ?? "", TablesText(p), p.Surfaces.Count, cached: false, ownerHash: p.OwnerHash, lookAhead: p.LookAhead);
        row.Backed = p.Backed;
        row.Booster = p.BoosterName.Length > 0;
        int deflections = 0;
        foreach ((ControlSurface surface, _) in p.Surfaces)
            foreach (double d in SurfaceDeflections(surface.MinDeg, surface.MaxDeg))
                if (d != 0.0)
                    deflections++;
        row.TotalDeflections = deflections;
        return row;
    }

    /// <summary>A row of its own: a sweep, or a cache hit handing one over (KsaAeroSweepCache).</summary>
    private static SweepProgress TrackCached(string craft, string tables, int surfaces, bool cached = true, ulong ownerHash = 0, bool lookAhead = false, SweepProgress source = null)
    {
        var progress = new SweepProgress
        {
            Craft = craft,
            Tables = tables,
            SurfacesTotal = surfaces,
            Cached = cached,
            OwnerHash = ownerHash,
            LookAhead = lookAhead,
            Source = source,
        };
        lock (SweepsGate)
        {
            Sweeps.Add(progress);
            int ended = 0;
            for (int i = Sweeps.Count - 1; i >= 0; i--)
            {
                if (Sweeps[i].Running)
                    continue;
                if (++ended > EndedSweepsKept)
                    Sweeps.RemoveAt(i);
            }
        }
        return progress;
    }

    /// <summary>
    /// What the aero data band says for this craft (AeroDataBandWindow): the least ready of its sweeps that still describe it, and the seconds to that sweep's next milestone - the first usable table while there is none (GENERATING), the fine one while the craft flies the coarse one (REFINING), the control surfaces after (SURFACES), or a cached sweep being handed over (LOADING). A sweep counts only while the craft still has the geometry it was asked for (SweepProgress.OwnerHash): a stack's sweep that runs on after staging belongs to no craft flying now, and kept the band up over an upper stage that had its tables (2026-12-07, "time estimate appears even when tables are built"). Sweeps taken ahead of a staging never count, nor do a booster reserve's (SweepProgress.Booster): filed under the stack's id, they said GENERATING over a stack whose own tables were done. Main thread.
    /// </summary>
    public static (double Seconds, AeroSweepEta.Phase Phase) AeroDataStatus(Vehicle vehicle)
    {
        if (vehicle == null)
            return (0.0, AeroSweepEta.Phase.None);
        string craft = vehicle.Id;
        ulong live = LiveMeshHash(vehicle);
        var phase = AeroSweepEta.Phase.None;
        double seconds = 0.0;
        lock (SweepsGate)
        {
            foreach (SweepProgress p in Sweeps)
            {
                if (p.Craft != craft || !p.Running || p.LookAhead || p.Booster || (p.OwnerHash != 0 && live != 0 && p.OwnerHash != live))
                    continue;
                (double coarse, double refined, double all) = p.Remaining();
                SweepProgress.Stage stage = p.Shown;
                (AeroSweepEta.Phase rowPhase, double rowSeconds) = stage switch
                {
                    _ when p.Cached && (p.Source == null || !p.Source.Running) => (AeroSweepEta.Phase.Loading, all),
                    _ when p.Backed => (AeroSweepEta.Phase.Surfaces, all),
                    SweepProgress.Stage.Mesh or SweepProgress.Stage.Body => (AeroSweepEta.Phase.Generating, coarse),
                    SweepProgress.Stage.Refine => (AeroSweepEta.Phase.Refining, refined),
                    _ => (AeroSweepEta.Phase.Surfaces, all),
                };
                if (!double.IsFinite(rowSeconds))
                    rowSeconds = double.NaN;
                // The least ready row speaks (the phases are ordered so), with the longest wait among the rows in its phase; an unplanned row's NaN reads as "estimating".
                if (rowPhase > phase)
                    (phase, seconds) = (rowPhase, rowSeconds);
                else if (rowPhase == phase && !double.IsNaN(seconds))
                    seconds = double.IsNaN(rowSeconds) ? double.NaN : Math.Max(seconds, rowSeconds);
            }
        }
        return (seconds, phase);
    }

    /// <summary>The sweeps of a craft (its whole-craft and booster sweeps), newest first: every one still running and the last few ended. Main thread.</summary>
    public static List<SweepProgress> SweepsOf(string craft, List<SweepProgress> into)
    {
        into.Clear();
        lock (SweepsGate)
        {
            for (int i = Sweeps.Count - 1; i >= 0; i--)
                if (Sweeps[i].Craft == craft)
                    into.Add(Sweeps[i]);
        }
        return into;
    }

    private static string TablesText(Prepared p)
    {
        string ahead = p.LookAhead ? "AHEAD " : "";
        if (p.BoosterName.Length > 0)
            return ahead + "BOOSTER " + p.BoosterName;
        string text = ahead + "TAIL";
        if (p.NoseFirst)
            text += " + NOSE";
        if (p.BellyFirst)
            text += " + BELLY TRIM";
        if (p.BellySide >= 0 && p.BellySide < BellyAxes.Length)
        {
            Brutal.Numerics.double3 a = BellyAxes[p.BellySide];
            text += " + BELLY " + (a.Y + a.Z > 0 ? "+" : "-") + (a.Y != 0 ? "Y" : "Z");
        }
        return text;
    }
}
