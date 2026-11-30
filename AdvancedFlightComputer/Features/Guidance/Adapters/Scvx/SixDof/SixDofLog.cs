#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// Flight telemetry for the 6-DOF guidance, written to CSV so a run can be read back afterwards instead of described from memory.
///  Three files per run, because they answer different questions:
///  -cycle.csv   one row per guidance step: state, solve outcome, defect, thrust demand vs capability, feasibility. The time series.
///   -plan.csv    periodic snapshots of the WHOLE planned trajectory. This is the one that settles "does the vehicle loop, or does the PLAN loop" - a question the cycle rows genuinely cannot answer, since they only ever record where the vehicle got to.
///   -events.log  engagement, node-gate steps, handover, touchdown, and every refused re-solve with its reason.
///  DESIGN CONSTRAINTS, both learned the hard way:
///  NOTHING HERE MAY THROW. This is called from the sim step and the ImGui draw, and an exception escaping either one unwinds past ImGui's End() and corrupts the frame - the game then reports "missing End" and names the wrong function entirely. Every public entry point swallows its own errors; a broken log must never break a flight.
///  NOTHING HERE MAY STALL. Rows accumulate in memory and are flushed on an interval, so the sim thread does not wait on the disk at 10 Hz.
/// </summary>
internal static class SixDofLog
{
    private const int FlushEveryRows = 60;
    private const int MaxFailedFlushes = 3;
    private static int _failedFlushes;

    private static readonly StringBuilder _cycle = new();
    private static readonly StringBuilder _plan = new();
    private static readonly StringBuilder _events = new();
    private static string _cyclePath = "", _planPath = "", _eventsPath = "";
    private static int _pendingRows;
    private static int _cycleIndex;
    private static double _lastPlanSnapshot = double.NegativeInfinity;

    /// <summary>A DIAGNOSTIC: AFC_X_DEFECT_LOG=1 adds every interval's nonlinear defect, every channel, and the whole-plan defect to plan.csv, and snapshots plans every 0.25 s.</summary>
    internal static readonly bool DefectLog = System.Environment.GetEnvironmentVariable("AFC_X_DEFECT_LOG") == "1";

    internal static bool Enabled { get; private set; }
    internal static string Directory { get; private set; } = "";
    internal static string RunName { get; private set; } = "";
    internal static int RowsWritten { get; private set; }

    /// <summary>Snapshot the full plan at most this often, in seconds of sim time.</summary>
    internal static double PlanSnapshotInterval = DefectLog ? 0.25 : 1.0;

    /// <summary>
    /// The vehicle this log belongs to. One log, one craft: guidance is per-vehicle now, so a second craft engaging must not silently take the file over and a first craft disengaging must not stop the log of one still flying.
    /// </summary>
    internal static object Owner { get; private set; }

    /// <summary>
    /// Begin a run for this vehicle. Refuses if another craft's run is already open - see Owner. Returns true if this call owns the log afterwards.
    ///  A refusal is not an error and is not worth surfacing: it means a booster is already being recorded and the upper stage will simply not be. Interleaving two craft in one CSV would make every column ambiguous, and the log's whole value has been that a row means one thing.
    /// </summary>
    internal static bool Start(object owner, string vehicleName, string bodyName)
    {
        if (Enabled && Owner != null && !ReferenceEquals(Owner, owner))
        {
            // Unless the craft holding it has written nothing for a while: one destroyed or unloaded mid-run never steps again to stop its own log, and held it from every later landing (as EntryLog did on 2026-11-18).
            if (Environment.TickCount64 - _lastWriteTick < StaleOwnerMs)
                return false;
            Stop(Owner);
        }
        _lastWriteTick = Environment.TickCount64;

        try
        {
            Stop();
            Owner = owner;

            // A NEW run starts clean. LastError was only ever assigned, never cleared, so one transient failure - a locked file, a missing folder on a previous run - was reported as "log error" for the rest of the session even once logging was working perfectly.
            LastError = "";

            Directory = Path.Combine(KSA.Constants.DocumentsFolderPath, "navbox-logs");
            System.IO.Directory.CreateDirectory(Directory);

            // A run switched off and on again within one second would reuse the name and append to the old files, so a clash gets a suffix.
            string runTime = DateTime.Now.ToString("yyyyMMdd-HHmmss", CultureInfo.InvariantCulture);
            RunName = runTime;
            int suffix = 1;
            while (File.Exists(Path.Combine(Directory, RunName + "-cycle.csv"))
                || File.Exists(Path.Combine(Directory, RunName + "-plan.csv"))
                || File.Exists(Path.Combine(Directory, RunName + "-events.log")))
                RunName = runTime + "-" + suffix++;
            _cyclePath = Path.Combine(Directory, RunName + "-cycle.csv");
            _planPath = Path.Combine(Directory, RunName + "-plan.csv");
            _eventsPath = Path.Combine(Directory, RunName + "-events.log");

            _cycle.Clear();
            _plan.Clear();
            _events.Clear();
            _cycleIndex = 0;
            _pendingRows = 0;
            _failedFlushes = 0;
            RowsWritten = 0;
            _lastPlanSnapshot = double.NegativeInfinity;

            // Header names match the field order in Cycle() exactly; keeping them in one place would be neater but this is read by eye as often as by tool.
            _cycle.AppendLine(string.Join(",",
                "cycle", "t", "alt", "rx", "ry", "rz", "vx", "vy", "vz", "speed",
                "qw", "qx", "qy", "qz", "tiltDeg", "wx", "wy", "wz", "mass",
                "solved", "status", "scvxIters", "accepted", "solveMs", "admm",
                "defectM", "defectLimitM", "defectChan", "defectGroup", "defectRaw", "defectNode",
                "gatedRatio", "gatedRaw", "gatedTol", "gatedDefectChan", "gatedDefectNode",
                "commitIntervals", "qFlips",
                "anchorM", "driftM", "driftLimitM", "seedShift",
                "trStart", "trEnd", "trMin", "fellBack", "escalations",
                "nodes", "sigma", "planElapsed",
                "thrustDemandN", "capabilityN", "throttle", "saturated",
                "tauX", "tauY", "tauZ", "allocX", "allocY", "allocZ", "allocSat",
                "twr", "twrMin", "ambientPa", "altToGo", "descentRate", "stopDistM",
                "glideViolM", "biasX", "biasY", "biasZ", "trackPosM", "trackVelMs", "trackThrustN", "vcVelMs",
                "allocRoll", "gimCmdY", "gimCmdZ", "gimAngY", "gimAngZ", "gimRateY", "gimRateZ", "gimMaxDeg", "gimSlewPerS", "gimThrustN", "gimCount",
                "rcsX", "rcsY", "rcsZ", "rcsGivenX", "rcsGivenY", "rcsGivenZ", "rcsShortNm", "rcsForceN", "rcsFlowKgS", "rcsFiring", "rcsReached",
                "attErrDeg", "rateErrDegS", "fbWantX", "fbWantY", "fbWantZ", "fbGimX", "fbGimY", "fbGimZ", "fbRcsX", "fbRcsY", "fbRcsZ", "fbShortNm",
                "toContact", "legsM", "cutShortM", "cutAction", "latencyS", "leadS",
                "error"));

            _plan.AppendLine("cycle,t,node,x,y,z,vx,vy,vz,thrustN,tiltDeg,qw,qx,qy,qz,wx,wy,wz,mass,tdx,tdy,tauRoll,solveTime,sigma,rcsX,rcsY,rcsZ,coast,coastIntervals,kind"
                + (DefectLog ? ",d_rx,d_ry,d_rz,d_vx,d_vy,d_vz,d_qw,d_qx,d_qy,d_qz,d_wx,d_wy,d_wz,d_m,wholeDefect" : ""));

            _events.AppendLine($"# navbox 6-DOF run {RunName}");
            _events.AppendLine($"# vehicle: {vehicleName}   body: {bodyName}");
            _events.AppendLine("# t(s)  event");

            Enabled = true;
            Event(Owner, 0.0, "logging started");
        }
        catch (Exception e)
        {
            Enabled = false;
            Owner = null;
            LastError = e.Message;
        }
        return Enabled;
    }

    internal static string LastError { get; private set; } = "";

    // A request from another owner must leave the current log running.
    internal static string Stop(object owner)
    {
        if (Owner != null && !ReferenceEquals(Owner, owner))
            return "";
        Owner = null;
        return Stop();
    }

    internal static string Stop()
    {
        if (!Enabled)
            return "";

        string error;
        try
        {
            error = Flush();
        }
        catch (Exception e)
        {
            LastError = e.Message;
            error = e.Message;
        }
        Enabled = false;
        return error;
    }

    /// <summary>
    /// May this caller write? The sink is single-owner by design, but only Start and Stop ever checked - so a second craft refused ownership went on appending to the same three buffers anyway, interleaving two vehicles' rows in one CSV and racing a StringBuilder between their guidance threads. Every write checks now.
    /// </summary>
    private static bool Writable(object owner)
    {
        if (!Enabled || !ReferenceEquals(Owner, owner))
            return false;
        _lastWriteTick = Environment.TickCount64;
        return true;
    }

    private static long _lastWriteTick;

    /// <summary>Wall-clock time without a write after which another craft may take the log, ms.</summary>
    private const long StaleOwnerMs = 5000;

    internal static void Event(object owner, double t, string message)
    {
        if (!Writable(owner))
            return;
        try
        {
            // Invariant, like every other number here. Interpolation defaults to the CURRENT culture, which writes "13,00" on a comma-decimal machine - the smoke test caught exactly that, and a timestamp that reads as two fields is worse than useless when correlating against the CSV.
            _events.AppendLine(
                string.Format(CultureInfo.InvariantCulture, "{0,10:F2}  {1}", t, message));
        }
        catch (Exception e)
        {
            LastError = e.Message;
        }
    }

    /// <summary>
    /// One guidance cycle. Values are passed in rather than pulled from statics so this stays a pure sink - nothing here reaches back into guidance state, so it cannot perturb what it is measuring.
    /// </summary>
    internal static void Cycle(object owner, in CycleRow r)
    {
        if (!Writable(owner))
            return;
        try
        {
            var sb = _cycle;
            sb.Append(_cycleIndex++).Append(',');
            F(sb, r.T); F(sb, r.Alt);
            F(sb, r.Rx); F(sb, r.Ry); F(sb, r.Rz);
            F(sb, r.Vx); F(sb, r.Vy); F(sb, r.Vz);
            F(sb, Math.Sqrt(r.Vx * r.Vx + r.Vy * r.Vy + r.Vz * r.Vz));
            F(sb, r.Qw); F(sb, r.Qx); F(sb, r.Qy); F(sb, r.Qz);
            F(sb, r.TiltDeg);
            F(sb, r.Wx); F(sb, r.Wy); F(sb, r.Wz);
            F(sb, r.Mass);
            sb.Append(r.Solved ? 1 : 0).Append(',');
            sb.Append(Csv(r.Status)).Append(',');
            sb.Append(r.ScvxIters).Append(',').Append(r.Accepted).Append(',');
            F(sb, r.SolveMs); sb.Append(r.Admm).Append(',');
            F(sb, r.DefectM); F(sb, r.DefectLimitM);
            sb.Append(Csv(r.DefectChan)).Append(',').Append(Csv(r.DefectGroup)).Append(',');
            F(sb, r.DefectRaw); sb.Append(r.DefectNode).Append(',');
            F(sb, r.GatedRatio); F(sb, r.GatedRaw); F(sb, r.GatedTolerance);
            sb.Append(Csv(r.GatedDefectChan)).Append(',').Append(r.GatedDefectNode).Append(',');
            sb.Append(r.CommitIntervals).Append(',');
            sb.Append(r.QFlips).Append(','); F(sb, r.AnchorM);
            F(sb, r.DriftM); F(sb, r.DriftLimitM); sb.Append(r.SeedShift).Append(',');
            F(sb, r.TrStart); F(sb, r.TrEnd); F(sb, r.TrMin);
            sb.Append(r.FellBack ? 1 : 0).Append(',').Append(r.Escalations).Append(',');
            sb.Append(r.Nodes).Append(',');
            F(sb, r.Sigma); F(sb, r.PlanElapsed);
            F(sb, r.ThrustDemandN); F(sb, r.CapabilityN); F(sb, r.Throttle);
            sb.Append(r.Saturated ? 1 : 0).Append(',');
            F(sb, r.TauX); F(sb, r.TauY); F(sb, r.TauZ);
            F(sb, r.AllocX); F(sb, r.AllocY); F(sb, r.AllocZ); F(sb, r.AllocSat);
            F(sb, r.Twr); F(sb, r.TwrMin); F(sb, r.AmbientPa);
            F(sb, r.AltToGo); F(sb, r.DescentRate); F(sb, r.StopDistM);
            F(sb, r.GlideViolM);
            F(sb, r.BiasX); F(sb, r.BiasY); F(sb, r.BiasZ);
            F(sb, r.TrackPosM); F(sb, r.TrackVelMs); F(sb, r.TrackThrustN);
            F(sb, r.VcVelMs);
            F(sb, r.AllocRoll);
            F(sb, r.GimCmdY); F(sb, r.GimCmdZ); F(sb, r.GimAngY); F(sb, r.GimAngZ); F(sb, r.GimRateY); F(sb, r.GimRateZ);
            F(sb, r.GimMaxDeg); F(sb, r.GimSlewPerS); F(sb, r.GimThrustN); sb.Append(r.GimCount).Append(',');
            F(sb, r.RcsX); F(sb, r.RcsY); F(sb, r.RcsZ);
            F(sb, r.RcsGivenX); F(sb, r.RcsGivenY); F(sb, r.RcsGivenZ);
            F(sb, r.RcsShortNm); F(sb, r.RcsForceN); F(sb, r.RcsFlowKgS); sb.Append(r.RcsFiring).Append(',').Append(r.RcsReached).Append(',');
            F(sb, r.AttErrDeg); F(sb, r.RateErrDegS);
            F(sb, r.FbWantX); F(sb, r.FbWantY); F(sb, r.FbWantZ);
            F(sb, r.FbGimX); F(sb, r.FbGimY); F(sb, r.FbGimZ);
            F(sb, r.FbRcsX); F(sb, r.FbRcsY); F(sb, r.FbRcsZ); F(sb, r.FbShortNm);
            sb.Append(r.ToContact ? 1 : 0).Append(',');
            F(sb, r.LegsM); F(sb, r.CutShortM);
            sb.Append(Csv(r.CutAction)).Append(',');
            F(sb, r.LatencyS); F(sb, r.LeadS);
            sb.Append(Csv(r.Error));
            sb.AppendLine();

            if (++_pendingRows >= FlushEveryRows)
                Flush();
        }
        catch (Exception e)
        {
            LastError = e.Message;
        }
    }

    /// <summary>
    /// Snapshot the whole planned trajectory, rate-limited. THE point of this file:
    /// a cycle row can only say where the vehicle went, so on its own it can never distinguish "the plan is a loop and the vehicle followed it" from "the plan was straight and the vehicle diverged". Those have opposite causes.
    /// </summary>
    /// <param name="kind">What the rows are: "published" (a plan flown or ready to be), "seed" (a cold solve's starting reference), or "iterate" (a cold solve's reference after an iteration). Anything but a published plan is written whatever the rate limit.</param>
    internal static void PlanSnapshot(object owner, double t, Ksa6DofPlan plan, string kind = "published")
    {
        if (!Writable(owner) || plan == null || plan.X.Length < plan.Nodes * 14
            || plan.U.Length < plan.Nodes * 4)
            return;
        bool published = kind == "published";
        if (published && t - _lastPlanSnapshot < PlanSnapshotInterval)
            return;
        try
        {
            if (published)
                _lastPlanSnapshot = t;
            for (int k = 0; k < plan.Nodes; k++)
            {
                int i = k * 14;
                int u = k * plan.NU;
                double qx = plan.X[i + 7], qy = plan.X[i + 8];
                double r22 = 1.0 - 2.0 * (qx * qx + qy * qy);
                double tilt = Math.Acos(Math.Clamp(r22, -1.0, 1.0)) * 180.0 / Math.PI;

                var sb = _plan;
                sb.Append(_cycleIndex).Append(',');
                F(sb, t);
                sb.Append(k).Append(',');
                F(sb, plan.X[i + 0]); F(sb, plan.X[i + 1]); F(sb, plan.X[i + 2]);
                F(sb, plan.X[i + 3]); F(sb, plan.X[i + 4]); F(sb, plan.X[i + 5]);
                F(sb, plan.U[u + 2]);
                F(sb, tilt);
                F(sb, plan.X[i + 6]); F(sb, plan.X[i + 7]);
                F(sb, plan.X[i + 8]); F(sb, plan.X[i + 9]);
                F(sb, plan.X[i + 10]); F(sb, plan.X[i + 11]); F(sb, plan.X[i + 12]);
                F(sb, plan.X[i + 13]);
                F(sb, plan.U[u + 0]); F(sb, plan.U[u + 1]); F(sb, plan.U[u + 3]);
                F(sb, plan.SolveTime); F(sb, plan.Sigma);
                // The plan's RCS torque, model body axes, N m.
                int r = u + Dynamics6Dof.IRCS;
                F(sb, plan.U[r]); F(sb, plan.U[r + 1]); F(sb, plan.U[r + 2]);
                F(sb, plan.Coast);
                sb.Append(plan.CoastIntervals).Append(',').Append(kind);
                if (DefectLog)
                {
                    for (int ch = 0; ch < 14; ch++)
                    {
                        sb.Append(',');
                        double d = plan.IntervalDefects != null && k < plan.Nodes - 1 ? plan.IntervalDefects[k * 14 + ch] : 0.0;
                        sb.Append(d.ToString("R", System.Globalization.CultureInfo.InvariantCulture));
                    }
                    sb.Append(',').Append(plan.WholeDefect.ToString("R", System.Globalization.CultureInfo.InvariantCulture));
                }
                sb.AppendLine();
            }
        }
        catch (Exception e)
        {
            LastError = e.Message;
        }
    }

    /// <summary>
    /// Write what is buffered and report this write. LastError keeps the last error of the run for the console, so it cannot say whether this write succeeded, because a repeated failure carries the same text.
    /// </summary>
    internal static string Flush()
    {
        if (!Enabled && _cycle.Length == 0)
            return "";
        try
        {
            if (_cycle.Length > 0) { File.AppendAllText(_cyclePath, _cycle.ToString()); RowsWritten += _pendingRows; _cycle.Clear(); }
            if (_plan.Length > 0) { File.AppendAllText(_planPath, _plan.ToString()); _plan.Clear(); }
            if (_events.Length > 0) { File.AppendAllText(_eventsPath, _events.ToString()); _events.Clear(); }
            _pendingRows = 0;
            _failedFlushes = 0;
        }
        catch (Exception e)
        {
            // What a failed write could not store is dropped. Kept, it would make every later row call this again with a larger buffer, on the sim thread. A run whose writes keep failing stops logging.
            _cycle.Clear();
            _plan.Clear();
            _events.Clear();
            _pendingRows = 0;
            LastError = e.Message;
            if (++_failedFlushes >= MaxFailedFlushes)
                Enabled = false;
            return e.Message;
        }
        return "";
    }

    // Invariant culture throughout: a machine with a comma decimal separator would otherwise write "1,234" into a comma-separated file and silently shift every column right of it.
    // Round-trip format, so a logged state can be fed back into the solver offline bit for bit.
    private static void F(StringBuilder sb, double v, bool last = false)
    {
        sb.Append(double.IsFinite(v) ? v.ToString("R", CultureInfo.InvariantCulture) : "");
        if (!last) sb.Append(',');
    }

    private static string Csv(string s)
    {
        if (string.IsNullOrEmpty(s)) return "";
        // Errors are free text and routinely contain commas.
        return "\"" + s.Replace("\"", "\"\"") + "\"";
    }

    internal struct CycleRow
    {
        public double T, Alt;
        public double Rx, Ry, Rz, Vx, Vy, Vz;
        public double Qw, Qx, Qy, Qz, TiltDeg, Wx, Wy, Wz, Mass;
        public bool Solved;
        public string Status;
        public int ScvxIters, Accepted, Admm, Escalations, Nodes;
        public double SolveMs, DefectM, DefectLimitM, AnchorM, Sigma, PlanElapsed;
        // WHERE the defect is, not just how big. DefectM is a max over all fourteen state channels scaled by the POSITION scale, so it is only a distance when the worst channel is a position - see Ksa6DofGuidance.LastDefectChannel.
        public string DefectChan, DefectGroup;
        public double DefectRaw;
        public int DefectNode;
        // The HORIZON-WEIGHTED figure the gate actually tested, and where it was worst.
        // DefectM above stays the honest full-horizon max, so the two together say both "how bad is this plan anywhere" and "how bad is it where we are about to fly".
        // CommitIntervals is how many intervals were judged at full strength this cycle; it moves with dt, so it is recorded rather than inferred.
        // See Scvx6DofSolver.WeightedDefect.
        // GatedRatio is DIMENSIONLESS - the worst channel as a multiple of its own tolerance, after horizon weighting - so 1.0 is the gate.
        // GatedRaw and GatedTolerance are that channel's numbers in its own units, so the row can be read without knowing the tolerance table.
        // DefectM above stays the legacy metre-scaled full-horizon max.
        public double GatedRatio, GatedRaw, GatedTolerance;
        public string GatedDefectChan;
        public int GatedDefectNode, CommitIntervals;
        // Nodes re-expressed onto the vehicle's quaternion branch this cycle. Normally zero; non-zero means the double cover was about to inject a defect that has no physical meaning. See Ksa6DofGuidance.AlignQuaternionBranch.
        public int QFlips;
        // TRUST REGION, start and end of the cycle, with its floor alongside.
        //  trEnd sitting at trMin means the region has collapsed and the plan may no longer be able to re-anchor within one interval of travel.
        //  trStart is what the cycle was reseeded from - normally the warm constant, TrustRegionMax after a wide-trust-region retry or a restart.
        // HOW FAR THE VEHICLE IS FROM ITS PLAN, and how far it is allowed to be.
        //  anchorM above cannot answer this: it measures ReferenceX[0] - x0 against an equality the subproblem enforces and a seed that is overwritten with x0, so it reads 0.000 by construction on exactly the cycles that are going wrong.
        // DriftM is Ksa6DofGuidance.MeasureDrift - the published plan's prediction for now, against where the vehicle actually is - and DriftLimitM is the threshold the cold-restart branch compares it to.
        //  SeedShift is the whole nodes the warm seed was shifted forward by. The two together separate "the vehicle left its plan" from "the seed was re-timed", which the logs so far could only distinguish by inference.
        public double DriftM, DriftLimitM;
        public int SeedShift;
        public double TrStart, TrEnd, TrMin;
        public bool FellBack;
        public double ThrustDemandN, CapabilityN, Throttle;
        public bool Saturated;
        public double TauX, TauY, TauZ, AllocX, AllocY, AllocZ, AllocSat;
        public double Twr, TwrMin, AmbientPa, AltToGo, DescentRate, StopDistM, GlideViolM;
        public double BiasX, BiasY, BiasZ;
        public double TrackPosM, TrackVelMs, TrackThrustN;
        // The scale velocity's virtual control was priced on for the last solve, m/s (Ksa6DofGuidance.PricingVelocityMs).
        public double VcVelMs;

        /// <summary>The share of the roll demand the allocation fitted (TvcAllocationResult.WeakAxisScale), and the highest-thrust gimbal's command, angle and rate in fractions of its range (KsaGimbalControl.GimbalTrace): gimCmd is what it was told, gimAng where it was, gimRate how fast it moved, per second.</summary>
        public double AllocRoll, GimCmdY, GimCmdZ, GimAngY, GimAngZ, GimRateY, GimRateZ, GimMaxDeg, GimSlewPerS, GimThrustN;
        public int GimCount;

        /// <summary>The plan's RCS torque, N m, model body axes; what the allocator's duties give of it; the part out of reach; the side force those duties bring, N; their propellant, kg/s; how many thrusters fire (KsaRcsTorqueControl.Report), and how many the worker's last pass reached (0 with a command standing: the pulses land nowhere).</summary>
        public double RcsX, RcsY, RcsZ, RcsGivenX, RcsGivenY, RcsGivenZ, RcsShortNm, RcsForceN, RcsFlowKgS;
        public int RcsFiring, RcsReached;

        /// <summary>The attitude feedback (AttitudeFeedback6Dof): attitude and rate error against the plan, deg and deg/s; the torque the law wanted, what the gimbals and the RCS took of it, and what did not fit, N m, model body axes. The tau and rcs columns include what was taken.</summary>
        public double AttErrDeg, RateErrDegS, FbWantX, FbWantY, FbWantZ, FbGimX, FbGimY, FbGimZ, FbRcsX, FbRcsY, FbRcsZ, FbShortNm;

        /// <summary>Flying to contact after the plan (1) or on it (0); the legs' height above the ground under the craft, m; and the cut supervisor's shortfall, m, and last action (#335).</summary>
        public bool ToContact;
        public double LegsM, CutShortM;
        public string CutAction;
        /// <summary>The last warm re-solve's measured latency, dispatch to first flown, s, and the lead the next one was posed ahead by, s (SixDof.SolveLeadS).</summary>
        public double LatencyS, LeadS;
        public string Error;
    }
}
