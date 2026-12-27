#nullable disable

using System;
using System.Threading;
using AdvancedFlightComputer.Guidance.Scvx.OrbitalEntry;
using Brutal.Numerics;
using KSA;

namespace AdvancedFlightComputer.Features.Guidance;

/// <summary>
/// The part of orbital entry above orbital speed (<see cref="FastEntry"/>), and AEROPASS, a pass through the air that comes out on an orbit. Both fly inside orbital entry: its sweep, trim, measured air and attitude, with the bank from here.
///
/// An entry takes this path by itself when it arrives faster than an orbit. Below orbital speed <see cref="EntryPlanner"/> starts to solve, and this holds a shallow glide until it has a plan.
/// </summary>
public static partial class GuidanceWindow
{
    /// <summary>The bank of the fast part flies the craft.</summary>
    internal static bool FastEntryFlying => OrbitalEntryLive && _s.OrbitalEntry.Fast != null;

    /// <summary>Sets AEROPASS for the pass that the planner has next.</summary>
    internal static void SetAeroPass(Vehicle vehicle, double apoapsisKm)
    {
        VehicleAutopilotState s = VehicleAutopilotState.For(vehicle);
        s.AeroPass = true;
        s.AeroPassApKm = Math.Round(apoapsisKm);
    }

    private static FastEntry.State FastState(IParentBody parent, double3 r, double3 v)
    {
        double3 w = parent.GetAngularVelocityCci();
        return new FastEntry.State(r.X, r.Y, r.Z, v.X, v.Y, v.Z, w.X, w.Y, w.Z);
    }

    /// <summary>One step above orbital speed: takes the craft over, solves on the worker, and passes it on. False when the entry planner and its tracker have the craft.</summary>
    /// <param name="wantsPlan">The craft is slow enough for <see cref="EntryPlanner"/>, which may solve.</param>
    private static bool StepFastEntry(Vehicle vehicle, IParentBody parent, OrbitalEntryState st, EntryConfig cfg, EntryModel nominal, double3 r, double3 vCci, double e, double rangeRad, double now, out bool wantsPlan)
    {
        wantsPlan = true;
        if (st.Phase != OrbitalEntryPhase.Entry)
        {
            st.Fast = null;
            return false;
        }
        var state = FastState(parent, r, vCci);
        EntryModel model = nominal.WithScales(st.DensityScale, st.LiftToDragScale);
        double ratio = FastEntry.SpeedRatio(model, state);
        bool pass = st.PassApoapsisM > 0.0;
        if (st.Fast == null)
        {
            if (st.FastDone || (!pass && ratio < FastEntry.TakeRatio))
                return false;
            st.Fast = new FastEntry(st.Tracker.BankDeg);
            st.Plan = null;
            GuidanceLog.Info(vehicle, FormattableString.Invariant($"Orbital entry: {(pass ? "AEROPASS" : "FAST ENTRY")}, {state.Speed:F0} m/s, {Math.Sqrt(ratio):F2} of orbital speed at the top of the air."));
        }
        FastEntry fast = st.Fast;
        if (pass && fast.Left)
        {
            double ap = FastEntry.Apoapsis(model.Mu, state) - model.BodyRadius;
            StopOrbitalEntry(vehicle, double.IsFinite(ap)
                ? FormattableString.Invariant($"AEROPASS DONE. AP {ap / 1000:F0} KM, {(st.PassApoapsisM - model.BodyRadius) / 1000:F0} ASKED. RAISE THE PERIAPSIS AT APOAPSIS.")
                : "AEROPASS DONE. NOT CAPTURED.");
            // The next entry lands again, unless it is asked for another pass.
            _s.AeroPass = false;
            wantsPlan = false;
            return true;
        }
        if (!pass && !st.FastBelow && fast.PulledOut && ratio < FastEntry.LeaveRatio)
        {
            st.FastBelow = true;
            st.FastPending = null;
            st.FastCommand = FastEntry.Waiting;
            st.FastShiftRad = FastEntry.AimShift(model, cfg, e, rangeRad);
            st.NextSolveAt = now;
            GuidanceLog.Info(vehicle, FormattableString.Invariant(
                $"Orbital entry: below orbital speed at {(state.R - model.BodyRadius) / 1000:F0} km, {rangeRad * model.BodyRadius / 1000:F0} km to go. The entry planner solves.{(st.FastShiftRad != 0.0 ? FormattableString.Invariant($" The site is out of reach by about {Math.Abs(st.FastShiftRad) * model.BodyRadius / 1000:F0} km.") : "")}"));
        }
        if (st.FastBelow)
        {
            if (st.Plan is not { Converged: true } && ratio > FastEntry.LastRatio)
                return true;
            st.Tracker.Take(fast.BankDeg, fast.Side);
            st.Fast = null;
            st.FastDone = true;
            GuidanceLog.Info(vehicle, FormattableString.Invariant($"Orbital entry: the plan takes the craft at bank {fast.BankDeg:F0} deg{(st.Plan is { Converged: true } ? "" : ", not converged")}."));
            return false;
        }
        wantsPlan = false;
        if (Interlocked.Exchange(ref st.FastPending, null) is { } found)
        {
            if (st.FastCommand == null || st.FastCommand.Ok != found.Ok || st.FastCommand.End != found.End)
                GuidanceLog.Info(vehicle, FormattableString.Invariant(
                    $"Fast entry: {found.End}, bank {found.EntryBankDeg:F0} deg then {(pass ? FormattableString.Invariant($"{found.ExitBankDeg:F0} deg") : FormattableString.Invariant($"path {found.PathDeg:F2} deg"))}, {found.MostG:F2} g, {found.MostHeat / 1000:F0} kW/m2, {(pass ? FormattableString.Invariant($"AP {(found.ApoapsisM - model.BodyRadius) / 1000:F0} km") : FormattableString.Invariant($"{found.RangeM / 1000:F0} km to go after it (in reach {found.NearM / 1000:F0}-{found.FarM / 1000:F0})"))}, {found.SolveMs:F0} ms."));
            st.FastCommand = found;
        }
        if (now >= st.NextSolveAt && st.Worker is { Busy: false })
        {
            double3 site = double3.Normalize(SiteDirCciAt(parent, 0));
            var aim = new FastEntry.Aim(pass ? FastGoal.Orbit : FastGoal.Land, site.X, site.Y, site.Z, st.PassApoapsisM, st.PassMany);
            (double bank, int side, bool pulled, FastEntry.Command last) = (fast.BankDeg, fast.Side, fast.PulledOut, st.FastCommand);
            st.NextSolveAt = now + (state.R - model.BodyRadius < model.AtmosphereTop ? 1.0 : 10.0);
            st.Worker.TryRun(st, ct => st.FastPending = FastEntry.Solve(model, cfg, aim, state, bank, side, pulled, last, ct));
        }
        return true;
    }

    /// <summary>The bank of the fast part this step, deg, and the status.</summary>
    private static double FastEntryBank(IParentBody parent, OrbitalEntryState st, EntryConfig cfg, EntryModel nominal, double3 r, double3 vCci, double headingErr, double dt)
    {
        EntryModel model = nominal.WithScales(st.DensityScale, st.LiftToDragScale);
        FastEntry fast = st.Fast;
        FastEntry.Command c = st.FastCommand;
        bool pass = st.PassApoapsisM > 0.0;
        int side = fast.Side;
        double bank = fast.Step(model, cfg, new FastEntry.Aim(pass ? FastGoal.Orbit : FastGoal.Land), FastState(parent, r, vCci), c, pass ? double.NaN : headingErr, dt);
        if (side != 0 && fast.Side != side)
            st.Reversals++;
        string name = pass ? "AEROPASS" : "FAST ENTRY", status;
        bool warn = false;
        if (c == null)
            status = name + ": SOLVING.";
        else if (st.FastBelow)
            status = "BELOW ORBITAL SPEED. PLANNING THE ENTRY.";
        else if (c.End == FastEntry.Ending.TimeOut)
            (status, warn) = (name + ": NO AIR IN THE NEXT 100 MIN.", true);
        else if (!c.Holds)
            (status, warn) = (c.End == FastEntry.Ending.Ground ? name + ": TOO STEEP. THE CRAFT DOES NOT PULL OUT." : pass ? name + ": TOO SHALLOW. NOT CAPTURED WITH ALL THE LIFT DOWN." : name + ": TOO SHALLOW. SKIPS OUT WITH ALL THE LIFT DOWN.", true);
        else
        {
            status = fast.PulledOut ? pass ? name + ": HOLDING THE EXIT" : name + ": HOLDING THE CRAFT IN THE AIR" : name + ": TO THE FIRST DIP";
            status += FormattableString.Invariant($", MOST {c.MostG:F1} g");
            if (pass)
                status += FormattableString.Invariant($", AP {(c.ApoapsisM - model.BodyRadius) / 1000:F0} KM.");
            else
            {
                status += FormattableString.Invariant($", {c.RangeM / 1000:F0} KM TO GO AT ORBITAL SPEED.");
                if (c.RangeM < c.NearM || c.RangeM > c.FarM)
                    (status, warn) = (status + (c.RangeM < c.NearM ? " SITE TOO CLOSE." : " SITE TOO FAR."), true);
            }
            if (!c.Ok)
                (status, warn) = ("OVER THE LIMITS. " + status, true);
        }
        st.SetStatus(status, warn);
        st.Last = new EntryTracker.Output(EntryTracker.Phase.PreEntry, bank, fast.TargetDeg, 0, 0, 0, Math.Abs(fast.TargetDeg), 0, fast.Side, fast.Reversing, false, false, false, status);
        return bank;
    }
}
