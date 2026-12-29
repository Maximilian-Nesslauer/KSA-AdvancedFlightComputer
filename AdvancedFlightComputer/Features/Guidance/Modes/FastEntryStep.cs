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
    /// <param name="normal">The plane to come out in, common frame.</param>
    /// <param name="away">The velocity far from the body to come out with, m/s, common frame, or zero for the apoapsis.</param>
    internal static void SetAeroPass(Vehicle vehicle, double apoapsisKm, double3 normal, double3 away)
    {
        VehicleAutopilotState s = VehicleAutopilotState.For(vehicle);
        s.AeroPass = true;
        doubleQuat toParent = vehicle.Orbit.Parent.GetCci2Cce().Inverse();
        s.AeroPassNormal = normal.Transform(toParent);
        s.AeroPassOut = away.Transform(toParent);
        if (apoapsisKm > 0.0)
            s.AeroPassApKm = Math.Round(apoapsisKm);
    }

    /// <summary>Sets the landing site that the planner has for a craft.</summary>
    internal static void SetLandingSite(Vehicle vehicle, double latDeg, double lonDeg)
    {
        VehicleAutopilotState s = VehicleAutopilotState.For(vehicle);
        if (ReferenceEquals(s, _s))
            RetargetVehicleSite(latDeg, lonDeg);
        else
            (s.SiteLatDeg, s.SiteLonDeg) = (latDeg, lonDeg);
    }

    /// <summary>AEROPASS off, with the exit and the plane that the planner gave it.</summary>
    private static void DropAeroPass()
    {
        _s.AeroPass = false;
        _s.AeroPassOut = _s.AeroPassNormal = default;
    }

    /// <summary>What the pass or the entry flies for.</summary>
    private static FastEntry.Aim FastAim(OrbitalEntryState st, double3 site)
    {
        if (!st.Passing)
            return new FastEntry.Aim(FastGoal.Land, site.X, site.Y, site.Z);
        double out2 = st.PassOut.Length();
        double3 way = out2 > 0.0 ? st.PassOut / out2 : default, n = st.PassMany ? default : st.PassNormal;
        return new FastEntry.Aim(FastGoal.Orbit, site.X, site.Y, site.Z, st.PassApoapsisM, st.PassMany)
        {
            EnergyJ = out2 > 0.0 ? 0.5 * out2 * out2 : double.NaN, Nx = n.X, Ny = n.Y, Nz = n.Z, Fx = way.X, Fy = way.Y, Fz = way.Z,
        };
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
        bool pass = st.Passing, goesOn = st.PassOut.Length() > 0.0;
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
            double far = Math.Sqrt(Math.Max(0.0, 2.0 * FastEntry.EnergyOf(model.Mu, state)));
            StopOrbitalEntry(vehicle, goesOn
                ? far > 0.0 ? FormattableString.Invariant($"AEROPASS DONE. V INF {far / 1000:F2} KM/S, {st.PassOut.Length() / 1000:F2} ASKED, PLANE OFF {Math.Abs(FastEntry.OffPlane(model.Mu, state, FastAim(st, default))):F1} DEG.") : "AEROPASS DONE. TOO SLOW TO LEAVE."
                : double.IsFinite(ap)
                ? FormattableString.Invariant($"AEROPASS DONE. AP {ap / 1000:F0} KM, {(st.PassApoapsisM - model.BodyRadius) / 1000:F0} ASKED. RAISE THE PERIAPSIS AT APOAPSIS.")
                : "AEROPASS DONE. NOT CAPTURED.");
            // The next entry lands again, unless it is asked for another pass.
            DropAeroPass();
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
                    $"Fast entry: {found.End}, bank {found.EntryBankDeg:F0} deg then {(pass ? FormattableString.Invariant($"{found.ExitBankDeg:F0} deg") : FormattableString.Invariant($"path {found.PathDeg:F2} deg"))}, {found.MostG:F2} g, {found.MostHeat / 1000:F0} kW/m2, {(goesOn ? FormattableString.Invariant($"V INF {Math.Sqrt(Math.Max(0.0, 2.0 * found.ExitJ)) / 1000:F2} km/s, plane off {found.OffPlaneDeg:F1} deg") : pass ? FormattableString.Invariant($"AP {(found.ApoapsisM - model.BodyRadius) / 1000:F0} km") : FormattableString.Invariant($"{found.RangeM / 1000:F0} km to go after it (in reach {found.NearM / 1000:F0}-{found.FarM / 1000:F0})"))}, {found.SolveMs:F0} ms."));
            st.FastCommand = found;
        }
        if (now >= st.NextSolveAt && st.Worker is { Busy: false })
        {
            double3 site = double3.Normalize(SiteDirCciAt(parent, 0));
            FastEntry.Aim aim = FastAim(st, site);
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
        bool pass = st.Passing, goesOn = st.PassOut.Length() > 0.0;
        int side = fast.Side;
        double bank = fast.Step(model, cfg, pass ? FastAim(st, default) : new FastEntry.Aim(FastGoal.Land), FastState(parent, r, vCci), c, pass ? double.NaN : headingErr, dt);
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
            if (goesOn)
                status += FormattableString.Invariant($", V INF OUT {Math.Sqrt(Math.Max(0.0, 2.0 * c.ExitJ)) / 1000:F2} KM/S.");
            else if (pass)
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
