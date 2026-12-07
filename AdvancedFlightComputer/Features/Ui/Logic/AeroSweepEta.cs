using System;

namespace AdvancedFlightComputer.Features.Ui.Logic;

/// <summary>
/// HOW LONG AN AERO SWEEP HAS LEFT, worked out from the sweep's own work and its own measured pace (2026-12-07: the old estimate was "totally wrong").
///
/// WHY THE OLD ONE WAS WRONG. It took the whole body pass as the last sweep's, whichever craft that was: a booster's 0.7 s body pass set the prior for a whole Starship-class stack's 22 s one, and the flaps' 4 s prior met 40 s flaps. Nothing in it knew how much work the sweep it was timing had, or how fast this one was going.
///
/// WHAT THIS DOES. A sweep's work is two kinds of call into the game, counted before it starts by a dry run of the same loops (KsaAeroSweep's sampler): a flow preparation per air direction (the mesh's shielding worked out again) and a force call per Mach row in that direction. Each is timed as it runs. The time left is the work left at the pace measured - over the last few seconds once there are enough calls in them, so a sweep that another starts sharing the cores with slows its estimate down with it - stretched by how much of the wall time went outside the calls (table fits, the thread waiting for a core). Before any call has been timed it starts from a prior: the last sweep's pace per call, scaled to this mesh's faces.
/// </summary>
public static class AeroSweepEta
{
    /// <summary>The meter's counts at one moment: the sweep's wall seconds so far, and the calls of each kind made and the seconds spent inside them.</summary>
    public readonly record struct Reading(double ElapsedS, long Prepares, double PrepareS, long Calls, double CallS)
    {
        public double OpS => PrepareS + CallS;
    }

    /// <summary>Seconds a flow preparation and a force call take, from earlier sweeps, scaled to this mesh; NaN where there is none.</summary>
    public readonly record struct Prior(double PrepareS, double CallS)
    {
        public static Prior None => new(double.NaN, double.NaN);
    }

    /// <summary>Own guesses before any sweep has been timed this game session, s: a prepared direction on a 40-part stack's mesh, and a force call on it (2026-12-07 harness, 2stage_KSAero, Debug: about 10 ms and 0.3 ms).</summary>
    public const double DefaultPrepareS = 0.010, DefaultCallS = 3e-4;

    /// <summary>Calls of a kind timed before this sweep's own pace replaces the prior's.</summary>
    public const long TrustCalls = 200, TrustPrepares = 20;

    /// <summary>The longest the recent window looks back, s, and the fewest calls it needs before its pace replaces the sweep's whole-run pace.</summary>
    public const double WindowS = 4.0;
    public const long WindowMinCalls = 100;

    /// <summary>
    /// The seconds per preparation and per call to plan the rest with: the window's own where it holds enough calls, else the sweep's so far where it has timed enough, else the prior, else the defaults.
    /// </summary>
    public static (double PrepareS, double CallS) Pace(in Reading now, in Reading windowStart, Prior prior)
    {
        double priorPrepare = double.IsFinite(prior.PrepareS) && prior.PrepareS > 0.0 ? prior.PrepareS : DefaultPrepareS;
        double priorCall = double.IsFinite(prior.CallS) && prior.CallS > 0.0 ? prior.CallS : DefaultCallS;
        // Blended rather than switched: n timed calls count for n, the prior for the trust count, so the estimate slides onto the sweep's own pace instead of jumping there.
        double call = (now.CallS + priorCall * TrustCalls) / (now.Calls + TrustCalls);
        double prepare = (now.PrepareS + priorPrepare * TrustPrepares) / (now.Prepares + TrustPrepares);
        long windowCalls = now.Calls - windowStart.Calls;
        long windowPrepares = now.Prepares - windowStart.Prepares;
        if (windowCalls >= WindowMinCalls && now.CallS - windowStart.CallS > 0.0)
        {
            // The window's pace against the run's: the same factor for both kinds, since what changes it (other threads on the cores) slows both alike. Prepares are fewer, so their own window is noisier.
            double recent = (now.CallS - windowStart.CallS) / windowCalls;
            double whole = now.Calls > 0 ? now.CallS / now.Calls : recent;
            double factor = whole > 0.0 ? Math.Clamp(recent / whole, 0.2, 5.0) : 1.0;
            call *= factor;
            prepare *= windowPrepares >= TrustPrepares && now.PrepareS - windowStart.PrepareS > 0.0
                ? Math.Clamp((now.PrepareS - windowStart.PrepareS) / windowPrepares / Math.Max(now.PrepareS / Math.Max(now.Prepares, 1), 1e-12), 0.2, 5.0)
                : factor;
        }
        return (prepare, call);
    }

    /// <summary>
    /// How much longer the wall clock runs than the calls themselves, a factor of 1 or more: the table fits and copies between calls, and a thread that waits its turn between them. From the window where it holds enough time, else the whole run, else 1.
    /// </summary>
    public static double Stretch(in Reading now, in Reading windowStart)
    {
        double opWindow = now.OpS - windowStart.OpS, wallWindow = now.ElapsedS - windowStart.ElapsedS;
        if (opWindow > 0.5 && wallWindow > 0.0)
            return Math.Clamp(wallWindow / opWindow, 1.0, 20.0);
        if (now.OpS > 0.5 && now.ElapsedS > 0.0)
            return Math.Clamp(now.ElapsedS / now.OpS, 1.0, 20.0);
        return 1.0;
    }

    /// <summary>Seconds the given work takes at the pace measured (<see cref="Pace"/>, <see cref="Stretch"/>).</summary>
    public static double SecondsFor(long prepares, long calls, in Reading now, in Reading windowStart, Prior prior)
    {
        if (prepares <= 0 && calls <= 0)
            return 0.0;
        (double prepare, double call) = Pace(now, windowStart, prior);
        return (Math.Max(prepares, 0) * prepare + Math.Max(calls, 0) * call) * Stretch(now, windowStart);
    }

    /// <summary>A prior from a finished sweep's totals, per call, scaled from its mesh's faces to another's: the game's force call and its flow preparation both loop over the panels. NaN where the sweep timed none.</summary>
    public static Prior PriorFrom(in Reading finished, int facesThen, int facesNow)
    {
        double scale = facesThen > 0 && facesNow > 0 ? (double)facesNow / facesThen : 1.0;
        double prepare = finished.Prepares > 0 ? finished.PrepareS / finished.Prepares * scale : double.NaN;
        double call = finished.Calls > 0 ? finished.CallS / finished.Calls * scale : double.NaN;
        return new Prior(prepare, call);
    }

    /// <summary>
    /// What a craft's aero data is waiting on, least ready last, so the band can speak for the least ready of a craft's sweeps: the surfaces (the fine table flying), the fine table (the coarse one flying), a cached or saved sweep being handed over (no table yet, seconds), or a sweep's first table (no table yet).
    /// </summary>
    public enum Phase { None, Surfaces, Refining, Loading, Generating }

    /// <summary>
    /// The band's words for a phase and the seconds to its milestone (NaN: not planned yet). Only GENERATING is a wait for a usable table; REFINING and SURFACES say the craft flies on what it has, so a pilot who sees them knows nothing is held up (2026-12-07: the old band read GENERATING over a craft that had its tables).
    /// </summary>
    public static string BandText(Phase phase, double seconds)
    {
        string eta = double.IsFinite(seconds) && seconds > 0.0 ? "~" + Fmt.Time(Shown(seconds)) : "ESTIMATING";
        return phase switch
        {
            Phase.Generating => double.IsFinite(seconds) ? "GENERATING AERO DATA: READY IN " + eta + " (ESTIMATE)" : "GENERATING AERO DATA: ESTIMATING",
            Phase.Loading => "LOADING AERO DATA",
            Phase.Refining => "REFINING AERO DATA " + eta + " (COARSE TABLES IN USE)",
            Phase.Surfaces => "SWEEPING CONTROL SURFACES " + eta + " (NOT FLOWN YET)",
            _ => "",
        };
    }

    /// <summary>The estimate as the band words it: whole seconds, at least one while anything is left.</summary>
    public static double Shown(double seconds) => seconds > 0.0 && double.IsFinite(seconds) ? Math.Max(1.0, Math.Ceiling(seconds)) : 0.0;
}
