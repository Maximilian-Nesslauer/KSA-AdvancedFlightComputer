#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System;
using System.Collections.Generic;
using System.Globalization;
using Brutal.Numerics;
using KSA;
using AdvancedFlightComputer.Features.AeroControl;
using AdvancedFlightComputer.Guidance.Numerics.Flight;

/// <summary>
/// THE SWEEP CACHE: a craft is swept once per geometry, this game session, and every mode takes that sweep.
///
/// WHY. Each mode kept its own sweep on the vehicle's state (the aim's, the entry's, DIAG's, touchdown's), and a reload
/// started from nothing: 2026-11-25, three whole-craft sweeps of the Starship in a minute, each with 40 s of flaps.
///
/// THE KEY is the craft's aero mesh hash (AeroMeshSource.Hash, which KSAero takes with every surface at rest, so a
/// flap's angle never changes it), the body flown over, and for a booster its name. Not the bounding box: a part's
/// bounds follow its subparts' poses, so a flap out can move the box when the mesh has not changed.
///
/// A HIT (<see cref="TryCached"/>) is a result that holds every table asked for. While its sweep still runs, the same
/// craft is handed the same job. Once it has ended, the same craft with its centre of mass where the sweep saw it is
/// handed the same result; any other is handed a view of it on its own thread (<see cref="ViewOf"/>): its surface
/// tables re-linked to the craft's parts as they are now (a reload makes new Part objects, and tables are matched to
/// surfaces by part), and every moment moved to the centre of mass the craft has now.
///
/// A MISS sweeps what was asked for plus what was swept before on the same geometry (<see cref="CacheUnion"/>), so
/// the newest result serves every mode that has asked. Kept in memory only, the last <see cref="CacheKept"/> sweeps.
/// </summary>
public static partial class KsaAeroSweep
{
    private sealed class CacheEntry
    {
        public ulong Hash;
        public ulong SurfaceHash;
        public string Body = "";
        public WeakReference<IParentBody> Parent;
        public string Booster = "";
        public bool Nose, Trim;
        public int Side = -1;
        public Job Job;
        public WeakReference<Vehicle> Owner;
        public string Craft = "";
    }

    /// <summary>Sweeps the cache keeps, newest first: a few craft and their table sets.</summary>
    private const int CacheKept = 8;

    /// <summary>A centre of mass this far from the one a sweep saw, m, has its moments moved; closer, the sweep's are taken as they are. Own choice: 5 cm on a 50 m craft is under 0.1 % of its length.</summary>
    public const double CacheComToleranceM = 0.05;

    private static readonly List<CacheEntry> Cache = new();

    private static string BodyKey(IParentBody parent) => (parent as Astronomical)?.Id ?? "";

    /// <summary>A part as a sweep found it: its template and its place on the craft, to a tenth of a metre. A reloaded craft's parts have new objects but the same keys.</summary>
    internal static string PartKey(Part part)
    {
        if (part == null)
            return "";
        double3 at = part.PositionVehicleAsmb;
        return string.Create(CultureInfo.InvariantCulture,
            $"{part.Template?.Id}@{Math.Round(at.X * 10.0):0},{Math.Round(at.Y * 10.0):0},{Math.Round(at.Z * 10.0):0}");
    }

    private static bool Covers(CacheEntry e, bool nose, bool trim, int side)
        => (!nose || e.Nose) && (!trim || e.Trim) && (side < 0 || e.Side == side);

    private static string CacheTablesText(CacheEntry e)
    {
        if (e.Booster.Length > 0)
            return e.Booster;
        string text = "TAIL";
        if (e.Nose)
            text += " + NOSE";
        if (e.Trim)
            text += " + BELLY TRIM";
        if (e.Side >= 0 && e.Side < BellyAxes.Length)
        {
            double3 a = BellyAxes[e.Side];
            text += " + BELLY " + (a.Y + a.Z > 0 ? "+" : "-") + (a.Y != 0 ? "Y" : "Z");
        }
        return text;
    }

    /// <summary>Drops all cached sweeps and progress rows so old star-system bodies and parts can be collected on system swap or mod unload. Main thread.</summary>
    internal static void ClearCache()
    {
        Cache.Clear();
        lock (SweepsGate)
            Sweeps.Clear();
    }

    private static bool SameParent(CacheEntry e, IParentBody parent)
    {
        if (parent == null)
            return e.Parent == null;
        if (e.Parent == null || !e.Parent.TryGetTarget(out IParentBody cached) || !ReferenceEquals(cached, parent))
            return false;
        return e.Job.Peek is not { } peek || ReferenceEquals(peek.Parent, parent);
    }

    /// <summary>Drops sweeps that failed. Main thread.</summary>
    private static void CachePrune()
    {
        Cache.RemoveAll(e => e.Job.Finished && e.Job.Peek == null);
        while (Cache.Count > CacheKept)
            Cache.RemoveAt(0);
    }

    /// <summary>The newest sweep of this geometry that holds every table asked for, if there is one: <paramref name="job"/> hands it over (see the class summary). Main thread.</summary>
    private static bool TryCached(Vehicle vehicle, IParentBody parent, ulong hash, string booster, bool nose, bool trim, int side, double3 comNow, double massNow, out Job job)
    {
        job = null;
        if (hash == 0)
            return false;
        CachePrune();
        string body = BodyKey(parent);
        ulong surfaceHash = SurfaceFingerprint(vehicle, booster);
        CacheEntry hit = null;
        for (int i = Cache.Count - 1; i >= 0 && hit == null; i--)
        {
            CacheEntry e = Cache[i];
            if (e.Hash == hash && e.SurfaceHash == surfaceHash && e.Body == body && SameParent(e, parent) && e.Booster == booster && Covers(e, nose, trim, side))
                hit = e;
        }
        if (hit == null)
            return TryStored(vehicle, parent, hash, surfaceHash, booster, side, comNow, massNow, out job);

        bool sameCraft = hit.Owner.TryGetTarget(out Vehicle owner) && ReferenceEquals(owner, vehicle);
        if (!hit.Job.Finished)
        {
            // Still sweeping: the same craft waits on the same sweep when its CoM has not shifted past tolerance.
            bool comOk = hit.Job.Peek is not { } partial || Distance(partial.BodyMomentComAsmb, comNow) <= CacheComToleranceM;
            if (sameCraft && comOk)
            {
                job = hit.Job;
                return true;
            }
        }
        else if (sameCraft && hit.Job.Peek is { } done && ReferenceEquals(done.Parent, parent)
                 && Distance(done.BodyMomentComAsmb, comNow) <= CacheComToleranceM)
        {
            job = Job.Completed(done);
            int surfaces = done.Surfaces?.Length ?? 0;
            SweepProgress row = TrackCached(vehicle?.Id ?? "", CacheTablesText(hit) + " (CACHED)", surfaces, ownerHash: LiveMeshHash(vehicle));
            row.Booster = booster.Length > 0;
            row.Handed(surfaces, surfaces);
            row.Enter(SweepProgress.Stage.Done);
            return true;
        }

        // A view: re-linked when the craft is not the one swept, moved when its centre of mass is not where the sweep saw it.
        Dictionary<string, List<(Part Part, string Name)>> parts = sameCraft || booster.Length > 0 ? null : SurfacePartsByKey(vehicle);
        Job source = hit.Job;
        ulong liveHash = LiveMeshHash(vehicle);
        string label = CacheTablesText(hit) + (sameCraft ? " (CACHED, NEW CoM)" : " (CACHED, RELOADED CRAFT)");
        Result ViewNow(Result src, SweepProgress row)
        {
            Result view = ViewOf(src, parts, comNow, parent, massNow);
            int swept = src.Surfaces?.Length ?? 0, kept = view.Surfaces?.Length ?? 0;
            row.Handed(swept, kept);
            if (kept < swept)
                row.Note($"{swept - kept} of {swept} surface tables found no part on the craft now");
            return view;
        }
        if (!source.Finished)
        {
            // Still sweeping: each table it hands over (coarse, fine, surfaces) is viewed as it comes, rather than all of them when it ends (Job.Follow).
            SweepProgress row = TrackCached(vehicle?.Id ?? "", label, 0, ownerHash: liveHash, source: source.Progress);
            row.Booster = booster.Length > 0;
            row.Enter(SweepProgress.Stage.Body);
            job = Job.Follow(source, src => ViewNow(src, row), row);
            source.SetPriority(System.Threading.ThreadPriority.BelowNormal);
        }
        else
        {
            SweepProgress progress = TrackCached(vehicle?.Id ?? "", label, 0, ownerHash: liveHash);
            progress.Booster = booster.Length > 0;
            progress.Enter(SweepProgress.Stage.Body);
            job = Job.Derived(() =>
            {
                Result src = source.Peek;
                if (src == null)
                    return (null, "the cached sweep failed");
                return (ViewNow(src, progress), "");
            }, progress);
        }
        // The view is this craft's from now on: the next ask, with the centre of mass where it is, takes it as it is.
        Cache.Add(new CacheEntry
        {
            Hash = hit.Hash, SurfaceHash = hit.SurfaceHash, Body = hit.Body,
            Parent = parent != null ? new WeakReference<IParentBody>(parent) : null,
            Booster = hit.Booster, Nose = hit.Nose, Trim = hit.Trim, Side = hit.Side,
            Job = job, Owner = new WeakReference<Vehicle>(vehicle), Craft = vehicle?.Id ?? "",
        });
        CachePrune();
        return true;
    }

    /// <summary>
    /// A saved sweep of this geometry (KsaAeroSweepStore), when the cache has none: read on its own thread, re-linked to the craft's parts and moved to its centre of mass, and kept in the cache from then on. A whole-craft file holds every table, so only its belly side must match, and the file name says it. A file that cannot be read is deleted, so the next ask sweeps. Main thread.
    /// </summary>
    private static bool TryStored(Vehicle vehicle, IParentBody parent, ulong hash, ulong surfaceHash, string booster, int side, double3 comNow, double massNow, out Job job)
    {
        job = null;
        string path = StorePathFor(vehicle, parent, hash, booster, booster.Length > 0 ? -1 : side);
        if (path == null || !System.IO.File.Exists(path))
            return false;
        Dictionary<string, List<(Part Part, string Name)>> parts = booster.Length > 0 ? null : SurfacePartsByKey(vehicle);
        var entry = new CacheEntry
        {
            Hash = hash, SurfaceHash = surfaceHash, Body = BodyKey(parent),
            Parent = parent != null ? new WeakReference<IParentBody>(parent) : null,
            Booster = booster,
            Nose = booster.Length == 0, Trim = booster.Length == 0, Side = booster.Length > 0 ? -1 : side,
            Owner = new WeakReference<Vehicle>(vehicle), Craft = vehicle?.Id ?? "",
        };
        SweepProgress progress = TrackCached(vehicle?.Id ?? "", CacheTablesText(entry) + " (SAVED)", 0, ownerHash: LiveMeshHash(vehicle));
        progress.Booster = booster.Length > 0;
        progress.Enter(SweepProgress.Stage.Body);
        job = Job.Derived(() =>
        {
            Result src = LoadSweep(path, parent, out string why);
            if (src == null)
            {
                try { System.IO.File.Delete(path); } catch (Exception) { }
                return (null, "saved aero tables: " + why);
            }
            Result view = ViewOf(src, parts, comNow, parent, massNow);
            int swept = src.Surfaces?.Length ?? 0, kept = view.Surfaces?.Length ?? 0;
            progress.Handed(swept, kept);
            if (kept < swept)
                progress.Note($"{swept - kept} of {swept} surface tables found no part on the craft now");
            return (view, "");
        }, progress);
        entry.Job = job;
        Cache.Add(entry);
        CachePrune();
        return true;
    }

    /// <summary>A new sweep of a geometry the cache has: what the newest one swept is swept again with what is asked for, so the new result covers both. A different belly side replaces the old one. Main thread.</summary>
    private static void CacheUnion(Vehicle vehicle, ulong hash, IParentBody parent, string booster, ref bool nose, ref bool trim, ref int side)
    {
        if (hash == 0)
            return;
        string body = BodyKey(parent);
        ulong surfaceHash = SurfaceFingerprint(vehicle, booster);
        for (int i = Cache.Count - 1; i >= 0; i--)
        {
            CacheEntry e = Cache[i];
            if (e.Hash != hash || e.SurfaceHash != surfaceHash || e.Body != body || !SameParent(e, parent) || e.Booster != booster || (e.Job.Finished && e.Job.Peek == null))
                continue;
            nose |= e.Nose;
            trim |= e.Trim;
            if (side < 0)
                side = e.Side;
            return;
        }
    }

    /// <summary>A sweep started: kept for the next ask. Main thread.</summary>
    /// <summary>Every sweep still running for <paramref name="vehicle"/> on a geometry other than <paramref name="liveHash"/> - the stack's after staging, its fins still going - at the lowest priority: kept, since the tables are worth having (a recovery of the same stack, the store), but behind whatever this craft needs now. Main thread.</summary>
    private static void DemoteStale(Vehicle vehicle, ulong liveHash)
    {
        if (vehicle == null || liveHash == 0)
            return;
        foreach (CacheEntry e in Cache)
        {
            if (e.Job.Finished || e.Booster.Length > 0 || e.Hash == liveHash)
                continue;
            if (e.Owner.TryGetTarget(out Vehicle owner) && ReferenceEquals(owner, vehicle))
                e.Job.SetPriority(System.Threading.ThreadPriority.Lowest);
        }
    }

    private static void CacheAdd(Vehicle vehicle, IParentBody parent, ulong hash, string booster, bool nose, bool trim, int side, Job job)
    {
        if (hash == 0 || job == null)
            return;
        Cache.Add(new CacheEntry
        {
            Hash = hash, SurfaceHash = SurfaceFingerprint(vehicle, booster), Body = BodyKey(parent),
            Parent = parent != null ? new WeakReference<IParentBody>(parent) : null,
            Booster = booster, Nose = nose, Trim = trim, Side = side,
            Job = job, Owner = new WeakReference<Vehicle>(vehicle), Craft = vehicle?.Id ?? "",
        });
        CachePrune();
    }

    /// <summary>The craft's control surfaces grouped by PartKey, preserving order so co-located identical parts do not overwrite one another. Main thread.</summary>
    private static Dictionary<string, List<(Part Part, string Name)>> SurfacePartsByKey(Vehicle vehicle)
    {
        var map = new Dictionary<string, List<(Part, string)>>();
        if (vehicle == null || !ControlSurfaces.Any)
            return map;
        var surfaces = new List<ControlSurface>();
        ControlSurfaces.Collect(vehicle, surfaces);
        foreach (ControlSurface s in surfaces)
        {
            string key = PartKey(s.Part);
            if (!map.TryGetValue(key, out var list))
                map[key] = list = new List<(Part, string)>(1);
            list.Add((s.Part, s.Name));
        }
        return map;
    }

    private static double Distance(double3 a, double3 b) => (a - b).Length();

    /// <summary>
    /// A sweep as another craft object or another centre of mass sees it: a shallow copy sharing every table it can.
    /// Surfaces are re-linked by <see cref="SurfaceTable.PartKey"/> where <paramref name="parts"/> is given (one with no
    /// part now is dropped). Moments are moved from the sweep's centre of mass c0 to <paramref name="comNow"/> c1:
    /// M1 = M0 + (c0 - c1) x F, which for coefficients (moment per q S L, force per q S) is C_M1 = C_M0 + (c0 - c1) x C_F / L,
    /// node by node, for every body-axis force and moment pair: the body, nose, belly, sphere and band tables and each
    /// surface's per-deflection changes. Pure: any thread.
    /// </summary>
    internal static Result ViewOf(Result src, Dictionary<string, List<(Part Part, string Name)>> parts, double3 comNow, IParentBody parent, double massNow = double.NaN)
    {
        Result v = src.ShallowCopy();
        if (parent != null)
            v.Parent = parent;
        if (massNow > 0.0 && double.IsFinite(massNow))
            v.Mass = massNow;
        double3 d = src.BodyMomentComAsmb - comNow;
        bool move = d.Length() > 1e-6;
        double length = src.ReferenceLength;
        if (move)
        {
            v.BodyMoment = MovedMoment(src.BodyAero, src.BodyMoment, d, length);
            v.NoseBodyMoment = MovedMoment(src.NoseBodyAero, src.NoseBodyMoment, d, length);
            v.BellyBodyMoment = MovedMoment(src.BellyBodyAero, src.BellyBodyMoment, d, length);
            v.SphereBodyMoment = MovedMoment(src.SphereBodyAero, src.SphereBodyMoment, d, length);
            v.BandBodyMoment = MovedMoment(src.BandBodyAero, src.BandBodyMoment, d, length);
            v.BodyMomentComAsmb = comNow;
            MoveRollAveraged(src, v, -d.X);
            if (src.Belly != null)
            {
                v.Belly = new BellySweep[src.Belly.Length];
                for (int k = 0; k < src.Belly.Length; k++)
                    v.Belly[k] = MovedTrimRows(src.Belly[k], d);
            }
        }

        SurfaceTable[] tables = System.Threading.Volatile.Read(ref src.Surfaces) ?? [];
        var kept = new List<SurfaceTable>(tables.Length);
        Dictionary<string, int> usedCounts = parts != null ? new Dictionary<string, int>(parts.Count) : null;
        foreach (SurfaceTable t in tables)
        {
            SurfaceTable c = t;
            if (parts != null)
            {
                string key = t.PartKey ?? "";
                if (!parts.TryGetValue(key, out List<(Part Part, string Name)> matches))
                    continue;
                int used = usedCounts.GetValueOrDefault(key);
                if (used >= matches.Count)
                    continue;
                usedCounts[key] = used + 1;
                (Part Part, string Name) now = matches[used];
                c = t.ShallowCopy();
                c.Part = now.Part;
                c.Name = now.Name;
            }
            if (move)
            {
                if (ReferenceEquals(c, t))
                    c = t.ShallowCopy();
                c.Moment = MovedMoments(t.Force, t.Moment, d, length);
                c.NoseMoment = MovedMoments(t.NoseForce, t.NoseMoment, d, length);
                c.BellyMoment = MovedMoments(t.BellyForce, t.BellyMoment, d, length);
                c.SphereMoment = MovedMoments(t.SphereForce, t.SphereMoment, d, length);
                c.BandMoment = MovedMoments(t.BandForce, t.BandMoment, d, length);
            }
            kept.Add(c);
        }
        v.Surfaces = kept.ToArray();
        return v;
    }

    /// <summary>A moment table moved by d = c0 - c1 (see ViewOf, AeroMomentMove), with its force table beside it on the same grid; the table as it was where either is missing.</summary>
    internal static BodyAeroTable MovedMoment(BodyAeroTable force, BodyAeroTable moment, double3 d, double length)
        => AeroMomentMove.Moved(force, moment, d.X, d.Y, d.Z, length);

    private static BodyAeroTable[] MovedMoments(BodyAeroTable[] force, BodyAeroTable[] moment, double3 d, double length)
    {
        if (moment == null || moment.Length == 0 || force == null || force.Length != moment.Length)
            return moment;
        var moved = new BodyAeroTable[moment.Length];
        for (int k = 0; k < moment.Length; k++)
            moved[k] = MovedMoment(force[k], moment[k], d, length);
        return moved;
    }

    /// <summary>
    /// The roll-averaged pitch moment and its centres of pressure, for the centre of mass <paramref name="towardsNoseM"/>
    /// further towards the nose (+x): a centre of pressure measured from the centre of mass is that much less, and the
    /// moment coefficient changes by -s times the arm table over the reference length (ArmTable). Only the move along the
    /// long axis: these tables are averaged over roll.
    /// </summary>
    private static void MoveRollAveraged(Result src, Result v, double towardsNoseM)
    {
        if (src.CentreOfPressureM != null)
        {
            v.CentreOfPressureM = new double[src.CentreOfPressureM.Length];
            for (int i = 0; i < v.CentreOfPressureM.Length; i++)
                v.CentreOfPressureM[i] = src.CentreOfPressureM[i] - towardsNoseM;
            v.BalanceWorstM = src.BalanceWorstM - towardsNoseM;
        }
        if (src.MomentTable != null && src.ArmTable != null && src.ArmTable.Length == src.MomentTable.Length && src.ReferenceLength > 0.0)
        {
            var cm = new double[src.MomentTable.Length];
            for (int i = 0; i < cm.Length; i++)
                cm[i] = src.MomentTable[i] - towardsNoseM * src.ArmTable[i] / src.ReferenceLength;
            v.MomentTable = cm;
            v.Moment = new AeroTable(src.MachGrid, src.AlphaGridDeg, cm);
        }
    }

    /// <summary>A belly-first trim row set (BellySweep) moved by d = c0 - c1 (AeroMomentMove.MovedTrimCm); the rows as they were where they cannot be.</summary>
    internal static BellySweep MovedTrimRows(BellySweep rows, double3 d)
    {
        double[] cm = rows == null ? null : AeroMomentMove.MovedTrimCm(rows.Cd, rows.Cl, rows.Cm, rows.AlphaDeg,
            rows.Axis.X, rows.Axis.Y, rows.Axis.Z, d.X, d.Y, d.Z, rows.ReferenceLength);
        if (cm == null)
            return rows;
        return new BellySweep
        {
            Axis = rows.Axis, MachGrid = rows.MachGrid, AlphaDeg = rows.AlphaDeg, Cd = rows.Cd, Cl = rows.Cl, Cm = cm,
            ReferenceArea = rows.ReferenceArea, ReferenceLength = rows.ReferenceLength,
        };
    }
}
