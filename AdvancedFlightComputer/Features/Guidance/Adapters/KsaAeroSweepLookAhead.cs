#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System;
using System.Collections.Generic;
using Brutal.Numerics;
using KSA;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.AeroControl;

/// <summary>
/// THE LOOK-AHEAD (2026-12-07, the user's ask: "no look ahead for stage separations"). Whatever a staging row will drop is swept before it drops: when the whole craft's sweep is asked for in air, each craft the next <see cref="LookAheadRows"/> rows separate (GuidanceWindow.PartsLeavingWith, the same reading of the sequence the booster reserves use) is prepared on the main thread as the vehicle it becomes (KsaBoosterGeometry, KsaBoosterAeroMesh) and swept on a thread of its own at the lowest priority, with every body table a whole-craft sweep has - tail, nose, belly trim and the belly side - so the craft it becomes finds its tables waiting when its first mode asks for them (<see cref="TryAdoptAhead"/>). The craft that stays, the side that keeps the vehicle's root part, is swept ahead the same way, in the frame the vehicle keeps: where the root sits in the first stage, that is the booster that comes back. Only pieces with a control module are swept: nothing asks for an interstage's tables.
///
/// WHY BY PART SET, NOT BY MESH HASH. The game hashes the exact float poses of a craft's colliders (AeroMeshSource), and a craft just split off poses them within 1e-4 m of the prediction but not to the bit (GuidanceBoosterAeroMeshTest), so the live hash of the separated craft cannot be known ahead. Its parts can: the split keeps the Part objects, so the separated craft is found by the set of its parts' instance ids.
///
/// WHAT IS NOT SWEPT AHEAD: the control surfaces. KSAero finds a surface's panels by boxes in the live craft's assembly frame (ControlSurfaces.Poser), which a re-rooted subset does not share. A craft that has surfaces takes the body tables swept ahead at once and sweeps itself afresh behind them, the surfaces last; the band says it is sweeping its surfaces, not that it has no tables.
/// </summary>
public static partial class KsaAeroSweep
{
    /// <summary>The staging rows looked ahead of: the next to fire and the one after (a booster's drop, then the core's).</summary>
    private const int LookAheadRows = 2;

    /// <summary>
    /// The look-ahead entries kept. NEVER ONE STILL SWEEPING DROPPED (2026-12-07 review): a sweep's thread cannot be stopped, and an entry dropped while it ran was started again on the next ask (every TryStart looks ahead), so a stack dropping more pieces than were kept piled up sweeps of the same parts. Only ended entries make room, oldest first; with none ended, nothing new starts until one ends. Two rows of a heavy with fairings come to under ten.
    /// </summary>
    private const int AheadKept = 16;

    private sealed class AheadEntry
    {
        public ulong PartKey;
        public string Body = "";
        public WeakReference<IParentBody> Parent;
        public int Side = -1;
        /// <summary>Null for a piece not swept (no control module, or it could not be prepared): kept, so it is not tried and logged again on every ask.</summary>
        public Job Job;
        public string Name = "";
        /// <summary>The craft that keeps the vehicle's root, swept in the stack's own frame (KsaBoosterAeroMesh keepFrame); never handed to a booster sweep, which is posed in its root's.</summary>
        public bool Stays;

        /// <summary>No tables to hand over, now or later.</summary>
        public bool Dead => Job == null || (Job.Finished && Job.Peek == null);

        /// <summary>Nothing more to come: a dead entry, or a sweep that has ended.</summary>
        public bool Ended => Job == null || Job.Finished;
    }

    private static readonly List<AheadEntry> Ahead = new();

    /// <summary>A craft's parts by instance id, sorted and hashed: what a separated craft shares with its prediction (see the type summary). Sub-parts are left out, as the mesh leaves them.</summary>
    private static ulong PartSetKey(IEnumerable<Part> parts)
    {
        var ids = new List<uint>();
        foreach (Part part in parts)
            if (part != null && !part.IsSubPart)
                ids.Add(part.InstanceId);
        ids.Sort();
        ulong key = 14695981039346656037UL;
        foreach (uint id in ids)
            key = unchecked((key ^ id) * 1099511628211UL);
        return unchecked((key ^ (uint)ids.Count) * 1099511628211UL);
    }

    /// <summary>
    /// The look-ahead sweeps of whatever the next staging rows separate from <paramref name="vehicle"/> (see the type summary), each started once. Main thread: reads the part tree and the sequence.
    /// </summary>
    private static void LookAheadFrom(Vehicle vehicle, IParentBody parent, double simTime, int bellySide)
    {
        if (vehicle?.Parts == null || !HasAir(parent))
            return;
        try
        {
            ReadOnlySpan<Sequence> sequences = vehicle.Parts.SequenceList.Sequences;
            Part vehicleRoot = vehicle.Parts.Root;
            var roots = new List<Part>();
            int rows = 0;
            for (int i = 0; i < sequences.Length && rows < LookAheadRows; i++)
            {
                if (sequences[i].Activated || sequences[i].Parts.IsEmpty)
                    continue;
                GuidanceWindow.SequenceRoots(sequences[i], roots);
                if (roots.Count == 0)
                    continue;
                rows++;
                foreach (Part root in roots)
                {
                    if (root == null || root.IsSubPart || root == vehicleRoot)
                        continue;
                    HashSet<Part> parts = GuidanceWindow.PartsLeavingWith(vehicle, root, i);
                    if (parts.Count == 0 || parts.Contains(vehicleRoot))
                        continue;
                    StartAhead(vehicle, root, parts, stays: false, i, parent, simTime, bellySide);
                }
                // THE CRAFT THAT STAYS (2026-12-07 review). Whichever side keeps the vehicle's root part keeps the vehicle, and that side is not a craft the row separates: where the root sits in the first stage, the stage that stays is the finned booster that comes back, and it was swept from scratch at staging as before. Its parts after the row are those of the root's subtree short of every row's drops up to this one (PartsLeavingWith from the root), posed in the frame the vehicle keeps.
                if (vehicleRoot != null && !vehicleRoot.IsSubPart)
                {
                    HashSet<Part> stays = GuidanceWindow.PartsLeavingWith(vehicle, vehicleRoot, i);
                    if (stays.Count > 0)
                        StartAhead(vehicle, vehicleRoot, stays, stays: true, i, parent, simTime, bellySide);
                }
            }
        }
        catch (Exception ex)
        {
            // A look-ahead is a head start, never a reason a sweep of the craft itself fails.
            Log($"[AFC] Aero look-ahead failed ({ex.GetType().Name}: {ex.Message}).");
        }
    }

    /// <summary>One piece's look-ahead sweep, unless it has one (running, done, or refused before). Main thread.</summary>
    private static void StartAhead(Vehicle vehicle, Part root, HashSet<Part> parts, bool stays, int row, IParentBody parent, double simTime, int bellySide)
    {
        ulong key = PartSetKey(parts);
        string body = BodyKey(parent);
        if (Ahead.Exists(e => e.PartKey == key && e.Body == body))
            return;
        string name = root.DisplayName ?? "";
        var entry = new AheadEntry
        {
            PartKey = key, Body = body, Parent = parent != null ? new WeakReference<IParentBody>(parent) : null,
            Side = bellySide, Name = stays ? name + " (STAYS)" : name, Stays = stays,
        };
        // Room for it, or nothing: see AheadKept.
        if (Ahead.Count >= AheadKept)
        {
            int ended = Ahead.FindIndex(e => e.Ended);
            if (ended < 0)
                return;
            Ahead.RemoveAt(ended);
        }
        // ONLY A CRAFT THAT CAN FLY A MODE. A piece with no control module (an interstage, a fairing half, a cargo bay's doors) never asks for its tables: swept ahead, it took a thread for nothing (2026-12-07 review). StageControl reads the stock control of just these parts, as the returnable stages do.
        if (StageControl.Evaluate(vehicle, parts) == null)
        {
            Ahead.Add(entry);
            return;
        }
        if (!TryPrepareBooster(vehicle, root, parts, parent, simTime, out Prepared prepared, out string error, keepFrame: stays))
        {
            Ahead.Add(entry);
            Log($"[AFC] Aero look-ahead of '{name}' on '{vehicle.Id}' not started: {error}.");
            return;
        }
        // Every body table a whole-craft sweep has (TryStart's "every table, every time"), so the craft it becomes needs nothing more of its body.
        prepared.NoseFirst = true;
        prepared.BellyFirst = true;
        prepared.BellySide = bellySide;
        prepared.LookAhead = true;
        prepared.OwnerHash = LiveMeshHash(vehicle);
        if (stays)
            prepared.BoosterName = name + " (STAYS)";
        entry.Job = Job.StartFor(prepared);
        Ahead.Add(entry);
        Log(stays
            ? $"[AFC] Aero look-ahead: sweeping what stays of '{vehicle.Id}' ({parts.Count} parts) after staging row {row + 1}, ahead of the separation."
            : $"[AFC] Aero look-ahead: sweeping '{name}' ({parts.Count} parts), which staging row {row + 1} separates from '{vehicle.Id}', ahead of the separation.");
    }

    /// <summary>
    /// The craft's tables swept ahead of the staging that made it (<see cref="LookAheadFrom"/>), if any: found by its parts, viewed as this craft (its centre of mass and mass now, its live mesh hash, so the staleness checks pass), and cached under the live hash for the next ask. A sweep still running is followed as it goes (Job.Follow) and raised to the priority of one a craft waits on. A craft with control surfaces sweeps itself afresh behind the adopted tables (<paramref name="behind"/> started by the caller), whose results replace them as they come. Main thread.
    /// </summary>
    private static bool TryAdoptAhead(Vehicle vehicle, IParentBody parent, ulong liveHash, int bellySide, double3 comNow, out Job adopted, out AheadEntry entry)
    {
        adopted = null;
        entry = null;
        if (vehicle?.Parts == null || Ahead.Count == 0)
            return false;
        var live = new List<Part>();
        foreach (Part part in vehicle.Parts.Parts)
            live.Add(part);
        ulong key = PartSetKey(live);
        string body = BodyKey(parent);
        for (int i = Ahead.Count - 1; i >= 0 && entry == null; i--)
        {
            AheadEntry e = Ahead[i];
            if (e.PartKey != key || e.Body != body || e.Dead)
                continue;
            if (e.Parent == null || !e.Parent.TryGetTarget(out IParentBody p) || !ReferenceEquals(p, parent))
                continue;
            if (bellySide >= 0 && e.Side != bellySide)
                continue;
            entry = e;
            Ahead.RemoveAt(i);
        }
        if (entry == null)
            return false;
        double mass = vehicle.TotalMass;
        SweepProgress row = TrackCached(vehicle.Id, "AHEAD " + entry.Name + " (ADOPTED)", 0, ownerHash: liveHash, source: entry.Job.Progress);
        row.Enter(SweepProgress.Stage.Body);
        entry.Job.SetPriority(System.Threading.ThreadPriority.BelowNormal);
        adopted = Job.Follow(entry.Job, src =>
        {
            Result view = ViewOf(src, null, comNow, parent, mass);
            view.MeshHash = liveHash;
            return view;
        }, row);
        Log($"[AFC] Aero tables of '{vehicle.Id}' taken from the look-ahead sweep of '{entry.Name}' ({(entry.Job.Finished ? "done" : "still sweeping")}).");
        return true;
    }

    /// <summary>Whether the craft has control surfaces for a sweep of its own to take: what a craft adopting look-ahead tables still lacks.</summary>
    private static bool HasSurfaces(Vehicle vehicle)
    {
        if (!ControlSurfaces.Any || vehicle == null)
            return false;
        var surfaces = new List<ControlSurface>();
        ControlSurfaces.Collect(vehicle, surfaces);
        return surfaces.Count > 0;
    }

    /// <summary>The booster sweep asked for (TryStartBooster) when one was swept ahead on the same parts: its job, raised to the priority of one a craft waits on. Main thread.</summary>
    private static bool TryAheadBooster(Vehicle vehicle, HashSet<Part> parts, IParentBody parent, double3 comNow, double massNow, out Job job)
    {
        job = null;
        if (parts == null || Ahead.Count == 0)
            return false;
        ulong key = PartSetKey(parts);
        string body = BodyKey(parent);
        foreach (AheadEntry e in Ahead)
        {
            if (e.PartKey != key || e.Body != body || e.Dead || e.Stays)
                continue;
            if (e.Parent == null || !e.Parent.TryGetTarget(out IParentBody p) || !ReferenceEquals(p, parent))
                continue;
            e.Job.SetPriority(System.Threading.ThreadPriority.BelowNormal);
            // Moved to the booster's centre of mass now: it was prepared when the look-ahead started, and has burnt since.
            SweepProgress row = TrackCached(vehicle?.Id ?? "", "AHEAD BOOSTER " + e.Name + " (CACHED)", 0, ownerHash: LiveMeshHash(vehicle), source: e.Job.Progress);
            row.Booster = true;
            row.Enter(SweepProgress.Stage.Body);
            job = Job.Follow(e.Job, src => ViewOf(src, null, comNow, parent, massNow), row);
            return true;
        }
        return false;
    }

    /// <summary>A job that hands over <paramref name="first"/>'s results, then <paramref name="then"/>'s as they come, chained (Result.Refined): adopted look-ahead tables at once, the craft's own sweep behind them. The own sweep's coarse table is passed over where the adopted ones are already fine (Job.Follow): never a step back.</summary>
    private static Job Then(Job first, Job then, SweepProgress progress)
        => Job.Follow(first, r => r, progress, then);
}
