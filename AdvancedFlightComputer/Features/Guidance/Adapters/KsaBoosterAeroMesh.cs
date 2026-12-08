namespace AdvancedFlightComputer.Features.Guidance;

using System.Diagnostics.CodeAnalysis;
using AdvancedFlightComputer.Features.AeroControl;
using System.Numerics;
using System.Runtime.CompilerServices;
using Brutal.Numerics;
using KSA;
using KSA.Aero;

internal static class KsaBoosterAeroMesh
{
    /// <summary>
    /// Builds the panel mesh for an ordinary decoupler split. Call between vehicle solver steps
    /// while the selected parts and their poses are stable. The key identifies those inputs
    /// within the current process. The caller must dispose the holder.
    /// </summary>
    internal static bool TryBuild(Part root, IReadOnlySet<Part> parts,
        [NotNullWhen(true)] out PartTree? holder, out ulong geometryHash, out string error)
    {
        holder = null;
        return TryGather(root, parts, out AeroMeshSource? source, out geometryHash, out error)
            && TryBuildHolder(source!, out holder, out error);
    }

    /// <summary>
    /// The booster's mesh source: its colliders, posed as the vehicle it becomes. Reads the parts, so main thread, between vehicle solver steps; the build from it (TryBuildHolder) reads nothing of the game's and can run on any thread.
    /// </summary>
    /// <param name="keepFrame">The parts that stay with the vehicle, its root among them (KsaAeroSweepLookAhead's remainder): posed in the stack's own assembly frame, which the vehicle keeps when the others leave it. Vehicle.Split re-roots only the craft that leaves.</param>
    internal static bool TryGather(Part root, IReadOnlySet<Part> parts,
        [NotNullWhen(true)] out AeroMeshSource? source, out ulong geometryHash, out string error, bool keepFrame = false)
    {
        source = null;
        geometryHash = 0;
        error = "";
        if (root.IsSubPart || !parts.Contains(root))
        {
            error = "the booster selection needs a full root part";
            return false;
        }

        try
        {
            var shapes = new AeroShapeSetBuilder();
            var partNames = new List<string>(parts.Count);
            double3 origin = keepFrame ? double3.Zero : root.PositionParentAsmb;
            doubleQuat stackToBooster = keepFrame ? doubleQuat.Identity : root.Asmb2ParentAsmb.Inverse();
            // THE KEY IS THE GEOMETRY'S, NOT THE SESSION'S (2026-12-07): part templates by name and collider poses by bits, so the same booster gets the same key in the next game session and its saved sweep is found (KsaAeroSweepStore). It mixed the parts' instance ids and the collider templates' object hashes before, which no two sessions share: a Super Heavy left 13 saved sweeps of itself, none of them ever read again.
            ulong key = Mix(MixText(14695981039346656037UL, root.Template.Id), (uint)parts.Count);

            // TransferPartSubtree visits the root first, then its descendants in this order.
            var descendants = new PartTreeChildrenIterator(root);
            for (Part? part = root; part != null; part = descendants.GetNextNode())
            {
                if (part.IsSubPart || !parts.Contains(part))
                    continue;

                int index = partNames.Count;
                partNames.Add(part.Template.Id);
                Span<ColliderModule> colliders = part.SubtreeModules.Get<ColliderModule>();
                key = Mix(MixText(key, part.Template.Id), (uint)colliders.Length);
                int colliderIndex = -1;
                foreach (ColliderModule collider in colliders)
                {
                    colliderIndex++;
                    ColliderTemplate template = collider.ShapeTemplate;
                    float scale = (float)collider.Scale;
                    GetColliderPose(collider, origin, stackToBooster, out Quaternion rotation, out Vector3 position);
                    if (!(scale > 0f) || !float.IsFinite(scale)
                        || !float.IsFinite(rotation.LengthSquared()) || !float.IsFinite(position.LengthSquared()))
                    {
                        error = "the booster has an invalid collider pose or scale";
                        return false;
                    }

                    if (shapes.TryAdd(template, scale, rotation, position, index))
                    {
                        key = Mix(key, (uint)colliderIndex);
                        key = MixFloat(key, scale);
                        key = MixFloat(key, rotation.X);
                        key = MixFloat(key, rotation.Y);
                        key = MixFloat(key, rotation.Z);
                        key = MixFloat(key, rotation.W);
                        key = MixFloat(key, position.X);
                        key = MixFloat(key, position.Y);
                        key = MixFloat(key, position.Z);
                    }
                }
            }

            AeroShapeSet shapeSet = shapes.Build();
            if (partNames.Count != parts.Count || shapeSet.Count == 0)
            {
                error = partNames.Count != parts.Count
                    ? "the booster selection contains parts outside its full-part subtree"
                    : "the booster has no supported aero colliders";
                return false;
            }

            // TryAdd uses shared hulls from AeroHulls. The source has no hull pool to clear.
            ulong hash = key == 0 ? 1UL : key;
            source = new AeroMeshSource(shapeSet, partNames.ToArray(), hash);
            geometryHash = hash;
            return true;
        }
        catch (Exception ex)
        {
            error = $"could not gather the booster aero mesh ({ex.Message})";
            return false;
        }
    }

    /// <summary>
    /// A private part tree holding the aero mesh built from <paramref name="source"/>: built on the calling thread (no worker pool), and stepped by nothing of the game's, so the aero sweep can fly it from any thread. The caller must dispose the holder.
    /// </summary>
    internal static bool TryBuildHolder(AeroMeshSource source, [NotNullWhen(true)] out PartTree? holder, out string error)
    {
        holder = null;
        error = "";
        PartTree? candidate = null;
        try
        {
            using var builder = new AerodynamicsBuilder();
            candidate = new PartTree();
            builder.Start(source, previous: null, shell: null, pool: null);
            if (!builder.TryTakeFinished(out Aerodynamics? aero))
            {
                error = "the game could not build the aero mesh";
                return false;
            }

            // The empty holder owns the finished product and clears its mesh and flow pool on disposal.
            candidate.ExchangeAerodynamics(aero);
            if (aero.Mesh.Surface.FaceCount == 0)
            {
                error = "the aero mesh has no faces";
                return false;
            }

            holder = candidate;
            candidate = null;
            return true;
        }
        catch (Exception ex)
        {
            error = $"could not build the aero mesh ({ex.Message})";
            return false;
        }
        finally
        {
            candidate?.Dispose();
        }
    }

    /// <summary>
    /// Meshes the booster as finely as the game will mesh it once it flies alone, where the piece carries a control surface: marks its shape set the way KSAero marks the shape set Gather returns for a vehicle with surfaces, and mixes the mark into <paramref name="hash"/>. Main thread (the surfaces are collected from the vehicle). Returns whether the source was marked.
    ///
    /// WHY (2026-12-07, afc-guidance-aero-sweep-timing). KSAero meshes a vehicle that carries one of its fins or flaps at 32 panels across instead of stock's 8 (KSAero.SurfaceMeshing: a flap a few panels wide otherwise keeps half its area or less). It marks the shape set in a postfix on AeroMeshSource.Gather, and TryGather builds its source without Gather, so a finned booster or look-ahead piece was meshed at stock's width while the same craft, once separated, is meshed by Gather at KSAero's. The look-ahead tables adopted at staging for a finned first stage were 15 % off a fresh sweep of the separated craft in force and 1.1 m in centre of pressure; the craft that stayed, which had no fins, matched to the bit.
    ///
    /// HOW. KSAero's mark is a private ConditionalWeakTable keyed by the shape set, read by its prefix on AeroAssembly.Build, which every build of this source passes through (TryBuildHolder). Found by name, as KSAero finds ControlSurfaces.Register, so neither assembly references the other; without KSAero, or where its table has moved, nothing is marked and the booster is meshed at stock's width as before, logged once. The mark goes into the geometry key so a sweep saved from the coarser mesh (KsaAeroSweepStore) is not read back for the finer one.
    /// </summary>
    internal static bool MarkSurfaceMeshing(Vehicle vehicle, IReadOnlySet<Part> parts, AeroMeshSource source, ref ulong hash)
    {
        if (vehicle == null || source?.Shapes == null || !ControlSurfaces.Any)
            return false;
        var surfaces = new List<ControlSurface>();
        ControlSurfaces.Collect(vehicle, surfaces);
        bool carries = false;
        foreach (ControlSurface surface in surfaces)
        {
            if (parts.Contains(surface.Part.FullPart))
            {
                carries = true;
                break;
            }
        }
        if (!carries)
            return false;

        ConditionalWeakTable<AeroShapeSet, object>? marked = SurfaceMeshingMarks();
        if (marked == null)
        {
            AdvancedFlightComputer.Core.LogHelper.WarnOnce("afc-booster-surface-meshing",
                "[AFC] A booster carries control surfaces, but KSAero's surface meshing was not found: its aero mesh is built at stock's panel width, coarser than the game will mesh it once it separates.");
            return false;
        }
        marked.AddOrUpdate(source.Shapes, marked);
        hash = Mix(hash, 0x5346u); // "SF": a finer mesh of the same geometry
        if (hash == 0)
            hash = 1UL;
        return true;
    }

    private static ConditionalWeakTable<AeroShapeSet, object>? _surfaceMarks;
    private static bool _surfaceMarksSought;

    /// <summary>KSAero.SurfaceMeshing's table of marked shape sets, or null. Main thread.</summary>
    private static ConditionalWeakTable<AeroShapeSet, object>? SurfaceMeshingMarks()
    {
        if (_surfaceMarksSought)
            return _surfaceMarks;
        foreach (System.Reflection.Assembly assembly in AppDomain.CurrentDomain.GetAssemblies())
        {
            Type? type = assembly.GetType("KSAero.SurfaceMeshing", throwOnError: false);
            if (type == null)
                continue;
            // Only a found KSAero settles the search: AFC can be asked before KSAero has loaded.
            _surfaceMarksSought = true;
            _surfaceMarks = type.GetField("Marked", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Static)
                ?.GetValue(null) as ConditionalWeakTable<AeroShapeSet, object>;
            return _surfaceMarks;
        }
        return null;
    }

    private static void GetColliderPose(ColliderModule collider, double3 origin, doubleQuat stackToBooster,
        out Quaternion rotation, out Vector3 position)
    {
        double4x4 parent = collider.Parent.ComputeMatrixAsmb2VehicleAsmb();

        // SetRootPose keeps the detached root at the same position and removes its rotation.
        // Gather uses unit rows for the parent's rotation because the collider has its own scale.
        Vector3 x = Vector3.Normalize(new double3(parent.M11, parent.M12, parent.M13).Transform(stackToBooster).ToBepu());
        Vector3 y = Vector3.Normalize(new double3(parent.M21, parent.M22, parent.M23).Transform(stackToBooster).ToBepu());
        Vector3 z = Vector3.Normalize(new double3(parent.M31, parent.M32, parent.M33).Transform(stackToBooster).ToBepu());
        var basis = new Matrix4x4(x.X, x.Y, x.Z, 0f, y.X, y.Y, y.Z, 0f, z.X, z.Y, z.Z, 0f, 0f, 0f, 0f, 1f);
        Quaternion parentRotation = Quaternion.Normalize(Quaternion.CreateFromRotationMatrix(basis));
        var parentPosition = new double3(parent.M41, parent.M42, parent.M43);
        rotation = Quaternion.Concatenate(collider.Collider2PartAsmb.ToBepu(), parentRotation);
        position = (origin + (parentPosition - origin).Transform(stackToBooster)).ToBepu()
            + Vector3.Transform(collider.PositionPartAsmb.ToBepu(), parentRotation);
    }

    private static ulong Mix(ulong hash, uint value) => unchecked((hash ^ value) * 1099511628211UL);

    /// <summary>A name mixed in character by character: the same in every session, unlike string.GetHashCode.</summary>
    private static ulong MixText(ulong hash, string? text)
    {
        foreach (char c in text ?? "")
            hash = Mix(hash, c);
        return Mix(hash, (uint)(text?.Length ?? 0));
    }

    private static ulong MixFloat(ulong hash, float value) => Mix(hash, BitConverter.SingleToUInt32Bits(value));
}
