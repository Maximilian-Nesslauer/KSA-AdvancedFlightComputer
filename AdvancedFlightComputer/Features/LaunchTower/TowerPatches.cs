using System.Diagnostics.CodeAnalysis;
using System.Numerics;
using System.Runtime.CompilerServices;
using AdvancedFlightComputer.Core;
using Brutal.Logging;
using Brutal.Numerics;
using HarmonyLib;
using KSA;
using KSA.Aero;

namespace AdvancedFlightComputer.Features.LaunchTower;

/// <summary>
/// The two Harmony patches of the launch towers, and their hit counters. The counters are written on whatever thread
/// the patched method runs on and logged once each from the main thread (<see cref="LogFirstHits"/>), so the log
/// shows that each patch took effect.
/// </summary>
internal static class TowerPatches
{
    private static long _wakeHits;
    private static long _gatherHits;
    private static int _wakeLogged;
    private static int _gatherLogged;

    internal static long WakeHits => Interlocked.Read(ref _wakeHits);

    internal static long GatherHits => Interlocked.Read(ref _gatherHits);

    internal static void ApplyWake(Harmony harmony)
        => harmony.Patch(GameReflection.KeyframeAnimationModule_AnyAnimating!,
            postfix: new HarmonyMethod(typeof(TowerWakePatch), nameof(TowerWakePatch.Postfix)));

    internal static void ApplyAero(Harmony harmony)
        => harmony.Patch(GameReflection.AeroMeshSource_Gather!,
            postfix: new HarmonyMethod(typeof(TowerAeroPatch), nameof(TowerAeroPatch.Postfix)) { priority = Priority.First });

    internal static void NoteWakeHit() => Interlocked.Increment(ref _wakeHits);

    internal static void NoteGatherHit() => Interlocked.Increment(ref _gatherHits);

    /// <summary>Main thread: one line for the first hit of each patch.</summary>
    internal static void LogFirstHits()
    {
        if (Volatile.Read(ref _wakeLogged) == 0 && WakeHits > 0 && Interlocked.Exchange(ref _wakeLogged, 1) == 0)
            DefaultCategory.Log.Info("[AFC] Launch towers: the wake patch keeps a moving tower off rails (first hit).");
        if (Volatile.Read(ref _gatherLogged) == 0 && GatherHits > 0 && Interlocked.Exchange(ref _gatherLogged, 1) == 0)
            DefaultCategory.Log.Info("[AFC] Launch towers: a tower craft got its one-collider aero source (first hit).");
    }

    internal static void Reset()
    {
        Interlocked.Exchange(ref _wakeHits, 0);
        Interlocked.Exchange(ref _gatherHits, 0);
        Interlocked.Exchange(ref _wakeLogged, 0);
        Interlocked.Exchange(ref _gatherLogged, 0);
    }
}

/// <summary>
/// A postfix on <see cref="KeyframeAnimationModule.AnyAnimating"/>, which PhysicsBubble asks on the vehicle workers
/// whether a craft must stay off rails, as stock does for a playing part animation. It turns false into true for the
/// trees in <see cref="TowerActuators.Awake"/> and leaves every other answer alone. The set holds trees and the
/// postfix reads their States at call time, because a tree replaces its States when it rebuilds.
/// </summary>
internal static class TowerWakePatch
{
    internal static void Postfix(ModuleStateList states, ref bool __result)
    {
        if (__result)
            return;
        PartTree[] awake = Volatile.Read(ref TowerActuators.Awake);
        for (int i = 0; i < awake.Length; i++)
        {
            if (ReferenceEquals(awake[i].States, states))
            {
                __result = true;
                TowerPatches.NoteWakeHit();
                return;
            }
        }
    }
}

/// <summary>
/// A first-priority postfix on <see cref="AeroMeshSource.Gather"/>. A tree made only of declared tower parts (the
/// tower craft) gets a source built from one small collider of the tower that no actuator moves, instead of every
/// collider of a 150 m lattice, so PartTree.RefreshAerodynamics builds a trivial mesh and the first awake step's
/// AwaitAerodynamics is cheap. Every other tree keeps the stock source. The pose of the one collider is composed as
/// stock Gather composes it.
/// </summary>
internal static class TowerAeroPatch
{
    internal static void Postfix(PartTree tree, ref AeroMeshSource __result)
    {
        try
        {
            if (!TowerRegistry.OnlyTowers(tree) || !TryTrivialSource(tree, out AeroMeshSource? trivial))
                return;
            __result = trivial;
            TowerPatches.NoteGatherHit();
        }
        catch (Exception ex)
        {
            // The stock source stands: a costly mesh is better than none.
            LogHelper.WarnOnce("launch-tower-gather:" + ex.GetType().Name, $"[AFC] Launch towers: the tower aero source could not be built, so the tower keeps its full mesh: {ex.Message}");
        }
    }

    private static bool TryTrivialSource(PartTree tree, [NotNullWhen(true)] out AeroMeshSource? source)
    {
        source = null;
        var names = new List<string>();
        ColliderModule? best = null;
        int bestIndex = -1;
        double bestVolume = double.PositiveInfinity;
        ReadOnlySpan<Part> parts = tree.Parts;
        for (int i = 0; i < parts.Length; i++)
        {
            Part part = parts[i];
            if (part.IsSubPart)
                continue;
            int index = names.Count;
            names.Add(part.Template.Id);
            TowerState? state = TowerState.Existing(part);
            Span<ColliderModule> colliders = part.SubtreeModules.Get<ColliderModule>();
            for (int k = 0; k < colliders.Length; k++)
            {
                ColliderModule c = colliders[k];
                if (state != null && Array.IndexOf(state.Subparts, c.Parent) >= 0)
                    continue;
                double volume = c.VolumeCubicMetres;
                if (double.IsFinite(volume) && volume > 0.0 && volume < bestVolume)
                {
                    best = c;
                    bestIndex = index;
                    bestVolume = volume;
                }
            }
        }
        if (best == null)
            return false;

        // As stock Gather: the parent's unit axes give the orientation (the collider has its own scale), then the collider's own place in the part.
        double4x4 m = best.Parent.ComputeMatrixAsmb2VehicleAsmb();
        Vector3 x = Vector3.Normalize(new Vector3((float)m.M11, (float)m.M12, (float)m.M13));
        Vector3 y = Vector3.Normalize(new Vector3((float)m.M21, (float)m.M22, (float)m.M23));
        Vector3 z = Vector3.Normalize(new Vector3((float)m.M31, (float)m.M32, (float)m.M33));
        var basis = new Matrix4x4(x.X, x.Y, x.Z, 0f, y.X, y.Y, y.Z, 0f, z.X, z.Y, z.Z, 0f, 0f, 0f, 0f, 1f);
        Quaternion parentRotation = Quaternion.Normalize(Quaternion.CreateFromRotationMatrix(basis));
        var parentPosition = new Vector3((float)m.M41, (float)m.M42, (float)m.M43);
        Quaternion rotation = Quaternion.Concatenate(best.Collider2PartAsmb.ToBepu(), parentRotation);
        Vector3 position = parentPosition + Vector3.Transform(best.PositionPartAsmb.ToBepu(), parentRotation);
        float scale = (float)best.Scale;
        if (!(scale > 0f) || !float.IsFinite(scale) || !float.IsFinite(rotation.LengthSquared()) || !float.IsFinite(position.LengthSquared()))
            return false;

        var builder = new AeroShapeSetBuilder();
        if (!builder.TryAdd(best.ShapeTemplate, scale, rotation, position, bestIndex))
            return false;
        AeroShapeSet shapes = builder.Build();
        if (shapes.Count == 0)
            return false;

        // The same inputs give the same hash, so AerodynamicsBuilder sees an unchanged tower as up to date. TryAdd uses shared hulls, so the source has no hull pool to clear.
        ulong hash = Mix(Mix(14695981039346656037UL, (uint)names.Count), unchecked((uint)RuntimeHelpers.GetHashCode(best.ShapeTemplate)));
        hash = MixFloat(hash, scale);
        hash = MixFloat(MixFloat(MixFloat(MixFloat(hash, rotation.X), rotation.Y), rotation.Z), rotation.W);
        hash = MixFloat(MixFloat(MixFloat(hash, position.X), position.Y), position.Z);
        source = new AeroMeshSource(shapes, names.ToArray(), hash == 0 ? 1UL : hash);
        return true;
    }

    private static ulong Mix(ulong hash, uint value) => unchecked((hash ^ value) * 1099511628211UL);

    private static ulong MixFloat(ulong hash, float value) => Mix(hash, BitConverter.SingleToUInt32Bits(value));
}
