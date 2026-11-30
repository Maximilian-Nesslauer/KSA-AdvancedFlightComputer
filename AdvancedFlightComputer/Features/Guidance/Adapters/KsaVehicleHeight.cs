#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System;
using System.Collections.Generic;
using BepuPhysics.Collidables;
using BoundingBox = BepuUtilities.BoundingBox;
using Brutal.Numerics;
using KSA;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// Measures how far the vehicle's lowest touchdown point sits below its centre of mass, along the thrust axis. That is the height the centre of mass has above the ground when the craft stands upright on its legs, which is what every landing mode's "vehicle height" means.
///  THIS IS A MEASUREMENT OF THE COLLIDERS, not of the meshes: the colliders are what the physics step lands on (the terrain-contact flag fires on a Bepu contact), so they are what "on the ground" means. Each collider's own Bepu shape is bounded at its live pose, so a sphere foot, a capsule strut and a box base each give their exact lowest point.
///  LANDING LEGS ARE MEASURED DEPLOYED, whatever they are doing now. KSA only ever poses a leg's subparts (and so its colliders) at the animation's CURRENT time, so a stowed leg reports its stowed geometry, and a height measured from it would be the engine bell's. Every landing leg (KsaLandingLegs, the same legs a landing deploys) is re-posed here at its deployed end - the same keyframe evaluation KeyframeAnimationModule.ApplyAnimationTransforms uses, without writing anything back to the part. Every other deployable part, such as a ramp, a dish or a bay door, is measured where it is, because a landing does not deploy it.
///  The centre of mass is read live: it climbs the vehicle as the propellant drains, and the height with it.
/// </summary>
public static class KsaVehicleHeight
{
    /// <summary>A collider in its deployed pose seen along the thrust axis: its centre in metres off the axis through the centre of mass, along the model X and Y axes, the half extent of its bounds along them, and the depth of its lowest point under the centre of mass.</summary>
    public readonly record struct Footprint(double X, double Y, double HalfX, double HalfY, double DepthM);

    public readonly struct Result(double deployedM, double currentM, int colliders, int deployables, int stowed,
                                  TouchdownContact.FootPoint[] footPoints, Footprint[] footprints)
    {
        /// <summary>Each collider in its deployed pose as a point that can meet the ground: its outer edge from the thrust axis through the centre of mass, and the depth of its lowest point under the centre of mass. The ground under a craft on a slope is not at one height, so the first contact needs both (TouchdownContact).</summary>
        public readonly TouchdownContact.FootPoint[] FootPoints = footPoints;

        /// <summary>The same colliders with their place around the axis, for the polygon the craft stands on (SiteSlope.Stance).</summary>
        public readonly Footprint[] Footprints = footprints;

        /// <summary>CoM to lowest point with every deployable at its deployed end, m. The touchdown height.</summary>
        public readonly double DeployedM = deployedM;

        /// <summary>CoM to lowest point with every part where it is right now, m.</summary>
        public readonly double CurrentM = currentM;

        public readonly int Colliders = colliders;

        /// <summary>Landing legs found (KsaLandingLegs).</summary>
        public readonly int Deployables = deployables;

        /// <summary>Of those, how many are not at their deployed end and not on their way there.</summary>
        public readonly int Stowed = stowed;

        /// <summary>CoM to the highest point along the thrust axis with every part where it is now, m (a catch's hull above its CoM: CatchCorridor.cs CatchHull).</summary>
        public double TopM { get; init; }

        /// <summary>The farthest any collider reaches from the thrust axis through the CoM with every part where it is now, m (a catch's hull radius, flaps and fins included).</summary>
        public double RadiusM { get; init; }

        /// <summary>
        /// Each collider, in its pose now and deployed, as a span along the thrust axis from the CoM and its reach off the axis: the farthest of its bounds' faces
        /// along the model X and Y axes, which is a round section's radius (not the bounds' corner, which RadiusM takes). A catch grows each hull point's keep-outs
        /// by the reach there (CatchCorridorBuilder.PointRadii).
        /// </summary>
        public HullSection[] Sections { get; init; }
    }

    private readonly struct Pose(double3 position, doubleQuat rotation, double4x4 matrix)
    {
        public readonly double3 Position = position;
        public readonly doubleQuat Rotation = rotation;
        public readonly double4x4 Matrix = matrix;
    }

    private readonly struct LocalPose(double3 position, doubleQuat rotation, double3 scale)
    {
        public readonly double3 Position = position;
        public readonly doubleQuat Rotation = rotation;
        public readonly double3 Scale = scale;
    }

    /// <summary>False when the vehicle has no collider to measure, or the result is not finite.</summary>
    public static bool TryMeasure(Vehicle vehicle, out Result result)
    {
        result = default;
        PartTree tree = vehicle?.Parts;
        if (tree == null)
            return false;

        Span<ColliderModule> colliders = tree.Modules.Get<ColliderModule>();
        if (colliders.Length == 0)
            return false;

        // Model +Z: the thrust axis, pointing up the vehicle. The same axis the 6-DOF plan's terminal attitude stands upright on, so "height" here is height in the attitude it lands in.
        KsaFrameBridge.BodyAxes(vehicle, out double3 mx, out double3 my, out double3 mz);
        float3 comF = vehicle.CenterOfMassAsmbF;
        var com = new double3(comF.X, comF.Y, comF.Z);
        double comUp = double3.Dot(com, mz);

        var deployed = new Dictionary<Part, LocalPose>();
        int deployables = 0, stowed = 0;
        foreach (KeyframeAnimationModule anim in tree.Modules.Get<KeyframeAnimationModule>())
        {
            if (!KsaLandingLegs.IsLeg(anim))
                continue;
            deployables++;
            if (!KsaLandingLegs.DeployCommanded(anim))
                stowed++;

            ReadOnlySpan<Part> subParts = anim.Parent.SubParts;
            for (int i = 0; i < subParts.Length; i++)
            {
                Part sub = subParts[i];
                if (!anim.Shared.PartLookup.TryGetValue(sub.Id, out KeyframeAnimationData.AnimatedPart animated))
                    continue;
                float4x4 m = anim.Shared.EvaluateWorldMatrix(animated, anim.Shared.Duration);
                float4x4.Decompose(m, out float3 scale, out floatQuat rotation, out float3 translation);
                deployed[sub] = new LocalPose(double3.Unpack(in translation), doubleQuat.Unpack(in rotation), double3.Unpack(in scale));
            }
        }

        var poses = new Dictionary<Part, Pose>();
        Shapes shapes = ConstraintSim.ReadOnlyShapes;
        double lowestNow = double.PositiveInfinity, lowestDeployed = double.PositiveInfinity, highestNow = double.NegativeInfinity, radiusNow = 0.0;
        int measured = 0;
        var feet = new List<TouchdownContact.FootPoint>(colliders.Length);
        var prints = new List<Footprint>(colliders.Length);
        var sections = new List<HullSection>(2 * colliders.Length);
        foreach (ColliderModule c in colliders)
        {
            if (c?.Parent == null || !c.Handle.Exists)
                continue;

            // Current pose: exactly what the game hands Bepu (Vehicle.UpdateColliderCompoundLeaves).
            double lowNow = ColliderLowest(shapes, c, c.PositionVehicleAsmb, c.Collider2VehicleAsmb, mx, my, mz, out double reachNow, out double halfXNow, out double halfYNow, out double highNow);
            double3 nowFromCom = c.PositionVehicleAsmb - com;
            double nowX = double3.Dot(nowFromCom, mx), nowY = double3.Dot(nowFromCom, my);

            // Deployed pose: the same composition, through the re-posed subparts.
            Pose p = PoseOf(c.Parent, deployed, poses);
            double3 pos = c.PositionPartAsmb.Transform(p.Rotation) + p.Position;
            doubleQuat rot = c.Collider2PartAsmb.Concatenate(p.Rotation);
            double lowDep = ColliderLowest(shapes, c, pos, rot, mx, my, mz, out double reach, out double halfX, out double halfY, out double highDep);

            if (!double.IsFinite(lowNow) || !double.IsFinite(lowDep))
                continue;
            lowestNow = Math.Min(lowestNow, lowNow);
            lowestDeployed = Math.Min(lowestDeployed, lowDep);
            if (double.IsFinite(highNow))
                highestNow = Math.Max(highestNow, highNow);
            radiusNow = Math.Max(radiusNow, Math.Sqrt(nowX * nowX + nowY * nowY) + reachNow);
            double3 fromCom = pos - com;
            double x = double3.Dot(fromCom, mx), y = double3.Dot(fromCom, my);
            if (double.IsFinite(highNow))
                sections.Add(new HullSection(lowNow - comUp, highNow - comUp, FaceReach(nowX, nowY, halfXNow, halfYNow)));
            if (double.IsFinite(highDep))
                sections.Add(new HullSection(lowDep - comUp, highDep - comUp, FaceReach(x, y, halfX, halfY)));
            double offAxis = Math.Sqrt(x * x + y * y);
            feet.Add(new TouchdownContact.FootPoint(offAxis + reach, comUp - lowDep));
            prints.Add(new Footprint(x, y, halfX, halfY, comUp - lowDep));
            measured++;
        }

        if (measured == 0)
            return false;
        result = new Result(comUp - lowestDeployed, comUp - lowestNow, measured, deployables, stowed, feet.ToArray(), prints.ToArray())
        {
            TopM = double.IsFinite(highestNow) ? highestNow - comUp : 0.0,
            RadiusM = radiusNow,
            Sections = sections.ToArray(),
        };
        return double.IsFinite(result.DeployedM) && result.DeployedM > 0.0;
    }

    // How far a collider's bounds reach off the axis along the model X and Y axes: a round section centred on the axis gives its radius.
    private static double FaceReach(double x, double y, double halfX, double halfY)
        => Math.Max(Math.Max(Math.Abs(x - halfX), Math.Abs(x + halfX)), Math.Max(Math.Abs(y - halfY), Math.Abs(y + halfY)));

    // Lowest point of one collider along +mz, in the vehicle assembly frame's units, and through lateralReach how far the corners of its bounds reach sideways from its own position. The collider's axes are carried into the model frame by transforming basis vectors with KSA's own Transform - the KsaFrameBridge rule, so no quaternion convention is assumed - and Bepu then bounds the shape exactly at that orientation; the Z of its box is the support along the thrust axis.
    private static double ColliderLowest(Shapes shapes, ColliderModule c, double3 positionAsmb, doubleQuat collider2Asmb,
                                         double3 mx, double3 my, double3 mz, out double lateralReach, out double halfX, out double halfY, out double highest)
    {
        double3 ax = new double3(1, 0, 0).Transform(collider2Asmb);
        double3 ay = new double3(0, 1, 0).Transform(collider2Asmb);
        double3 az = new double3(0, 0, 1).Transform(collider2Asmb);
        // System.Numerics is row-vector: row i is the image of basis vector i.
        var basis = new System.Numerics.Matrix4x4(
            (float)double3.Dot(ax, mx), (float)double3.Dot(ax, my), (float)double3.Dot(ax, mz), 0f,
            (float)double3.Dot(ay, mx), (float)double3.Dot(ay, my), (float)double3.Dot(ay, mz), 0f,
            (float)double3.Dot(az, mx), (float)double3.Dot(az, my), (float)double3.Dot(az, mz), 0f,
            0f, 0f, 0f, 1f);
        System.Numerics.Quaternion q = System.Numerics.Quaternion.Normalize(System.Numerics.Quaternion.CreateFromRotationMatrix(basis));
        shapes.UpdateBounds(System.Numerics.Vector3.Zero, q, c.Handle, out BoundingBox bounds);
        halfX = Math.Max(Math.Abs(bounds.Min.X), Math.Abs(bounds.Max.X));
        halfY = Math.Max(Math.Abs(bounds.Min.Y), Math.Abs(bounds.Max.Y));
        lateralReach = Math.Sqrt(halfX * halfX + halfY * halfY);
        highest = double3.Dot(positionAsmb, mz) + bounds.Max.Z;
        return double3.Dot(positionAsmb, mz) + bounds.Min.Z;
    }

    // A part's pose in the vehicle assembly frame, with any re-posed animated subpart substituted for its live local transform. Mirrors Part.PositionVehicleAsmb / Asmb2VehicleAsmb / MatrixAsmb2VehicleAsmb, so a part with nothing re-posed above it comes out exactly as the game has it.
    private static Pose PoseOf(Part part, Dictionary<Part, LocalPose> deployed, Dictionary<Part, Pose> cache)
    {
        if (cache.TryGetValue(part, out Pose cached))
            return cached;

        Pose pose;
        if (!part.IsSubPart)
        {
            pose = new Pose(part.PositionVehicleAsmb, part.Asmb2VehicleAsmb, part.MatrixAsmb2VehicleAsmb);
        }
        else
        {
            Pose parent = PoseOf(part.PartParent, deployed, cache);
            double3 position, scale;
            doubleQuat rotation;
            if (deployed.TryGetValue(part, out LocalPose local))
            {
                position = local.Position;
                rotation = local.Rotation;
                scale = local.Scale;
            }
            else
            {
                position = part.PositionParentAsmb;
                rotation = part.Asmb2ParentAsmb;
                scale = part.Scale;
            }
            double4x4 localMatrix = double4x4.CreateScale(scale) * double4x4.CreateFromQuaternion(rotation) * double4x4.CreateTranslation(position);
            pose = new Pose(position.Transform(parent.Matrix), doubleQuat.Concatenate(rotation, parent.Rotation), localMatrix * parent.Matrix);
        }
        cache[part] = pose;
        return pose;
    }
}
