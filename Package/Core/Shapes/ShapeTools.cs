using System; using System.Numerics; using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>Small operations on shape handles for code that must not see the binding.</summary>
public static unsafe class ShapeTools
{
    public static void AddRef(IntPtr shape) { if (shape != IntPtr.Zero) JoltPhysics.Shape_AddRef(shape); }
    public static void Release(IntPtr shape) { if (shape != IntPtr.Zero) JoltPhysics.Shape_Release(shape); }
    public static float Volume(IntPtr shape) => JoltPhysics.Shape_GetVolume(shape);
    /// <summary>Index of the hit triangle in the indices the mesh shape was made from; -1 when the hit part is not a triangle mesh.</summary>
    public static int TriangleIndex(WorldContext context, in RayHit hit)
    {
        uint rest = 0; IntPtr shape = JoltPhysics.BodyInterface_GetShape(context.HitBodies, hit.Body.Value);
        IntPtr leaf = shape == IntPtr.Zero ? shape : JoltPhysics.Shape_GetLeafShape(shape, hit.SubShape, &rest);
        return leaf != IntPtr.Zero && JoltPhysics.Shape_GetSubType(leaf) == ShapeSubType.Mesh ? (int)JoltPhysics.MeshShape_GetTriangleUserData(leaf, rest) : -1;
    }
    /// <summary>Centre of mass in the shape's own space.</summary>
    public static Vector3 CenterOfMass(IntPtr shape) => JoltPhysics.Shape_GetCenterOfMass(shape).ToNumerics();
    /// <summary>World bounds of a shape whose own origin is at <paramref name="pose"/>.</summary>
    public static (Vector3 Min, Vector3 Max) Bounds(IntPtr shape, Pose pose)
    {
        Vec3 min, max; Vector3 center = pose.Position + Vector3.Transform(CenterOfMass(shape), pose.Rotation);
        JoltPhysics.Shape_GetWorldSpaceBounds(shape, Convert.ToMat44(center, pose.Rotation), Vector3.One.ToVec3(), &min, &max);
        return (min.ToNumerics(), max.ToNumerics());
    }

    // The one collider's own shape and world pose, for tests that must only see that collider. False when the part cannot be found.
    internal static bool TryPart(WorldContext context, ColliderId id, BodyId body, Pose bodyPose, out IntPtr shape, out Pose pose)
    {
        shape = IntPtr.Zero;
        pose = default;
        if (context == null || !body.IsValid) return false;
        shape = JoltPhysics.BodyInterface_GetShape(context.HitBodies, body.Value);
        if (shape == IntPtr.Zero) return false;

        // A single collider keeps the body's whole shape; the part is the body itself.
        ReadOnlySpan<ColliderId> ids = context.Colliders.IdsOf(body);
        if (ids.Length == 0) return false;
        int index = -1;
        for (int i = 0; i < ids.Length; i++)
            if (ids[i].Value == id.Value) { index = i; break; }
        if (index < 0) return false;
        if (ids.Length == 1 && context.Colliders.Resolve(body, 0).Value == id.Value)
        {
            pose = bodyPose;
            return true;
        }

        // A compound body: unwrap decorators (only an offset centre of mass sits here) down to the compound.
        IntPtr compound = shape;
        for (int guard = 0; guard < 16 && JoltPhysics.Shape_GetType(compound) == ShapeType.Decorated; guard++)
        {
            compound = JoltPhysics.DecoratedShape_GetInnerShape(compound);
            if (compound == IntPtr.Zero) return false;
        }
        if (JoltPhysics.Shape_GetType(compound) != ShapeType.Compound) return false;
        if (index >= JoltPhysics.CompoundShape_GetNumSubShapes(compound)) return false;

        IntPtr child = JoltPhysics.CompoundShape_GetSubShape(compound, index);
        if (child == IntPtr.Zero) return false;
        Vector3 childPos = JoltPhysics.CompoundShape_GetSubShapePosition(compound, index).ToNumerics();
        Quaternion childRot = JoltPhysics.CompoundShape_GetSubShapeRotation(compound, index).ToNumerics();
        if (!float.IsFinite(childPos.X) || !float.IsFinite(childPos.Y) || !float.IsFinite(childPos.Z)
            || !float.IsFinite(childRot.X) || !float.IsFinite(childRot.Y) || !float.IsFinite(childRot.Z) || !float.IsFinite(childRot.W))
            return false;

        // Jolt stores a child by its centre of mass relative to the compound's, so rebuild the child's origin from those.
        Vector3 compoundCom = CenterOfMass(compound);
        Vector3 childCom = CenterOfMass(child);
        Vector3 childCentre = compoundCom + childPos;
        Vector3 childOrigin = childCentre - Vector3.Transform(childCom, childRot);
        Quaternion rotation = bodyPose.Rotation * childRot;
        Vector3 position = bodyPose.Position + Vector3.Transform(childOrigin, bodyPose.Rotation);
        // The body sits at its pose origin; a decorator above the compound only shifts the centre of mass, not this origin.
        shape = child;
        pose = new Pose(position, rotation);
        return true;
    }
}
