using System;
using N = System.Numerics;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>Shapes of box, capsule and sphere queries, borrowed per thread from ThreadShapes.</summary>
internal static class QueryShapes
{
    public static IntPtr Box(Vector3 halfExtents)
        => ThreadShapes.Box(new N.Vector3(Math.Abs(halfExtents.x), Math.Abs(halfExtents.y), Math.Abs(halfExtents.z)));

    /// <summary>Capsule between the centres of its two end spheres. Pose holds its middle and direction.</summary>
    public static IntPtr Capsule(Vector3 point1, Vector3 point2, float radius, out Pose pose)
    {
        float r = Math.Abs(radius);
        N.Vector3 centre = (point1 + point2).ToCore() * 0.5f;
        N.Vector3 axis = (point2 - point1).ToCore();
        float length = axis.Length();

        if (length < 1e-6f || !float.IsFinite(length))
        {
            pose = new Pose(centre, N.Quaternion.Identity);
            return ThreadShapes.Sphere(r);
        }

        pose = new Pose(centre, RotationFromY(axis / length));
        return ThreadShapes.Capsule(length, r);
    }

    public static IntPtr Sphere(float radius) => ThreadShapes.Sphere(Math.Abs(radius));

    /// <summary>Rotation that turns Y onto dir. The opposite direction takes a half turn around X, where the general formula degenerates.</summary>
    static N.Quaternion RotationFromY(N.Vector3 dir)
    {
        N.Vector3 up = N.Vector3.UnitY;
        float dot = N.Vector3.Dot(up, dir);
        if (dot < -0.999999f)
            return N.Quaternion.CreateFromAxisAngle(N.Vector3.UnitX, MathF.PI);

        N.Vector3 q = N.Vector3.Cross(up, dir);
        return N.Quaternion.Normalize(new N.Quaternion(q.X, q.Y, q.Z, 1f + dot));
    }

    /// <summary>(0,0,0,0), C#'s default argument, means no rotation.</summary>
    public static Quaternion Orientation(Quaternion q)
        => q == default ? Quaternion.identity : q;
}
