using System;
using System.Buffers;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>Convex hull and triangle mesh shapes from vertex data; callable from any thread, the caller owns the returned shape.</summary>
public static class MeshShapes
{
    public static unsafe IntPtr ConvexHull(ReadOnlySpan<Vector3> points, Vector3 scale)
    {
        if (points.Length < 4)
            throw new ArgumentException("A convex hull needs at least 4 points.", nameof(points));

        Vec3[] buffer = ArrayPool<Vec3>.Shared.Rent(points.Length);
        try
        {
            for (int i = 0; i < points.Length; i++)
                buffer[i] = (points[i] * scale).ToVec3();

            IntPtr shape;
            fixed (Vec3* p = buffer)
                shape = JoltPhysics.ConvexHullShape_Create(p, points.Length, 0.02f);
            if (shape == IntPtr.Zero)
                throw new InvalidOperationException($"Jolt failed to create a convex hull shape: {JoltRuntime.LastError()}");
            return shape;
        }
        finally
        {
            ArrayPool<Vec3>.Shared.Return(buffer);
        }
    }

    public static unsafe IntPtr Mesh(ReadOnlySpan<Vector3> vertices, ReadOnlySpan<int> indices, Vector3 scale)
    {
        if (indices.Length % 3 != 0)
            throw new ArgumentException("The index count must be a multiple of 3.", nameof(indices));
        for (int i = 0; i < indices.Length; i++)
        {
            int index = indices[i];
            if ((uint)index >= (uint)vertices.Length)
                throw new ArgumentException($"Index {index} at position {i} is out of range for {vertices.Length} vertices.", nameof(indices));
        }

        Vec3[] verts = ArrayPool<Vec3>.Shared.Rent(vertices.Length);
        IndexedTriangle[] tris = ArrayPool<IndexedTriangle>.Shared.Rent(indices.Length / 3);
        try
        {
            for (int i = 0; i < vertices.Length; i++)
                verts[i] = (vertices[i] * scale).ToVec3();

            // An odd number of mirrored axes flips every face, so swap the 2nd and 3rd index to keep faces pointing outward.
            bool flip = (scale.X < 0f) ^ (scale.Y < 0f) ^ (scale.Z < 0f);
            int triCount = 0;
            for (int i = 0; i < indices.Length; i += 3)
            {
                Vector3 a = verts[indices[i]].ToNumerics();
                Vector3 b = verts[indices[i + 1]].ToNumerics();
                Vector3 c = verts[indices[i + 2]].ToNumerics();
                if (Vector3.Cross(b - a, c - a).LengthSquared() < 1e-16f)
                    continue;
                tris[triCount++] = new IndexedTriangle
                {
                    I1 = (uint)indices[i],
                    I2 = (uint)(flip ? indices[i + 2] : indices[i + 1]),
                    I3 = (uint)(flip ? indices[i + 1] : indices[i + 2]),
                    UserData = (uint)(i / 3), // Jolt reorders triangles; this finds the original one after a hit
                };
            }
            if (triCount == 0)
                throw new ArgumentException("No non-degenerate triangles remain.", nameof(indices));

            IntPtr shape;
            fixed (Vec3* vp = verts)
            fixed (IndexedTriangle* tp = tris)
            {
                IntPtr settings = JoltPhysics.MeshShapeSettings_Create2(vp, (uint)vertices.Length, tp, (uint)triCount);
                // JoltC bug: the handle is a wrapper whose first field points to the settings, but this setter writes into what it gets
                // as if it were the settings themselves. On the handle it would damage the heap. Once JoltC fixes it, this line crashes at
                // once in the tests: then pass the handle.
                JoltPhysics.MeshShapeSettings_SetPerTriangleUserData(*(IntPtr*)settings, 1);
                shape = JoltPhysics.MeshShapeSettings_CreateShape(settings);
                JoltPhysics.MeshShapeSettings_Destroy(settings);
            }
            if (shape == IntPtr.Zero)
                throw new InvalidOperationException($"Jolt failed to create a mesh shape: {JoltRuntime.LastError()}");
            return shape;
        }
        finally
        {
            ArrayPool<Vec3>.Shared.Return(verts);
            ArrayPool<IndexedTriangle>.Shared.Return(tris);
        }
    }
}
