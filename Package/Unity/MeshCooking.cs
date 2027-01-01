using System;
using System.Collections.Generic;
using Unity.Collections;
using UnityEngine;
using UnityEngine.Rendering;
using NVector3 = System.Numerics.Vector3;
namespace AxlePhysics.Unity;

/// <summary>Turns Unity meshes into shared physics shapes, cooked on worker threads.</summary>
internal static class MeshCooking
{
    static readonly CookedAssets _assets = new("MeshCollider");

    // The last copied mesh, reused when the next request is for the same mesh number.
    static ulong _copiedId;
    static NVector3[] _copiedVertices;
    static int[] _copiedIndices;

    /// <summary>Main thread. Copies the mesh data and starts cooking if this mesh, scale and kind is not cooked yet.</summary>
    public static void Prewarm(Mesh mesh, Vector3 scale, bool convex)
    {
        _ = PhysicsRuntime.World;
        if (mesh == null || !mesh.isReadable) return;
        ShapeKey key = _assets.KeyOf(EntityId.ToULong(mesh.GetEntityId()), scale.ToCore(), convex);
        if (!_assets.Start(key) || !CheckUsable(key, mesh, convex)) return;
        var (vertices, indices) = CopyMesh(mesh);
        NVector3 coreScale = scale.ToCore();
        _assets.Cook(key, () => Cook(vertices, indices, coreScale, convex));
    }

    /// <summary>Main thread. Waits if needed. Adds one reference for the caller; zero when the mesh cannot be used.</summary>
    public static IntPtr Get(Mesh mesh, Vector3 scale, bool convex)
    {
        if (mesh == null) return IntPtr.Zero;
        if (!mesh.isReadable)
        {
            ReportOnce(mesh, "is not readable; enable Read/Write in its import settings");
            return IntPtr.Zero;
        }
        ShapeKey key = _assets.KeyOf(EntityId.ToULong(mesh.GetEntityId()), scale.ToCore(), convex);
        if (_assets.IsFailed(key)) return IntPtr.Zero;
        _ = PhysicsRuntime.World;
        // Cooked right here unless Prewarm started it: waiting for a pool task just queued could wait for a busy pool.
        if (_assets.Start(key) && !CheckUsable(key, mesh, convex)) return IntPtr.Zero;
        if (_assets.TryGet(key, () => CookFor(key, mesh, scale, convex), out IntPtr shape, out Exception error))
            return shape;
        ReportOnce(mesh, $"could not be cooked ({(convex ? "convex" : "non-convex")}): {error.Message}");
        return IntPtr.Zero;
    }

    /// <summary>Main thread. The mesh's vertices changed: the next Get cooks again. Also clears cached copies and failures for the mesh.</summary>
    public static void Invalidate(Mesh mesh)
    {
        if (mesh == null) return;
        ulong id = EntityId.ToULong(mesh.GetEntityId());
        _assets.Invalidate(id);
        if (_copiedId == id) { _copiedId = 0UL; _copiedVertices = null; _copiedIndices = null; }
    }

    public static void Clear()
    {
        _assets.Clear();
        _copiedId = 0UL;
        _copiedVertices = null;
        _copiedIndices = null;
    }

    // Copy on the main thread; reuses the kept copy when it is for this mesh number.
    static (NVector3[] Vertices, int[] Indices) CopyMesh(Mesh mesh)
    {
        ulong id = EntityId.ToULong(mesh.GetEntityId());
        if (_copiedVertices != null && id == _copiedId && _copiedId != 0UL)
            return (_copiedVertices, _copiedIndices);
        NVector3[] vertices;
        int[] indices;
        using (var data = Mesh.AcquireReadOnlyMeshData(mesh))
        {
            var md = data.Length > 0 ? data[0] : default(Mesh.MeshData);
            vertices = new NVector3[md.vertexCount];
            var vertexBuffer = new NativeArray<Vector3>(md.vertexCount, Allocator.TempJob);
            try
            {
                md.GetVertices(vertexBuffer);
                for (int i = 0; i < vertexBuffer.Length; i++) vertices[i] = vertexBuffer[i].ToCore();
            }
            finally { vertexBuffer.Dispose(); }
            var indexList = new List<int>();
            for (int s = 0; s < md.subMeshCount; s++)
            {
                SubMeshDescriptor sub = md.GetSubMesh(s);
                if (sub.topology != MeshTopology.Triangles || sub.indexCount == 0) continue;
                var indexBuffer = new NativeArray<int>(sub.indexCount, Allocator.TempJob);
                try
                {
                    md.GetIndices(indexBuffer, s, true);
                    for (int i = 0; i < indexBuffer.Length; i++) indexList.Add(indexBuffer[i]);
                }
                finally { indexBuffer.Dispose(); }
            }
            indices = indexList.ToArray();
        }
        _copiedId = id;
        _copiedVertices = vertices;
        _copiedIndices = indices;
        return (vertices, indices);
    }

    static bool CheckUsable(ShapeKey key, Mesh mesh, bool convex)
    {
        var (vertices, indices) = CopyMesh(mesh);
        if (IsUsable(vertices, indices, convex)) return true;
        _assets.Fail(key);
        ReportOnce(mesh, convex ? $"has {vertices.Length} vertices, fewer than 4 for a convex hull" : "has no triangles");
        return false;
    }

    static bool IsUsable(NVector3[] vertices, int[] indices, bool convex)
    {
        if (convex) return vertices.Length >= 4;
        return indices.Length >= 3;
    }

    static IntPtr CookFor(ShapeKey key, Mesh mesh, Vector3 scale, bool convex)
    {
        var (vertices, indices) = CopyMesh(mesh);
        return Cook(vertices, indices, scale.ToCore(), convex);
    }

    static void ReportOnce(Mesh mesh, string reason)
    {
        ulong id = mesh == null ? 0UL : EntityId.ToULong(mesh.GetEntityId());
        string name = mesh == null ? "<null mesh>" : $"'{mesh.name}'";
        _assets.ReportOnce(id, $"mesh {name} {reason}");
    }

    // Runs off the main thread: captures only the copied arrays, scale and flag.
    static IntPtr Cook(NVector3[] vertices, int[] indices, NVector3 coreScale, bool convex)
    {
        if (convex)
        {
            try { return MeshShapes.ConvexHull(vertices, coreScale); }
            catch (Exception)
            {
                if (!TryThicken(vertices, out NVector3[] thickened)) throw;
                return MeshShapes.ConvexHull(thickened, coreScale);
            }
        }
        return MeshShapes.Mesh(vertices, indices, coreScale);
    }

    // A flat mesh has a degenerate hull: lift each point off the plane by a small amount and try again.
    static bool TryThicken(NVector3[] points, out NVector3[] thickened)
    {
        thickened = null;
        if (points.Length < 4) return false;
        NVector3 a = points[0];
        NVector3 ab = NVector3.Zero, ac = NVector3.Zero;
        float longest = 0f;
        int bIndex = -1, cIndex = -1;
        for (int i = 1; i < points.Length; i++)
        {
            float length = (points[i] - a).LengthSquared();
            if (length > longest) { longest = length; bIndex = i; }
        }
        if (bIndex < 0) return false;
        ab = points[bIndex] - a;
        float bestArea = 0f;
        for (int i = 0; i < points.Length; i++)
        {
            if (i == 0 || i == bIndex) continue;
            float area = NVector3.Cross(ab, points[i] - a).LengthSquared();
            if (area > bestArea) { bestArea = area; cIndex = i; }
        }
        if (cIndex < 0 || bestArea <= 1e-18f) return false;
        ac = points[cIndex] - a;
        NVector3 normal = NVector3.Cross(ab, ac);
        float normalLength = normal.Length();
        if (normalLength <= 0f || float.IsNaN(normalLength)) return false;
        normal /= normalLength;
        float maxExtent = 0f;
        for (int i = 0; i < points.Length; i++)
        {
            NVector3 p = points[i];
            maxExtent = MathF.Max(maxExtent, MathF.Max(MathF.Abs(p.X - a.X), MathF.Max(MathF.Abs(p.Y - a.Y), MathF.Abs(p.Z - a.Z))));
            maxExtent = MathF.Max(maxExtent, MathF.Max(MathF.Abs(p.X - points[bIndex].X), MathF.Max(MathF.Abs(p.Y - points[bIndex].Y), MathF.Abs(p.Z - points[bIndex].Z))));
            maxExtent = MathF.Max(maxExtent, MathF.Max(MathF.Abs(p.X - points[cIndex].X), MathF.Max(MathF.Abs(p.Y - points[cIndex].Y), MathF.Abs(p.Z - points[cIndex].Z))));
        }
        float offset = MathF.Max(0.005f * maxExtent, 0.001f);
        thickened = new NVector3[points.Length * 2];
        for (int i = 0; i < points.Length; i++)
        {
            thickened[i] = points[i];
            thickened[points.Length + i] = points[i] + normal * offset;
        }
        return true;
    }
}
