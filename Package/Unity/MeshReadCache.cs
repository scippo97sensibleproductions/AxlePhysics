using System.Collections.Generic;
using UnityEngine;
namespace AxlePhysics.Unity;

// Main thread only; the last 4 meshes, replaced least recently used. An entry is out of date when
// the mesh's vertexCount differs, or more than one second of realtime has passed since it was read,
// so an edited mesh is seen again soon.
internal static class MeshReadCache
{
    const int Capacity = 4;
    const float MaxAgeSeconds = 1f;

    sealed class Entry
    {
        public ulong Id;
        public Mesh Mesh;
        public int[] Triangles;
        public Vector3[] Vertices;
        public Vector2[] Uv;
        public Vector2[] Uv2;
        public int VertexCount;
        public float ReadAt;
        public bool HasUv;
        public bool HasUv2;
    }

    static readonly List<Entry> s_entries = new();

    public static void Forget(Mesh mesh)
    {
        if (mesh == null) return;
        ulong id = EntityId.ToULong(mesh.GetEntityId());
        s_entries.RemoveAll(e => e.Id == id);
    }

    public static void Clear() => s_entries.Clear();

    static Entry Get(Mesh mesh)
    {
        ulong id = EntityId.ToULong(mesh.GetEntityId());
        float now = Time.realtimeSinceStartup;
        for (int i = 0; i < s_entries.Count; i++)
        {
            Entry e = s_entries[i];
            if (e.Id != id) continue;
            if (e.VertexCount == mesh.vertexCount && now - e.ReadAt <= MaxAgeSeconds)
            {
                s_entries.RemoveAt(i);
                s_entries.Add(e);
                return e;
            }
            s_entries.RemoveAt(i);
            break;
        }
        var fresh = new Entry
        {
            Id = id,
            Mesh = mesh,
            Triangles = mesh.triangles,
            Vertices = mesh.vertices,
            VertexCount = mesh.vertexCount,
            ReadAt = Time.realtimeSinceStartup,
        };
        s_entries.Add(fresh);
        while (s_entries.Count > Capacity) s_entries.RemoveAt(0);
        return fresh;
    }

    public static int[] Triangles(Mesh mesh) => Get(mesh).Triangles;

    public static Vector3[] Vertices(Mesh mesh) => Get(mesh).Vertices;

    public static Vector2[] Uv(Mesh mesh)
    {
        Entry e = Get(mesh);
        if (!e.HasUv) { e.Uv = e.Mesh.uv; e.HasUv = true; }
        return e.Uv;
    }

    public static Vector2[] Uv2(Mesh mesh)
    {
        Entry e = Get(mesh);
        if (!e.HasUv2) { e.Uv2 = e.Mesh.uv2; e.HasUv2 = true; }
        return e.Uv2;
    }
}
