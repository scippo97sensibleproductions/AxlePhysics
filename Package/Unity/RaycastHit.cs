using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>Result of a ray or shape cast. Plain data, so it fits in a NativeArray; the collider is looked up by id.</summary>
public struct RaycastHit
{
    /// <summary>A ColliderId as a plain number: assemblies that put this struct in a NativeArray need no reference to the engine core.</summary>
    internal Vector3 m_Point, m_Normal; internal float m_Distance; internal uint m_Collider; internal EntityId m_Entity; internal int m_Triangle;
    public Vector3 point { get => m_Point; set => m_Point = value; }
    public Vector3 normal { get => m_Normal; set => m_Normal = value; }
    public float distance { get => m_Distance; set => m_Distance = value; }
    public Collider collider => PhysicsRuntime.Find(new ColliderId(m_Collider));
    /// <summary>Readable from jobs, unlike the collider.</summary>
    public EntityId colliderEntityId => m_Entity;
    /// <summary>Index of the triangle in mesh.triangles / 3; -1 unless a non-convex MeshCollider was hit.</summary>
    public int triangleIndex => m_Triangle;
    public Rigidbody rigidbody { get { Collider hit = collider; return hit != null ? hit.Host?.Rigidbody : null; } }
    public Transform transform { get { Collider hit = collider; if (hit == null) return null; Rigidbody body = hit.Host?.Rigidbody; return body != null ? body.transform : hit.transform; } }
    bool TryTriangle(out Mesh mesh, out int i0, out int i1, out int i2, out Vector3 weights)
    {
        mesh = null; i0 = i1 = i2 = 0; weights = default;
        if (m_Triangle < 0 || collider is not MeshCollider { sharedMesh: { } found } hit) return false;
        int[] triangles = MeshReadCache.Triangles(found); Vector3[] vertices = MeshReadCache.Vertices(found); int at = m_Triangle * 3;
        if (at + 2 >= triangles.Length || vertices.Length == 0) return false;
        i0 = triangles[at]; i1 = triangles[at + 1]; i2 = triangles[at + 2];
        if ((uint)i0 >= (uint)vertices.Length || (uint)i1 >= (uint)vertices.Length || (uint)i2 >= (uint)vertices.Length) return false;
        Vector3 a = vertices[i0], ab = vertices[i1] - a, ac = vertices[i2] - a, ap = hit.transform.InverseTransformPoint(m_Point) - a;
        float bb = Vector3.Dot(ab, ab), bc = Vector3.Dot(ab, ac), cc = Vector3.Dot(ac, ac), pb = Vector3.Dot(ap, ab), pc = Vector3.Dot(ap, ac), area = bb * cc - bc * bc;
        if (!float.IsFinite(area) || area == 0f) return false;
        float v = (cc * pb - bc * pc) / area, w = (bb * pc - bc * pb) / area;
        weights = new Vector3(1f - v - w, v, w);
        mesh = found;
        return true;
    }

    /// <summary>Weights of the hit triangle's three corners.</summary>
    public Vector3 barycentricCoordinate => TryTriangle(out _, out _, out _, out _, out Vector3 weights) ? weights : new Vector3(1f, 0f, 0f);

    /// <summary>First-channel coordinates at the hit point; zero unless a non-convex MeshCollider was hit.</summary>
    public Vector2 textureCoord => Interpolate(second: false);

    /// <summary>Second-channel coordinates at the hit point; falls back to the first channel when there is none.</summary>
    public Vector2 textureCoord2 => Interpolate(second: true);

    /// <summary>Second-channel coordinates mapped into the lightmap by the hit collider's Renderer, when it has one.</summary>
    public Vector2 lightmapCoord
    {
        get
        {
            Vector2 uv = textureCoord2;
            if (collider is not { } hit || hit.GetComponent<Renderer>() is not { } renderer) return uv;
            Vector4 scaleOffset = renderer.lightmapScaleOffset;
            return new Vector2(uv.x * scaleOffset.x + scaleOffset.z, uv.y * scaleOffset.y + scaleOffset.w);
        }
    }

    Vector2 Interpolate(bool second)
    {
        if (!TryTriangle(out Mesh mesh, out int i0, out int i1, out int i2, out Vector3 weights)) return Vector2.zero;
        Vector2[] channel = second && MeshReadCache.Uv2(mesh) is { Length: > 0 } uv2 ? uv2 : MeshReadCache.Uv(mesh);
        if (channel is not { Length: > 0 } || (uint)i0 >= (uint)channel.Length || (uint)i1 >= (uint)channel.Length || (uint)i2 >= (uint)channel.Length) return Vector2.zero;
        Vector2 a = channel[i0], b = channel[i1], c = channel[i2];
        return a * weights.x + b * weights.y + c * weights.z;
    }
    internal static RaycastHit From(in RayHit hit)
    {
        Collider collider = PhysicsRuntime.FindAnyThread(hit.Collider);
        int triangle = collider is MeshCollider { m_Convex: false } ? ShapeTools.TriangleIndex(PhysicsRuntime.World.Context, hit) : -1;
        return new() { m_Point = hit.Point.ToUnity(), m_Normal = hit.Normal.ToUnity(), m_Distance = hit.Distance, m_Collider = hit.Collider.Value, m_Entity = collider is null ? default : collider.Entity, m_Triangle = triangle };
    }
}
