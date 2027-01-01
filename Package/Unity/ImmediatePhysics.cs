using System;
using System.Collections.Generic;
using Unity.Collections;
using UnityEngine;
namespace AxlePhysics.Unity.LowLevelPhysics;

public struct ImmediateTransform
{
    Vector3 _position;
    Quaternion _rotation;

    public ImmediateTransform(Vector3 position, Quaternion rotation)
    {
        _position = position;
        _rotation = rotation;
    }

    public Vector3 Position { get => _position; set => _position = value; }
    public Quaternion Rotation { get => _rotation; set => _rotation = value; }
}

public struct ImmediateContact
{
    Vector3 _normal;
    Vector3 _point;
    float _separation;

    public ImmediateContact(Vector3 normal, Vector3 point, float separation)
    {
        _normal = normal;
        _point = point;
        _separation = separation;
    }

    public Vector3 Normal { get => _normal; set => _normal = value; }
    public Vector3 Point { get => _point; set => _point = value; }
    public float Separation { get => _separation; set => _separation = value; }
}

public static class ImmediatePhysics
{
    const int PairContactCapacity = 16;

    struct Resolved
    {
        public IntPtr Shape;
        public Vector3 Offset;
        public Quaternion Rotation;
        public bool Owned;
    }

    /// <summary>
    /// Contacts between geometry pairs outside any world. Contacts of every pair are stored one
    /// after another in outContacts; outContactCounts receives how many each pair wrote. Returns
    /// the total number written.
    /// </summary>
    public static int GenerateContacts(
        NativeArray<GeometryHolder>.ReadOnly geom1,
        NativeArray<GeometryHolder>.ReadOnly geom2,
        NativeArray<ImmediateTransform>.ReadOnly xform1,
        NativeArray<ImmediateTransform>.ReadOnly xform2,
        int pairCount,
        NativeArray<ImmediateContact> outContacts,
        NativeArray<int> outContactCounts,
        float contactDistance = 0.01f)
    {
        if (pairCount < 0) throw new ArgumentOutOfRangeException(nameof(pairCount));
        if (geom1.Length < pairCount) throw new ArgumentException("geom1 is shorter than pairCount.", nameof(geom1));
        if (geom2.Length < pairCount) throw new ArgumentException("geom2 is shorter than pairCount.", nameof(geom2));
        if (xform1.Length < pairCount) throw new ArgumentException("xform1 is shorter than pairCount.", nameof(xform1));
        if (xform2.Length < pairCount) throw new ArgumentException("xform2 is shorter than pairCount.", nameof(xform2));
        if (outContactCounts.Length < pairCount) throw new ArgumentException("outContactCounts is shorter than pairCount.", nameof(outContactCounts));
        if (pairCount == 0) return 0;

        JoltRuntime.Acquire(); // shapes are made here, perhaps before any world exists
        var cache = new Dictionary<GeometryHolder, Resolved>(pairCount * 2);
        var owned = new List<IntPtr>();
        try
        {
            Span<AxlePhysics.ContactPoint> buffer = stackalloc AxlePhysics.ContactPoint[PairContactCapacity];
            int total = 0;
            for (int i = 0; i < pairCount; i++)
            {
                outContactCounts[i] = 0;
                if (!TryResolve(geom1[i], cache, owned, out Resolved a) || !TryResolve(geom2[i], cache, owned, out Resolved b))
                    continue;

                ImmediateTransform ta = xform1[i], tb = xform2[i];
                Vector3 posA = ta.Position + ta.Rotation * a.Offset;
                Quaternion rotA = ta.Rotation * a.Rotation;
                Vector3 posB = tb.Position + tb.Rotation * b.Offset;
                Quaternion rotB = tb.Rotation * b.Rotation;
                var poseA = new AxlePhysics.Pose(posA.ToCore(), rotA.ToCore());
                var poseB = new AxlePhysics.Pose(posB.ToCore(), rotB.ToCore());

                int found = ShapePairs.GenerateContacts(a.Shape, poseA, b.Shape, poseB, contactDistance, buffer);
                int written = 0;
                for (int k = 0; k < found && total < outContacts.Length; k++)
                {
                    AxlePhysics.ContactPoint contact = buffer[k];
                    outContacts[total] = new ImmediateContact
                    {
                        Normal = contact.Normal.ToUnity(),
                        Point = contact.Point.ToUnity(),
                        Separation = contact.Separation,
                    };
                    total++;
                    written++;
                }
                outContactCounts[i] = written;
            }
            return total;
        }
        finally
        {
            for (int i = 0; i < owned.Count; i++) ShapeTools.Release(owned[i]);
            JoltRuntime.Release();
        }
    }

    static bool TryResolve(GeometryHolder geometry, Dictionary<GeometryHolder, Resolved> cache, List<IntPtr> owned, out Resolved resolved)
    {
        if (cache.TryGetValue(geometry, out resolved)) return resolved.Shape != IntPtr.Zero;
        resolved = new Resolved { Rotation = Quaternion.identity };
        switch (geometry.Type)
        {
            case GeometryType.Box:
            {
                Vector3 half = geometry.As<BoxGeometry>().HalfExtents;
                resolved.Shape = PrimitiveShapes.SharpBox(new System.Numerics.Vector3(half.x * 2f, half.y * 2f, half.z * 2f));
                resolved.Owned = true;
                break;
            }
            case GeometryType.Sphere:
                resolved.Shape = PrimitiveShapes.Sphere(geometry.As<SphereGeometry>().Radius);
                resolved.Owned = true;
                break;
            case GeometryType.Capsule:
            {
                CapsuleGeometry capsule = geometry.As<CapsuleGeometry>();
                resolved.Shape = PrimitiveShapes.Capsule(2f * (capsule.HalfLength + capsule.Radius), capsule.Radius, 0);
                resolved.Owned = true;
                break;
            }
            case GeometryType.ConvexMesh:
                ResolveMesh(geometry.As<ConvexMeshGeometry>().Entity, ref resolved);
                break;
            case GeometryType.TriangleMesh:
                ResolveMesh(geometry.As<TriangleMeshGeometry>().Entity, ref resolved);
                break;
            case GeometryType.Terrain:
                ResolveMesh(geometry.As<TerrainGeometry>().Entity, ref resolved);
                break;
        }
        if (resolved.Owned && resolved.Shape != IntPtr.Zero) owned.Add(resolved.Shape);
        cache[geometry] = resolved;
        return resolved.Shape != IntPtr.Zero;
    }

    static void ResolveMesh(EntityId entity, ref Resolved resolved)
    {
        Collider collider = entity == default ? null : Resources.EntityIdToObject(entity) as Collider;
        if (collider == null) return;
        if (!collider.TryGetShape(out IntPtr shape, out UnityEngine.Vector3 offset, out UnityEngine.Quaternion rotation)) return;
        resolved.Shape = shape;
        resolved.Offset = offset;
        resolved.Rotation = rotation;
    }
}
