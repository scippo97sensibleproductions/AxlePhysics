using System;
using UnityEngine;
namespace AxlePhysics.Unity.LowLevelPhysics;

public enum GeometryType
{
    Invalid = -1,
    Sphere = 0,
    Capsule = 2,
    Box = 3,
    ConvexMesh = 4,
    TriangleMesh = 5,
    Terrain = 6,
}

public interface IGeometry
{
    GeometryType GeometryType { get; }
}

/// <summary>A box; half extents in the collider's world scale.</summary>
public struct BoxGeometry : IGeometry
{
    public Vector3 HalfExtents;

    public BoxGeometry(Vector3 halfExtents) { HalfExtents = halfExtents; }
    public GeometryType GeometryType => global::AxlePhysics.Unity.LowLevelPhysics.GeometryType.Box;
}

public struct SphereGeometry : IGeometry
{
    public float Radius;

    public SphereGeometry(float radius) { Radius = radius; }
    public GeometryType GeometryType => global::AxlePhysics.Unity.LowLevelPhysics.GeometryType.Sphere;
}

/// <summary>HalfLength is the centre to the centre of an end sphere; the capsule runs along X.</summary>
public struct CapsuleGeometry : IGeometry
{
    public float Radius, HalfLength;

    public CapsuleGeometry(float radius, float halfLength) { Radius = radius; HalfLength = halfLength; }
    public GeometryType GeometryType => global::AxlePhysics.Unity.LowLevelPhysics.GeometryType.Capsule;
}

public struct ConvexMeshGeometry : IGeometry
{
    public Vector3 Scale;
    public Quaternion ScaleAxisRotation;
    internal EntityId Entity;

    public ConvexMeshGeometry(Vector3 scale) : this(scale, Quaternion.identity) { }
    public ConvexMeshGeometry(Vector3 scale, Quaternion scaleAxisRotation)
    {
        Scale = scale;
        ScaleAxisRotation = scaleAxisRotation;
    }
    internal ConvexMeshGeometry(Vector3 scale, Quaternion scaleAxisRotation, EntityId entity)
    {
        Scale = scale;
        ScaleAxisRotation = scaleAxisRotation;
        Entity = entity;
    }
    public GeometryType GeometryType => global::AxlePhysics.Unity.LowLevelPhysics.GeometryType.ConvexMesh;
}

public struct TriangleMeshGeometry : IGeometry
{
    public Vector3 Scale;
    public Quaternion ScaleAxisRotation;
    internal EntityId Entity;

    public TriangleMeshGeometry(Vector3 scale) : this(scale, Quaternion.identity) { }
    public TriangleMeshGeometry(Vector3 scale, Quaternion scaleAxisRotation)
    {
        Scale = scale;
        ScaleAxisRotation = scaleAxisRotation;
    }
    internal TriangleMeshGeometry(Vector3 scale, Quaternion scaleAxisRotation, EntityId entity)
    {
        Scale = scale;
        ScaleAxisRotation = scaleAxisRotation;
        Entity = entity;
    }
    public GeometryType GeometryType => global::AxlePhysics.Unity.LowLevelPhysics.GeometryType.TriangleMesh;
}

public struct TerrainGeometry : IGeometry
{
    internal EntityId Entity;

    internal TerrainGeometry(EntityId entity) { Entity = entity; }
    public GeometryType GeometryType => global::AxlePhysics.Unity.LowLevelPhysics.GeometryType.Terrain;
}

/// <summary>One geometry of any kind, stored without managed references.</summary>
public struct GeometryHolder : IEquatable<GeometryHolder>
{
    GeometryType _type;
    Vector3 _halfExtents;
    float _radius, _halfLength;
    Vector3 _scale;
    Quaternion _scaleAxisRotation;
    EntityId _entity;

    public GeometryType Type => _type;

    internal static readonly GeometryHolder Invalid = new GeometryHolder { _type = GeometryType.Invalid };

    public static GeometryHolder Create<T>(T geometry) where T : struct, IGeometry
    {
        if (geometry is BoxGeometry box)
            return new GeometryHolder { _type = GeometryType.Box, _halfExtents = box.HalfExtents };
        if (geometry is SphereGeometry sphere)
            return new GeometryHolder { _type = GeometryType.Sphere, _radius = sphere.Radius };
        if (geometry is CapsuleGeometry capsule)
            return new GeometryHolder { _type = GeometryType.Capsule, _radius = capsule.Radius, _halfLength = capsule.HalfLength };
        if (geometry is ConvexMeshGeometry convex)
            return new GeometryHolder { _type = GeometryType.ConvexMesh, _scale = convex.Scale, _scaleAxisRotation = convex.ScaleAxisRotation, _entity = convex.Entity };
        if (geometry is TriangleMeshGeometry triangle)
            return new GeometryHolder { _type = GeometryType.TriangleMesh, _scale = triangle.Scale, _scaleAxisRotation = triangle.ScaleAxisRotation, _entity = triangle.Entity };
        if (geometry is TerrainGeometry terrain)
            return new GeometryHolder { _type = GeometryType.Terrain, _entity = terrain.Entity };
        return new GeometryHolder { _type = GeometryType.Invalid };
    }

    public readonly T As<T>() where T : struct, IGeometry
    {
        GeometryType wanted = default(T).GeometryType;
        if (_type != wanted)
            throw new InvalidOperationException($"The holder stores {_type}, not {wanted}.");
        if (typeof(T) == typeof(BoxGeometry)) return (T)(object)new BoxGeometry(_halfExtents);
        if (typeof(T) == typeof(SphereGeometry)) return (T)(object)new SphereGeometry(_radius);
        if (typeof(T) == typeof(CapsuleGeometry)) return (T)(object)new CapsuleGeometry(_radius, _halfLength);
        if (typeof(T) == typeof(ConvexMeshGeometry)) return (T)(object)new ConvexMeshGeometry(_scale, _scaleAxisRotation, _entity);
        if (typeof(T) == typeof(TriangleMeshGeometry)) return (T)(object)new TriangleMeshGeometry(_scale, _scaleAxisRotation, _entity);
        if (typeof(T) == typeof(TerrainGeometry)) return (T)(object)new TerrainGeometry(_entity);
        throw new InvalidOperationException($"The holder cannot produce {typeof(T).Name}.");
    }

    public readonly bool Equals(GeometryHolder other) =>
        _type == other._type && _halfExtents == other._halfExtents && _radius == other._radius && _halfLength == other._halfLength &&
        _scale == other._scale && _scaleAxisRotation == other._scaleAxisRotation && _entity == other._entity;

    public override readonly bool Equals(object obj) => obj is GeometryHolder other && Equals(other);

    public override readonly int GetHashCode() => HashCode.Combine(_type, _halfExtents, _radius, _halfLength, _scale, _scaleAxisRotation, _entity);
}

internal static class GeometryExtensions
{
    public static GeometryHolder GetGeometryHolder(this Collider collider)
    {
        if (collider == null) return GeometryHolder.Invalid;
        Vector3 scale = collider.transform.lossyScale;
        float sx = Math.Abs(scale.x), sy = Math.Abs(scale.y), sz = Math.Abs(scale.z);
        switch (collider)
        {
            case BoxCollider box:
                Vector3 size = box.size;
                return GeometryHolder.Create(new BoxGeometry(new Vector3(size.x * sx, size.y * sy, size.z * sz) * 0.5f));
            case SphereCollider sphere:
                return GeometryHolder.Create(new SphereGeometry(sphere.radius * Math.Max(sx, Math.Max(sy, sz))));
            case CapsuleCollider capsule:
                int direction = capsule.direction;
                float axisScale = direction == 0 ? sx : direction == 1 ? sy : sz;
                float firstOther = direction == 0 ? sy : sx;
                float secondOther = direction == 2 ? sy : sz;
                float radius = capsule.radius * Math.Max(firstOther, secondOther);
                float height = capsule.height * axisScale;
                return GeometryHolder.Create(new CapsuleGeometry(radius, Math.Max(0f, height * 0.5f - radius)));
            case MeshCollider mesh:
                return mesh.convex
                    ? GeometryHolder.Create(new ConvexMeshGeometry(scale, Quaternion.identity, mesh.Entity))
                    : GeometryHolder.Create(new TriangleMeshGeometry(scale, Quaternion.identity, mesh.Entity));
            case TerrainCollider terrain:
                return GeometryHolder.Create(new TerrainGeometry(terrain.Entity));
            default:
                return GeometryHolder.Invalid;
        }
    }
}
