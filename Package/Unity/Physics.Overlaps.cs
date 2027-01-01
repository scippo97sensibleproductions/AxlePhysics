using System;
using N = System.Numerics;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>Overlap and check queries on Jolt, with Unity's masks and trigger rules.</summary>
public static partial class Physics
{
    [ThreadStatic] static ColliderId[] t_overlapBuffer;

    static int GrowOverlapBuffer(int needed = 256)
    {
        if (t_overlapBuffer == null || t_overlapBuffer.Length < needed)
        {
            int size = t_overlapBuffer == null ? 256 : t_overlapBuffer.Length;
            while (size < needed)
                size *= 2;
            if (t_overlapBuffer == null)
                t_overlapBuffer = new ColliderId[size];
            else
                Array.Resize(ref t_overlapBuffer, size);
        }
        return t_overlapBuffer.Length;
    }

    static Collider[] ToColliders(ColliderId[] buffer, int count)
    {
        if (count <= 0)
            return Array.Empty<Collider>();
        var result = new Collider[count];
        int n = 0;
        for (int i = 0; i < count; i++)
        {
            Collider collider = PhysicsRuntime.Find(buffer[i]);
            if (collider != null)
                result[n++] = collider;
        }
        if (n == count)
            return result;
        if (n == 0)
            return Array.Empty<Collider>();
        var trimmed = new Collider[n];
        Array.Copy(result, trimmed, n);
        return trimmed;
    }

    static Collider[] OverlapSphereCore(Vector3 position, float radius, int layerMask, QueryTriggerInteraction queryTriggerInteraction)
    {
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layerMask, queryTriggerInteraction);
        GrowOverlapBuffer();
        int count = OverlapQueries.Sphere(PhysicsRuntime.World.Context, position.ToCore(), radius, filter, t_overlapBuffer.AsSpan());
        while (count == t_overlapBuffer.Length && t_overlapBuffer.Length < 65536)
        {
            Array.Resize(ref t_overlapBuffer, Math.Min(t_overlapBuffer.Length * 2, 65536));
            count = OverlapQueries.Sphere(PhysicsRuntime.World.Context, position.ToCore(), radius, filter, t_overlapBuffer.AsSpan());
        }
        return ToColliders(t_overlapBuffer, count);
    }

    static Collider[] OverlapBoxCore(Vector3 center, Vector3 halfExtents, int layerMask, Quaternion orientation, QueryTriggerInteraction queryTriggerInteraction)
    {
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layerMask, queryTriggerInteraction);
        IntPtr shape = QueryShapes.Box(halfExtents);
        var pose = new Pose(center.ToCore(), QueryShapes.Orientation(orientation).ToCore());
        GrowOverlapBuffer();
        int count = OverlapQueries.Shape(PhysicsRuntime.World.Context, shape, pose, filter, t_overlapBuffer.AsSpan());
        while (count == t_overlapBuffer.Length && t_overlapBuffer.Length < 65536)
        {
            Array.Resize(ref t_overlapBuffer, Math.Min(t_overlapBuffer.Length * 2, 65536));
            count = OverlapQueries.Shape(PhysicsRuntime.World.Context, shape, pose, filter, t_overlapBuffer.AsSpan());
        }
        return ToColliders(t_overlapBuffer, count);
    }

    static Collider[] OverlapCapsuleCore(Vector3 point0, Vector3 point1, float radius, int layerMask, QueryTriggerInteraction queryTriggerInteraction)
    {
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layerMask, queryTriggerInteraction);
        IntPtr shape = QueryShapes.Capsule(point0, point1, radius, out Pose pose);
        GrowOverlapBuffer();
        int count = OverlapQueries.Shape(PhysicsRuntime.World.Context, shape, pose, filter, t_overlapBuffer.AsSpan());
        while (count == t_overlapBuffer.Length && t_overlapBuffer.Length < 65536)
        {
            Array.Resize(ref t_overlapBuffer, Math.Min(t_overlapBuffer.Length * 2, 65536));
            count = OverlapQueries.Shape(PhysicsRuntime.World.Context, shape, pose, filter, t_overlapBuffer.AsSpan());
        }
        return ToColliders(t_overlapBuffer, count);
    }

    static int OverlapSphereNonAllocCore(Vector3 position, float radius, Collider[] results, int layerMask, QueryTriggerInteraction queryTriggerInteraction)
    {
        if (results == null || results.Length == 0)
            return 0;
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layerMask, queryTriggerInteraction);
        GrowOverlapBuffer(results.Length);
        int count = OverlapQueries.Sphere(PhysicsRuntime.World.Context, position.ToCore(), radius, filter, t_overlapBuffer.AsSpan(0, results.Length));
        int n = 0;
        for (int i = 0; i < count; i++)
        {
            Collider collider = PhysicsRuntime.Find(t_overlapBuffer[i]);
            if (collider is not null)
                results[n++] = collider;
        }
        return n;
    }

    static int OverlapBoxNonAllocCore(Vector3 center, Vector3 halfExtents, Collider[] results, Quaternion orientation, int layerMask, QueryTriggerInteraction queryTriggerInteraction)
    {
        if (results == null || results.Length == 0)
            return 0;
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layerMask, queryTriggerInteraction);
        IntPtr shape = QueryShapes.Box(halfExtents);
        var pose = new Pose(center.ToCore(), QueryShapes.Orientation(orientation).ToCore());
        GrowOverlapBuffer(results.Length);
        int count = OverlapQueries.Shape(PhysicsRuntime.World.Context, shape, pose, filter, t_overlapBuffer.AsSpan(0, results.Length));
        int n = 0;
        for (int i = 0; i < count; i++)
        {
            Collider collider = PhysicsRuntime.Find(t_overlapBuffer[i]);
            if (collider is not null)
                results[n++] = collider;
        }
        return n;
    }

    static int OverlapCapsuleNonAllocCore(Vector3 point0, Vector3 point1, float radius, Collider[] results, int layerMask, QueryTriggerInteraction queryTriggerInteraction)
    {
        if (results == null || results.Length == 0)
            return 0;
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layerMask, queryTriggerInteraction);
        IntPtr shape = QueryShapes.Capsule(point0, point1, radius, out Pose pose);
        GrowOverlapBuffer(results.Length);
        int count = OverlapQueries.Shape(PhysicsRuntime.World.Context, shape, pose, filter, t_overlapBuffer.AsSpan(0, results.Length));
        int n = 0;
        for (int i = 0; i < count; i++)
        {
            Collider collider = PhysicsRuntime.Find(t_overlapBuffer[i]);
            if (collider is not null)
                results[n++] = collider;
        }
        return n;
    }

    public static Collider[] OverlapCapsule(Vector3 point0, Vector3 point1, float radius, int layerMask = AllLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => OverlapCapsuleCore(point0, point1, radius, layerMask, queryTriggerInteraction);

    public static Collider[] OverlapSphere(Vector3 position, float radius, int layerMask = AllLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => OverlapSphereCore(position, radius, layerMask, queryTriggerInteraction);

    public static int OverlapSphereNonAlloc(Vector3 position, float radius, Collider[] results, int layerMask = AllLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => OverlapSphereNonAllocCore(position, radius, results, layerMask, queryTriggerInteraction);

    public static bool CheckSphere(Vector3 position, float radius, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layerMask, queryTriggerInteraction);
        IntPtr shape = QueryShapes.Sphere(radius);
        var pose = new Pose(position.ToCore(), N.Quaternion.Identity);
        return OverlapQueries.Any(PhysicsRuntime.World.Context, shape, pose, filter);
    }

    public static bool CheckCapsule(Vector3 start, Vector3 end, float radius, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layerMask, queryTriggerInteraction);
        IntPtr shape = QueryShapes.Capsule(start, end, radius, out Pose pose);
        return OverlapQueries.Any(PhysicsRuntime.World.Context, shape, pose, filter);
    }

    public static bool CheckBox(Vector3 center, Vector3 halfExtents, Quaternion orientation = default, int layermask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layermask, queryTriggerInteraction);
        IntPtr shape = QueryShapes.Box(halfExtents);
        var pose = new Pose(center.ToCore(), QueryShapes.Orientation(orientation).ToCore());
        return OverlapQueries.Any(PhysicsRuntime.World.Context, shape, pose, filter);
    }

    public static Collider[] OverlapBox(Vector3 center, Vector3 halfExtents, Quaternion orientation = default, int layerMask = AllLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => OverlapBoxCore(center, halfExtents, layerMask, orientation, queryTriggerInteraction);

    public static int OverlapBoxNonAlloc(Vector3 center, Vector3 halfExtents, Collider[] results, Quaternion orientation = default, int layerMask = AllLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => OverlapBoxNonAllocCore(center, halfExtents, results, orientation, layerMask, queryTriggerInteraction);

    public static int OverlapCapsuleNonAlloc(Vector3 point0, Vector3 point1, float radius, Collider[] results, int layerMask = AllLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => OverlapCapsuleNonAllocCore(point0, point1, radius, results, layerMask, queryTriggerInteraction);
}
