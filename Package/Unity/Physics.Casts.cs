using System;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>Ray and shape casts on Jolt, with Unity's start-overlap rules.</summary>
public static partial class Physics
{
    [ThreadStatic] static RayHit[] t_rayBuffer;
    [ThreadStatic] static RayHit[] t_allBuffer;

    static bool IsValidCast(Vector3 direction, float maxDistance)
    {
        if (maxDistance <= 0f || float.IsNaN(maxDistance))
            return false;
        if (direction.sqrMagnitude <= 0f || !float.IsFinite(direction.sqrMagnitude))
            return false;
        return true;
    }

    static bool SingleRay(Vector3 origin, Vector3 direction, out RaycastHit hitInfo, float maxDistance, int layerMask, QueryTriggerInteraction queryTriggerInteraction)
    {
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layerMask, queryTriggerInteraction);
        bool ok = RaycastCoreWithFilter(origin, direction, out RayHit hit, maxDistance, filter);
        hitInfo = ok ? RaycastHit.From(in hit) : default;
        return ok;
    }

    static bool RaycastCoreWithFilter(Vector3 origin, Vector3 direction, out RayHit hit, float maxDistance, in QueryFilter filter)
    {
        hit = default;
        if (!IsValidCast(direction, maxDistance))
            return false;
        return RayQueries.Raycast(PhysicsRuntime.World.Context, origin.ToCore(), direction.ToCore(), maxDistance, filter, out hit);
    }

    static bool ShapeCastCore(IntPtr shape, Pose start, Vector3 direction, float maxDistance, in QueryFilter filter, out RayHit hit)
    {
        hit = default;
        if (shape == IntPtr.Zero || !IsValidCast(direction, maxDistance))
            return false;
        return SweepQueries.ShapeCast(PhysicsRuntime.World.Context, shape, start, direction.ToCore(), maxDistance, filter, out hit);
    }

    static bool SphereCastCore(Vector3 origin, float radius, Vector3 direction, float maxDistance, in QueryFilter filter, out RayHit hit)
    {
        hit = default;
        if (!IsValidCast(direction, maxDistance))
            return false;
        return SweepQueries.SphereCast(PhysicsRuntime.World.Context, origin.ToCore(), radius, direction.ToCore(), maxDistance, filter, out hit);
    }

    static int GrowRayBuffer(ref RayHit[] buffer, int needed)
    {
        if (buffer == null)
        {
            int size = 16;
            while (size < needed)
                size *= 2;
            buffer = new RayHit[size];
        }
        else if (buffer.Length < needed)
        {
            int size = buffer.Length;
            while (size < needed)
                size *= 2;
            Array.Resize(ref buffer, size);
        }
        return buffer.Length;
    }

    static int RaycastAllCore(Vector3 origin, Vector3 direction, float maxDistance, in QueryFilter filter, Span<RayHit> hits)
    {
        if (!IsValidCast(direction, maxDistance) || hits.Length == 0)
            return 0;
        return RayQueries.RaycastAll(PhysicsRuntime.World.Context, origin.ToCore(), direction.ToCore(), maxDistance, filter, hits);
    }

    static int ShapeCastAllCore(IntPtr shape, Pose start, Vector3 direction, float maxDistance, in QueryFilter filter, Span<RayHit> hits)
    {
        if (shape == IntPtr.Zero || !IsValidCast(direction, maxDistance) || hits.Length == 0)
            return 0;
        return SweepQueries.ShapeCastAll(PhysicsRuntime.World.Context, shape, start, direction.ToCore(), maxDistance, filter, hits);
    }

    static RaycastHit[] ConvertAll(RayHit[] buffer, int count)
    {
        if (count <= 0)
            return Array.Empty<RaycastHit>();
        var result = new RaycastHit[count];
        for (int i = 0; i < count; i++)
            result[i] = RaycastHit.From(in buffer[i]);
        return result;
    }

    static RaycastHit[] RaycastAllBuffer(Vector3 origin, Vector3 direction, float maxDistance, in QueryFilter filter)
    {
        if (!IsValidCast(direction, maxDistance))
            return Array.Empty<RaycastHit>();

        RayHit[] buffer = t_allBuffer;
        if (buffer == null || buffer.Length < 256)
        {
            buffer = t_allBuffer = new RayHit[256];
        }

        int count = RaycastAllCore(origin, direction, maxDistance, filter, buffer.AsSpan());
        while (count == buffer.Length && buffer.Length < 65536)
        {
            int size = Math.Min(buffer.Length * 2, 65536);
            Array.Resize(ref buffer, size);
            t_allBuffer = buffer;
            count = RaycastAllCore(origin, direction, maxDistance, filter, buffer.AsSpan());
        }

        return ConvertAll(buffer, count);
    }

    static RaycastHit[] ShapeCastAllBuffer(IntPtr shape, Pose start, Vector3 direction, float maxDistance, in QueryFilter filter)
    {
        if (shape == IntPtr.Zero || !IsValidCast(direction, maxDistance))
            return Array.Empty<RaycastHit>();

        RayHit[] buffer = t_allBuffer;
        if (buffer == null || buffer.Length < 256)
        {
            buffer = t_allBuffer = new RayHit[256];
        }

        int count = ShapeCastAllCore(shape, start, direction, maxDistance, filter, buffer.AsSpan());
        while (count == buffer.Length && buffer.Length < 65536)
        {
            int size = Math.Min(buffer.Length * 2, 65536);
            Array.Resize(ref buffer, size);
            t_allBuffer = buffer;
            count = ShapeCastAllCore(shape, start, direction, maxDistance, filter, buffer.AsSpan());
        }

        return ConvertAll(buffer, count);
    }

    static int RaycastNonAllocCore(Vector3 origin, Vector3 direction, RaycastHit[] results, float maxDistance, in QueryFilter filter)
    {
        if (results == null || results.Length == 0 || !IsValidCast(direction, maxDistance))
            return 0;

        GrowRayBuffer(ref t_rayBuffer, results.Length);
        int count = RaycastAllCore(origin, direction, maxDistance, filter, t_rayBuffer.AsSpan(0, results.Length));
        int n = Math.Min(count, results.Length);
        for (int i = 0; i < n; i++)
            results[i] = RaycastHit.From(in t_rayBuffer[i]);
        return n;
    }

    static int ShapeCastNonAllocCore(IntPtr shape, Pose start, Vector3 direction, RaycastHit[] results, float maxDistance, in QueryFilter filter)
    {
        if (results == null || results.Length == 0 || shape == IntPtr.Zero || !IsValidCast(direction, maxDistance))
            return 0;

        GrowRayBuffer(ref t_rayBuffer, results.Length);
        int count = ShapeCastAllCore(shape, start, direction, maxDistance, filter, t_rayBuffer.AsSpan(0, results.Length));
        int n = Math.Min(count, results.Length);
        for (int i = 0; i < n; i++)
            results[i] = RaycastHit.From(in t_rayBuffer[i]);
        return n;
    }

    // Raycast
    public static bool Raycast(Vector3 origin, Vector3 direction, float maxDistance = Mathf.Infinity, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layerMask, queryTriggerInteraction);
        return IsValidCast(direction, maxDistance) && RayQueries.Raycast(PhysicsRuntime.World.Context, origin.ToCore(), direction.ToCore(), maxDistance, filter, out _);
    }

    public static bool Raycast(Vector3 origin, Vector3 direction, out RaycastHit hitInfo, float maxDistance = Mathf.Infinity, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => SingleRay(origin, direction, out hitInfo, maxDistance, layerMask, queryTriggerInteraction);

    public static bool Raycast(Ray ray, float maxDistance = Mathf.Infinity, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => Raycast(ray.origin, ray.direction, maxDistance, layerMask, queryTriggerInteraction);

    public static bool Raycast(Ray ray, out RaycastHit hitInfo, float maxDistance = Mathf.Infinity, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => SingleRay(ray.origin, ray.direction, out hitInfo, maxDistance, layerMask, queryTriggerInteraction);

    // Linecast
    public static bool Linecast(Vector3 start, Vector3 end, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        Vector3 direction = end - start;
        float maxDistance = direction.magnitude;
        return Raycast(start, direction, maxDistance, layerMask, queryTriggerInteraction);
    }

    public static bool Linecast(Vector3 start, Vector3 end, out RaycastHit hitInfo, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        Vector3 direction = end - start;
        float maxDistance = direction.magnitude;
        return SingleRay(start, direction, out hitInfo, maxDistance, layerMask, queryTriggerInteraction);
    }

    // CapsuleCast
    public static bool CapsuleCast(Vector3 point1, Vector3 point2, float radius, Vector3 direction, float maxDistance = Mathf.Infinity, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layerMask, queryTriggerInteraction);
        if (!IsValidCast(direction, maxDistance))
            return false;
        IntPtr shape = QueryShapes.Capsule(point1, point2, radius, out Pose pose);
        return ShapeCastCore(shape, pose, direction, maxDistance, filter, out _);
    }

    public static bool CapsuleCast(Vector3 point1, Vector3 point2, float radius, Vector3 direction, out RaycastHit hitInfo, float maxDistance = Mathf.Infinity, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layerMask, queryTriggerInteraction);
        hitInfo = default;
        if (!IsValidCast(direction, maxDistance))
            return false;
        IntPtr shape = QueryShapes.Capsule(point1, point2, radius, out Pose pose);
        if (ShapeCastCore(shape, pose, direction, maxDistance, filter, out RayHit hit))
        {
            hitInfo = RaycastHit.From(in hit);
            return true;
        }
        return false;
    }

    // SphereCast
    public static bool SphereCast(Vector3 center, float radius, Vector3 direction, float maxDistance = Mathf.Infinity, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layerMask, queryTriggerInteraction);
        if (!IsValidCast(direction, maxDistance))
            return false;
        return SphereCastCore(center, radius, direction, maxDistance, filter, out _);
    }

    public static bool SphereCast(Vector3 center, float radius, Vector3 direction, out RaycastHit hitInfo, float maxDistance = Mathf.Infinity, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layerMask, queryTriggerInteraction);
        hitInfo = default;
        if (!IsValidCast(direction, maxDistance))
            return false;
        if (SphereCastCore(center, radius, direction, maxDistance, filter, out RayHit hit))
        {
            hitInfo = RaycastHit.From(in hit);
            return true;
        }
        return false;
    }

    public static bool SphereCast(Ray ray, float radius, float maxDistance = Mathf.Infinity, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => SphereCast(ray.origin, radius, ray.direction, maxDistance, layerMask, queryTriggerInteraction);

    public static bool SphereCast(Ray ray, float radius, out RaycastHit hitInfo, float maxDistance = Mathf.Infinity, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => SphereCast(ray.origin, radius, ray.direction, out hitInfo, maxDistance, layerMask, queryTriggerInteraction);

    // BoxCast
    public static bool BoxCast(Vector3 center, Vector3 halfExtents, Vector3 direction, Quaternion orientation = default, float maxDistance = Mathf.Infinity, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layerMask, queryTriggerInteraction);
        if (!IsValidCast(direction, maxDistance))
            return false;
        IntPtr shape = QueryShapes.Box(halfExtents);
        var pose = new Pose(center.ToCore(), QueryShapes.Orientation(orientation).ToCore());
        return ShapeCastCore(shape, pose, direction, maxDistance, filter, out _);
    }

    public static bool BoxCast(Vector3 center, Vector3 halfExtents, Vector3 direction, out RaycastHit hitInfo, Quaternion orientation = default, float maxDistance = Mathf.Infinity, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layerMask, queryTriggerInteraction);
        hitInfo = default;
        if (!IsValidCast(direction, maxDistance))
            return false;
        IntPtr shape = QueryShapes.Box(halfExtents);
        var pose = new Pose(center.ToCore(), QueryShapes.Orientation(orientation).ToCore());
        if (ShapeCastCore(shape, pose, direction, maxDistance, filter, out RayHit hit))
        {
            hitInfo = RaycastHit.From(in hit);
            return true;
        }
        return false;
    }

    // RaycastAll
    public static RaycastHit[] RaycastAll(Vector3 origin, Vector3 direction, float maxDistance = Mathf.Infinity, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layerMask, queryTriggerInteraction);
        return RaycastAllBuffer(origin, direction, maxDistance, filter);
    }

    public static RaycastHit[] RaycastAll(Ray ray, float maxDistance = Mathf.Infinity, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => RaycastAll(ray.origin, ray.direction, maxDistance, layerMask, queryTriggerInteraction);

    // RaycastNonAlloc
    public static int RaycastNonAlloc(Ray ray, RaycastHit[] results, float maxDistance = Mathf.Infinity, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => RaycastNonAlloc(ray.origin, ray.direction, results, maxDistance, layerMask, queryTriggerInteraction);

    public static int RaycastNonAlloc(Vector3 origin, Vector3 direction, RaycastHit[] results, float maxDistance = Mathf.Infinity, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        if (results == null || results.Length == 0)
            return 0;
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layerMask, queryTriggerInteraction);
        return RaycastNonAllocCore(origin, direction, results, maxDistance, filter);
    }

    // CapsuleCastAll
    public static RaycastHit[] CapsuleCastAll(Vector3 point1, Vector3 point2, float radius, Vector3 direction, float maxDistance = Mathf.Infinity, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layerMask, queryTriggerInteraction);
        if (!IsValidCast(direction, maxDistance))
            return Array.Empty<RaycastHit>();
        IntPtr shape = QueryShapes.Capsule(point1, point2, radius, out Pose pose);
        return ShapeCastAllBuffer(shape, pose, direction, maxDistance, filter);
    }

    // SphereCastAll
    public static RaycastHit[] SphereCastAll(Vector3 center, float radius, Vector3 direction, float maxDistance = Mathf.Infinity, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layerMask, queryTriggerInteraction);
        if (!IsValidCast(direction, maxDistance))
            return Array.Empty<RaycastHit>();
        IntPtr shape = QueryShapes.Sphere(radius);
        var pose = new Pose(center.ToCore(), global::System.Numerics.Quaternion.Identity);
        return ShapeCastAllBuffer(shape, pose, direction, maxDistance, filter);
    }

    public static RaycastHit[] SphereCastAll(Ray ray, float radius, float maxDistance = Mathf.Infinity, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => SphereCastAll(ray.origin, radius, ray.direction, maxDistance, layerMask, queryTriggerInteraction);

    // CapsuleCastNonAlloc
    public static int CapsuleCastNonAlloc(Vector3 point1, Vector3 point2, float radius, Vector3 direction, RaycastHit[] results, float maxDistance = Mathf.Infinity, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        if (results == null || results.Length == 0)
            return 0;
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layerMask, queryTriggerInteraction);
        if (!IsValidCast(direction, maxDistance))
            return 0;
        IntPtr shape = QueryShapes.Capsule(point1, point2, radius, out Pose pose);
        return ShapeCastNonAllocCore(shape, pose, direction, results, maxDistance, filter);
    }

    // SphereCastNonAlloc
    public static int SphereCastNonAlloc(Vector3 center, float radius, Vector3 direction, RaycastHit[] results, float maxDistance = Mathf.Infinity, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        if (results == null || results.Length == 0)
            return 0;
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layerMask, queryTriggerInteraction);
        if (!IsValidCast(direction, maxDistance))
            return 0;
        IntPtr shape = QueryShapes.Sphere(radius);
        var pose = new Pose(center.ToCore(), global::System.Numerics.Quaternion.Identity);
        return ShapeCastNonAllocCore(shape, pose, direction, results, maxDistance, filter);
    }

    public static int SphereCastNonAlloc(Ray ray, float radius, RaycastHit[] results, float maxDistance = Mathf.Infinity, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => SphereCastNonAlloc(ray.origin, radius, ray.direction, results, maxDistance, layerMask, queryTriggerInteraction);

    // BoxCastNonAlloc
    public static int BoxCastNonAlloc(Vector3 center, Vector3 halfExtents, Vector3 direction, RaycastHit[] results, Quaternion orientation = default, float maxDistance = Mathf.Infinity, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        if (results == null || results.Length == 0)
            return 0;
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layerMask, queryTriggerInteraction);
        if (!IsValidCast(direction, maxDistance))
            return 0;
        IntPtr shape = QueryShapes.Box(halfExtents);
        var pose = new Pose(center.ToCore(), QueryShapes.Orientation(orientation).ToCore());
        return ShapeCastNonAllocCore(shape, pose, direction, results, maxDistance, filter);
    }

    // BoxCastAll
    public static RaycastHit[] BoxCastAll(Vector3 center, Vector3 halfExtents, Vector3 direction, Quaternion orientation = default, float maxDistance = Mathf.Infinity, int layerMask = DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        PhysicsRuntime.PrepareQuery();
        QueryFilter filter = Filter(layerMask, queryTriggerInteraction);
        if (!IsValidCast(direction, maxDistance))
            return Array.Empty<RaycastHit>();
        IntPtr shape = QueryShapes.Box(halfExtents);
        var pose = new Pose(center.ToCore(), QueryShapes.Orientation(orientation).ToCore());
        return ShapeCastAllBuffer(shape, pose, direction, maxDistance, filter);
    }
}
