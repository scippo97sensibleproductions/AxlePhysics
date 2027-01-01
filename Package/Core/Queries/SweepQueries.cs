using System; using System.Numerics; using System.Runtime.InteropServices;
using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>Shape sweeps (sphere/box/capsule casts) with Unity's rules: the single version skips start overlaps, the All version reports them at distance 0.</summary>
public static unsafe class SweepQueries
{
    const float MaxDistanceLimit = 100000f;

    struct CollectorState
    {
        public WorldContext Context;
        public Vector3 Direction;      // normalised
        public float MaxDistance;
        public bool All;
        public RayHit* HitsPtr;
        public int HitsLength;
        public int Count;
        public float BestFraction;
        public ShapeCastResult Best;
        public bool HasBest;
        public Exception Error;
    }

    [ThreadStatic] static CollectorState t_state;
    static readonly CastShapeResultFn CollectorFn = (_, result) => OnHit(result);
    static readonly IntPtr CollectorPtr = Marshal.GetFunctionPointerForDelegate(CollectorFn);

    static void OnHit(ShapeCastResult* result)
    {
        try
        {
            ref CollectorState s = ref t_state;
            if (!s.All)
            {
                if (result->Fraction <= 0f) return;
                if (s.HasBest && result->Fraction >= s.BestFraction) return;
                var closestBody = new BodyId(result->BodyID2);
                var closestCollider = s.Context.Colliders.Resolve(closestBody, result->SubShapeID2);
                if (!QueryFilters.Passes(closestCollider)) return;
                s.Best = *result; s.BestFraction = result->Fraction; s.HasBest = true;
                return;
            }
            if (result->Fraction <= 0f)
            {
                var startBody = new BodyId(result->BodyID2);
                var startCollider = s.Context.Colliders.Resolve(startBody, result->SubShapeID2);
                if (startCollider.Value == 0) return;
                if (!QueryFilters.Passes(startCollider)) return;
                for (int i = 0; i < s.Count; i++)
                {
                    if (s.HitsPtr[i].Collider.Value != startCollider.Value) continue;
                    if (s.HitsPtr[i].Distance == 0f) return;
                    // A later positive hit was already recorded for this collider; the start overlap is closer.
                    s.HitsPtr[i] = new RayHit { Body = startBody, Collider = startCollider, Point = Vector3.Zero, Normal = -s.Direction, Distance = 0f, SubShape = result->SubShapeID2 };
                    return;
                }
                if (s.Count >= s.HitsLength) return;
                s.HitsPtr[s.Count++] = new RayHit { Body = startBody, Collider = startCollider, Point = Vector3.Zero, Normal = -s.Direction, Distance = 0f, SubShape = result->SubShapeID2 };
                return;
            }
            var body = new BodyId(result->BodyID2);
            var collider = s.Context.Colliders.Resolve(body, result->SubShapeID2);
            if (collider.Value == 0) return;
            if (!QueryFilters.Passes(collider)) return;
            float dist = result->Fraction * s.MaxDistance;
            for (int i = 0; i < s.Count; i++)
            {
                if (s.HitsPtr[i].Collider.Value != collider.Value) continue;
                if (dist < s.HitsPtr[i].Distance)
                    s.HitsPtr[i] = ConvertHit(s.Direction, s.MaxDistance, *result, collider);
                return;
            }
            if (s.Count >= s.HitsLength) return;
            s.HitsPtr[s.Count++] = ConvertHit(s.Direction, s.MaxDistance, *result, collider);
        }
        catch (Exception ex)
        {
            ref CollectorState s = ref t_state;
            s.Error ??= ex;
        }
    }

    static RayHit ConvertHit(Vector3 direction, float maxDistance, in ShapeCastResult result, ColliderId collider)
    {
        float dist = result.Fraction * maxDistance;
        Vec3 axis = result.PenetrationAxis;
        float len2 = axis.X * axis.X + axis.Y * axis.Y + axis.Z * axis.Z;
        Vector3 normal = Vector3.Zero;
        if (len2 > 0f && float.IsFinite(len2))
        {
            float inv = 1f / MathF.Sqrt(len2);
            normal = new Vector3(-axis.X * inv, -axis.Y * inv, -axis.Z * inv);
        }
        _ = direction;
        return new RayHit
        {
            Body = new BodyId(result.BodyID2),
            Collider = collider,
            Point = result.ContactPointOn2.ToNumerics(),
            Normal = normal,
            Distance = dist,
            SubShape = result.SubShapeID2,
        };
    }

    static bool TrySetup(WorldContext context, Vector3 direction, float maxDistance, in QueryFilter filter,
        out Vector3 dir, out float maxDist)
    {
        dir = direction; maxDist = maxDistance;
        if (maxDist > MaxDistanceLimit) maxDist = MaxDistanceLimit;
        if (maxDist <= 0f || float.IsNaN(maxDist)) return false;
        float len2 = dir.LengthSquared();
        if (!float.IsFinite(len2) || len2 <= 0f) return false;
        dir /= MathF.Sqrt(len2);
        QueryFilters.Begin(context, filter);
        return true;
    }

    static ShapeCastSettings MakeSettings(in QueryFilter filter)
    {
        ShapeCastSettings settings = default;
        JoltPhysics.ShapeCastSettings_Init(&settings);
        settings.BackFaceModeTriangles = BackFaceMode.Ignore;
        settings.BackFaceModeConvex = BackFaceMode.Ignore;
        return settings;
    }

    static RayHit FinishHit(Vector3 direction, float maxDistance, in ShapeCastResult result)
        => ConvertHit(direction, maxDistance, result, default);

    static Mat44 StartTransform(IntPtr shape, Pose start)
    {
        Vec3 com = JoltPhysics.Shape_GetCenterOfMass(shape);
        Vector3 comNumerics = com.ToNumerics();
        Vector3 origin = start.Position + Vector3.Transform(comNumerics, start.Rotation);
        return Convert.ToMat44(origin, start.Rotation);
    }

    public static bool SphereCast(WorldContext context, Vector3 origin, float radius, Vector3 direction, float maxDistance, in QueryFilter filter, out RayHit hit)
    {
        hit = default;
        if (!float.IsFinite(radius) || radius <= 0f) return false;
        if (!TrySetup(context, direction, maxDistance, filter, out Vector3 dir, out float maxDist)) return false;
        IntPtr sphere = ThreadShapes.Sphere(radius);
        if (sphere == IntPtr.Zero) return false;
        return CastClosest(context, sphere, new Pose(origin, Quaternion.Identity), dir, maxDist, filter, out hit);
    }

    public static bool ShapeCast(WorldContext context, IntPtr shape, Pose start, Vector3 direction, float maxDistance, in QueryFilter filter, out RayHit hit)
    {
        hit = default;
        if (shape == IntPtr.Zero) return false;
        if (!TrySetup(context, direction, maxDistance, filter, out Vector3 dir, out float maxDist)) return false;
        return CastClosest(context, shape, start, dir, maxDist, filter, out hit);
    }

    public static int ShapeCastAll(WorldContext context, IntPtr shape, Pose start, Vector3 direction, float maxDistance, in QueryFilter filter, Span<RayHit> hits)
    {
        if (shape == IntPtr.Zero || hits.Length == 0) return 0;
        if (!TrySetup(context, direction, maxDistance, filter, out Vector3 dir, out float maxDist)) return 0;
        CollectorState saved = t_state;
        fixed (RayHit* hitsPtr = hits)
        {
            t_state = new CollectorState { Context = context, Direction = dir, MaxDistance = maxDist, All = true, HitsPtr = hitsPtr, HitsLength = hits.Length, Count = 0, BestFraction = float.PositiveInfinity, HasBest = false };
            try
            {
            ShapeCastSettings settings = MakeSettings(filter);
            Mat44 transform = StartTransform(shape, start);
            Vec3 scale = new Vec3 { X = 1f, Y = 1f, Z = 1f };
            Vec3 joltDir = (dir * maxDist).ToVec3();
            RVec3 baseOffset = new RVec3 { X = 0, Y = 0, Z = 0 };
            JoltPhysics.NarrowPhaseQuery_CastShape2(context.Query, shape, scale, transform, joltDir, &settings, baseOffset, CollectorPtr, null, IntPtr.Zero, QueryFilters.Layers, QueryFilters.Bodies, IntPtr.Zero);
            if (t_state.Error != null) throw t_state.Error;
            return t_state.Count;
            }
            finally { t_state = saved; }
        }
    }

    // Closest hit with Unity's start-overlap rule: fraction <= 0 counts as overlapped at the start and is skipped.
    // The native closest cast stops early, but it would stop at a start overlap or a filtered collider,
    // so only a positive passing result is taken from it; anything else falls back to the full sweep.
    static bool CastClosest(WorldContext context, IntPtr shape, Pose start, Vector3 dir, float maxDist, in QueryFilter filter, out RayHit hit)
    {
        hit = default;
        ShapeCastSettings settings = MakeSettings(filter);
        Mat44 transform = StartTransform(shape, start);
        Vec3 scale = new Vec3 { X = 1f, Y = 1f, Z = 1f };
        Vec3 joltDir = (dir * maxDist).ToVec3();
        RVec3 baseOffset = new RVec3 { X = 0, Y = 0, Z = 0 };
        ShapeCastResult closest = default;
        if (!JoltPhysics.NarrowPhaseQuery_CastShapeClosest(context.Query, shape, scale, transform, joltDir, &settings, baseOffset, &closest, IntPtr.Zero, QueryFilters.Layers, QueryFilters.Bodies, IntPtr.Zero))
            return false;
        if (closest.Fraction > 0f)
        {
            var closestBody = new BodyId(closest.BodyID2);
            var closestCollider = context.Colliders.Resolve(closestBody, closest.SubShapeID2);
            if (QueryFilters.Passes(closestCollider))
            {
                hit = FinishHit(dir, maxDist, closest);
                hit.Collider = closestCollider;
                return true;
            }
        }
        CollectorState saved = t_state;
        t_state = new CollectorState { Context = context, Direction = dir, MaxDistance = maxDist, All = false, HitsPtr = null, HitsLength = 0, Count = 0, BestFraction = float.PositiveInfinity, HasBest = false };
        try
        {
            JoltPhysics.NarrowPhaseQuery_CastShape2(context.Query, shape, scale, transform, joltDir, &settings, baseOffset, CollectorPtr, null, IntPtr.Zero, QueryFilters.Layers, QueryFilters.Bodies, IntPtr.Zero);
            if (t_state.Error != null) throw t_state.Error;
            if (!t_state.HasBest) return false;
            ShapeCastResult best = t_state.Best;
            if (best.Fraction <= 0f) return false;
            hit = FinishHit(dir, maxDist, best);
            hit.Collider = context.Colliders.Resolve(hit.Body, best.SubShapeID2);
            return true;
        }
        finally { t_state = saved; }
    }
}
