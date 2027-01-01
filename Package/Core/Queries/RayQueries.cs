using System; using System.Numerics; using System.Runtime.InteropServices;
using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>Raycasts with Unity's rules (no self-hit from inside, back faces off unless asked), safe from any thread between steps.</summary>
public static unsafe class RayQueries
{
    const float MaxDistanceLimit = 100000f;

    sealed class Slot
    {
        public WorldContext Context;
        public Vector3 Origin;
        public Vector3 Direction;
        public float MaxDistance;
        public bool All;
        public bool Faces;
        public RayHit* HitsPtr;
        public int HitsLength;
        public uint[] SubShapes;
        public int Count;
        public float BestFraction;
        public RayCastResult Best;
        public bool HasBest;
        public bool HasFastMiss;
        public Exception Error;
    }

    [ThreadStatic] static Slot t_slot;
    static readonly CastRayCollectorFn CollectorFn = (_, result) => OnHit(result);
    static readonly IntPtr CollectorPtr = Marshal.GetFunctionPointerForDelegate(CollectorFn);

    static void OnHit(RayCastResult* result)
    {
        Slot s = t_slot;
        if (s == null || s.Context == null) return;
        try
        {
            if (!s.All)
            {
                if (!s.HasBest || result->Fraction < s.BestFraction)
                {
                    var candidate = s.Context.Colliders.Resolve(new BodyId(result->BodyID), result->SubShapeID2);
                    if (!QueryFilters.Passes(candidate)) return;
                    s.Best = *result; s.BestFraction = result->Fraction; s.HasBest = true;
                }
                return;
            }
            var body = new BodyId(result->BodyID);
            var collider = s.Context.Colliders.Resolve(body, result->SubShapeID2);
            if (collider.Value == 0) return;
            if (!QueryFilters.Passes(collider)) return;
            float d = result->Fraction * s.MaxDistance;
            if (!s.Faces)
            {
                for (int i = 0; i < s.Count; i++)
                {
                    if (s.HitsPtr[i].Collider.Value != collider.Value) continue;
                    if (d < s.HitsPtr[i].Distance)
                    {
                        s.HitsPtr[i].Body = body;
                        s.HitsPtr[i].Point = s.Origin + s.Direction * d;
                        s.HitsPtr[i].Distance = d;
                        s.SubShapes[i] = result->SubShapeID2;
                    }
                    return;
                }
            }
            else
            {
                // Jolt reports each triangle of a mesh separately, and the two triangles of one
                // quad share a distance: keep only the first hit at each distinct distance.
                for (int i = 0; i < s.Count; i++)
                    if (s.HitsPtr[i].Collider.Value == collider.Value && d == s.HitsPtr[i].Distance) return;
            }
            // With Faces the merging above is skipped: every crossed triangle is its own hit.
            if (s.SubShapes == null || s.SubShapes.Length < s.HitsLength)
            {
                var grown = new uint[s.HitsLength];
                if (s.SubShapes != null) Array.Copy(s.SubShapes, grown, s.SubShapes.Length);
                s.SubShapes = grown;
            }
            if (s.Count >= s.HitsLength)
            {
                if (!s.Faces) return;
                // Keep the nearest ones: replace the farthest held hit when this one is closer.
                int farthest = -1;
                float farthestDist = d;
                for (int i = 0; i < s.Count; i++)
                {
                    if (s.HitsPtr[i].Distance > farthestDist)
                    {
                        farthestDist = s.HitsPtr[i].Distance;
                        farthest = i;
                    }
                }
                if (farthest < 0) return;
                s.HitsPtr[farthest] = new RayHit
                {
                    Body = body,
                    Collider = collider,
                    Point = s.Origin + s.Direction * d,
                    Distance = d,
                };
                s.SubShapes[farthest] = result->SubShapeID2;
                return;
            }
            s.HitsPtr[s.Count] = new RayHit
            {
                Body = body,
                Collider = collider,
                Point = s.Origin + s.Direction * d,
                Distance = d,
            };
            s.SubShapes[s.Count] = result->SubShapeID2;
            s.Count++;
        }
        catch (Exception ex) { s.Error ??= ex; }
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

    static RayCastSettings MakeSettings(in QueryFilter filter) => new()
    {
        BackFaceModeTriangles = filter.HitBackFaces ? BackFaceMode.Collide : BackFaceMode.Ignore,
        BackFaceModeConvex = filter.HitBackFaces ? BackFaceMode.Collide : BackFaceMode.Ignore,
        TreatConvexAsSolid = 0,
    };

    // The surface normal of a back face points along the ray; Unity's hit normals always point against it.
    static Vector3 SurfaceNormal(WorldContext context, BodyId body, uint subShape, Vector3 point, Vector3 direction)
    {
        Vector3 normal = JoltPhysics.BodyInterface_GetWorldSpaceSurfaceNormal(context.HitBodies, body.Value, subShape, point.ToRVec3()).ToNumerics();
        return Vector3.Dot(normal, direction) > 0f ? -normal : normal;
    }

    static RayHit FinishHit(WorldContext context, Vector3 origin, Vector3 direction, float maxDistance, RayCastResult result)
    {
        float dist = result.Fraction * maxDistance;
        Vector3 point = origin + direction * dist;
        var body = new BodyId(result.BodyID);
        return new RayHit
        {
            Body = body,
            Collider = context.Colliders.Resolve(body, result.SubShapeID2),
            Point = point,
            Normal = SurfaceNormal(context, body, result.SubShapeID2, point, direction),
            Distance = dist,
            SubShape = result.SubShapeID2,
        };
    }

    public static bool Raycast(WorldContext context, Vector3 origin, Vector3 direction, float maxDistance, in QueryFilter filter, out RayHit hit)
    {
        hit = default;
        if (!TrySetup(context, direction, maxDistance, filter, out Vector3 dir, out float maxDist)) return false;
        Slot slot = t_slot ??= new Slot();
        slot.Context = context; slot.Origin = origin; slot.Direction = dir; slot.MaxDistance = maxDist;
        slot.All = false; slot.Faces = false; slot.HitsPtr = null; slot.HitsLength = 0; slot.Count = 0;
        slot.BestFraction = float.PositiveInfinity; slot.HasBest = false; slot.HasFastMiss = false; slot.Error = null;
        try
        {
            Vec3 joltDir = (dir * maxDist).ToVec3();
            if (!filter.HitBackFaces)
            {
                if (TryFastClosest(context, origin, dir, maxDist, joltDir, out hit)) return true;
                // The fast call already proved nothing can be hit when it returned false; the callback
                // path below is only needed when its answer was unusable (inside origin, back face, or
                // a collider the filter rejects). TryFastClosest reports that via HasFastMiss.
                if (slot.HasFastMiss) return false;
            }
            RayCastSettings settings = MakeSettings(filter);
            JoltPhysics.NarrowPhaseQuery_CastRay3(context.Query, origin.ToRVec3(), joltDir, &settings, CollectorPtr, null, IntPtr.Zero, QueryFilters.Layers, QueryFilters.Bodies, IntPtr.Zero);
            if (slot.Error != null) throw slot.Error;
            if (!slot.HasBest) return false;
            hit = FinishHit(context, origin, dir, maxDist, slot.Best);
            return true;
        }
        finally
        {
            slot.Context = null;
            slot.HitsPtr = null;
            slot.HitsLength = 0;
            slot.All = false;
            slot.Count = 0;
            slot.Faces = false;
            slot.HasFastMiss = false;
            slot.Error = null;
        }
    }

    // CastRay2 stops at the closest hit, but treats convex shapes as solid and hits mesh back faces, so
    // its answer is only trusted when it is a front face, passes the filter, and starts outside the shape.
    // A false return means nothing can be hit and slot.HasFastMiss says so; every other outcome falls back.
    static bool TryFastClosest(WorldContext context, Vector3 origin, Vector3 direction, float maxDistance, Vec3 joltDir, out RayHit hit)
    {
        hit = default;
        RayCastResult result;
        if (!JoltPhysics.NarrowPhaseQuery_CastRay2(context.Query, origin.ToRVec3(), joltDir, &result, IntPtr.Zero, QueryFilters.Layers, QueryFilters.Bodies))
        {
            t_slot.HasFastMiss = true;
            return false;
        }
        if (result.Fraction <= 0f) return false;
        var body = new BodyId(result.BodyID);
        var collider = context.Colliders.Resolve(body, result.SubShapeID2);
        if (!QueryFilters.Passes(collider)) return false;
        float dist = result.Fraction * maxDistance;
        Vector3 point = origin + direction * dist;
        Vector3 normal = JoltPhysics.BodyInterface_GetWorldSpaceSurfaceNormal(context.HitBodies, body.Value, result.SubShapeID2, point.ToRVec3()).ToNumerics();
        if (Vector3.Dot(normal, direction) >= 0f) return false;
        hit = new RayHit { Body = body, Collider = collider, Point = point, Normal = normal, Distance = dist, SubShape = result.SubShapeID2 };
        return true;
    }

    public static int RaycastAll(WorldContext context, Vector3 origin, Vector3 direction, float maxDistance, in QueryFilter filter, Span<RayHit> hits)
        => RaycastMany(context, origin, direction, maxDistance, filter, hits, faces: false);

    /// <summary>Like RaycastAll, but every crossed face is its own hit (no merging per collider). Sorted by distance; when the span is full, the nearest hits are kept.</summary>
    public static int RaycastFaces(WorldContext context, Vector3 origin, Vector3 direction, float maxDistance, in QueryFilter filter, Span<RayHit> hits)
        => RaycastMany(context, origin, direction, maxDistance, filter, hits, faces: true);

    static int RaycastMany(WorldContext context, Vector3 origin, Vector3 direction, float maxDistance, in QueryFilter filter, Span<RayHit> hits, bool faces)
    {
        if (!TrySetup(context, direction, maxDistance, filter, out Vector3 dir, out float maxDist)) return 0;
        Slot slot = t_slot ??= new Slot();
        slot.Context = context; slot.Origin = origin; slot.Direction = dir; slot.MaxDistance = maxDist;
        slot.All = true; slot.Faces = faces; slot.Count = 0; slot.Error = null;
        fixed (RayHit* hitsPtr = hits)
        {
            slot.HitsPtr = hitsPtr;
            slot.HitsLength = hits.Length;
            try
            {
                RayCastSettings settings = MakeSettings(filter);
                Vec3 joltDir = (dir * maxDist).ToVec3();
                JoltPhysics.NarrowPhaseQuery_CastRay3(context.Query, origin.ToRVec3(), joltDir, &settings, CollectorPtr, null, IntPtr.Zero, QueryFilters.Layers, QueryFilters.Bodies, IntPtr.Zero);
                if (slot.Error != null) throw slot.Error;
                int count = slot.Count;
                for (int i = 0; i < count; i++)
                {
                    RayHit h = hits[i];
                    hits[i].SubShape = slot.SubShapes[i];
                    if (h.Body.IsValid)
                        hits[i].Normal = SurfaceNormal(context, h.Body, slot.SubShapes[i], h.Point, dir);
                }
                if (faces && count > 1)
                {
                    // Insertion sort: arrival order is unspecified, and face counts are small.
                    for (int i = 1; i < count; i++)
                    {
                        RayHit held = hits[i];
                        int j = i - 1;
                        while (j >= 0 && hits[j].Distance > held.Distance)
                        {
                            hits[j + 1] = hits[j];
                            j--;
                        }
                        hits[j + 1] = held;
                    }
                }
                return count;
            }
            finally
            {
                slot.Context = null;
                slot.HitsPtr = null;
                slot.HitsLength = 0;
                slot.All = false;
                slot.Faces = false;
                slot.Count = 0;
                slot.Error = null;
            }
        }
    }
}
