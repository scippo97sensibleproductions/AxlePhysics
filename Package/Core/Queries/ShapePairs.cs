using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.InteropServices;
using System.Threading;
using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>Exact geometry between two single shapes outside any world, run on small private "bench" worlds so any number of threads can work at once.</summary>
public static unsafe class ShapePairs
{
    const float MinDepth = 1e-5f, ProbeRadius = 0.001f;

    sealed class Bench
    {
        public readonly int Generation;
        public readonly WorldContext Context;
        public readonly uint Body;
        /// <summary>Tiny sphere that stands in for a point.</summary>
        public readonly IntPtr Probe;
        IntPtr shape;
        Pose? placed;
        bool hasBody;

        public Bench(int generation)
        {
            Generation = generation;
            Context = new WorldContext(new WorldSettings
            {
                MaxBodies = 8,
                MaxBodyPairs = 8,
                MaxContacts = 8,
                WorkerThreads = 0,
                TempBytes = 64 << 10,
            });
            Probe = JoltPhysics.SphereShape_Create(ProbeRadius);
            BodyCreationSettings s = default;
            JoltPhysics.BodyCreationSettings_SetDefault(&s);
            IntPtr start = JoltPhysics.BoxShape_Create(new Vector3(0.5f, 0.5f, 0.5f).ToVec3(), 0.02f);
            s.Shape = start;
            s.MotionType = MotionType.Static;
            s.AllowDynamicOrKinematic = 1;
            s.Friction = 0f;
            s.Restitution = 0f;
            Body = JoltPhysics.BodyInterface_CreateBody(Context.Bodies, &s);
            // The body keeps its own reference; ours is dropped so every shape has one owner.
            JoltPhysics.Shape_Release(start);
            JoltPhysics.BodyInterface_AddBody(Context.Bodies, Body, Activation.DontActivate);
            shape = JoltPhysics.BodyInterface_GetShape(Context.Bodies, Body);
            hasBody = Body != 0xFFFFFFFF;
        }

        // Place shape B: swap the body's shape only when it is not already that shape, then move it.
        public void Place(IntPtr shapeB, Pose pose)
        {
            if (shapeB != shape)
            {
                JoltPhysics.BodyInterface_SetShape(Context.Bodies, Body, shapeB, false, Activation.DontActivate);
                shape = JoltPhysics.BodyInterface_GetShape(Context.Bodies, Body);
                placed = null; // the centre of mass differs per shape
            }
            if (placed is Pose p && p.Position == pose.Position && p.Rotation == pose.Rotation) return;
            placed = pose;
            JoltPhysics.BodyInterface_SetPositionAndRotation(Context.Bodies, Body,
                pose.Position.ToRVec3(), pose.Rotation.ToQuat(), Activation.DontActivate);
        }

        // Remove and destroy the body before disposing the context: the body holds the shape's reference.
        public void Dispose()
        {
            if (hasBody)
            {
                JoltPhysics.BodyInterface_RemoveBody(Context.Bodies, Body);
                JoltPhysics.BodyInterface_DestroyBody(Context.Bodies, Body);
                hasBody = false;
            }
            JoltPhysics.Shape_Release(Probe);
            Context.Dispose();
        }
    }

    static readonly ConcurrentBag<Bench> s_benches = new();
    static int s_generation;

    static Bench TakeBench() => s_benches.TryTake(out Bench bench) ? bench : new Bench(Volatile.Read(ref s_generation));

    static void ReturnBench(Bench bench)
    {
        // A bench made before the last ReleaseAll must not rejoin the pool, or it would outlive that release.
        if (bench.Generation != Volatile.Read(ref s_generation))
        {
            bench.Dispose();
            return;
        }
        s_benches.Add(bench);
        // ReleaseAll may have bumped the generation while this bench was being added, leaving it pooled but stale.
        if (Volatile.Read(ref s_generation) != bench.Generation)
        {
            while (s_benches.TryTake(out Bench pooled))
                pooled.Dispose();
        }
    }

    /// <summary>Dispose every bench currently in the pool. Benches in use are disposed when next returned.</summary>
    internal static void ReleaseAll()
    {
        Interlocked.Increment(ref s_generation);
        while (s_benches.TryTake(out Bench bench))
            bench.Dispose();
    }

    static Mat44 ComTransform(IntPtr shape, Pose pose)
    {
        Vector3 com = JoltPhysics.Shape_GetCenterOfMass(shape).ToNumerics();
        return Convert.ToMat44(pose.Position + Vector3.Transform(com, pose.Rotation), pose.Rotation);
    }

    sealed class Slot
    {
        public CollideShapeResult Best;
        public float BestOverlap;
        public bool HasBest;
        public Vector3 BestPoint;
        public float BestSeparation;
        public bool HasPoint;
        public Exception Error;
    }

    [ThreadStatic] static Slot t_slot;

    // Native code keeps these pointers between calls, so the delegates stay rooted in static fields.
    static readonly CollideShapeResultFn PenetrationFn = (_, result) => OnPenetration(result);
    static readonly IntPtr PenetrationPtr = Marshal.GetFunctionPointerForDelegate(PenetrationFn);
    static readonly CollideShapeResultFn ClosestFn = (_, result) => OnClosest(result);
    static readonly IntPtr ClosestPtr = Marshal.GetFunctionPointerForDelegate(ClosestFn);

    static void OnPenetration(CollideShapeResult* result)
    {
        // Keep the result with the largest depth, matching Unity. Validated values from Jolt:
        // PenetrationAxis.Length() is the separation (it grows past the touching point by the
        // convex radii), PenetrationDepth is the overlap, negative when separated.
        Slot slot = t_slot;
        if (slot == null || result == null) return;
        try
        {
            float overlap = result->PenetrationDepth;
            if (overlap < MinDepth) return;
            if (!slot.HasBest || overlap > slot.BestOverlap)
            {
                slot.Best = *result;
                slot.BestOverlap = overlap;
                slot.HasBest = true;
            }
        }
        catch (Exception ex) { slot.Error ??= ex; }
    }

    static void OnClosest(CollideShapeResult* result)
    {
        Slot slot = t_slot;
        if (slot == null || result == null) return;
        try
        {
            // ClosestPointOn2 is the point on shape 2 nearest the tiny sphere's centre: its
            // distance from that centre is 0.001 + separation; keep the smallest separation.
            // Validated: PenetrationDepth is the overlap (negative when separated), so the
            // separation is -PenetrationDepth; rank by that.
            Vector3 point2 = result->ContactPointOn2.ToNumerics();
            float separation = -result->PenetrationDepth;

            if (!slot.HasPoint || separation < slot.BestSeparation)
            {
                slot.BestPoint = point2;
                slot.BestSeparation = separation;
                slot.HasPoint = true;
            }
        }
        catch (Exception ex) { slot.Error ??= ex; }
    }

    public static bool ComputePenetration(IntPtr shapeA, Pose poseA, IntPtr shapeB, Pose poseB, out Vector3 direction, out float distance)
    {
        direction = Vector3.Zero;
        distance = 0f;
        if (shapeA == IntPtr.Zero) throw new ArgumentException("Shape A must not be zero.", nameof(shapeA));
        if (shapeB == IntPtr.Zero) throw new ArgumentException("Shape B must not be zero.", nameof(shapeB));

        Bench bench = TakeBench();
        try
        {
            // B sits at the origin, so far-from-origin poses stay precise and testing many shapes against the same B does not move it.
            bench.Place(shapeB, new Pose(Vector3.Zero, poseB.Rotation));
            Vector3 start = poseA.Position - poseB.Position;

            Slot slot = t_slot ??= new Slot();
            slot.HasBest = false;
            slot.BestOverlap = 0f;
            slot.Error = null;

            var settings = stackalloc CollideShapeSettings[1];
            JoltPhysics.CollideShapeSettings_Init(settings);
            settings[0].MaxSeparationDistance = 0f;
            settings[0].BackFaceMode = BackFaceMode.Ignore; // back faces are ignored
            settings[0].CollisionTolerance = 0f; settings[0].PenetrationTolerance = 0f;

            Vector3 total = Vector3.Zero;
            for (int iter = 0; iter < 4; iter++)
            {
                slot.HasBest = false;
                slot.BestOverlap = 0f;
                slot.Error = null;

                Mat44 transform = ComTransform(shapeA, new Pose(start + total, poseA.Rotation));
                JoltPhysics.NarrowPhaseQuery_CollideShape2(bench.Context.Query, shapeA, Vector3.One.ToVec3(), transform, settings,
                    Vector3.Zero.ToRVec3(), PenetrationPtr, null, IntPtr.Zero, IntPtr.Zero, IntPtr.Zero, IntPtr.Zero);
                if (slot.Error != null) throw slot.Error;
                if (!slot.HasBest) break;

                // PenetrationAxis points from shape 1 (A) towards shape 2 (B); its length is the
                // separation including convex radii, PenetrationDepth is the true overlap, so
                // the separating move for A is -axis normalised, scaled by the overlap. Touching
                // then reports a zero overlap on the next probe (rather than 0.04 of radii).
                Vector3 axis = slot.Best.PenetrationAxis.ToNumerics();
                float len = axis.Length();
                if (len <= 0f || !float.IsFinite(len)) break;
                total += -axis / len * slot.BestOverlap;
            }

            float length = total.Length();
            if (length < MinDepth) return false;
            direction = total / length;
            distance = length;
            return true;
        }
        finally
        {
            ReturnBench(bench);
        }
    }

    /// <summary>
    /// Moves A along direction (normalised) until it touches B. Distance is 0 when they already overlap at the start;
    /// normal is B's surface normal, against the movement. Back faces of meshes are ignored.
    /// </summary>
    public static bool Sweep(IntPtr shapeA, Pose poseA, IntPtr shapeB, Pose poseB, Vector3 direction, float maxDistance, out float distance, out Vector3 normal)
    {
        distance = 0f; normal = Vector3.Zero;
        if (shapeA == IntPtr.Zero) throw new ArgumentException("Shape A must not be zero.", nameof(shapeA));
        if (shapeB == IntPtr.Zero) throw new ArgumentException("Shape B must not be zero.", nameof(shapeB));
        Bench bench = TakeBench();
        try
        {
            bench.Place(shapeB, new Pose(Vector3.Zero, poseB.Rotation));
            ShapeCastSettings settings = default;
            JoltPhysics.ShapeCastSettings_Init(&settings);
            settings.BackFaceModeTriangles = BackFaceMode.Ignore;
            settings.UseShrunkenShapeAndConvexRadius = 1; // the same rounded corners ComputePenetration sees
            settings.BackFaceModeConvex = BackFaceMode.Collide; // also reports a start overlap that A is leaving
            ShapeCastResult result = default;
            if (!JoltPhysics.NarrowPhaseQuery_CastShapeClosest(bench.Context.Query, shapeA, Vector3.One.ToVec3(), ComTransform(shapeA, new Pose(poseA.Position - poseB.Position, poseA.Rotation)),
                    (direction * maxDistance).ToVec3(), &settings, Vector3.Zero.ToRVec3(), &result, IntPtr.Zero, IntPtr.Zero, IntPtr.Zero, IntPtr.Zero))
                return false;
            distance = MathF.Max(0f, result.Fraction) * maxDistance;
            Vector3 axis = result.PenetrationAxis.ToNumerics();
            float length = axis.Length();
            normal = length > 0f && float.IsFinite(length) ? -axis / length : -direction;
            return true;
        }
        finally { ReturnBench(bench); }
    }

    public static Vector3 ClosestPoint(IntPtr shape, Pose pose, Vector3 point)
    {
        if (shape == IntPtr.Zero) throw new ArgumentException("The shape must not be zero.", nameof(shape));

        // Jolt tests points relative to the centre of mass.
        Vector3 local = Vector3.Transform(point - pose.Position, Quaternion.Inverse(pose.Rotation))
            - JoltPhysics.Shape_GetCenterOfMass(shape).ToNumerics();
        if (JoltPhysics.Shape_CollidePoint(shape, local.ToVec3()) != 0)
            return point;

        Vector3 rel = point - pose.Position;
        Bench bench = TakeBench();
        try
        {
            bench.Place(shape, new Pose(Vector3.Zero, pose.Rotation));

            Mat44 boundsTransform = ComTransform(shape, new Pose(Vector3.Zero, pose.Rotation));
            Vec3 bottom, top;
            JoltPhysics.Shape_GetWorldSpaceBounds(shape, boundsTransform, Vector3.One.ToVec3(), &bottom, &top);
            Vector3 farCorner = top.ToNumerics();
            float bound = Vector3.Distance(farCorner, rel) + Vector3.Distance(farCorner, bottom.ToNumerics()) + ProbeRadius;

            Slot slot = t_slot ??= new Slot();
            slot.HasPoint = false;
            slot.BestPoint = Vector3.Zero;
            slot.BestSeparation = float.PositiveInfinity;
            slot.Error = null;

            var settings = stackalloc CollideShapeSettings[1];
            JoltPhysics.CollideShapeSettings_Init(settings);
            settings[0].MaxSeparationDistance = bound;
            settings[0].BackFaceMode = BackFaceMode.Collide;
            settings[0].CollisionTolerance = 0f; settings[0].PenetrationTolerance = 0f;

            Mat44 transform = ComTransform(bench.Probe, new Pose(rel, Quaternion.Identity));
            JoltPhysics.NarrowPhaseQuery_CollideShape2(bench.Context.Query, bench.Probe, Vector3.One.ToVec3(), transform, settings,
                Vector3.Zero.ToRVec3(), ClosestPtr, null, IntPtr.Zero, IntPtr.Zero, IntPtr.Zero, IntPtr.Zero);
            if (slot.Error != null) throw slot.Error;
            if (!slot.HasPoint) return point;
            return pose.Position + slot.BestPoint;
        }
        finally
        {
            ReturnBench(bench);
        }
    }

    public static bool Raycast(IntPtr shape, Pose pose, Vector3 origin, Vector3 direction, float maxDistance, out RayHit hit)
    {
        hit = default;
        if (shape == IntPtr.Zero) throw new ArgumentException("The shape must not be zero.", nameof(shape));

        Bench bench = TakeBench();
        try
        {
            bench.Place(shape, new Pose(Vector3.Zero, pose.Rotation));

            // Same rules as RayQueries.Raycast, but the origin is relative to the shape so
            // far-from-origin poses stay precise; the hit's point goes back to world space.
            Vector3 relOrigin = origin - pose.Position;
            bool ok = RayQueries.Raycast(bench.Context, relOrigin, direction, maxDistance, QueryFilter.Everything, out RayHit relHit);
            if (!ok) return false;
            hit = relHit;
            hit.Point += pose.Position;
            hit.Collider = default;
            return true;
        }
        finally
        {
            ReturnBench(bench);
        }
    }

    // ---- GenerateContacts ----

    const float ContactParallelCos = 0.9961947f; // cos 5 degrees
    const float ContactEpsilon = 1e-5f;
    const int MaxContactsPerResult = 4;
    const int ContactPolygonCapacity = 16;

    [ThreadStatic] static List<CollideShapeResult> t_contactResults;
    static readonly CollideShapeResultFn ContactResultFn = (_, result) => OnContactResult(result);
    static readonly IntPtr ContactResultPtr = Marshal.GetFunctionPointerForDelegate(ContactResultFn);

    static void OnContactResult(CollideShapeResult* result)
    {
        if (result == null || t_contactResults == null) return;
        // Native code called this: an exception must not pass through it.
        try { t_contactResults.Add(*result); } catch (Exception) { }
    }

    /// <summary>
    /// Contact manifold between two shapes: up to four points per result when the supporting faces
    /// are parallel within 5 degrees, else the single deepest point. Normal points from B to A;
    /// separation is negative when overlapping. Returns the number of contacts written.
    /// </summary>
    public static int GenerateContacts(IntPtr shapeA, Pose poseA, IntPtr shapeB, Pose poseB, float maxDistance, Span<ContactPoint> contacts)
    {
        if (shapeA == IntPtr.Zero) throw new ArgumentException("Shape A must not be zero.", nameof(shapeA));
        if (shapeB == IntPtr.Zero) throw new ArgumentException("Shape B must not be zero.", nameof(shapeB));
        if (contacts.IsEmpty) return 0;
        if (!(maxDistance >= 0f)) maxDistance = 0f;

        Bench bench = TakeBench();
        try
        {
            bench.Place(shapeB, new Pose(Vector3.Zero, poseB.Rotation));
            var benchPoseA = new Pose(poseA.Position - poseB.Position, poseA.Rotation);
            var benchPoseB = new Pose(Vector3.Zero, poseB.Rotation);

            List<CollideShapeResult> results = t_contactResults ??= new List<CollideShapeResult>(8);
            results.Clear();

            var settings = stackalloc CollideShapeSettings[1];
            JoltPhysics.CollideShapeSettings_Init(settings);
            settings[0].MaxSeparationDistance = maxDistance;
            settings[0].BackFaceMode = BackFaceMode.Ignore;
            settings[0].CollisionTolerance = 0f;
            settings[0].PenetrationTolerance = 0f;

            Mat44 transform = ComTransform(shapeA, benchPoseA);
            JoltPhysics.NarrowPhaseQuery_CollideShape2(bench.Context.Query, shapeA, Vector3.One.ToVec3(), transform, settings,
                Vector3.Zero.ToRVec3(), ContactResultPtr, null, IntPtr.Zero, IntPtr.Zero, IntPtr.Zero, IntPtr.Zero);

            int written = 0;
            for (int r = 0; r < results.Count && written < contacts.Length; r++)
                written += EmitResultContacts(shapeA, benchPoseA, shapeB, benchPoseB, results[r], maxDistance, contacts.Slice(written));
            for (int i = 0; i < written; i++)
                contacts[i].Point += poseB.Position;
            return written;
        }
        finally
        {
            t_contactResults?.Clear();
            ReturnBench(bench);
        }
    }

    static int EmitResultContacts(IntPtr shapeA, Pose poseA, IntPtr shapeB, Pose poseB, in CollideShapeResult result, float maxDistance, Span<ContactPoint> output)
    {
        Vector3 axis = result.PenetrationAxis.ToNumerics();
        float axisLength = axis.Length();
        if (!(axisLength > 1e-12f) || !float.IsFinite(axisLength)) return 0;
        // PenetrationAxis points from shape 1 (A) to shape 2 (B); the contact normal points from B to A.
        Vector3 normal = -axis / axisLength;

        Span<Vector3> faceA = stackalloc Vector3[MaxContactsPerResult];
        Span<Vector3> faceB = stackalloc Vector3[MaxContactsPerResult];
        int countA = SupportingFace(shapeA, poseA, -normal, faceA, out Vector3 normalA);
        int countB = SupportingFace(shapeB, poseB, normal, faceB, out Vector3 normalB);

        if (countA >= 2 && countB >= 2 && Vector3.Dot(normalA, normalB) <= -ContactParallelCos)
            // The narrower one is clipped: a capsule touches a box along its own line, not across the box.
            return countA == 2 && countB > 2
                ? EmitClippedContacts(faceB, countB, normalB, faceA, countA, -normal, maxDistance, output, normal)
                : EmitClippedContacts(faceA, countA, normalA, faceB, countB, normal, maxDistance, output, normal);

        float separation = -result.PenetrationDepth;
        if (!float.IsFinite(separation) || separation > maxDistance + ContactEpsilon) return 0;
        Vector3 point = (result.ContactPointOn1.ToNumerics() + result.ContactPointOn2.ToNumerics()) * 0.5f;
        output[0] = new ContactPoint { Point = point, Normal = normal, Separation = separation };
        return 1;
    }

    static int EmitClippedContacts(Span<Vector3> faceA, int countA, Vector3 normalA, Span<Vector3> faceB, int countB, Vector3 normal, float maxDistance, Span<ContactPoint> output, Vector3 reported)
    {
        Span<Vector3> bufferA = stackalloc Vector3[ContactPolygonCapacity];
        Span<Vector3> bufferB = stackalloc Vector3[ContactPolygonCapacity];
        Span<Vector3> src = bufferA, dst = bufferB;
        for (int i = 0; i < countB; i++) src[i] = faceB[i];
        int count = countB;

        // Sutherland-Hodgman: clip B's face against A's side planes.
        if (countA == 2)
        {
            Vector3 segment = faceA[1] - faceA[0];
            float segmentLength = segment.Length();
            if (segmentLength > 1e-9f)
            {
                segment /= segmentLength;
                count = ClipPolygon(src, count, dst, faceA[0], segment);
                Span<Vector3> swap = src; src = dst; dst = swap;
                if (count > 0)
                {
                    count = ClipPolygon(src, count, dst, faceA[1], -segment);
                    swap = src; src = dst; dst = swap;
                }
            }
        }
        else
        {
            for (int i = 0; i < countA && count > 0; i++)
            {
                Vector3 edge = faceA[(i + 1) % countA] - faceA[i];
                Vector3 side = Vector3.Cross(normalA, edge);
                float sideLength = side.Length();
                if (sideLength < 1e-9f) continue;
                side /= sideLength;
                count = ClipPolygon(src, count, dst, faceA[i], side);
                Span<Vector3> swap = src; src = dst; dst = swap;
            }
        }
        if (count <= 0) return 0;

        Vector3 planePoint = faceA[0];
        Span<Vector3> points = stackalloc Vector3[ContactPolygonCapacity];
        Span<float> separations = stackalloc float[ContactPolygonCapacity];
        int kept = 0;
        for (int i = 0; i < count && kept < ContactPolygonCapacity; i++)
        {
            Vector3 p = src[i];
            float separation = Vector3.Dot(p - planePoint, normalA);
            if (!float.IsFinite(separation) || separation > maxDistance + ContactEpsilon) continue;
            bool duplicate = false;
            for (int j = 0; j < kept; j++)
                if ((points[j] - p).LengthSquared() < 1e-10f) { duplicate = true; break; }
            if (duplicate) continue;
            points[kept] = p;
            separations[kept] = separation;
            kept++;
        }
        if (kept == 0) return 0;

        int emit = Math.Min(kept, MaxContactsPerResult);
        if (kept > MaxContactsPerResult)
        {
            // Keep the deepest points when clipping produced more than four vertices.
            Span<int> order = stackalloc int[ContactPolygonCapacity];
            for (int i = 0; i < kept; i++) order[i] = i;
            for (int i = 1; i < kept; i++)
            {
                int value = order[i];
                int j = i - 1;
                while (j >= 0 && separations[order[j]] > separations[value]) { order[j + 1] = order[j]; j--; }
                order[j + 1] = value;
            }
            for (int i = 0; i < emit && i < output.Length; i++)
            {
                int index = order[i];
                Vector3 p = points[index];
                float separation = separations[index];
                output[i] = new ContactPoint { Point = p + 0.5f * separation * normal, Normal = reported, Separation = separation };
            }
            return Math.Min(emit, output.Length);
        }

        int written = Math.Min(emit, output.Length);
        for (int i = 0; i < written; i++)
        {
            Vector3 p = points[i];
            float separation = separations[i];
            output[i] = new ContactPoint { Point = p + 0.5f * separation * normal, Normal = reported, Separation = separation };
        }
        return written;
    }

    static int ClipPolygon(Span<Vector3> src, int count, Span<Vector3> dst, Vector3 planePoint, Vector3 insideNormal)
    {
        if (count == 0) return 0;
        int outCount = 0;
        Vector3 previous = src[count - 1];
        float previousDistance = Vector3.Dot(previous - planePoint, insideNormal);
        bool previousInside = previousDistance >= -1e-6f;
        for (int i = 0; i < count; i++)
        {
            Vector3 current = src[i];
            float currentDistance = Vector3.Dot(current - planePoint, insideNormal);
            bool currentInside = currentDistance >= -1e-6f;
            if (currentInside)
            {
                if (!previousInside && outCount < dst.Length)
                    dst[outCount++] = previous + (current - previous) * (previousDistance / (previousDistance - currentDistance));
                if (outCount < dst.Length) dst[outCount++] = current;
            }
            else if (previousInside)
            {
                if (outCount < dst.Length)
                    dst[outCount++] = previous + (current - previous) * (previousDistance / (previousDistance - currentDistance));
            }
            previous = current;
            previousDistance = currentDistance;
            previousInside = currentInside;
        }
        return outCount;
    }

    static int SupportingFace(IntPtr shape, Pose pose, Vector3 outward, Span<Vector3> vertices, out Vector3 faceNormal)
    {
        float length = outward.Length();
        if (!(length > 1e-12f) || !float.IsFinite(length))
        {
            faceNormal = Vector3.Zero;
            return 0;
        }
        outward /= length;
        faceNormal = outward;
        switch (JoltPhysics.Shape_GetSubType(shape))
        {
            case ShapeSubType.Box:
                return BoxFace(shape, pose, outward, vertices, out faceNormal);
            case ShapeSubType.Sphere:
                return SphereFace(shape, pose, outward, vertices);
            case ShapeSubType.Capsule:
            case ShapeSubType.RotatedTranslated: // a capsule along X or Z
                return CapsuleFace(shape, pose, outward, vertices);
            default:
                return 0;
        }
    }

    static int SphereFace(IntPtr shape, Pose pose, Vector3 outward, Span<Vector3> vertices)
    {
        float radius = JoltPhysics.SphereShape_GetRadius(shape);
        vertices[0] = pose.Position + outward * radius;
        return 1;
    }

    static int BoxFace(IntPtr shape, Pose pose, Vector3 outward, Span<Vector3> vertices, out Vector3 faceNormal)
    {
        AABox bounds = JoltPhysics.Shape_GetLocalBounds(shape);
        Vector3 min = bounds.Min.ToNumerics(), max = bounds.Max.ToNumerics();
        Vector3 center = (max + min) * 0.5f;
        Vector3 halfOuter = (max - min) * 0.5f;
        float radius = JoltPhysics.BoxShape_GetConvexRadius(shape);
        Vector3 halfInner = new Vector3(MathF.Max(0f, halfOuter.X - radius), MathF.Max(0f, halfOuter.Y - radius), MathF.Max(0f, halfOuter.Z - radius));

        Vector3 direction = Vector3.Transform(outward, Quaternion.Inverse(pose.Rotation));
        int axis = 0;
        float best = MathF.Abs(direction.X);
        if (MathF.Abs(direction.Y) > best) { best = MathF.Abs(direction.Y); axis = 1; }
        if (MathF.Abs(direction.Z) > best) { best = MathF.Abs(direction.Z); axis = 2; }
        float component = axis == 0 ? direction.X : axis == 1 ? direction.Y : direction.Z;
        float sign = component >= 0f ? 1f : -1f;

        Vector3 localNormal = Axis(axis) * sign;
        faceNormal = Vector3.Transform(localNormal, pose.Rotation);
        int a1 = (axis + 1) % 3, a2 = (axis + 2) % 3;
        if (sign < 0f) (a1, a2) = (a2, a1);
        Vector3 basePoint = center + localNormal * halfOuter[axis];
        Vector3 u = Axis(a1) * halfInner[a1];
        Vector3 v = Axis(a2) * halfInner[a2];
        vertices[0] = ToWorld(pose, basePoint + u + v);
        vertices[1] = ToWorld(pose, basePoint - u + v);
        vertices[2] = ToWorld(pose, basePoint - u - v);
        vertices[3] = ToWorld(pose, basePoint + u - v);
        return 4;
    }

    static int CapsuleFace(IntPtr shape, Pose pose, Vector3 outward, Span<Vector3> vertices)
    {
        IntPtr inner = shape;
        if (JoltPhysics.Shape_GetSubType(shape) != ShapeSubType.Capsule)
        {
            inner = JoltPhysics.DecoratedShape_GetInnerShape(shape);
            if (inner == IntPtr.Zero || JoltPhysics.Shape_GetSubType(inner) != ShapeSubType.Capsule) return 0;
        }
        float radius = JoltPhysics.CapsuleShape_GetRadius(inner);
        float half = JoltPhysics.CapsuleShape_GetHalfHeightOfCylinder(inner);
        if (half <= 1e-5f)
        {
            vertices[0] = pose.Position + outward * radius;
            return 1;
        }

        AABox bounds = JoltPhysics.Shape_GetLocalBounds(shape);
        Vector3 min = bounds.Min.ToNumerics(), max = bounds.Max.ToNumerics();
        Vector3 halfBounds = (max - min) * 0.5f;
        int axis = 0;
        if (halfBounds.Y >= halfBounds.X && halfBounds.Y >= halfBounds.Z) axis = 1;
        else if (halfBounds.Z > halfBounds.X && halfBounds.Z > halfBounds.Y) axis = 2;

        Vector3 direction = Vector3.Transform(outward, Quaternion.Inverse(pose.Rotation));
        Vector3 axisLocal = Axis(axis);
        Vector3 end1 = axisLocal * half, end2 = -axisLocal * half;
        float dot1 = Vector3.Dot(end1, direction), dot2 = Vector3.Dot(end2, direction);
        Vector3 shift = direction * radius;
        if (MathF.Abs(dot1 - dot2) <= 1e-4f * MathF.Max(1f, radius))
        {
            vertices[0] = ToWorld(pose, end1 + shift);
            vertices[1] = ToWorld(pose, end2 + shift);
            return 2;
        }
        vertices[0] = ToWorld(pose, (dot1 >= dot2 ? end1 : end2) + shift);
        return 1;
    }

    static Vector3 Axis(int index) => index == 0 ? Vector3.UnitX : index == 1 ? Vector3.UnitY : Vector3.UnitZ;

    static Vector3 ToWorld(Pose pose, Vector3 local) => pose.Position + Vector3.Transform(local, pose.Rotation);
}
