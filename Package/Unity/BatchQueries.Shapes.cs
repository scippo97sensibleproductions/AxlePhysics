using System;
using Unity.Collections;
using Unity.Jobs;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>One box cast of a batched boxcast; same synchronous execution as <see cref="RaycastCommand"/>.</summary>
public struct BoxcastCommand
{
    public Vector3 center;
    public Vector3 halfExtents;
    public Quaternion orientation;
    public Vector3 direction;
    public QueryParameters queryParameters;
    public float distance;
    public PhysicsScene physicsScene;

    public BoxcastCommand(Vector3 center, Vector3 halfExtents, Quaternion orientation, Vector3 direction, QueryParameters queryParameters, float distance = float.MaxValue)
    {
        this.center = center;
        this.halfExtents = halfExtents;
        this.orientation = orientation;
        this.direction = direction;
        this.queryParameters = queryParameters;
        this.distance = distance;
        physicsScene = new PhysicsScene(true);
    }

    public BoxcastCommand(PhysicsScene physicsScene, Vector3 center, Vector3 halfExtents, Quaternion orientation, Vector3 direction, QueryParameters queryParameters, float distance = float.MaxValue)
    {
        this.center = center;
        this.halfExtents = halfExtents;
        this.orientation = orientation;
        this.direction = direction;
        this.queryParameters = queryParameters;
        this.distance = distance;
        this.physicsScene = physicsScene;
    }

    public static JobHandle ScheduleBatch(NativeArray<BoxcastCommand> commands, NativeArray<RaycastHit> results, int minCommandsPerJob, JobHandle dependsOn = default)
        => ScheduleBatch(commands, results, minCommandsPerJob, 1, dependsOn);

    public static JobHandle ScheduleBatch(NativeArray<BoxcastCommand> commands, NativeArray<RaycastHit> results, int minCommandsPerJob, int maxHits, JobHandle dependsOn = default)
        => BatchRunner.RunBoxcasts(commands, results, minCommandsPerJob, maxHits, dependsOn);
}

/// <summary>One capsule cast of a batched capsulecast; same synchronous execution as <see cref="RaycastCommand"/>.</summary>
public struct CapsulecastCommand
{
    public Vector3 point1;
    public Vector3 point2;
    public float radius;
    public Vector3 direction;
    public QueryParameters queryParameters;
    public float distance;
    public PhysicsScene physicsScene;

    public CapsulecastCommand(Vector3 p1, Vector3 p2, float radius, Vector3 direction, QueryParameters queryParameters, float distance = float.MaxValue)
    {
        point1 = p1;
        point2 = p2;
        this.radius = radius;
        this.direction = direction;
        this.queryParameters = queryParameters;
        this.distance = distance;
        physicsScene = new PhysicsScene(true);
    }

    public CapsulecastCommand(PhysicsScene physicsScene, Vector3 p1, Vector3 p2, float radius, Vector3 direction, QueryParameters queryParameters, float distance = float.MaxValue)
    {
        point1 = p1;
        point2 = p2;
        this.radius = radius;
        this.direction = direction;
        this.queryParameters = queryParameters;
        this.distance = distance;
        this.physicsScene = physicsScene;
    }

    public static JobHandle ScheduleBatch(NativeArray<CapsulecastCommand> commands, NativeArray<RaycastHit> results, int minCommandsPerJob, JobHandle dependsOn = default)
        => ScheduleBatch(commands, results, minCommandsPerJob, 1, dependsOn);

    public static JobHandle ScheduleBatch(NativeArray<CapsulecastCommand> commands, NativeArray<RaycastHit> results, int minCommandsPerJob, int maxHits, JobHandle dependsOn = default)
        => BatchRunner.RunCapsulecasts(commands, results, minCommandsPerJob, maxHits, dependsOn);
}

/// <summary>One box overlap of a batched overlap test; same synchronous execution as <see cref="RaycastCommand"/>.</summary>
public struct OverlapBoxCommand
{
    public Vector3 center;
    public Vector3 halfExtents;
    public Quaternion orientation;
    public QueryParameters queryParameters;
    public PhysicsScene physicsScene;

    public OverlapBoxCommand(Vector3 center, Vector3 halfExtents, Quaternion orientation, QueryParameters queryParameters)
    {
        this.center = center;
        this.halfExtents = halfExtents;
        this.orientation = orientation;
        this.queryParameters = queryParameters;
        physicsScene = new PhysicsScene(true);
    }

    public OverlapBoxCommand(PhysicsScene physicsScene, Vector3 center, Vector3 halfExtents, Quaternion orientation, QueryParameters queryParameters)
    {
        this.center = center;
        this.halfExtents = halfExtents;
        this.orientation = orientation;
        this.queryParameters = queryParameters;
        this.physicsScene = physicsScene;
    }

    public static JobHandle ScheduleBatch(NativeArray<OverlapBoxCommand> commands, NativeArray<ColliderHit> results, int minCommandsPerJob, int maxHits, JobHandle dependsOn = default)
        => BatchRunner.RunOverlapBoxes(commands, results, minCommandsPerJob, maxHits, dependsOn);
}

/// <summary>
/// One closest-point request of a batched closest-point test. The results are the closest points; a null,
/// unknown or concave collider gives the input point back. The scale field is stored and not applied: the
/// collider's own scale from its Transform is used, exactly as Physics.ClosestPoint does.
/// </summary>
public struct ClosestPointCommand
{
    public Vector3 point;
    public EntityId colliderEntityId;
    public Vector3 position;
    public Quaternion rotation;
    /// <summary>Stored and not applied; the collider's own scale is used (see the struct summary).</summary>
    public Vector3 scale;

    public ClosestPointCommand(Vector3 point, Collider collider, Vector3 position, Quaternion rotation, Vector3 scale)
        : this(point, collider != null ? collider.Entity : default, position, rotation, scale) { }

    public ClosestPointCommand(Vector3 point, EntityId colliderEntityId, Vector3 position, Quaternion rotation, Vector3 scale)
    {
        this.point = point;
        this.colliderEntityId = colliderEntityId;
        this.position = position;
        this.rotation = rotation;
        this.scale = scale;
    }

    public static JobHandle ScheduleBatch(NativeArray<ClosestPointCommand> commands, NativeArray<Vector3> results, int minCommandsPerJob, JobHandle dependsOn = default)
        => BatchRunner.RunClosestPoints(commands, results, minCommandsPerJob, dependsOn);
}

internal static unsafe partial class BatchRunner
{
    static BoxcastCommand* s_boxcastCommands;
    static CapsulecastCommand* s_capsulecastCommands;
    static OverlapBoxCommand* s_overlapBoxCommands;

    static readonly Action<int, int> s_runBoxcasts = RunBoxcasts;
    static readonly Action<int, int> s_runCapsulecasts = RunCapsulecasts;
    static readonly Action<int, int> s_runOverlapBoxes = RunOverlapBoxes;
    static readonly Action<int, int> s_runClosestPoints = RunClosestPoints;

    // Reused main-thread staging for ClosestPoint: TryGetShape may only run on the main thread, so each
    // command's shape and world pose are resolved here before the workers measure the nearest point.
    // Closest starts as the input point, so an unknown or concave collider gives the point back.
    static IntPtr[] s_closestShapes;
    static Pose[] s_closestPoses;
    static Vector3[] s_closestPoints;
    static int s_closestCount;

    internal static JobHandle RunBoxcasts(NativeArray<BoxcastCommand> commands, NativeArray<RaycastHit> results, int minCommandsPerJob, int maxHits, JobHandle dependsOn)
    {
        if (!Begin(dependsOn, commands.Length, results.Length, maxHits)) return default;
        try
        {
            Prepare(commands.Length, maxHits);
            fixed (BoxcastCommand* p = commands.AsSpan())
            {
                s_boxcastCommands = p;
                s_ranges.Run(commands.Length, Math.Max(1, minCommandsPerJob), s_runBoxcasts);
            }
            ConvertRayResults(results, commands.Length);
            return default;
        }
        finally { End(); }
    }

    internal static JobHandle RunCapsulecasts(NativeArray<CapsulecastCommand> commands, NativeArray<RaycastHit> results, int minCommandsPerJob, int maxHits, JobHandle dependsOn)
    {
        if (!Begin(dependsOn, commands.Length, results.Length, maxHits)) return default;
        try
        {
            Prepare(commands.Length, maxHits);
            fixed (CapsulecastCommand* p = commands.AsSpan())
            {
                s_capsulecastCommands = p;
                s_ranges.Run(commands.Length, Math.Max(1, minCommandsPerJob), s_runCapsulecasts);
            }
            ConvertRayResults(results, commands.Length);
            return default;
        }
        finally { End(); }
    }

    internal static JobHandle RunOverlapBoxes(NativeArray<OverlapBoxCommand> commands, NativeArray<ColliderHit> results, int minCommandsPerJob, int maxHits, JobHandle dependsOn)
    {
        if (!Begin(dependsOn, commands.Length, results.Length, maxHits)) return default;
        try
        {
            Prepare(commands.Length, maxHits);
            fixed (OverlapBoxCommand* p = commands.AsSpan())
            {
                s_overlapBoxCommands = p;
                s_ranges.Run(commands.Length, Math.Max(1, minCommandsPerJob), s_runOverlapBoxes);
            }
            ConvertColliderResults(results, commands.Length);
            return default;
        }
        finally { End(); }
    }

    internal static JobHandle RunClosestPoints(NativeArray<ClosestPointCommand> commands, NativeArray<Vector3> results, int minCommandsPerJob, JobHandle dependsOn)
    {
        // Begin sees commands.Length as a fitting result count; the check in the try keeps its own message.
        if (!Begin(dependsOn, commands.Length, commands.Length, 1)) return default;
        try
        {
            if (results.Length < commands.Length)
                throw new ArgumentException("The results array is too small for the commands.");
            PrepareStaging(commands.Length);
            for (int i = 0; i < commands.Length; i++)
            {
                ClosestPointCommand command = commands[i];
                s_closestPoints[i] = command.point;
                s_closestShapes[i] = IntPtr.Zero;
                Collider collider = command.colliderEntityId == default ? null : Resources.EntityIdToObject(command.colliderEntityId) as Collider;
                if (collider == null) continue;
                if (collider.IsConcave) continue;
                if (!collider.TryGetShape(out IntPtr shape, out Vector3 offset, out Quaternion shapeRotation)) continue;
                s_closestShapes[i] = shape;
                s_closestPoses[i] = Collider.ShapePose(command.position, QueryShapes.Orientation(command.rotation), offset, shapeRotation);
            }
            s_ranges.Run(commands.Length, Math.Max(1, minCommandsPerJob), s_runClosestPoints);
            Span<Vector3> dest = results.AsSpan();
            for (int i = 0; i < commands.Length; i++)
                dest[i] = s_closestPoints[i];
            return default;
        }
        finally { End(); }
    }

    static void PrepareStaging(int commandCount)
    {
        PhysicsRuntime.PrepareQuery();
        s_closestShapes = Grow(s_closestShapes, commandCount);
        s_closestPoses = Grow(s_closestPoses, commandCount);
        s_closestPoints = Grow(s_closestPoints, commandCount);
        s_closestCount = commandCount;
    }

    static void RunBoxcasts(int start, int end)
    {
        WorldContext context = s_context;
        int maxHits = s_maxHits;
        for (int i = start; i < end; i++)
        {
            BoxcastCommand command = s_boxcastCommands[i];
            s_counts[i] = 0;
            if (!IsValidCast(command.direction, command.distance)) continue;
            QueryFilter filter = MakeFilter(command.queryParameters);
            IntPtr shape = QueryShapes.Box(command.halfExtents);
            var pose = new Pose(command.center.ToCore(), QueryShapes.Orientation(command.orientation).ToCore());
            if (maxHits == 1)
            {
                if (SweepQueries.ShapeCast(context, shape, pose, command.direction.ToCore(), command.distance, filter, out RayHit hit))
                {
                    s_rayHits[i] = hit;
                    s_counts[i] = 1;
                }
            }
            else
            {
                s_counts[i] = SweepQueries.ShapeCastAll(context, shape, pose, command.direction.ToCore(), command.distance, filter, s_rayHits.AsSpan(i * maxHits, maxHits));
            }
        }
    }

    static void RunCapsulecasts(int start, int end)
    {
        WorldContext context = s_context;
        int maxHits = s_maxHits;
        for (int i = start; i < end; i++)
        {
            CapsulecastCommand command = s_capsulecastCommands[i];
            s_counts[i] = 0;
            if (!IsValidCast(command.direction, command.distance)) continue;
            QueryFilter filter = MakeFilter(command.queryParameters);
            IntPtr shape = QueryShapes.Capsule(command.point1, command.point2, command.radius, out Pose pose);
            if (maxHits == 1)
            {
                if (SweepQueries.ShapeCast(context, shape, pose, command.direction.ToCore(), command.distance, filter, out RayHit hit))
                {
                    s_rayHits[i] = hit;
                    s_counts[i] = 1;
                }
            }
            else
            {
                s_counts[i] = SweepQueries.ShapeCastAll(context, shape, pose, command.direction.ToCore(), command.distance, filter, s_rayHits.AsSpan(i * maxHits, maxHits));
            }
        }
    }

    static void RunOverlapBoxes(int start, int end)
    {
        WorldContext context = s_context;
        int maxHits = s_maxHits;
        for (int i = start; i < end; i++)
        {
            OverlapBoxCommand command = s_overlapBoxCommands[i];
            QueryFilter filter = MakeFilter(command.queryParameters);
            IntPtr shape = QueryShapes.Box(command.halfExtents);
            var pose = new Pose(command.center.ToCore(), QueryShapes.Orientation(command.orientation).ToCore());
            s_counts[i] = OverlapQueries.Shape(context, shape, pose, filter, s_colliderHits.AsSpan(i * maxHits, maxHits));
        }
    }

    static void RunClosestPoints(int start, int end)
    {
        for (int i = start; i < end; i++)
        {
            IntPtr shape = s_closestShapes[i];
            if (shape == IntPtr.Zero) continue;
            Vector3 point = s_closestPoints[i];
            global::System.Numerics.Vector3 closest = ShapePairs.ClosestPoint(shape, s_closestPoses[i], point.ToCore());
            s_closestPoints[i] = closest.ToUnity();
        }
    }
}
