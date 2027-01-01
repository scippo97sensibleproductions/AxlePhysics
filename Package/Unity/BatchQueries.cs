using System;
using System.Threading;
using Unity.Collections;
using Unity.Jobs;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>Parameters shared by the batched query commands. hitMultipleFaces is honoured by batched rays (maxHits &gt; 1): every crossed face is its own hit.</summary>
public struct QueryParameters
{
    public int layerMask;
    public bool hitMultipleFaces;
    public QueryTriggerInteraction hitTriggers;
    public bool hitBackfaces;

    public QueryParameters(int layerMask = Physics.DefaultRaycastLayers, bool hitMultipleFaces = false, QueryTriggerInteraction hitTriggers = QueryTriggerInteraction.UseGlobal, bool hitBackfaces = false)
    {
        this.layerMask = layerMask;
        this.hitMultipleFaces = hitMultipleFaces;
        this.hitTriggers = hitTriggers;
        this.hitBackfaces = hitBackfaces;
    }

    public static QueryParameters Default => new(Physics.DefaultRaycastLayers, false, QueryTriggerInteraction.UseGlobal, false);
}

/// <summary>Plain-data result of a batched overlap query; the collider is looked up by id.</summary>
public struct ColliderHit
{
    /// <summary>A ColliderId as a plain number: assemblies that put this struct in a NativeArray need no reference to the engine core.</summary>
    internal uint m_Collider;
    internal EntityId m_Entity;

    public EntityId entityId => m_Entity;
    public Collider collider => PhysicsRuntime.Find(new ColliderId(m_Collider));
}

/// <summary>One ray of a batched raycast. ScheduleBatch runs the whole batch on our own worker threads and returns only when it is done; nothing is deferred to Unity's job system.</summary>
public struct RaycastCommand
{
    public Vector3 from;
    public Vector3 direction;
    public float distance;
    public QueryParameters queryParameters;
    public PhysicsScene physicsScene;

    public RaycastCommand(Vector3 from, Vector3 direction, QueryParameters queryParameters, float distance = float.MaxValue)
    {
        this.from = from;
        this.direction = direction;
        this.queryParameters = queryParameters;
        this.distance = distance;
        physicsScene = new PhysicsScene(true);
    }

    public RaycastCommand(PhysicsScene physicsScene, Vector3 from, Vector3 direction, QueryParameters queryParameters, float distance = float.MaxValue)
    {
        this.from = from;
        this.direction = direction;
        this.queryParameters = queryParameters;
        this.distance = distance;
        this.physicsScene = physicsScene;
    }

    public static JobHandle ScheduleBatch(NativeArray<RaycastCommand> commands, NativeArray<RaycastHit> results, int minCommandsPerJob, JobHandle dependsOn = default)
        => ScheduleBatch(commands, results, minCommandsPerJob, 1, dependsOn);

    public static JobHandle ScheduleBatch(NativeArray<RaycastCommand> commands, NativeArray<RaycastHit> results, int minCommandsPerJob, int maxHits, JobHandle dependsOn = default)
        => BatchRunner.RunRays(commands, results, minCommandsPerJob, maxHits, dependsOn);
}

/// <summary>One sphere cast of a batched spherecast; same synchronous execution as <see cref="RaycastCommand"/>.</summary>
public struct SpherecastCommand
{
    public Vector3 origin;
    public float radius;
    public Vector3 direction;
    public float distance;
    public QueryParameters queryParameters;
    public PhysicsScene physicsScene;

    public SpherecastCommand(Vector3 origin, float radius, Vector3 direction, QueryParameters queryParameters, float distance = float.MaxValue)
    {
        this.origin = origin;
        this.radius = radius;
        this.direction = direction;
        this.queryParameters = queryParameters;
        this.distance = distance;
        physicsScene = new PhysicsScene(true);
    }

    public SpherecastCommand(PhysicsScene physicsScene, Vector3 origin, float radius, Vector3 direction, QueryParameters queryParameters, float distance = float.MaxValue)
    {
        this.origin = origin;
        this.radius = radius;
        this.direction = direction;
        this.queryParameters = queryParameters;
        this.distance = distance;
        this.physicsScene = physicsScene;
    }

    public static JobHandle ScheduleBatch(NativeArray<SpherecastCommand> commands, NativeArray<RaycastHit> results, int minCommandsPerJob, JobHandle dependsOn = default)
        => ScheduleBatch(commands, results, minCommandsPerJob, 1, dependsOn);

    public static JobHandle ScheduleBatch(NativeArray<SpherecastCommand> commands, NativeArray<RaycastHit> results, int minCommandsPerJob, int maxHits, JobHandle dependsOn = default)
        => BatchRunner.RunSpheres(commands, results, minCommandsPerJob, maxHits, dependsOn);
}

/// <summary>One sphere overlap of a batched overlap test; same synchronous execution as <see cref="RaycastCommand"/>.</summary>
public struct OverlapSphereCommand
{
    public Vector3 point;
    public float radius;
    public QueryParameters queryParameters;
    public PhysicsScene physicsScene;

    public OverlapSphereCommand(Vector3 point, float radius, QueryParameters queryParameters)
    {
        this.point = point;
        this.radius = radius;
        this.queryParameters = queryParameters;
        physicsScene = new PhysicsScene(true);
    }

    public OverlapSphereCommand(PhysicsScene physicsScene, Vector3 point, float radius, QueryParameters queryParameters)
    {
        this.point = point;
        this.radius = radius;
        this.queryParameters = queryParameters;
        this.physicsScene = physicsScene;
    }

    public static JobHandle ScheduleBatch(NativeArray<OverlapSphereCommand> commands, NativeArray<ColliderHit> results, int minCommandsPerJob, int maxHits, JobHandle dependsOn = default)
        => BatchRunner.RunOverlapSpheres(commands, results, minCommandsPerJob, maxHits, dependsOn);
}

/// <summary>One capsule overlap of a batched overlap test; same synchronous execution as <see cref="RaycastCommand"/>.</summary>
public struct OverlapCapsuleCommand
{
    public Vector3 point0;
    public Vector3 point1;
    public float radius;
    public QueryParameters queryParameters;
    public PhysicsScene physicsScene;

    public OverlapCapsuleCommand(Vector3 point0, Vector3 point1, float radius, QueryParameters queryParameters)
    {
        this.point0 = point0;
        this.point1 = point1;
        this.radius = radius;
        this.queryParameters = queryParameters;
        physicsScene = new PhysicsScene(true);
    }

    public OverlapCapsuleCommand(PhysicsScene physicsScene, Vector3 point0, Vector3 point1, float radius, QueryParameters queryParameters)
    {
        this.point0 = point0;
        this.point1 = point1;
        this.radius = radius;
        this.queryParameters = queryParameters;
        this.physicsScene = physicsScene;
    }

    public static JobHandle ScheduleBatch(NativeArray<OverlapCapsuleCommand> commands, NativeArray<ColliderHit> results, int minCommandsPerJob, int maxHits, JobHandle dependsOn = default)
        => BatchRunner.RunOverlapCapsules(commands, results, minCommandsPerJob, maxHits, dependsOn);
}

/// <summary>
/// Runs batched queries. ScheduleBatch does the whole batch before it returns and returns a completed
/// handle: our own worker threads do the work, not Unity's job system, so results are readable at once.
/// The commands are reached from the workers through a raw pointer pinned for the duration of the run;
/// hits are staged in reused buffers, and the final conversion runs on the worker threads too,
/// through a raw pointer pinned for the duration of that run.
/// </summary>
internal static unsafe partial class BatchRunner
{
    internal static readonly ParallelRanges s_ranges = new();

    static RayHit[] s_rayHits;
    static ColliderId[] s_colliderHits;
    static int[] s_counts;
    static int s_maxHits;
    static bool s_queriesHitTriggers;
    static WorldContext s_context;
    static int s_busy;

    static RaycastCommand* s_rayCommands;
    static SpherecastCommand* s_sphereCommands;
    static OverlapSphereCommand* s_overlapSphereCommands;
    static OverlapCapsuleCommand* s_overlapCapsuleCommands;
    static RaycastHit* s_rayResults;
    static ColliderHit* s_colliderResults;

    static readonly Action<int, int> s_runRays = RunRays;
    static readonly Action<int, int> s_runSpheres = RunSpheres;
    static readonly Action<int, int> s_runOverlapSpheres = RunOverlapSpheres;
    static readonly Action<int, int> s_runOverlapCapsules = RunOverlapCapsules;
    static readonly Action<int, int> s_convertRays = ConvertRays;
    static readonly Action<int, int> s_convertColliders = ConvertColliders;

    internal static JobHandle RunRays(NativeArray<RaycastCommand> commands, NativeArray<RaycastHit> results, int minCommandsPerJob, int maxHits, JobHandle dependsOn)
    {
        if (!Begin(dependsOn, commands.Length, results.Length, maxHits)) return default;
        try
        {
            Prepare(commands.Length, maxHits);
            fixed (RaycastCommand* p = commands.AsSpan())
            fixed (RaycastHit* r = results.AsSpan())
            {
                s_rayCommands = p;
                s_rayResults = r;
                s_ranges.Run(commands.Length, Math.Max(1, minCommandsPerJob), s_runRays);
            }
            return default;
        }
        finally { End(); }
    }

    internal static JobHandle RunSpheres(NativeArray<SpherecastCommand> commands, NativeArray<RaycastHit> results, int minCommandsPerJob, int maxHits, JobHandle dependsOn)
    {
        if (!Begin(dependsOn, commands.Length, results.Length, maxHits)) return default;
        try
        {
            Prepare(commands.Length, maxHits);
            fixed (SpherecastCommand* p = commands.AsSpan())
            fixed (RaycastHit* r = results.AsSpan())
            {
                s_sphereCommands = p;
                s_rayResults = r;
                s_ranges.Run(commands.Length, Math.Max(1, minCommandsPerJob), s_runSpheres);
            }
            return default;
        }
        finally { End(); }
    }

    internal static JobHandle RunOverlapSpheres(NativeArray<OverlapSphereCommand> commands, NativeArray<ColliderHit> results, int minCommandsPerJob, int maxHits, JobHandle dependsOn)
    {
        if (!Begin(dependsOn, commands.Length, results.Length, maxHits)) return default;
        try
        {
            Prepare(commands.Length, maxHits);
            fixed (OverlapSphereCommand* p = commands.AsSpan())
            {
                s_overlapSphereCommands = p;
                s_ranges.Run(commands.Length, Math.Max(1, minCommandsPerJob), s_runOverlapSpheres);
            }
            ConvertColliderResults(results, commands.Length);
            return default;
        }
        finally { End(); }
    }

    internal static JobHandle RunOverlapCapsules(NativeArray<OverlapCapsuleCommand> commands, NativeArray<ColliderHit> results, int minCommandsPerJob, int maxHits, JobHandle dependsOn)
    {
        if (!Begin(dependsOn, commands.Length, results.Length, maxHits)) return default;
        try
        {
            Prepare(commands.Length, maxHits);
            fixed (OverlapCapsuleCommand* p = commands.AsSpan())
            {
                s_overlapCapsuleCommands = p;
                s_ranges.Run(commands.Length, Math.Max(1, minCommandsPerJob), s_runOverlapCapsules);
            }
            ConvertColliderResults(results, commands.Length);
            return default;
        }
        finally { End(); }
    }

    static bool Begin(JobHandle dependsOn, int commandCount, int resultCount, int maxHits)
    {
        if (Interlocked.Exchange(ref s_busy, 1) != 0)
            throw new InvalidOperationException("Batched queries run one at a time and from the main thread.");
        try
        {
            dependsOn.Complete();
            Validate(commandCount, resultCount, maxHits);
        }
        catch
        {
            End();
            throw;
        }
        if (commandCount == 0)
        {
            End();
            return false;
        }
        return true;
    }

    static void End()
    {
        s_context = null;
        s_rayCommands = null;
        s_sphereCommands = null;
        s_overlapSphereCommands = null;
        s_overlapCapsuleCommands = null;
        s_rayResults = null;
        s_boxcastCommands = null;
        s_capsulecastCommands = null;
        s_overlapBoxCommands = null;
        if (s_closestShapes != null)
            Array.Clear(s_closestShapes, 0, s_closestCount);
        s_closestCount = 0;
        Volatile.Write(ref s_busy, 0);
    }

    static void Validate(int commandCount, int resultCount, int maxHits)
    {
        if (maxHits < 1)
            throw new ArgumentException("maxHits must be at least 1.", nameof(maxHits));
        if (resultCount < (long)commandCount * maxHits)
            throw new ArgumentException("The results array is too small for the commands and maxHits.");
    }

    static void Prepare(int commandCount, int maxHits)
    {
        PhysicsRuntime.PrepareQuery();
        s_context = PhysicsRuntime.World.Context;
        s_queriesHitTriggers = Physics.queriesHitTriggers;
        s_maxHits = maxHits;
        int needed = commandCount * maxHits;
        s_rayHits = Grow(s_rayHits, needed);
        s_colliderHits = Grow(s_colliderHits, needed);
        s_counts = Grow(s_counts, commandCount);
    }

    static T[] Grow<T>(T[] buffer, int needed)
    {
        // Above 2^30 doubling would overflow.
        int size = needed > 1 << 30 ? needed : 1;
        while (size < needed)
            size <<= 1;
        return buffer != null && buffer.Length >= size ? buffer : new T[size];
    }

    static QueryFilter MakeFilter(QueryParameters queryParameters) => new()
    {
        Layers = unchecked((uint)queryParameters.layerMask),
        HitSensors = queryParameters.hitTriggers switch
        {
            QueryTriggerInteraction.Ignore => false,
            QueryTriggerInteraction.Collide => true,
            _ => s_queriesHitTriggers,
        },
        HitBackFaces = queryParameters.hitBackfaces,
    };

    static bool IsValidCast(Vector3 direction, float maxDistance)
    {
        if (maxDistance <= 0f || float.IsNaN(maxDistance))
            return false;
        float sqrMagnitude = direction.sqrMagnitude;
        return sqrMagnitude > 0f && float.IsFinite(sqrMagnitude);
    }

    // Workers below call only engine code (plus QueryShapes, which keeps its shapes per thread) and read
    // PhysicsRuntime's tables through FindAnyThread, which makes no Unity call. They never touch a
    // NativeArray; results are reached through a raw pointer pinned for the run.

    static void RunRays(int start, int end)
    {
        WorldContext context = s_context;
        int maxHits = s_maxHits;
        for (int i = start; i < end; i++)
        {
            RaycastCommand command = s_rayCommands[i];
            // Results go straight to their place: a second pass over thousands of them costs as much as many rays.
            s_counts[i] = 0;
            if (!IsValidCast(command.direction, command.distance)) { s_rayResults[i * maxHits] = default; continue; }
            QueryFilter filter = MakeFilter(command.queryParameters);
            if (maxHits == 1)
            {
                s_rayResults[i] = RayQueries.Raycast(context, command.from.ToCore(), command.direction.ToCore(), command.distance, filter, out RayHit hit) ? RaycastHit.From(in hit) : default;
                continue;
            }
            if (command.queryParameters.hitMultipleFaces)
            {
                s_counts[i] = RayQueries.RaycastFaces(context, command.from.ToCore(), command.direction.ToCore(), command.distance, filter, s_rayHits.AsSpan(i * maxHits, maxHits));
            }
            else
            {
                s_counts[i] = RayQueries.RaycastAll(context, command.from.ToCore(), command.direction.ToCore(), command.distance, filter, s_rayHits.AsSpan(i * maxHits, maxHits));
            }
            ConvertRays(i, i + 1);
        }
    }

    static void RunSpheres(int start, int end)
    {
        WorldContext context = s_context;
        int maxHits = s_maxHits;
        for (int i = start; i < end; i++)
        {
            SpherecastCommand command = s_sphereCommands[i];
            s_counts[i] = 0;
            if (!IsValidCast(command.direction, command.distance)) { s_rayResults[i * maxHits] = default; continue; }
            QueryFilter filter = MakeFilter(command.queryParameters);
            if (maxHits == 1)
                s_rayResults[i] = SweepQueries.SphereCast(context, command.origin.ToCore(), command.radius, command.direction.ToCore(), command.distance, filter, out RayHit hit) ? RaycastHit.From(in hit) : default;
            else
            {
                IntPtr shape = QueryShapes.Sphere(command.radius);
                var pose = new Pose(command.origin.ToCore(), global::System.Numerics.Quaternion.Identity);
                s_counts[i] = SweepQueries.ShapeCastAll(context, shape, pose, command.direction.ToCore(), command.distance, filter, s_rayHits.AsSpan(i * maxHits, maxHits));
                ConvertRays(i, i + 1);
            }
        }
    }

    static void RunOverlapSpheres(int start, int end)
    {
        WorldContext context = s_context;
        int maxHits = s_maxHits;
        for (int i = start; i < end; i++)
        {
            OverlapSphereCommand command = s_overlapSphereCommands[i];
            QueryFilter filter = MakeFilter(command.queryParameters);
            s_counts[i] = OverlapQueries.Sphere(context, command.point.ToCore(), command.radius, filter, s_colliderHits.AsSpan(i * maxHits, maxHits));
        }
    }

    static void RunOverlapCapsules(int start, int end)
    {
        WorldContext context = s_context;
        int maxHits = s_maxHits;
        for (int i = start; i < end; i++)
        {
            OverlapCapsuleCommand command = s_overlapCapsuleCommands[i];
            QueryFilter filter = MakeFilter(command.queryParameters);
            IntPtr shape = QueryShapes.Capsule(command.point0, command.point1, command.radius, out Pose pose);
            s_counts[i] = OverlapQueries.Shape(context, shape, pose, filter, s_colliderHits.AsSpan(i * maxHits, maxHits));
        }
    }

    static void ConvertRayResults(NativeArray<RaycastHit> results, int commandCount)
    {
        fixed (RaycastHit* p = results.AsSpan())
        {
            s_rayResults = p;
            try { s_ranges.Run(commandCount, 256, s_convertRays); } finally { s_rayResults = null; }
        }
    }

    static void ConvertRays(int start, int end)
    {
        RaycastHit* dest = s_rayResults;
        int maxHits = s_maxHits;
        for (int i = start; i < end; i++)
        {
            int at = i * maxHits;
            int count = s_counts[i];
            for (int j = 0; j < count; j++)
                dest[at + j] = RaycastHit.From(in s_rayHits[at + j]);
            if (count < maxHits)
                dest[at + count] = default;
        }
    }

    static void ConvertColliderResults(NativeArray<ColliderHit> results, int commandCount)
    {
        fixed (ColliderHit* p = results.AsSpan())
        {
            s_colliderResults = p;
            try { s_ranges.Run(commandCount, 256, s_convertColliders); } finally { s_colliderResults = null; }
        }
    }

    static void ConvertColliders(int start, int end)
    {
        ColliderHit* dest = s_colliderResults;
        int maxHits = s_maxHits;
        for (int i = start; i < end; i++)
        {
            int at = i * maxHits;
            int count = s_counts[i];
            int written = 0;
            for (int j = 0; j < count; j++)
            {
                ColliderId id = s_colliderHits[at + j];
                Collider collider = PhysicsRuntime.FindAnyThread(id);
                if (collider is null) continue;
                dest[at + written++] = new ColliderHit { m_Collider = id.Value, m_Entity = collider.Entity };
            }
            if (written < maxHits)
                dest[at + written] = default;
        }
    }
}
