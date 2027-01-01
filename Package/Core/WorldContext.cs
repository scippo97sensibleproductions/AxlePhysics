using System; using System.Numerics; using System.Runtime.InteropServices; using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

public sealed class WorldSettings
{
    public int MaxBodies = 16384, MaxBodyPairs = 65536, MaxContacts = 32768;
    /// <summary>Jolt worker threads besides the thread that calls Step; 0 runs everything on that thread.</summary>
    public int WorkerThreads = Math.Max(1, Environment.ProcessorCount - 2);
    public uint TempBytes = 64 << 20;
    public Vector3 Gravity = new(0, -9.81f, 0);
}

/// <summary>
/// Owns one native world and its handles. Every other class in Core takes a context and keeps no native world state of its own.
/// Threading: create, change and remove bodies only between steps. Queries are safe from any thread between steps.
/// </summary>
public sealed unsafe class WorldContext : IDisposable
{
    internal IntPtr System, Bodies, BodiesNoLock, Locks, LocksNoLock, Jobs, Temp;
    IntPtr _query, _queryNoLock;
    /// <summary>Between steps nothing moves, so queries need no body locks; every thread taking them for each ray slows the others down.</summary>
    internal IntPtr Query => IsStepping ? _query : _queryNoLock;
    /// <summary>For every call about a body: locks only matter while Jolt's workers run.</summary>
    internal IntPtr HitBodies => IsStepping ? Bodies : BodiesNoLock;
    internal IntPtr HitLocks => IsStepping ? Locks : LocksNoLock;
    public WorldSettings Settings { get; }
    public LayerMatrix Layers { get; }
    public ColliderMap Colliders { get; }
    /// <summary>The overlap Jolt leaves between two bodies at rest.</summary>
    public float PenetrationSlop { get { PhysicsSettings s; JoltPhysics.PhysicsSystem_GetPhysicsSettings(System, &s); return s.PenetrationSlop; } }
    /// <summary>True while native workers run. Anything that changes the world must check it.</summary>
    public bool IsStepping { get; private set; }

    public WorldContext(WorldSettings settings = null)
    {
        Settings = settings ?? new WorldSettings(); JoltRuntime.Acquire();
        const uint n = LayerMatrix.ObjectLayerCount;
        IntPtr broad = JoltPhysics.BroadPhaseLayerInterfaceTable_Create(n, 2);
        for (int i = 0; i < n; i++) JoltPhysics.BroadPhaseLayerInterfaceTable_MapObjectToBroadPhaseLayer(broad, (ushort)i, (byte)(i & 1));
        IntPtr pairs = JoltPhysics.ObjectLayerPairFilterTable_Create(n); Layers = new LayerMatrix(pairs);
        IntPtr broadFilter = JoltPhysics.ObjectVsBroadPhaseLayerFilterTable_Create(broad, 2, pairs, n);
        System = JoltPhysics.PhysicsSystem_Create();
        JoltPhysics.PhysicsSystem_Init(System, (uint)Settings.MaxBodies, 0, (uint)Settings.MaxBodyPairs, (uint)Settings.MaxContacts, broad, broadFilter, pairs);
        Bodies = OwnCopy(JoltPhysics.PhysicsSystem_GetBodyInterface(System), 2); BodiesNoLock = OwnCopy(JoltPhysics.PhysicsSystem_GetBodyInterfaceNoLock(System), 2);
        Locks = JoltPhysics.PhysicsSystem_GetBodyLockInterface(System); LocksNoLock = JoltPhysics.PhysicsSystem_GetBodyLockInterfaceNoLock(System);
        _query = OwnCopy(JoltPhysics.PhysicsSystem_GetNarrowPhaseQuery(System), 1); _queryNoLock = OwnCopy(JoltPhysics.PhysicsSystem_GetNarrowPhaseQueryNoLock(System), 1);
        Temp = JoltPhysics.TempAllocator_Create(Settings.TempBytes); Jobs = Settings.WorkerThreads > 0 ? JoltPhysics.JobSystemThreadPool_Create(2048, 8, Settings.WorkerThreads) : JoltPhysics.JobSystemSingleThreaded_Create(2048);
        JoltPhysics.PhysicsSystem_SetGravity(System, Settings.Gravity.ToVec3());
        Colliders = new ColliderMap(Settings.MaxBodies);
    }
    /// <summary>
    /// JoltC returns these handles from one slot per thread that the next world overwrites and that dies with the thread
    /// (JoltC src/wrappers.h: a body interface is two pointers, a query one). Each world keeps its own copy instead.
    /// PhysicsWorldTests' two-world test fails if a Jolt update changes that layout.
    /// </summary>
    static IntPtr OwnCopy(IntPtr handle, int pointers)
    {
        if (handle == IntPtr.Zero) throw new InvalidOperationException("Jolt returned no handle for the new world.");
        var copy = (IntPtr*)NativeMemory.Alloc((nuint)pointers, (nuint)sizeof(IntPtr));
        for (int i = 0; i < pointers; i++) copy[i] = ((IntPtr*)handle)[i];
        return (IntPtr)copy;
    }
    /// <summary>
    /// Call for one body of a pair whose right to collide changed. While two bodies barely move, Jolt reuses their last contact
    /// without asking the filters again, so an ignored pair that already touches would go on colliding.
    /// </summary>
    public void RulesChanged(BodyId body)
    {
        ThrowIfStepping();
        if (body.IsValid) JoltPhysics.BodyInterface_InvalidateContactCache(Bodies, body.Value);
    }
    /// <summary>What the last step had no room for (see <see cref="WorldSettings"/>), or null. The step itself went on without it.</summary>
    public string OutOfRoom { get; private set; }
    public void Step(float seconds, int collisionSteps = 1)
    {
        ThrowIfStepping(); IsStepping = true; uint error;
        try { error = JoltPhysics.PhysicsSystem_Update(System, seconds, collisionSteps, Temp, Jobs); } finally { IsStepping = false; }
        OutOfRoom = error == 0 ? null : ((PhysicsUpdateError)error).ToString();
    }
    public void SetGravity(Vector3 gravity) { ThrowIfStepping(); JoltPhysics.PhysicsSystem_SetGravity(System, gravity.ToVec3()); }
    internal void ThrowIfStepping() { if (IsStepping) throw new InvalidOperationException("The physics world cannot be changed during a step."); }
    /// <summary>Remove all bodies first. The layer tables have no destroy call in this binding.</summary>
    public void Dispose()
    {
        if (System == IntPtr.Zero) return; ThrowIfStepping();
        JoltPhysics.PhysicsSystem_Destroy(System); JoltPhysics.JobSystem_Destroy(Jobs); JoltPhysics.TempAllocator_Destroy(Temp);
        NativeMemory.Free((void*)Bodies); NativeMemory.Free((void*)BodiesNoLock); NativeMemory.Free((void*)_query); NativeMemory.Free((void*)_queryNoLock);
        System = Bodies = BodiesNoLock = _query = _queryNoLock = IntPtr.Zero; JoltRuntime.Release();
    }
}
