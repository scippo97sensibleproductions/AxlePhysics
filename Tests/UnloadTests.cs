using System; using System.Numerics; using System.Reflection; using System.Runtime.CompilerServices; using System.Runtime.Loader;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Unity loads code so that it can be unloaded: a world with native callbacks must work there and go away with it.</summary>
public sealed class UnloadTests
{
    sealed class CollectibleContext : AssemblyLoadContext
    {
        readonly string _folder;
        public CollectibleContext(string folder) : base("unload-test", isCollectible: true) => _folder = folder;
        protected override Assembly Load(AssemblyName assemblyName) =>
            assemblyName.Name == "AxlePhysics"
                ? LoadFromAssemblyPath(System.IO.Path.Combine(_folder, "AxlePhysics.dll"))
                : base.Load(assemblyName);
        protected override IntPtr LoadUnmanagedDll(string unmanagedDllName) =>
            unmanagedDllName == "JoltC"
                ? LoadUnmanagedDllFromPath(System.IO.Path.Combine(_folder, "JoltC.dll"))
                : base.LoadUnmanagedDll(unmanagedDllName);
    }

    static Type Require(Type type, string name) => type ?? throw new InvalidOperationException($"Missing type {name}.");

    [Fact]
    public void WorksFromACollectibleContext()
    {
        (WeakReference weakWorld, WeakReference weakContext) = RunCollectible(AppContext.BaseDirectory);
        for (int i = 0; i < 20 && (weakWorld.IsAlive || weakContext.IsAlive); i++)
        {
            GC.Collect();
            GC.WaitForPendingFinalizers();
            GC.Collect();
        }
        Assert.False(weakWorld.IsAlive, "the collectible PhysicsWorld was not collected");
        Assert.False(weakContext.IsAlive, "the collectible AssemblyLoadContext was not collected");
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    static (WeakReference, WeakReference) RunCollectible(string folder)
    {
        var context = new CollectibleContext(folder);
        Assembly assembly = context.LoadFromAssemblyPath(System.IO.Path.Combine(folder, "AxlePhysics.dll"));
        Type worldType = Require(assembly.GetType("AxlePhysics.PhysicsWorld"), "AxlePhysics.PhysicsWorld");
        Type boxesType = Require(assembly.GetType("AxlePhysics.PrimitiveShapes"), "AxlePhysics.PrimitiveShapes");
        Type bodyStoreType = Require(assembly.GetType("AxlePhysics.BodyStore"), "AxlePhysics.BodyStore");
        Type bodyDescType = Require(assembly.GetType("AxlePhysics.BodyDesc"), "AxlePhysics.BodyDesc");
        Type poseType = Require(assembly.GetType("AxlePhysics.Pose"), "AxlePhysics.Pose");
        Type rayQueriesType = Require(assembly.GetType("AxlePhysics.RayQueries"), "AxlePhysics.RayQueries");
        Type queryFilterType = Require(assembly.GetType("AxlePhysics.QueryFilter"), "AxlePhysics.QueryFilter");
        Type colliderIdType = Require(assembly.GetType("AxlePhysics.ColliderId"), "AxlePhysics.ColliderId");
        Type rayHitType = Require(assembly.GetType("AxlePhysics.RayHit"), "AxlePhysics.RayHit");

        object world = Activator.CreateInstance(worldType, new object[] { null })!;
        IntPtr shape = (IntPtr)boxesType.GetMethod("Box")!.Invoke(null, new object[] { new Vector3(1f) })!;
        object desc = bodyDescType.GetProperty("Default")!.GetValue(null)!;
        bodyDescType.GetField("Shape")!.SetValue(desc, shape);
        bodyDescType.GetField("Kind")!.SetValue(desc, Enum.ToObject(bodyDescType.GetField("Kind")!.FieldType, 0));
        bodyDescType.GetField("Pose")!.SetValue(desc, Activator.CreateInstance(poseType, new Vector3(0, 0, 3), Quaternion.Identity));
        Array colliders = Array.CreateInstance(colliderIdType, 1);
        colliders.SetValue(Activator.CreateInstance(colliderIdType, 1u), 0);
        object bodyStore = worldType.GetProperty("Bodies")!.GetValue(world)!;
        object body = bodyStoreType.GetMethod("Create")!.Invoke(bodyStore, new object[] { desc, IntPtr.Zero, colliders })!;
        Assert.NotNull(body);

        // HitBackFaces forces the CastRay3 callback path; the fast CastRay2 path never calls back into managed code.
        object filter = Activator.CreateInstance(queryFilterType)!;
        queryFilterType.GetField("Layers")!.SetValue(filter, 0xFFFFFFFFu);
        queryFilterType.GetField("HitSensors")!.SetValue(filter, true);
        queryFilterType.GetField("HitBackFaces")!.SetValue(filter, true);

        object ctx = worldType.GetProperty("Context")!.GetValue(world)!;
        object[] args = { ctx, Vector3.Zero, Vector3.UnitZ, 10f, filter, Activator.CreateInstance(rayHitType)! };
        bool hit = (bool)rayQueriesType.GetMethod("Raycast")!.Invoke(null, args)!;
        Assert.True(hit);
        object hitValue = args[5]!;
        object collider = rayHitType.GetField("Collider")!.GetValue(hitValue)!;
        Assert.Equal(1u, (uint)collider.GetType().GetProperty("Value")!.GetValue(collider)!);
        Assert.Equal(2.5f, (float)rayHitType.GetField("Distance")!.GetValue(hitValue)!, 3);

        var weakWorld = new WeakReference(world);
        var weakContext = new WeakReference(context);
        ((IDisposable)world).Dispose();
        world = null!;
        context.Unload();
        return (weakWorld, weakContext);
    }
}
