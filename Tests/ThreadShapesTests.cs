using System;
using System.Linq;
using System.Numerics;
using System.Threading;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>ThreadShapes: one borrowed pointer per key per thread, released before Jolt shuts down.</summary>
public sealed class ThreadShapesTests
{
    static QueryFilter Filter => new() { Layers = 0xFFFFFFFF, HitSensors = true };

    [Fact]
    public void SamePointerForSameKeyTwice()
    {
        using var world = new TestWorld();
        Assert.Equal(ThreadShapes.Sphere(0.5f), ThreadShapes.Sphere(0.5f));
        Assert.NotEqual(ThreadShapes.Sphere(0.5f), ThreadShapes.Sphere(0.6f));
        Assert.Equal(ThreadShapes.Box(new Vector3(1, 2, 3)), ThreadShapes.Box(new Vector3(1, 2, 3)));
        Assert.Equal(ThreadShapes.Capsule(2f, 0.5f), ThreadShapes.Capsule(2f, 0.5f));
    }

    [Fact]
    public void EvictsOldestThenFirstKeyWorksAgain()
    {
        using var world = new TestWorld();
        IntPtr first = ThreadShapes.Sphere(0.31f);
        Assert.NotEqual(IntPtr.Zero, first);
        for (int i = 0; i < 16; i++) Assert.NotEqual(IntPtr.Zero, ThreadShapes.Sphere(0.40f + i * 0.01f));
        IntPtr again = ThreadShapes.Sphere(0.31f);
        Assert.NotEqual(IntPtr.Zero, again);
        Assert.Equal(again, ThreadShapes.Sphere(0.31f));
        var buffer = new ColliderId[4];
        Assert.Equal(0, OverlapQueries.Sphere(world.Context, Vector3.Zero, 0.31f, Filter, buffer));
    }

    [Fact]
    public void SphereCastSameResultAcrossFiveWorlds()
    {
        for (int round = 0; round < 5; round++)
        {
            RayHit hit;
            using (var world = new TestWorld())
            {
                world.Box(new ColliderId(1), new Vector3(5, 1, 5), Vector3.Zero);
                bool ok = SweepQueries.SphereCast(world.Context, new Vector3(0, 5, 0), 0.5f, -Vector3.UnitY, 10f, Filter, out hit);
                Assert.True(ok);
                Assert.Equal(1u, hit.Collider.Value);
                Assert.InRange(hit.Distance, 3.45f, 3.55f);
            }
            using (var world = new TestWorld())
            {
                world.Box(new ColliderId(1), new Vector3(5, 1, 5), Vector3.Zero);
                bool ok = SweepQueries.SphereCast(world.Context, new Vector3(0, 5, 0), 0.5f, -Vector3.UnitY, 10f, Filter, out RayHit second);
                Assert.True(ok);
                Assert.Equal(hit.Collider.Value, second.Collider.Value);
                Assert.Equal(hit.Distance, second.Distance, 4);
            }
        }
    }

    [Fact]
    public void FourThreadsReleasedThenUsableAgain()
    {
        using var world = new TestWorld();
        world.Box(new ColliderId(1), new Vector3(1f), new Vector3(0, 0, 3));
        var threads = new Thread[4];
        var handles = new IntPtr[4];
        var errors = new Exception[4];
        for (int t = 0; t < 4; t++)
        {
            int index = t;
            threads[t] = new Thread(() =>
            {
                try
                {
                    handles[index] = ThreadShapes.Sphere(0.5f);
                    var buffer = new ColliderId[4];
                    int n = OverlapQueries.Sphere(world.Context, new Vector3(0, 0, 3), 1f, Filter, buffer);
                    Assert.Equal(1, n);
                    Assert.Equal(new ColliderId(1), buffer[0]);
                    Assert.Equal(handles[index], ThreadShapes.Sphere(0.5f));
                }
                catch (Exception ex) { errors[index] = ex; }
            });
            threads[t].Start();
        }
        foreach (Thread thread in threads) thread.Join();
        Assert.All(errors, ex => Assert.Null(ex));

        ThreadShapes.ReleaseAll();
        Assert.Equal(ThreadShapes.Sphere(0.5f), ThreadShapes.Sphere(0.5f));
        var buffer2 = new ColliderId[4];
        Assert.Equal(1, OverlapQueries.Sphere(world.Context, new Vector3(0, 0, 3), 1f, Filter, buffer2));
    }

    [Fact]
    public void RefCountDoesNotGrowOver1000Queries()
    {
        using var world = new TestWorld();
        world.Box(new ColliderId(1), new Vector3(5, 1, 5), Vector3.Zero);
        IntPtr shape = ThreadShapes.Sphere(0.5f);
        Assert.NotEqual(IntPtr.Zero, shape);
        var getRefCount = typeof(Evergine.Bindings.JoltPhysics.JoltPhysics).GetMethod("Shape_GetRefCount");
        int before = getRefCount == null ? 0 : System.Convert.ToInt32(getRefCount.Invoke(null, [shape]));
        for (int i = 0; i < 1000; i++)
        {
            bool ok = SweepQueries.SphereCast(world.Context, new Vector3(0, 5, 0), 0.5f, -Vector3.UnitY, 10f, Filter, out RayHit hit);
            Assert.True(ok);
            Assert.Equal(1u, hit.Collider.Value);
            Assert.Equal(shape, ThreadShapes.Sphere(0.5f));
        }
        if (getRefCount != null)
        {
            int after = System.Convert.ToInt32(getRefCount.Invoke(null, [shape]));
            Assert.Equal(before, after);
        }
    }
}
