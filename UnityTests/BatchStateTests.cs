using System;
using System.Reflection;
using System.Threading;
using Unity.Collections;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

/// <summary>What a running batch holds (world context, closest-point shapes, the busy flag) must be released when it returns.</summary>
public sealed class BatchStateTests : World
{
    static readonly FieldInfo s_contextField = typeof(BatchRunner).GetField("s_context", BindingFlags.Static | BindingFlags.NonPublic);
    static readonly FieldInfo s_busyField = typeof(BatchRunner).GetField("s_busy", BindingFlags.Static | BindingFlags.NonPublic);
    static readonly FieldInfo s_closestShapesField = typeof(BatchRunner).GetField("s_closestShapes", BindingFlags.Static | BindingFlags.NonPublic);

    static object Context => s_contextField.GetValue(null);
    static int Busy => (int)s_busyField.GetValue(null);

    [Fact]
    public void ContextClearedAfterBatchAndNextBatchWorks()
    {
        Box("Box", new Vector3(0, 1, 0), Vector3.one);
        Steps(1);

        var commands = new NativeArray<RaycastCommand>(1, Allocator.Persistent);
        var results = new NativeArray<RaycastHit>(1, Allocator.Persistent);
        commands[0] = new RaycastCommand(new Vector3(0, 5, 0), Vector3.down, QueryParameters.Default, 20f);

        RaycastCommand.ScheduleBatch(commands, results, 1);
        Assert.NotNull(results[0].collider);
        Assert.Null(Context);
        Assert.Equal(0, Busy);

        RaycastCommand.ScheduleBatch(commands, results, 1);
        Assert.NotNull(results[0].collider);
        Assert.Null(Context);
        Assert.Equal(0, Busy);

        commands.Dispose();
        results.Dispose();
    }

    [Fact]
    public void ContextClearedAfterThrowingBatchAndNextBatchWorks()
    {
        Box("Box", new Vector3(0, 1, 0), Vector3.one);
        Steps(1);

        var commands = new NativeArray<RaycastCommand>(2, Allocator.Persistent);
        var small = new NativeArray<RaycastHit>(1, Allocator.Persistent);
        var enough = new NativeArray<RaycastHit>(2, Allocator.Persistent);
        commands[0] = new RaycastCommand(new Vector3(0, 5, 0), Vector3.down, QueryParameters.Default, 20f);
        commands[1] = commands[0];

        Assert.Throws<ArgumentException>(() => RaycastCommand.ScheduleBatch(commands, small, 1, 1));
        Assert.Null(Context);
        Assert.Equal(0, Busy);
        Assert.Throws<ArgumentException>(() => RaycastCommand.ScheduleBatch(commands, enough, 1, 0));
        Assert.Null(Context);
        Assert.Equal(0, Busy);

        RaycastCommand.ScheduleBatch(commands, enough, 1);
        Assert.NotNull(enough[0].collider);
        Assert.Null(Context);
        Assert.Equal(0, Busy);

        commands.Dispose();
        small.Dispose();
        enough.Dispose();
    }

    [Fact]
    public void SecondBatchWhileBusyThrowsAndLeavesState()
    {
        Box("Box", new Vector3(0, 1, 0), Vector3.one);
        Steps(1);

        var commands = new NativeArray<RaycastCommand>(1, Allocator.Persistent);
        var results = new NativeArray<RaycastHit>(1, Allocator.Persistent);
        commands[0] = new RaycastCommand(new Vector3(0, 5, 0), Vector3.down, QueryParameters.Default, 20f);

        // Stand in for a batch already running: the busy flag set and the world context held.
        object world = PhysicsRuntime.World.Context;
        s_busyField.SetValue(null, 1);
        s_contextField.SetValue(null, world);
        try
        {
            Exception caught = null;
            var thread = new Thread(() =>
            {
                try { RaycastCommand.ScheduleBatch(commands, results, 1); }
                catch (Exception e) { caught = e; }
            });
            thread.Start();
            thread.Join();

            Assert.IsType<InvalidOperationException>(caught);
            Assert.Equal("Batched queries run one at a time and from the main thread.", caught.Message);
            Assert.Equal(1, Busy);
            Assert.Same(world, Context);
        }
        finally
        {
            s_busyField.SetValue(null, 0);
            s_contextField.SetValue(null, null);
        }

        RaycastCommand.ScheduleBatch(commands, results, 1);
        Assert.NotNull(results[0].collider);

        commands.Dispose();
        results.Dispose();
    }

    [Fact]
    public void ClosestShapesClearedAfterBatch()
    {
        BoxCollider box = Box("Box", new Vector3(0, 1, 0), new Vector3(2, 2, 2));
        Steps(1);

        var commands = new NativeArray<ClosestPointCommand>(1, Allocator.Persistent);
        var results = new NativeArray<Vector3>(1, Allocator.Persistent);
        commands[0] = new ClosestPointCommand(new Vector3(5f, 1f, 0f), box, new Vector3(0, 1, 0), Quaternion.identity, Vector3.one);

        ClosestPointCommand.ScheduleBatch(commands, results, 1);
        Near(new Vector3(1f, 1f, 0f), results[0], 0.02f);

        var shapes = (IntPtr[])s_closestShapesField.GetValue(null);
        Assert.NotNull(shapes);
        Assert.Equal(IntPtr.Zero, shapes[0]);
        Assert.Null(Context);
        Assert.Equal(0, Busy);

        commands.Dispose();
        results.Dispose();
    }

    [Fact]
    public void NoAllocationPerBatchAfterWarmUp()
    {
        Floor();
        Box("Box", new Vector3(0, 3, 0), Vector3.one);
        Steps(1);

        const int count = 64;
        var commands = new NativeArray<RaycastCommand>(count, Allocator.Persistent);
        var results = new NativeArray<RaycastHit>(count, Allocator.Persistent);
        for (int i = 0; i < count; i++)
            commands[i] = new RaycastCommand(new Vector3(-5f + i * 0.05f, 10f, 0f), Vector3.down, QueryParameters.Default, 50f);

        // The second batch through the same code path is the warm-up; the third is measured.
        RaycastCommand.ScheduleBatch(commands, results, count);
        RaycastCommand.ScheduleBatch(commands, results, count);
        long allocated = Allocations.Steady(() => RaycastCommand.ScheduleBatch(commands, results, count));

        Assert.Equal(0, allocated);
        Assert.NotNull(results[0].collider);

        commands.Dispose();
        results.Dispose();
    }

    [Fact]
    public void TooManyHitsPerCommandIsRefused()
    {
        var commands = new NativeArray<RaycastCommand>(2, Allocator.Persistent);
        var results = new NativeArray<RaycastHit>(2, Allocator.Persistent);
        // 2 * 2^30 does not fit an int.
        Assert.Throws<ArgumentException>(() => { RaycastCommand.ScheduleBatch(commands, results, 1, 1 << 30); });
        Assert.Equal(0, Busy);
        commands.Dispose();
        results.Dispose();
    }
}
