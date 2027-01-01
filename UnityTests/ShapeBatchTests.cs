using System;
using System.Linq;
using System.Collections.Generic;
using Unity.Collections;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

/// <summary>The four batched shape queries against their single forms, plus hitMultipleFaces rays.</summary>
public sealed class ShapeBatchTests : World
{
    static HashSet<string> OverlappingNames(ColliderHit[] actuals)
    {
        var set = new HashSet<string>();
        foreach (ColliderHit hit in actuals)
            if (hit.collider != null) set.Add(hit.collider.name);
        return set;
    }

    static HashSet<string> Names(Collider[] colliders)
    {
        var set = new HashSet<string>();
        foreach (Collider collider in colliders) set.Add(collider.name);
        return set;
    }

    void Scene()
    {
        Floor();
        Box("A", new Vector3(0, 1, 0), Vector3.one * 2);
        Box("B", new Vector3(3, 1, 0), Vector3.one * 2);
        Box("C", new Vector3(-3, 1, 0), Vector3.one * 2);
        var trigger = Box("T", new Vector3(0, 4, 0), Vector3.one * 2);
        trigger.isTrigger = true;
        var layer2 = Box("L2", new Vector3(6, 1, 0), Vector3.one * 2);
        layer2.gameObject.layer = 2;
        Physics.SyncTransforms();
    }

    [Fact]
    public void BoxAndCapsuleBatchesMatchSingleCasts()
    {
        Scene();
        Steps(1);

        const int count = 200;
        var rng = new System.Random(4242);
        var origins = new Vector3[count];
        var directions = new Vector3[count];
        var boxPulls = new Vector3[count];
        var caps = new (Vector3 P1, Vector3 P2)[count];
        var paramsList = new QueryParameters[count];
        var distances = new float[count];
        for (int i = 0; i < count; i++)
        {
            origins[i] = new Vector3((float)(rng.NextDouble() * 20 - 10), (float)(rng.NextDouble() * 6 - 1), (float)(rng.NextDouble() * 8 - 4));
            directions[i] = i % 10 == 0 ? Vector3.zero
                : new Vector3((float)(rng.NextDouble() * 2 - 1), (float)(rng.NextDouble() * 2 - 1), (float)(rng.NextDouble() * 2 - 1)).normalized;
            boxPulls[i] = new Vector3(0.4f + (float)rng.NextDouble() * 0.6f, 0.4f + (float)rng.NextDouble() * 0.6f, 0.4f + (float)rng.NextDouble() * 0.6f);
            caps[i] = (origins[i], origins[i] + new Vector3((float)(rng.NextDouble() * 2 - 1), (float)(rng.NextDouble() * 2 - 1), (float)(rng.NextDouble() * 2 - 1)));
            paramsList[i] = (i % 4) switch
            {
                0 => QueryParameters.Default,
                1 => new QueryParameters(1 << 2),
                2 => new QueryParameters(Physics.AllLayers, false, QueryTriggerInteraction.Ignore),
                _ => new QueryParameters(Physics.AllLayers, false, QueryTriggerInteraction.Collide),
            };
            distances[i] = 1f + (float)rng.NextDouble() * 20f;
        }

        var boxCommands = new NativeArray<BoxcastCommand>(count, Allocator.Persistent);
        var capCommands = new NativeArray<CapsulecastCommand>(count, Allocator.Persistent);
        var boxResults = new NativeArray<RaycastHit>(count, Allocator.Persistent);
        var capResults = new NativeArray<RaycastHit>(count, Allocator.Persistent);
        for (int i = 0; i < count; i++)
        {
            boxCommands[i] = new BoxcastCommand(origins[i], boxPulls[i], Quaternion.identity, directions[i], paramsList[i], distances[i]);
            capCommands[i] = new CapsulecastCommand(caps[i].P1, caps[i].P2, 0.5f, directions[i], paramsList[i], distances[i]);
        }

        BoxcastCommand.ScheduleBatch(boxCommands, boxResults, 4);
        CapsulecastCommand.ScheduleBatch(capCommands, capResults, 4);
        var boxActuals = boxResults.ToArray();
        var capActuals = capResults.ToArray();
        boxCommands.Dispose();
        capCommands.Dispose();
        boxResults.Dispose();
        capResults.Dispose();

        for (int i = 0; i < count; i++)
        {
            AssertCastEqual(
                Physics.BoxCast(origins[i], boxPulls[i], directions[i], out RaycastHit expectedBox, Quaternion.identity, distances[i], paramsList[i].layerMask, paramsList[i].hitTriggers),
                expectedBox, boxActuals[i]);
            AssertCastEqual(
                Physics.CapsuleCast(caps[i].P1, caps[i].P2, 0.5f, directions[i], out RaycastHit expectedCap, distances[i], paramsList[i].layerMask, paramsList[i].hitTriggers),
                expectedCap, capActuals[i]);
        }
    }

    [Fact]
    public void OverlapBoxMatchesOverlapBox()
    {
        Scene();
        Steps(1);

        const int count = 200;
        var rng = new System.Random(777);
        var centres = new Vector3[count];
        var halves = new Vector3[count];
        var paramsList = new QueryParameters[count];
        for (int i = 0; i < count; i++)
        {
            centres[i] = new Vector3((float)(rng.NextDouble() * 16 - 8), (float)(rng.NextDouble() * 6 - 1), (float)(rng.NextDouble() * 6 - 3));
            halves[i] = new Vector3(0.3f + (float)rng.NextDouble(), 0.3f + (float)rng.NextDouble(), 0.3f + (float)rng.NextDouble());
            paramsList[i] = (i % 4) switch
            {
                0 => new QueryParameters(Physics.AllLayers),
                1 => new QueryParameters(1 << 2),
                2 => new QueryParameters(Physics.AllLayers, false, QueryTriggerInteraction.Ignore),
                _ => new QueryParameters(Physics.AllLayers, false, QueryTriggerInteraction.Collide),
            };
        }

        var commands = new NativeArray<OverlapBoxCommand>(count, Allocator.Persistent);
        var results = new NativeArray<ColliderHit>(count * 8, Allocator.Persistent);
        for (int i = 0; i < count; i++)
            commands[i] = new OverlapBoxCommand(centres[i], halves[i], Quaternion.identity, paramsList[i]);

        OverlapBoxCommand.ScheduleBatch(commands, results, 4, 8);
        var actuals = results.ToArray();
        commands.Dispose();
        results.Dispose();

        for (int i = 0; i < count; i++)
        {
            var slot = new ColliderHit[8];
            Array.Copy(actuals, i * 8, slot, 0, 8);
            Assert.Equal(
                Names(Physics.OverlapBox(centres[i], halves[i], Quaternion.identity, paramsList[i].layerMask, paramsList[i].hitTriggers)),
                OverlappingNames(slot));
        }
    }

    [Fact]
    public void ClosestPointBatchMatchesSingle()
    {
        BoxCollider box = Box("Box", new Vector3(0, 1, 0), new Vector3(2, 2, 2));
        BoxCollider plain = Box("Plain", new Vector3(10, 1, 0), Vector3.one);
        Steps(1);

        Vector3[] points =
        {
            new(5f, 1f, 0f), new(0f, 5f, 0f), new(5f, 5f, 5f), new(0.2f, 1f, 0.3f), new(10.5f, 1f, 1f),
        };
        var commands = new NativeArray<ClosestPointCommand>(points.Length, Allocator.Persistent);
        var results = new NativeArray<Vector3>(points.Length, Allocator.Persistent);
        for (int i = 0; i < points.Length; i++)
        {
            Collider target = i == points.Length - 1 ? plain : box;
            commands[i] = new ClosestPointCommand(points[i], target, new Vector3(0, 1, 0), Quaternion.identity, Vector3.one * 7f);
        }

        ClosestPointCommand.ScheduleBatch(commands, results, 2);
        var actuals = results.ToArray();
        commands.Dispose();
        results.Dispose();

        for (int i = 0; i < points.Length; i++)
        {
            Collider target = i == points.Length - 1 ? plain : box;
            Vector3 expected = Physics.ClosestPoint(points[i], target, new Vector3(0, 1, 0), Quaternion.identity);
            Near(expected, actuals[i], 0.02f);
        }
    }

    /// <summary>Unity's NativeArray refuses types that hold references; the fake one does not.</summary>
    [Fact]
    public void EveryTypeUsedInNativeArraysIsUnmanaged()
    {
        var managed = typeof(RaycastCommand).Assembly.GetTypes()
            .Where(t => t.IsPublic && t.IsValueType && !t.IsEnum && (t.Name.EndsWith("Command") || t == typeof(RaycastHit) || t == typeof(ColliderHit)))
            .Where(t => (bool)typeof(System.Runtime.CompilerServices.RuntimeHelpers).GetMethod("IsReferenceOrContainsReferences").MakeGenericMethod(t).Invoke(null, null));
        Assert.Empty(managed);
    }

    [Fact]
    public void ClosestPointEntityIdFormAndUnknownCollider()
    {
        BoxCollider box = Box("Box", new Vector3(0, 1, 0), new Vector3(2, 2, 2));
        Steps(1);

        var point = new Vector3(5f, 1f, 0f);
        var viaId = new ClosestPointCommand(point, box.Entity, new Vector3(0, 1, 0), Quaternion.identity, Vector3.one);
        var unknown = new ClosestPointCommand(point, default(EntityId), new Vector3(0, 1, 0), Quaternion.identity, Vector3.one);
        var nullCollider = new ClosestPointCommand(point, (Collider)null, new Vector3(0, 1, 0), Quaternion.identity, Vector3.one);

        var commands = new NativeArray<ClosestPointCommand>(3, Allocator.Persistent);
        var results = new NativeArray<Vector3>(3, Allocator.Persistent);
        commands[0] = viaId;
        commands[1] = unknown;
        commands[2] = nullCollider;

        ClosestPointCommand.ScheduleBatch(commands, results, 1);
        var actuals = results.ToArray();
        commands.Dispose();
        results.Dispose();

        Near(new Vector3(1f, 1f, 0f), actuals[0], 0.02f);
        Near(point, actuals[1], 0.0001f);
        Near(point, actuals[2], 0.0001f);
    }

    [Fact]
    public void ClosestPointConcaveGivesThePointBack()
    {
        ErrorsExpected = true;
        var go = new GameObject("Concave");
        go.transform.position = new Vector3(0, 1, 0);
        var mc = go.AddComponent<MeshCollider>();
        mc.sharedMesh = new Mesh
        {
            vertices = new[]
            {
                new Vector3(-1f, 0f, -1f), new Vector3(1f, 0f, -1f),
                new Vector3(1f, 0f, 1f), new Vector3(-1f, 0f, 1f),
            },
            triangles = new[] { 0, 2, 1, 0, 3, 2 },
        };
        Steps(1);
        Physics.SyncTransforms();

        var point = new Vector3(5f, 1f, 0f);
        var commands = new NativeArray<ClosestPointCommand>(1, Allocator.Persistent);
        var results = new NativeArray<Vector3>(1, Allocator.Persistent);
        commands[0] = new ClosestPointCommand(point, mc, new Vector3(0, 1, 0), Quaternion.identity, Vector3.one);

        ClosestPointCommand.ScheduleBatch(commands, results, 1);
        var actuals = results.ToArray();
        commands.Dispose();
        results.Dispose();

        Near(point, actuals[0], 0.0001f);
    }

    [Fact]
    public void TooSmallResultsThrow()
    {
        Scene();
        Steps(1);

        var boxes = new NativeArray<BoxcastCommand>(2, Allocator.Persistent);
        var boxResults = new NativeArray<RaycastHit>(1, Allocator.Persistent);
        Assert.Throws<ArgumentException>(() => BoxcastCommand.ScheduleBatch(boxes, boxResults, 1, 1));
        Assert.Throws<ArgumentException>(() => BoxcastCommand.ScheduleBatch(boxes, boxResults, 1, 0));
        boxes.Dispose();
        boxResults.Dispose();

        var capsules = new NativeArray<CapsulecastCommand>(2, Allocator.Persistent);
        var capResults = new NativeArray<RaycastHit>(1, Allocator.Persistent);
        Assert.Throws<ArgumentException>(() => CapsulecastCommand.ScheduleBatch(capsules, capResults, 1));
        capsules.Dispose();
        capResults.Dispose();

        var overlaps = new NativeArray<OverlapBoxCommand>(2, Allocator.Persistent);
        var overlapResults = new NativeArray<ColliderHit>(1, Allocator.Persistent);
        Assert.Throws<ArgumentException>(() => OverlapBoxCommand.ScheduleBatch(overlaps, overlapResults, 1, 1));
        overlaps.Dispose();
        overlapResults.Dispose();

        var closest = new NativeArray<ClosestPointCommand>(2, Allocator.Persistent);
        var closestResults = new NativeArray<Vector3>(1, Allocator.Persistent);
        Assert.Throws<ArgumentException>(() => ClosestPointCommand.ScheduleBatch(closest, closestResults, 1));
        closest.Dispose();
        closestResults.Dispose();
    }

    [Fact]
    public void SecondBoxcastBatchAllocatesNothing()
    {
        Scene();
        Steps(1);

        const int count = 200;
        var commands = new NativeArray<BoxcastCommand>(count, Allocator.Persistent);
        var results = new NativeArray<RaycastHit>(count, Allocator.Persistent);
        for (int i = 0; i < count; i++)
            commands[i] = new BoxcastCommand(new Vector3(-8f + i * 0.08f, 5f, 0f), new Vector3(0.5f, 0.5f, 0.5f), Quaternion.identity, Vector3.down, QueryParameters.Default, 20f);

        BoxcastCommand.ScheduleBatch(commands, results, 1);
        long allocated = Allocations.Steady(() => { BoxcastCommand.ScheduleBatch(commands, results, 1); });

        Assert.True(allocated < 200, $"allocated {allocated} bytes");
        commands.Dispose();
        results.Dispose();
    }

    [Fact]
    public void RayHitMultipleFacesThroughCubeMesh()
    {
        MeshCollider shell = CubeShell();
        Steps(1);
        Physics.SyncTransforms();

        var parameters = new QueryParameters(Physics.AllLayers, hitMultipleFaces: true, hitBackfaces: false);
        var closed = new NativeArray<RaycastCommand>(1, Allocator.Persistent);
        var closedResults = new NativeArray<RaycastHit>(4, Allocator.Persistent);
        closed[0] = new RaycastCommand(new Vector3(-5f, 0f, 0f), Vector3.right, parameters, 20f);
        RaycastCommand.ScheduleBatch(closed, closedResults, 1, 4);
        var closedActuals = closedResults.ToArray();
        closed.Dispose();
        closedResults.Dispose();

        Assert.Same(shell, closedActuals[0].collider);
        Assert.Equal(4f, closedActuals[0].distance, 3);
        Assert.Null(closedActuals[1].collider);

        var backfaces = new QueryParameters(Physics.AllLayers, hitMultipleFaces: true, hitBackfaces: true);
        var open = new NativeArray<RaycastCommand>(1, Allocator.Persistent);
        var openResults = new NativeArray<RaycastHit>(4, Allocator.Persistent);
        open[0] = new RaycastCommand(new Vector3(-5f, 0f, 0f), Vector3.right, backfaces, 20f);
        RaycastCommand.ScheduleBatch(open, openResults, 1, 4);
        var openActuals = openResults.ToArray();
        open.Dispose();
        openResults.Dispose();

        Assert.Same(shell, openActuals[0].collider);
        Assert.Equal(4f, openActuals[0].distance, 3);
        Assert.Same(shell, openActuals[1].collider);
        Assert.Equal(6f, openActuals[1].distance, 3);
        Assert.Null(openActuals[2].collider);
    }

    [Fact]
    public void RayHitMultipleFacesThroughStackedQuadsAndNearestTwo()
    {
        MeshCollider stack = StackedQuads();
        Steps(1);
        Physics.SyncTransforms();

        var parameters = new QueryParameters(Physics.AllLayers, hitMultipleFaces: true, hitBackfaces: true);

        var commands = new NativeArray<RaycastCommand>(1, Allocator.Persistent);
        var results = new NativeArray<RaycastHit>(6, Allocator.Persistent);
        commands[0] = new RaycastCommand(new Vector3(0f, 5f, 0f), Vector3.down, parameters, 20f);
        RaycastCommand.ScheduleBatch(commands, results, 1, 6);
        var actuals = results.ToArray();
        commands.Dispose();
        results.Dispose();

        Assert.Same(stack, actuals[0].collider);
        Assert.Same(stack, actuals[1].collider);
        Assert.Same(stack, actuals[2].collider);
        Assert.Equal(2f, actuals[0].distance, 3);
        Assert.Equal(3f, actuals[1].distance, 3);
        Assert.Equal(4f, actuals[2].distance, 3);
        Assert.Null(actuals[3].collider);

        var twoCommands = new NativeArray<RaycastCommand>(1, Allocator.Persistent);
        var twoResults = new NativeArray<RaycastHit>(2, Allocator.Persistent);
        twoCommands[0] = new RaycastCommand(new Vector3(0f, 5f, 0f), Vector3.down, parameters, 20f);
        RaycastCommand.ScheduleBatch(twoCommands, twoResults, 1, 2);
        var twoActuals = twoResults.ToArray();
        twoCommands.Dispose();
        twoResults.Dispose();

        Assert.Equal(2f, twoActuals[0].distance, 3);
        Assert.Equal(3f, twoActuals[1].distance, 3);
    }

    [Fact]
    public void RayWithoutHitMultipleFacesMergesPerCollider()
    {
        MeshCollider stack = StackedQuads();
        Steps(1);
        Physics.SyncTransforms();

        var parameters = new QueryParameters(Physics.AllLayers, hitMultipleFaces: false, hitBackfaces: true);
        var commands = new NativeArray<RaycastCommand>(1, Allocator.Persistent);
        var results = new NativeArray<RaycastHit>(6, Allocator.Persistent);
        commands[0] = new RaycastCommand(new Vector3(0f, 5f, 0f), Vector3.down, parameters, 20f);
        RaycastCommand.ScheduleBatch(commands, results, 1, 6);
        var actuals = results.ToArray();
        commands.Dispose();
        results.Dispose();

        Assert.Same(stack, actuals[0].collider);
        Assert.Equal(2f, actuals[0].distance, 3);
        Assert.Null(actuals[1].collider);
    }

    static MeshCollider CubeShell()
    {
        var go = new GameObject("CubeShell");
        var mc = go.AddComponent<MeshCollider>();
        mc.sharedMesh = new Mesh
        {
            vertices = new[]
            {
                new Vector3(-1f, -1f, -1f), new Vector3(1f, -1f, -1f),
                new Vector3(1f, 1f, -1f), new Vector3(-1f, 1f, -1f),
                new Vector3(-1f, -1f, 1f), new Vector3(1f, -1f, 1f),
                new Vector3(1f, 1f, 1f), new Vector3(-1f, 1f, 1f),
            },
            triangles = new[]
            {
                0, 2, 1, 0, 3, 2,
                4, 5, 6, 4, 6, 7,
                0, 4, 7, 0, 7, 3,
                1, 2, 6, 1, 6, 5,
                0, 1, 5, 0, 5, 4,
                3, 7, 6, 3, 6, 2,
            },
        };
        return mc;
    }

    static MeshCollider StackedQuads()
    {
        // Three horizontal quads at y = 3, 2, 1 in one mesh; front faces point up.
        var go = new GameObject("StackedQuads");
        var mc = go.AddComponent<MeshCollider>();
        mc.sharedMesh = new Mesh
        {
            vertices = new[]
            {
                new Vector3(-2f, 3f, -2f), new Vector3(2f, 3f, -2f), new Vector3(2f, 3f, 2f), new Vector3(-2f, 3f, 2f),
                new Vector3(-2f, 2f, -2f), new Vector3(2f, 2f, -2f), new Vector3(2f, 2f, 2f), new Vector3(-2f, 2f, 2f),
                new Vector3(-2f, 1f, -2f), new Vector3(2f, 1f, -2f), new Vector3(2f, 1f, 2f), new Vector3(-2f, 1f, 2f),
            },
            triangles = new[]
            {
                0, 2, 1, 0, 3, 2,
                4, 6, 5, 4, 7, 6,
                8, 10, 9, 8, 11, 10,
            },
        };
        return mc;
    }

    static void AssertCastEqual(bool expectedHit, RaycastHit expected, RaycastHit actual)
    {
        if (!expectedHit)
        {
            Assert.Null(actual.collider);
            Assert.Equal(default(EntityId), actual.colliderEntityId);
            return;
        }
        Assert.Same(expected.collider, actual.collider);
        Assert.Equal(expected.distance, actual.distance, 3);
        Assert.True((expected.point - actual.point).magnitude <= 0.001f,
            $"point: expected {expected.point}, got {actual.point}");
        Assert.True((expected.normal - actual.normal).magnitude <= 0.001f,
            $"normal: expected {expected.normal}, got {actual.normal}");
    }
}
