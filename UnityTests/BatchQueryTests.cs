using System;
using System.Collections.Generic;
using Unity.Collections;
using Unity.Jobs;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

public sealed class BatchQueryTests : World
{
    static List<BoxCollider> Grid()
    {
        var boxes = new List<BoxCollider>();
        for (int gx = 0; gx < 20; gx++)
            for (int gz = 0; gz < 10; gz++)
                boxes.Add(Box($"Box{gx}_{gz}", new Vector3(-19 + gx * 2, 1, -9 + gz * 2), Vector3.one));
        return boxes;
    }

    static HashSet<string> Names(Collider[] colliders)
    {
        var set = new HashSet<string>();
        foreach (Collider collider in colliders)
            set.Add(collider.name);
        return set;
    }

    [Fact]
    public void RayBatch2000MatchesRaycastOneByOne()
    {
        Grid();
        Steps(1);

        const int count = 2000;
        var commands = new NativeArray<RaycastCommand>(count, Allocator.Persistent);
        var results = new NativeArray<RaycastHit>(count, Allocator.Persistent);
        var origins = new Vector3[count];
        var directions = new Vector3[count];
        for (int i = 0; i < count; i++)
        {
            float x = -20f + (i % 41) + ((i * 37) % 10) * 0.07f;
            float z = -10f + ((i / 41) % 21) + ((i * 53) % 10) * 0.07f;
            origins[i] = new Vector3(x, 10f, z);
            directions[i] = i % 7 == 0 ? new Vector3(0.1f, -1f, 0.05f) : Vector3.down;
            commands[i] = new RaycastCommand(origins[i], directions[i], QueryParameters.Default, 50f);
        }

        RaycastCommand.ScheduleBatch(commands, results, 1);
        var actuals = results.ToArray();
        commands.Dispose();
        results.Dispose();

        for (int i = 0; i < count; i++)
        {
            bool expected = Physics.Raycast(origins[i], directions[i], out RaycastHit hit, 50f);
            RaycastHit actual = actuals[i];
            if (!expected)
            {
                Assert.Null(actual.collider);
                Assert.Equal(default(EntityId), actual.colliderEntityId);
            }
            else
            {
                Assert.Same(hit.collider, actual.collider);
                Near(hit.point, actual.point, 0.001f);
                Assert.Equal(hit.distance, actual.distance, 3);
            }
        }
    }

    [Fact]
    public void SphereBatch300MatchesSphereCastOneByOne()
    {
        Grid();
        Steps(1);

        const int count = 300;
        var commands = new NativeArray<SpherecastCommand>(count, Allocator.Persistent);
        var results = new NativeArray<RaycastHit>(count, Allocator.Persistent);
        var origins = new Vector3[count];
        var directions = new Vector3[count];
        for (int i = 0; i < count; i++)
        {
            float x = -20f + (i % 41) + ((i * 37) % 10) * 0.07f;
            float z = -10f + ((i / 41) % 21) + ((i * 53) % 10) * 0.07f;
            origins[i] = new Vector3(x, 6f, z);
            directions[i] = i % 5 == 0 ? new Vector3(0.1f, -1f, 0.05f) : Vector3.down;
            commands[i] = new SpherecastCommand(origins[i], 0.4f, directions[i], QueryParameters.Default, 50f);
        }

        SpherecastCommand.ScheduleBatch(commands, results, 1);
        var actuals = results.ToArray();
        commands.Dispose();
        results.Dispose();

        for (int i = 0; i < count; i++)
        {
            bool expected = Physics.SphereCast(origins[i], 0.4f, directions[i], out RaycastHit hit, 50f);
            RaycastHit actual = actuals[i];
            if (!expected)
            {
                Assert.Null(actual.collider);
                Assert.Equal(default(EntityId), actual.colliderEntityId);
            }
            else
            {
                Assert.Same(hit.collider, actual.collider);
                Near(hit.point, actual.point, 0.001f);
                Assert.Equal(hit.distance, actual.distance, 3);
            }
        }
    }

    [Fact]
    public void RayBatchMaxHits3ThroughThreeBoxesAndEndMarkerUncheckedRest()
    {
        BoxCollider a = Box("A", new Vector3(0, 3, 0), Vector3.one);
        BoxCollider b = Box("B", new Vector3(0, 1, 0), Vector3.one);
        BoxCollider c = Box("C", new Vector3(0, -1, 0), Vector3.one);
        BoxCollider d = Box("D", new Vector3(5, 1, 0), Vector3.one);
        Steps(1);

        var commands = new NativeArray<RaycastCommand>(2, Allocator.Persistent);
        var results = new NativeArray<RaycastHit>(6, Allocator.Persistent);
        commands[0] = new RaycastCommand(new Vector3(0, 5, 0), Vector3.down, QueryParameters.Default, 20f);
        commands[1] = new RaycastCommand(new Vector3(5, 5, 0), Vector3.down, QueryParameters.Default, 20f);
        results[5] = new RaycastHit { distance = 999f };

        RaycastCommand.ScheduleBatch(commands, results, 1, 3);
        var actuals = results.ToArray();
        commands.Dispose();
        results.Dispose();

        RaycastHit[] all = Physics.RaycastAll(new Vector3(0, 5, 0), Vector3.down, 20f);
        Assert.Equal(3, all.Length);
        var firstThree = new[] { actuals[0], actuals[1], actuals[2] };
        Assert.Contains(firstThree, h => ReferenceEquals(h.collider, a));
        Assert.Contains(firstThree, h => ReferenceEquals(h.collider, b));
        Assert.Contains(firstThree, h => ReferenceEquals(h.collider, c));
        Assert.Same(d, actuals[3].collider);
        Assert.Null(actuals[4].collider);
        Assert.Equal(default(EntityId), actuals[4].colliderEntityId);
        Assert.Equal(999f, actuals[5].distance);
    }

    [Fact]
    public void RayBatchLayerMaskAndTriggerInteraction()
    {
        BoxCollider layer2 = Box("Layer2", new Vector3(0, 3, 0), Vector3.one);
        layer2.gameObject.layer = 2;
        BoxCollider layer0 = Box("Layer0", new Vector3(0, 1, 0), Vector3.one);
        BoxCollider trigger = Box("Trigger", new Vector3(5, 3, 0), Vector3.one);
        trigger.isTrigger = true;
        Physics.SyncTransforms();

        var commands = new NativeArray<RaycastCommand>(4, Allocator.Persistent);
        var results = new NativeArray<RaycastHit>(4, Allocator.Persistent);
        commands[0] = new RaycastCommand(new Vector3(0, 5, 0), Vector3.down, QueryParameters.Default, 20f);
        commands[1] = new RaycastCommand(new Vector3(0, 5, 0), Vector3.down, new QueryParameters(1 << 2), 20f);
        commands[2] = new RaycastCommand(new Vector3(5, 5, 0), Vector3.down, new QueryParameters(Physics.AllLayers, false, QueryTriggerInteraction.Ignore), 20f);
        commands[3] = new RaycastCommand(new Vector3(5, 5, 0), Vector3.down, new QueryParameters(Physics.AllLayers, false, QueryTriggerInteraction.Collide), 20f);

        RaycastCommand.ScheduleBatch(commands, results, 1);
        Assert.Same(layer0, results[0].collider);
        Assert.Same(layer2, results[1].collider);
        Assert.Null(results[2].collider);
        Assert.Same(trigger, results[3].collider);

        commands[2] = new RaycastCommand(new Vector3(5, 5, 0), Vector3.down, QueryParameters.Default, 20f);
        RaycastCommand.ScheduleBatch(commands, results, 1);
        Assert.Same(trigger, results[2].collider);

        Physics.queriesHitTriggers = false;
        try { RaycastCommand.ScheduleBatch(commands, results, 1); }
        finally { Physics.queriesHitTriggers = true; }
        Assert.Null(results[2].collider);
        Assert.Same(trigger, results[3].collider);
        commands.Dispose();
        results.Dispose();
    }

    [Fact]
    public void OverlapSphereAndCapsuleBatchMatchPhysicsOverlaps()
    {
        Box("Near1", new Vector3(0, 1, 0), Vector3.one);
        Box("Near2", new Vector3(1, 1, 0), Vector3.one);
        Box("Near3", new Vector3(-1, 1, 0), Vector3.one);
        Box("Edge", new Vector3(0, 1, 2), Vector3.one);
        Box("Far", new Vector3(10, 1, 0), Vector3.one);
        Steps(1);

        var parameters = new QueryParameters(Physics.AllLayers);

        var sphereCommands = new NativeArray<OverlapSphereCommand>(1, Allocator.Persistent);
        var sphereResults = new NativeArray<ColliderHit>(8, Allocator.Persistent);
        sphereCommands[0] = new OverlapSphereCommand(new Vector3(0, 1, 0), 1.6f, parameters);
        OverlapSphereCommand.ScheduleBatch(sphereCommands, sphereResults, 1, 8);
        var sphereActuals = sphereResults.ToArray();
        sphereCommands.Dispose();
        sphereResults.Dispose();

        var expectedSphere = Names(Physics.OverlapSphere(new Vector3(0, 1, 0), 1.6f));
        var actualSphere = new HashSet<string>();
        for (int i = 0; i < 8; i++)
        {
            if (sphereActuals[i].collider == null) continue;
            actualSphere.Add(sphereActuals[i].collider.name);
        }
        Assert.Equal(expectedSphere, actualSphere);
        int sphereHits = 0;
        while (sphereHits < sphereActuals.Length && sphereActuals[sphereHits].collider != null) sphereHits++;
        Assert.Equal(4, sphereHits);
        Assert.Null(sphereActuals[sphereHits].collider);
        Assert.Equal(default(EntityId), sphereActuals[sphereHits].entityId);

        var capsuleCommands = new NativeArray<OverlapCapsuleCommand>(1, Allocator.Persistent);
        var capsuleResults = new NativeArray<ColliderHit>(8, Allocator.Persistent);
        capsuleCommands[0] = new OverlapCapsuleCommand(new Vector3(-1, 1, 0), new Vector3(1, 1, 0), 0.75f, parameters);
        OverlapCapsuleCommand.ScheduleBatch(capsuleCommands, capsuleResults, 1, 8);
        var capsuleActuals = capsuleResults.ToArray();
        capsuleCommands.Dispose();
        capsuleResults.Dispose();

        var expectedCapsule = Names(Physics.OverlapCapsule(new Vector3(-1, 1, 0), new Vector3(1, 1, 0), 0.75f));
        var actualCapsule = new HashSet<string>();
        for (int i = 0; i < 8; i++)
        {
            if (capsuleActuals[i].collider == null) continue;
            actualCapsule.Add(capsuleActuals[i].collider.name);
        }
        Assert.Equal(expectedCapsule, actualCapsule);
        int capsuleHits = 0;
        while (capsuleHits < capsuleActuals.Length && capsuleActuals[capsuleHits].collider != null) capsuleHits++;
        Assert.Null(capsuleActuals[capsuleHits].collider);
    }

    [Fact]
    public void TooSmallResultsAndZeroMaxHitsThrow()
    {
        Box("Box", new Vector3(0, 1, 0), Vector3.one);
        Steps(1);

        var commands = new NativeArray<RaycastCommand>(2, Allocator.Persistent);
        var results = new NativeArray<RaycastHit>(1, Allocator.Persistent);
        commands[0] = new RaycastCommand(new Vector3(0, 5, 0), Vector3.down, QueryParameters.Default, 10f);
        commands[1] = commands[0];
        Assert.Throws<ArgumentException>(() => RaycastCommand.ScheduleBatch(commands, results, 1, 1));
        Assert.Throws<ArgumentException>(() => RaycastCommand.ScheduleBatch(commands, results, 1, 0));
        commands.Dispose();
        results.Dispose();

        var overlapCommands = new NativeArray<OverlapSphereCommand>(2, Allocator.Persistent);
        var overlapResults = new NativeArray<ColliderHit>(1, Allocator.Persistent);
        Assert.Throws<ArgumentException>(() => OverlapSphereCommand.ScheduleBatch(overlapCommands, overlapResults, 1, 1));
        overlapCommands.Dispose();
        overlapResults.Dispose();
    }

    [Fact]
    public void EmptyBatchWorks()
    {
        using var commands = new NativeArray<RaycastCommand>(0, Allocator.Persistent);
        using var results = new NativeArray<RaycastHit>(0, Allocator.Persistent);
        JobHandle handle = RaycastCommand.ScheduleBatch(commands, results, 1);
        Assert.True(handle.IsCompleted);
    }

    [Fact]
    public void DefaultCommandsAreMisses()
    {
        Box("Box", new Vector3(0, 1, 0), Vector3.one);
        Steps(1);

        var rayCommands = new NativeArray<RaycastCommand>(1, Allocator.Persistent);
        var rayResults = new NativeArray<RaycastHit>(1, Allocator.Persistent);
        RaycastCommand.ScheduleBatch(rayCommands, rayResults, 1);
        var rayActuals = rayResults.ToArray();
        rayCommands.Dispose();
        rayResults.Dispose();
        Assert.Null(rayActuals[0].collider);
        Assert.Equal(default(EntityId), rayActuals[0].colliderEntityId);
        Assert.Equal(0f, rayActuals[0].distance);

        var sphereCommands = new NativeArray<SpherecastCommand>(1, Allocator.Persistent);
        var sphereResults = new NativeArray<RaycastHit>(1, Allocator.Persistent);
        SpherecastCommand.ScheduleBatch(sphereCommands, sphereResults, 1);
        var sphereActuals = sphereResults.ToArray();
        sphereCommands.Dispose();
        sphereResults.Dispose();
        Assert.Null(sphereActuals[0].collider);
        Assert.Equal(default(EntityId), sphereActuals[0].colliderEntityId);

        var overlapCommands = new NativeArray<OverlapSphereCommand>(1, Allocator.Persistent);
        var overlapResults = new NativeArray<ColliderHit>(1, Allocator.Persistent);
        OverlapSphereCommand.ScheduleBatch(overlapCommands, overlapResults, 1, 1);
        var overlapActuals = overlapResults.ToArray();
        overlapCommands.Dispose();
        overlapResults.Dispose();
        Assert.Null(overlapActuals[0].collider);
        Assert.Equal(default(EntityId), overlapActuals[0].entityId);
    }

    [Fact]
    public void SecondIdenticalBatchAllocatesLessThan200Bytes()
    {
        Floor();
        Box("Box", new Vector3(0, 3, 0), Vector3.one);
        Steps(1);

        const int count = 500;
        var commands = new NativeArray<RaycastCommand>(count, Allocator.Persistent);
        var results = new NativeArray<RaycastHit>(count, Allocator.Persistent);
        for (int i = 0; i < count; i++)
        {
            float x = -5f + (i % 11) + ((i * 37) % 10) * 0.05f;
            float z = -5f + ((i / 11) % 11) + ((i * 53) % 10) * 0.05f;
            commands[i] = new RaycastCommand(new Vector3(x, 10f, z), Vector3.down, QueryParameters.Default, 50f);
        }

        RaycastCommand.ScheduleBatch(commands, results, 1);
        long allocated = Allocations.Steady(() => { RaycastCommand.ScheduleBatch(commands, results, 1); });

        Assert.True(allocated < 200, $"allocated {allocated} bytes");
        Assert.NotNull(results[0].collider);
        commands.Dispose();
        results.Dispose();
    }
}
