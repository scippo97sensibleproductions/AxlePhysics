using System;
using System.Linq;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Shape sweeps must filter by each collider's own layer and trigger flag, and the closest cast must match the all-hits nearest.</summary>
public sealed unsafe class SweepPerColliderTests
{
    static QueryFilter Filter(uint layers, bool hitSensors) => new() { Layers = layers, HitSensors = hitSensors };

    static PhysicsWorld World() => new(new WorldSettings { WorkerThreads = 0, Gravity = Vector3.Zero });

    // One body with two colliders: solid box at z=3 on layer 3, trigger box at z=5 on layer 5.
    static (ColliderId Solid, ColliderId Trigger) TwoColliderBody(PhysicsWorld world)
    {
        ColliderId solid = world.Colliders.Allocate(SurfaceMaterial.Default, layer: 3, trigger: false);
        ColliderId trigger = world.Colliders.Allocate(SurfaceMaterial.Default, layer: 5, trigger: true);
        IntPtr b0 = JoltPhysics.BoxShape_Create(new Vector3(0.5f).ToVec3(), 0.02f);
        IntPtr b1 = JoltPhysics.BoxShape_Create(new Vector3(0.5f).ToVec3(), 0.02f);
        BodyShape shape = CompoundBuilder.Build([
            new CompoundPart { Shape = b0, Position = new Vector3(0, 0, 3), Rotation = Quaternion.Identity },
            new CompoundPart { Shape = b1, Position = new Vector3(0, 0, 5), Rotation = Quaternion.Identity },
        ]);
        BodyDesc desc = BodyDesc.Default;
        desc.Shape = shape.Root;
        desc.Kind = BodyKind.Static;
        desc.Pose = new Pose(Vector3.Zero, Quaternion.Identity);
        world.Bodies.Create(desc, shape.Compound, [solid, trigger]);
        JoltPhysics.Shape_Release(b0);
        JoltPhysics.Shape_Release(b1);
        return (solid, trigger);
    }

    [Fact]
    public void SphereCastRespectsPerColliderLayersAndTriggers()
    {
        using var world = World();
        (ColliderId solid, ColliderId trigger) = TwoColliderBody(world);

        Assert.True(SweepQueries.SphereCast(world.Context, Vector3.Zero, 0.3f, Vector3.UnitZ, 10f, Filter(1u << 3, true), out RayHit hit));
        Assert.Equal(solid, hit.Collider);

        Assert.True(SweepQueries.SphereCast(world.Context, Vector3.Zero, 0.3f, Vector3.UnitZ, 10f, Filter(1u << 5, true), out hit));
        Assert.Equal(trigger, hit.Collider);

        Assert.False(SweepQueries.SphereCast(world.Context, Vector3.Zero, 0.3f, Vector3.UnitZ, 10f, Filter(1u << 5, false), out _));

        Assert.True(SweepQueries.SphereCast(world.Context, Vector3.Zero, 0.3f, Vector3.UnitZ, 10f, Filter(0xFFFFFFFF, true), out hit));
        Assert.Equal(solid, hit.Collider);
    }

    [Fact]
    public void ShapeCastAllReturnsExactlyPassingColliders()
    {
        using var world = World();
        (ColliderId solid, ColliderId trigger) = TwoColliderBody(world);
        IntPtr sphere = JoltPhysics.SphereShape_Create(0.3f);
        try
        {
            Span<RayHit> hits = new RayHit[8];
            Pose start = new(Vector3.Zero, Quaternion.Identity);

            int n = SweepQueries.ShapeCastAll(world.Context, sphere, start, Vector3.UnitZ, 10f, Filter(1u << 3, true), hits);
            Assert.Equal(1, n);
            Assert.Equal(solid, hits[0].Collider);

            n = SweepQueries.ShapeCastAll(world.Context, sphere, start, Vector3.UnitZ, 10f, Filter(1u << 5, true), hits);
            Assert.Equal(1, n);
            Assert.Equal(trigger, hits[0].Collider);

            n = SweepQueries.ShapeCastAll(world.Context, sphere, start, Vector3.UnitZ, 10f, Filter(1u << 5, false), hits);
            Assert.Equal(0, n);

            n = SweepQueries.ShapeCastAll(world.Context, sphere, start, Vector3.UnitZ, 10f, Filter(0xFFFFFFFF, true), hits);
            Assert.Equal(2, n);
            Assert.Contains(solid, hits[..n].ToArray().Select(h => h.Collider));
            Assert.Contains(trigger, hits[..n].ToArray().Select(h => h.Collider));
        }
        finally { JoltPhysics.Shape_Release(sphere); }
    }

    [Fact]
    public void StartOverlapSkippedAndNextBoxFound()
    {
        using var world = World();
        ColliderId first = world.Colliders.Allocate(SurfaceMaterial.Default, layer: 1);
        ColliderId second = world.Colliders.Allocate(SurfaceMaterial.Default, layer: 1);
        foreach ((ColliderId id, float z) in new[] { (first, 0f), (second, 5f) })
        {
            BodyDesc desc = BodyDesc.Default;
            desc.Shape = JoltPhysics.BoxShape_Create(new Vector3(1f).ToVec3(), 0.02f);
            desc.Kind = BodyKind.Static;
            desc.Pose = new Pose(new Vector3(0, 0, z), Quaternion.Identity);
            world.Bodies.Create(desc, IntPtr.Zero, [id]);
        }

        Assert.True(SweepQueries.SphereCast(world.Context, Vector3.Zero, 0.5f, Vector3.UnitZ, 10f, Filter(1u << 1, true), out RayHit hit));
        Assert.Equal(second, hit.Collider);
    }

    [Fact]
    public void StartOverlapFilteredTriggerNotReportedByAll()
    {
        using var world = World();
        ColliderId trigger = world.Colliders.Allocate(SurfaceMaterial.Default, layer: 5, trigger: true);
        BodyDesc desc = BodyDesc.Default;
        desc.Shape = JoltPhysics.BoxShape_Create(new Vector3(1f).ToVec3(), 0.02f);
        desc.Kind = BodyKind.Static;
        desc.Pose = new Pose(Vector3.Zero, Quaternion.Identity);
        world.Bodies.Create(desc, IntPtr.Zero, [trigger]);

        IntPtr sphere = JoltPhysics.SphereShape_Create(0.5f);
        try
        {
            Span<RayHit> hits = new RayHit[4];
            Pose start = new(Vector3.Zero, Quaternion.Identity);

            int n = SweepQueries.ShapeCastAll(world.Context, sphere, start, Vector3.UnitZ, 10f, Filter(1u << 5, false), hits);
            Assert.Equal(0, n);

            n = SweepQueries.ShapeCastAll(world.Context, sphere, start, Vector3.UnitZ, 10f, Filter(1u << 5, true), hits);
            Assert.Equal(1, n);
            Assert.Equal(trigger, hits[0].Collider);
            Assert.Equal(0f, hits[0].Distance);
        }
        finally { JoltPhysics.Shape_Release(sphere); }
    }

    [Fact]
    public void RandomSphereCastsClosestMatchesAllNearest()
    {
        using var world = World();
        var rng = new Random(20261231);
        for (int i = 0; i < 200; i++)
        {
            ColliderId id = world.Colliders.Allocate(SurfaceMaterial.Default, layer: i % 4);
            BodyDesc desc = BodyDesc.Default;
            if ((i & 1) == 0)
                desc.Shape = JoltPhysics.BoxShape_Create(new Vector3(
                    0.2f + (float)rng.NextDouble() * 0.8f,
                    0.2f + (float)rng.NextDouble() * 0.8f,
                    0.2f + (float)rng.NextDouble() * 0.8f).ToVec3(), 0.02f);
            else
                desc.Shape = JoltPhysics.SphereShape_Create(0.2f + (float)rng.NextDouble() * 0.8f);
            desc.Kind = BodyKind.Static;
            desc.Pose = new Pose(new Vector3(
                (float)(rng.NextDouble() * 20 - 10),
                (float)(rng.NextDouble() * 6 - 3),
                (float)(rng.NextDouble() * 30)), Quaternion.Identity);
            world.Bodies.Create(desc, IntPtr.Zero, [id]);
        }

        const int casts = 500;
        var origins = new Vector3[casts];
        var dirs = new Vector3[casts];
        for (int i = 0; i < casts; i++)
        {
            origins[i] = new Vector3(
                (float)(rng.NextDouble() * 20 - 10),
                (float)(rng.NextDouble() * 6 - 3),
                (float)(rng.NextDouble() * 10 - 5));
            dirs[i] = Vector3.Normalize(new Vector3(
                (float)(rng.NextDouble() - 0.5),
                (float)(rng.NextDouble() - 0.5) * 0.4f,
                1f));
        }

        IntPtr sphere = JoltPhysics.SphereShape_Create(0.4f);
        try
        {
            QueryFilter filter = Filter(0xFFFFFFFF, true);
            Span<RayHit> hits = new RayHit[256];
            for (int i = 0; i < casts; i++)
            {
                bool single = SweepQueries.SphereCast(world.Context, origins[i], 0.4f, dirs[i], 40f, filter, out RayHit closest);
                int n = SweepQueries.ShapeCastAll(world.Context, sphere, new Pose(origins[i], Quaternion.Identity), dirs[i], 40f, filter, hits);

                RayHit nearest = default;
                bool hasNearest = false;
                for (int j = 0; j < n; j++)
                {
                    if (hits[j].Distance <= 0f) continue;
                    if (!hasNearest || hits[j].Distance < nearest.Distance) { nearest = hits[j]; hasNearest = true; }
                }

                Assert.Equal(hasNearest, single);
                if (!hasNearest) continue;
                Assert.Equal(nearest.Collider, closest.Collider);
                Assert.Equal(nearest.Distance, closest.Distance, 3);
            }
        }
        finally { JoltPhysics.Shape_Release(sphere); }
    }
}
