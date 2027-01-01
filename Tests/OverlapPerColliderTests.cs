using System;
using System.Linq;
using System.Numerics;
using System.Threading.Tasks;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Overlap queries must filter by each collider's own layer and trigger flag, not the body's.</summary>
public sealed unsafe class OverlapPerColliderTests
{
    static int Sphere(WorldContext ctx, Vector3 center, float radius, QueryFilter filter, Span<ColliderId> results)
        => OverlapQueries.Sphere(ctx, center, radius, filter, results);

    static QueryFilter Filter(uint layers, bool hitSensors) => new() { Layers = layers, HitSensors = hitSensors };

    static void AssertSameIds(Span<ColliderId> actual, int count, params ColliderId[] expected)
    {
        Assert.Equal(expected.Length, count);
        Assert.Equal(
            expected.OrderBy(id => id.Value).ToArray(),
            actual.Slice(0, count).ToArray().OrderBy(id => id.Value).ToArray());
    }

    // One body with two colliders: solid sphere at -1 on layer 3, trigger sphere at +1 on layer 5.
    // Returns the body, the solid collider id and the trigger collider id.
    static (BodyId Body, ColliderId Solid, ColliderId Trigger) TwoColliderBody(PhysicsWorld world)
    {
        ColliderId solid = world.Colliders.Allocate(SurfaceMaterial.Default, layer: 3, trigger: false);
        ColliderId trigger = world.Colliders.Allocate(SurfaceMaterial.Default, layer: 5, trigger: true);
        IntPtr s0 = JoltPhysics.SphereShape_Create(0.5f);
        IntPtr s1 = JoltPhysics.SphereShape_Create(0.5f);
        BodyShape shape = CompoundBuilder.Build([
            new CompoundPart { Shape = s0, Position = new(-1, 0, 0), Rotation = Quaternion.Identity },
            new CompoundPart { Shape = s1, Position = new(1, 0, 0), Rotation = Quaternion.Identity },
        ]);
        BodyDesc desc = BodyDesc.Default;
        desc.Shape = shape.Root;
        desc.Kind = BodyKind.Static;
        desc.Pose = new Pose(Vector3.Zero, Quaternion.Identity);
        BodyId body = world.Bodies.Create(desc, shape.Compound, [solid, trigger]);
        JoltPhysics.Shape_Release(s0);
        JoltPhysics.Shape_Release(s1);
        return (body, solid, trigger);
    }

    [Fact]
    public void SphereRespectsPerColliderLayersAndTriggers()
    {
        using var world = new PhysicsWorld(new WorldSettings
        {
            WorkerThreads = 0,
            Gravity = Vector3.Zero,
        });
        (_, ColliderId solid, ColliderId trigger) = TwoColliderBody(world);

        Span<ColliderId> results = stackalloc ColliderId[8];

        int n = Sphere(world.Context, Vector3.Zero, 2f, Filter(1u << 3, hitSensors: true), results);
        AssertSameIds(results, n, solid);

        n = Sphere(world.Context, Vector3.Zero, 2f, Filter(1u << 5, hitSensors: true), results);
        AssertSameIds(results, n, trigger);

        n = Sphere(world.Context, Vector3.Zero, 2f, Filter(1u << 5, hitSensors: false), results);
        AssertSameIds(results, n);

        n = Sphere(world.Context, Vector3.Zero, 2f, Filter(0xFFFFFFFF, hitSensors: true), results);
        AssertSameIds(results, n, solid, trigger);
    }

    [Fact]
    public void AnyRespectsPerColliderLayersAndTriggers()
    {
        using var world = new PhysicsWorld(new WorldSettings
        {
            WorkerThreads = 0,
            Gravity = Vector3.Zero,
        });
        (_, ColliderId solid, ColliderId trigger) = TwoColliderBody(world);

        IntPtr sphere = JoltPhysics.SphereShape_Create(2f);
        Pose pose = new(Vector3.Zero, Quaternion.Identity);

        Assert.True(OverlapQueries.Any(world.Context, sphere, pose, Filter(1u << 3, hitSensors: true)));
        Assert.True(OverlapQueries.Any(world.Context, sphere, pose, Filter(1u << 5, hitSensors: true)));
        Assert.False(OverlapQueries.Any(world.Context, sphere, pose, Filter(1u << 5, hitSensors: false)));
        Assert.True(OverlapQueries.Any(world.Context, sphere, pose, Filter(0xFFFFFFFF, hitSensors: true)));

        JoltPhysics.Shape_Release(sphere);
    }

    [Fact]
    public void ResultSpanLengthOneOverThreeBoxes()
    {
        using var world = new PhysicsWorld(new WorldSettings
        {
            WorkerThreads = 0,
            Gravity = Vector3.Zero,
        });

        ColliderId[] ids = new ColliderId[3];
        for (int i = 0; i < 3; i++)
        {
            ids[i] = world.Colliders.Allocate(SurfaceMaterial.Default, layer: 1);
            BodyDesc desc = BodyDesc.Default;
            desc.Shape = JoltPhysics.BoxShape_Create(new Vector3(0.5f).ToVec3(), 0.02f);
            desc.Kind = BodyKind.Static;
            desc.Pose = new Pose(new Vector3(i - 1, 0, 0), Quaternion.Identity);
            world.Bodies.Create(desc, IntPtr.Zero, [ids[i]]);
        }

        Span<ColliderId> results = stackalloc ColliderId[1];
        int n = Sphere(world.Context, Vector3.Zero, 2f, Filter(1u << 1, hitSensors: true), results);
        Assert.Equal(1, n);
        Assert.Contains(results[0], ids);
    }

    [Fact]
    public void ParallelSphereCallsEachKeepOwnFilter()
    {
        using var world = new PhysicsWorld(new WorldSettings
        {
            WorkerThreads = 0,
            Gravity = Vector3.Zero,
        });
        (_, ColliderId solid, ColliderId trigger) = TwoColliderBody(world);

        // Warm up concentric sphere caches and slot creation off the measured loop.
        Span<ColliderId> warm = stackalloc ColliderId[8];
        Sphere(world.Context, Vector3.Zero, 2f, Filter(1u << 3, hitSensors: true), warm);

        const int count = 1000;
        var counts = new int[count];
        var firsts = new ColliderId[count];
        Parallel.For(0, count, i =>
        {
            QueryFilter filter = (i & 1) == 0
                ? Filter(1u << 3, hitSensors: true)
                : Filter(1u << 5, hitSensors: true);
            Span<ColliderId> results = stackalloc ColliderId[4];
            int n = Sphere(world.Context, Vector3.Zero, 2f, filter, results);
            counts[i] = n;
            firsts[i] = n > 0 ? results[0] : default;
        });

        for (int i = 0; i < count; i++)
        {
            Assert.Equal(1, counts[i]);
            Assert.Equal((i & 1) == 0 ? solid : trigger, firsts[i]);
        }
    }
}
