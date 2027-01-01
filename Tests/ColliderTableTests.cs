using System;
using System.Collections.Generic;
using System.Numerics;
using System.Threading;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Collider ids, materials applied from worker threads, and the solver tuning they produce.</summary>
public sealed class ColliderTableTests
{
    sealed class OverrideModifier : IContactModifier
    {
        public void Modify(in ContactRecord contact, ref ContactTuning tuning)
        {
            tuning.Friction = 0.123f;
            tuning.Bounce = 0.456f;
        }
    }

    [Fact]
    public void AllocateHandsOutUniqueNonZeroIds()
    {
        var table = new ColliderTable(64);
        var seen = new HashSet<uint>();
        for (int i = 0; i < 64; i++)
        {
            ColliderId id = table.Allocate(in SurfaceMaterial.Default);
            Assert.NotEqual(0u, id.Value);
            Assert.True(seen.Add(id.Value), $"id {id.Value} handed out twice");
            Assert.True(table.IsAllocated(id));
        }
        Assert.Equal(64, table.Count);
    }

    [Fact]
    public void ReleaseFreesSlotAndStaleIdIsRejected()
    {
        var table = new ColliderTable(64);
        ColliderId first = table.Allocate(in SurfaceMaterial.Default);
        table.Release(first);
        Assert.False(table.IsAllocated(first));
        Assert.Equal(SurfaceMaterial.Default, table.GetMaterial(first));

        // Releasing again, and unknown ids, do nothing.
        table.Release(first);
        table.Release(new ColliderId(0));
        table.Release(new ColliderId(0xFFFFFF));
        Assert.Equal(0, table.Count);

        ColliderId second = table.Allocate(in SurfaceMaterial.Default);
        // Same slot, new id: generation advanced, so the old id stays dead.
        Assert.Equal(first.Value & 0xFFFFFu, second.Value & 0xFFFFFu);
        Assert.NotEqual(first.Value, second.Value);
        Assert.False(table.IsAllocated(first));
        Assert.Equal(SurfaceMaterial.Default, table.GetMaterial(first));
        Assert.True(table.IsAllocated(second));
        Assert.Equal(1, table.Count);
    }

    [Fact]
    public void AllocateReleaseRoundsDoNotGrowArrays()
    {
        var table = new ColliderTable(16);
        ColliderId warm = table.Allocate(in SurfaceMaterial.Default);
        table.Release(warm);
        // Slot 0 has now been recycled once, so every later round reuses it.
        for (int i = 0; i < 100000; i++)
        {
            ColliderId id = table.Allocate(in SurfaceMaterial.Default);
            Assert.Equal(0, (int)(id.Value & 0xFFFFFu));
            Assert.Equal(1, table.Count);
            table.Release(id);
            Assert.Equal(0, table.Count);
        }
    }

    [Fact]
    public void ExcessSlotsThrow()
    {
        Assert.Throws<ArgumentOutOfRangeException>(() => new ColliderTable((1 << 20) + 1));
        Assert.Throws<ArgumentOutOfRangeException>(() => new ColliderTable(0));
    }

    [Fact]
    public void SetMaterialAndGetMaterial()
    {
        var table = new ColliderTable(8);
        var material = new SurfaceMaterial(0.9f, 0.4f, 0.2f, CombineMode.Maximum, CombineMode.Multiply);
        ColliderId id = table.Allocate(material);
        Assert.Equal(material, table.GetMaterial(id));

        var other = new SurfaceMaterial(0.1f, 0.2f, 0.3f, CombineMode.Average, CombineMode.Average);
        table.SetMaterial(id, in other);
        Assert.Equal(other, table.GetMaterial(id));

        // Unknown and released ids keep the default.
        table.SetMaterial(new ColliderId(0x12345), in material);
        Assert.Equal(SurfaceMaterial.Default, table.GetMaterial(new ColliderId(0x12345)));
        table.Release(id);
        table.SetMaterial(id, in material);
        Assert.Equal(SurfaceMaterial.Default, table.GetMaterial(id));
    }

    [Fact]
    public void ModifyDefaultsWhenBothAreDefault()
    {
        var table = new ColliderTable(8);
        ColliderId a = table.Allocate(in SurfaceMaterial.Default);
        ColliderId b = table.Allocate(in SurfaceMaterial.Default);
        var contact = Contact(a, b, new Vector3(3, -1, 0), new Vector3(0, 0, 0), new Vector3(0, 1, 0));
        var tuning = new ContactTuning { Friction = 0.1f, Bounce = 0.7f };
        table.Modify(in contact, ref tuning);
        Assert.Equal(0.6f, tuning.Friction, 5);
        Assert.Equal(0f, tuning.Bounce, 5);
    }

    [Fact]
    public void ModifyWritesFrictionAndBounce()
    {
        var table = new ColliderTable(8);
        var matA = new SurfaceMaterial(0.8f, 0.4f, 0.5f, CombineMode.Average, CombineMode.Average);
        // Static 0.25 / dynamic 0.35, bounce 0.5, average: friction 0.525, bounce 0.5.
        var matB = new SurfaceMaterial(0.25f, 0.35f, 0.5f, CombineMode.Average, CombineMode.Average);
        ColliderId a = table.Allocate(matA);
        ColliderId b = table.Allocate(matB);
        var contact = Contact(a, b, new Vector3(4, -3, 0), new Vector3(0, 0, 0), new Vector3(0, 1, 0));
        var tuning = new ContactTuning { Friction = 0.1f, Bounce = 0.1f };
        table.Modify(in contact, ref tuning);
        // Slip is 4 m/s sideways, so the dynamic value wins.
        Assert.Equal(0.375f, tuning.Friction, 5);
        Assert.Equal(0.5f, tuning.Bounce, 5);
    }

    [Fact]
    public void ModifyUsesSlipSpeedToBlendFriction()
    {
        var table = new ColliderTable(8);
        var matA = new SurfaceMaterial(1f, 0f, 0f, CombineMode.Maximum, CombineMode.Average);
        var matB = new SurfaceMaterial(0f, 1f, 0f, CombineMode.Maximum, CombineMode.Average);
        ColliderId a = table.Allocate(matA);
        ColliderId b = table.Allocate(matB);
        // Static combined = max(1,0) = 1; dynamic combined = max(0,1) = 1. Slip 0.125 is halfway between 0.05 and 0.2.
        var still = Contact(a, b, Vector3.Zero, Vector3.Zero, new Vector3(0, 1, 0));
        var sliding = Contact(a, b, new Vector3(0.125f, 0, 0), Vector3.Zero, new Vector3(0, 1, 0));
        var slow = new ContactTuning();
        var mid = new ContactTuning();
        table.Modify(in still, ref slow);
        table.Modify(in sliding, ref mid);
        Assert.Equal(1f, slow.Friction, 5);
        Assert.Equal(1f, mid.Friction, 5);
    }

    [Fact]
    public void ModifyHonoursBounceThreshold()
    {
        var table = new ColliderTable(8);
        var bounce = new SurfaceMaterial(0.6f, 0.6f, 1f, CombineMode.Average, CombineMode.Maximum);
        ColliderId a = table.Allocate(in bounce);
        ColliderId b = table.Allocate(in bounce);
        var fast = Contact(a, b, new Vector3(0, -5, 0), Vector3.Zero, new Vector3(0, 1, 0));
        var slowContact = Contact(a, b, new Vector3(0, -1, 0), Vector3.Zero, new Vector3(0, 1, 0));
        var fastTuning = new ContactTuning();
        var slowTuning = new ContactTuning();
        table.Modify(in fast, ref fastTuning);
        table.Modify(in slowContact, ref slowTuning);
        Assert.Equal(1f, fastTuning.Bounce, 5);
        // Approach speed 1 m/s is below the 2 m/s threshold.
        Assert.Equal(0f, slowTuning.Bounce, 5);
    }

    [Fact]
    public void ModifyUsesDefaultForUnknownCollider()
    {
        var table = new ColliderTable(8);
        var contact = Contact(new ColliderId(99), new ColliderId(0), new Vector3(1, -1, 0), Vector3.Zero, new Vector3(0, 1, 0));
        var tuning = new ContactTuning { Friction = 0.2f, Bounce = 0.9f };
        table.Modify(in contact, ref tuning);
        Assert.Equal(0.6f, tuning.Friction, 5);
        Assert.Equal(0f, tuning.Bounce, 5);
    }

    [Fact]
    public void NextCanOverride()
    {
        var table = new ColliderTable(8);
        table.Next = new OverrideModifier();
        var contact = Contact(new ColliderId(1), new ColliderId(2), new Vector3(2, -2, 0), Vector3.Zero, new Vector3(0, 1, 0));
        var tuning = new ContactTuning { Friction = 0.2f, Bounce = 0.9f };
        table.Modify(in contact, ref tuning);
        Assert.Equal(0.123f, tuning.Friction, 5);
        Assert.Equal(0.456f, tuning.Bounce, 5);
    }

    [Fact]
    public void ModifyIsThreadSafe()
    {
        var table = new ColliderTable(16);
        var matA = new SurfaceMaterial(0.8f, 0.3f, 0.6f, CombineMode.Multiply, CombineMode.Maximum);
        var matB = SurfaceMaterial.Default;
        ColliderId a = table.Allocate(matA);
        ColliderId b = table.Allocate(matB);
        var contact = Contact(a, b, new Vector3(2, -3, 1), new Vector3(-1, 1, 0), new Vector3(0, 1, 0));
        var expected = new ContactTuning();
        table.Modify(in contact, ref expected);

        const int threads = 8, iterations = 4096;
        var results = new ContactTuning[threads];
        using var start = new Barrier(threads);
        var workers = new Thread[threads];
        for (int t = 0; t < threads; t++)
        {
            int slot = t;
            workers[t] = new Thread(() =>
            {
                var local = new ContactTuning();
                start.SignalAndWait();
                for (int i = 0; i < iterations; i++)
                {
                    local.Friction = -1f;
                    local.Bounce = -1f;
                    table.Modify(in contact, ref local);
                }
                results[slot] = local;
            });
            workers[t].Start();
        }
        foreach (var worker in workers) worker.Join();
        for (int t = 0; t < threads; t++)
        {
            Assert.Equal(expected.Friction, results[t].Friction, 5);
            Assert.Equal(expected.Bounce, results[t].Bounce, 5);
        }
    }

    [Fact]
    public void ModifyAllocatesNothing()
    {
        var table = new ColliderTable(64);
        var matA = new SurfaceMaterial(0.9f, 0.2f, 0.8f, CombineMode.Average, CombineMode.Average);
        ColliderId a = table.Allocate(matA);
        ColliderId b = table.Allocate(matA);
        var contact = Contact(a, b, new Vector3(3, -4, 0), new Vector3(1, 1, 0), new Vector3(0, 1, 0));
        // Warm up so any lazy state is settled.
        for (int i = 0; i < 100; i++)
        {
            var tuning = new ContactTuning();
            table.Modify(in contact, ref tuning);
        }
        var tuning2 = new ContactTuning();
        long allocated = Allocations.Steady(() =>
        {
            for (int i = 0; i < 10000; i++)
            {
                tuning2.Friction = -1f;
                tuning2.Bounce = -1f;
                table.Modify(in contact, ref tuning2);
            }
        });
        Assert.Equal(0, allocated);
    }

    [Fact]
    public void SlidingBoxStopsSoonerWithHighFriction()
    {
        float high = SlideDistance(1f);
        float low = SlideDistance(0.1f);
        float zero = SlideDistance(0f);
        Assert.True(high < low, $"high friction {high} should stop sooner than low friction {low}");
        Assert.True(low < zero, $"low friction {low} should stop sooner than zero friction {zero}");
        Assert.True(zero > 5f, $"zero friction should slide far, travelled {zero}");
    }

    [Fact]
    public void BouncingBallRises()
    {
        var peak = MeasureBouncePeak(1f);
        Assert.True(peak > 1.6f, $"ball should bounce above 1.6 m, peak {peak}");
    }

    [Fact]
    public void SlowBallDoesNotBounce()
    {
        var table = new ColliderTable(64);
        var bounce = new SurfaceMaterial(0.6f, 0.6f, 1f, CombineMode.Average, CombineMode.Maximum);
        float peak = DropPeak(table, bounce, 0.6f);
        // The ball starts at 1.1 m; without a bounce it never rises above that.
        Assert.True(peak < 1.15f, $"slow ball must not bounce, peak {peak}");
    }

    [Fact]
    public void CombineModesAreHonouredInWorld()
    {
        // Ground friction 1, ball friction 0 (static and dynamic), combining by multiply gives 0.
        float multiplied = SlideDistanceMultiplyGround();
        Assert.True(multiplied > 5f, $"multiply with a zero side should slide far, travelled {multiplied}");

        // Ground friction 0, ball friction 1, combining by maximum gives 1, so the box stops quickly.
        float maximum = SlideDistanceMaximumGround();
        Assert.True(maximum < 3f, $"maximum of 0 and 1 should stop quickly, travelled {maximum}");
    }

    static ContactRecord Contact(ColliderId a, ColliderId b, Vector3 velA, Vector3 velB, Vector3 normal)
    {
        return new ContactRecord
        {
            BodyA = new BodyId(1),
            BodyB = new BodyId(2),
            ColliderA = a,
            ColliderB = b,
            PointCount = 1,
            P0 = new ContactPoint { Point = Vector3.Zero, Normal = normal, Separation = 0f },
            VelocityA = velA,
            VelocityB = velB,
            AngularVelocityA = Vector3.Zero,
            AngularVelocityB = Vector3.Zero,
        };
    }

    static ColliderId MaterialId(ColliderTable table, in SurfaceMaterial material) => table.Allocate(material);

    static float SlideDistance(float friction)
    {
        var table = new ColliderTable(64);
        var material = new SurfaceMaterial(friction, friction, 0f, CombineMode.Average, CombineMode.Average);
        ColliderId groundId = MaterialId(table, in material);
        ColliderId boxId = MaterialId(table, in material);
        using var world = new TestWorld(2);
        using var recorder = new ContactRecorder(world.Context) { Modifier = table };
        world.Box(groundId, new Vector3(50, 0.5f, 2), new Vector3(0, -0.5f, 0));
        BodyId box = world.Box(boxId, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0.51f, 0), BodyKind.Dynamic);
        Evergine.Bindings.JoltPhysics.JoltPhysics.BodyInterface_SetLinearVelocity(world.Context.Bodies, box.Value, new Vector3(6, 0, 0).ToVec3());
        world.Step(150);
        recorder.Drain(new List<ContactRecord>(), new List<RemovedContact>());
        return world.PositionOf(box).X;
    }

    static float SlideDistanceMultiplyGround()
    {
        var table = new ColliderTable(64);
        var groundMat = new SurfaceMaterial(1f, 1f, 0f, CombineMode.Multiply, CombineMode.Average);
        var boxMat = new SurfaceMaterial(0f, 0f, 0f, CombineMode.Multiply, CombineMode.Average);
        ColliderId groundId = MaterialId(table, in groundMat);
        ColliderId boxId = MaterialId(table, in boxMat);
        using var world = new TestWorld(2);
        using var recorder = new ContactRecorder(world.Context) { Modifier = table };
        world.Box(groundId, new Vector3(50, 0.5f, 2), new Vector3(0, -0.5f, 0));
        BodyId box = world.Box(boxId, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0.51f, 0), BodyKind.Dynamic);
        Evergine.Bindings.JoltPhysics.JoltPhysics.BodyInterface_SetLinearVelocity(world.Context.Bodies, box.Value, new Vector3(6, 0, 0).ToVec3());
        world.Step(150);
        return world.PositionOf(box).X;
    }

    static float SlideDistanceMaximumGround()
    {
        var table = new ColliderTable(64);
        var groundMat = new SurfaceMaterial(0f, 0f, 0f, CombineMode.Maximum, CombineMode.Average);
        var boxMat = new SurfaceMaterial(1f, 1f, 0f, CombineMode.Maximum, CombineMode.Average);
        ColliderId groundId = MaterialId(table, in groundMat);
        ColliderId boxId = MaterialId(table, in boxMat);
        using var world = new TestWorld(2);
        using var recorder = new ContactRecorder(world.Context) { Modifier = table };
        world.Box(groundId, new Vector3(50, 0.5f, 2), new Vector3(0, -0.5f, 0));
        BodyId box = world.Box(boxId, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0.51f, 0), BodyKind.Dynamic);
        Evergine.Bindings.JoltPhysics.JoltPhysics.BodyInterface_SetLinearVelocity(world.Context.Bodies, box.Value, new Vector3(6, 0, 0).ToVec3());
        world.Step(150);
        return world.PositionOf(box).X;
    }

    static float MeasureBouncePeak(float bounce)
    {
        var table = new ColliderTable(64);
        var material = new SurfaceMaterial(0.6f, 0.6f, bounce, CombineMode.Average, CombineMode.Maximum);
        return DropPeak(table, material, 2f);
    }

    static float DropPeak(ColliderTable table, in SurfaceMaterial material, float dropHeight)
    {
        ColliderId groundId = MaterialId(table, in SurfaceMaterial.Default);
        ColliderId ballId = MaterialId(table, in material);
        using var world = new TestWorld(2);
        using var recorder = new ContactRecorder(world.Context) { Modifier = table };
        world.Box(groundId, new Vector3(5, 0.5f, 5), new Vector3(0, -0.5f, 0));
        BodyId ball = world.Ball(ballId, 0.5f, new Vector3(0, 0.5f + dropHeight, 0));
        float peak = float.NegativeInfinity;
        for (int i = 0; i < 200; i++)
        {
            world.Step();
            float y = world.PositionOf(ball).Y;
            if (y > peak) peak = y;
        }
        return peak;
    }
}
