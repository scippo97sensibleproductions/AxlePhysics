using System;
using System.Numerics;
using System.Threading;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Depenetration speed caps: a body pushed out of a deep overlap moves no faster than its limit.</summary>
public sealed class DepenetrationTests
{
    const float Dt = 0.02f;

    static PhysicsWorld World(int workers = 2, bool gravity = false)
        => new(new WorldSettings { WorkerThreads = workers, Gravity = gravity ? new Vector3(0, -9.81f, 0) : Vector3.Zero });

    static BodyId Box(PhysicsWorld w, uint collider, Vector3 half, Vector3 at, BodyKind kind = BodyKind.Static)
    {
        BodyDesc d = BodyDesc.Default;
        d.Shape = Evergine.Bindings.JoltPhysics.JoltPhysics.BoxShape_Create(half.ToVec3(), 0.02f);
        d.Kind = kind;
        d.Pose = new Pose(at, Quaternion.Identity);
        d.AllowSleep = false;
        return w.Bodies.Create(d, IntPtr.Zero, new[] { new ColliderId(collider) });
    }

    // Floor top at y=0; 1 m box sunk so its centre is 0.5 m deep: centre y = 0.
    static float Overlap(PhysicsWorld w, BodyId box) => 0.5f - w.Bodies.GetPose(box).Position.Y;

    [Fact]
    public void NoLimitExitsWithinThirtySteps()
    {
        using var w = World();
        Box(w, 1, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        BodyId box = Box(w, 2, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0f, 0), BodyKind.Dynamic);
        int steps = 0;
        for (; steps < 30; steps++)
        {
            w.Step(Dt);
            if (Overlap(w, box) < 0.03f) break;
        }
        Assert.True(Overlap(w, box) < 0.03f, $"still overlapped after {steps + 1} steps: {Overlap(w, box)}");
    }

    [Fact]
    public void LimitOneMetrePerSecondNeverExceedsAndExitsWithinTwoAndHalfSeconds()
    {
        using var w = World();
        Box(w, 1, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        BodyId box = Box(w, 2, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0f, 0), BodyKind.Dynamic);
        w.Depenetration.Set(box, 1f);
        float prevY = w.Bodies.GetPose(box).Position.Y;
        float maxSpeed = 0f;
        for (int i = 0; i < 125; i++)
        {
            w.Step(Dt);
            float y = w.Bodies.GetPose(box).Position.Y;
            float speed = (y - prevY) / Dt;
            if (speed > maxSpeed) maxSpeed = speed;
            prevY = y;
        }
        Assert.True(maxSpeed <= 1.1f * 1f, $"max rise speed {maxSpeed} m/s");
        Assert.True(Overlap(w, box) < 0.03f, $"still overlapped after 2.5 s: {Overlap(w, box)}");
    }

    [Fact]
    public void LimitPointTwoIsSlowerAndCapped()
    {
        using var w = World();
        Box(w, 1, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        BodyId box = Box(w, 2, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0f, 0), BodyKind.Dynamic);
        w.Depenetration.Set(box, 0.2f);
        float prevY = w.Bodies.GetPose(box).Position.Y;
        float maxSpeed = 0f;
        for (int i = 0; i < 60; i++)
        {
            w.Step(Dt);
            float y = w.Bodies.GetPose(box).Position.Y;
            float speed = (y - prevY) / Dt;
            if (speed > maxSpeed) maxSpeed = speed;
            prevY = y;
        }
        Assert.True(maxSpeed <= 1.1f * 0.2f, $"max rise speed {maxSpeed} m/s");
        // Slower than 1 m/s: much still to come out after 1.2 s, but it is moving.
        Assert.True(Overlap(w, box) > 0.1f, $"should still be deep, overlap {Overlap(w, box)}");
        Assert.True(Overlap(w, box) < 0.5f, $"should have made progress, overlap {Overlap(w, box)}");
    }

    [Fact]
    public void TwoDynamicBoxesOneWithLimitIsCapped()
    {
        using var w = World();
        // Overlapping pair in mid-air, no floor: they push each other apart.
        BodyId a = Box(w, 1, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(-0.25f, 0, 0), BodyKind.Dynamic);
        BodyId b = Box(w, 2, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0.25f, 0, 0), BodyKind.Dynamic);
        w.Depenetration.Set(a, 1f);
        float minSep = 1f;
        float prevSep = 0.5f;
        float maxSpeed = 0f;
        for (int i = 0; i < 75; i++)
        {
            w.Step(Dt);
            float pa = w.Bodies.GetPose(a).Position.X;
            float pb = w.Bodies.GetPose(b).Position.X;
            float sep = MathF.Abs(pb - pa);
            if (sep < minSep) minSep = sep;
            float relSpeed = MathF.Abs(sep - prevSep) / Dt;
            if (relSpeed > maxSpeed) maxSpeed = relSpeed;
            prevSep = sep;
        }
        // Separation rate is the relative exit speed; the capped pair must not burst apart.
        Assert.True(maxSpeed <= 1.1f * 1f + 1e-4f, $"max relative exit speed {maxSpeed} m/s");
        float finalSep = MathF.Abs(w.Bodies.GetPose(b).Position.X - w.Bodies.GetPose(a).Position.X);
        Assert.True(finalSep > 0.9f, $"pair should be out, separation {finalSep}");
    }

    [Fact]
    public void BoxWithLimitRestingUnderGravityDoesNotSink()
    {
        using var w = World(gravity: true);
        Box(w, 1, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        BodyId box = Box(w, 2, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0.55f, 0), BodyKind.Dynamic);
        w.Depenetration.Set(box, 1f);
        for (int i = 0; i < 200; i++) w.Step(Dt);
        float y = w.Bodies.GetPose(box).Position.Y;
        // Resting centre is 0.5 m; sinking under 2 cm means y above 0.48 m.
        Assert.True(y > 0.48f, $"box sank, y={y}");
        Assert.True(y < 0.65f, $"box floats, y={y}");
    }

    [Fact]
    public void ReportedSeparationIsTrueNotCapped()
    {
        using var w = World();
        Box(w, 1, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        BodyId box = Box(w, 2, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0f, 0), BodyKind.Dynamic);
        w.Depenetration.Set(box, 0.2f);
        w.Step(Dt);
        // Every record of that step must report the true deep separation, not the capped one.
        float best = float.MaxValue;
        int found = 0;
        for (int i = 0; i < w.Changes.Count; i++)
        {
            ContactChange c = w.Changes[i];
            if (c.RecordIndex < 0) continue;
            ref readonly ContactRecord rec = ref w.Record(c.RecordIndex);
            for (int p = 0; p < rec.PointCount; p++)
            {
                float sep = p == 0 ? rec.P0.Separation : p == 1 ? rec.P1.Separation : p == 2 ? rec.P2.Separation : rec.P3.Separation;
                if (sep < best) best = sep;
                found++;
            }
        }
        Assert.True(found > 0, "no contact points reported");
        Assert.True(best < -0.1f, $"reported separation {best} looks capped");
        Assert.True(Overlap(w, box) > 0.4f, $"box should still be deep after one capped step, overlap {Overlap(w, box)}");
    }

    [Fact]
    public void LimitGoneForNewBodyInSameSlot()
    {
        using var w = World();
        BodyId first = Box(w, 1, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 2f, 0), BodyKind.Dynamic);
        w.Depenetration.Set(first, 1f);
        Assert.Equal(1f, w.Depenetration.Get(first));
        Assert.Equal(1, w.Depenetration.Count);
        w.DestroyBody(first);
        Assert.Equal(float.PositiveInfinity, w.Depenetration.Get(first));
        Assert.Equal(0, w.Depenetration.Count);
        BodyId second = Box(w, 2, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 2f, 0), BodyKind.Dynamic);
        // Whether or not Jolt reuses the slot, the old limit must not apply to a different full id.
        if (!second.Equals(first))
            Assert.Equal(float.PositiveInfinity, w.Depenetration.Get(second));
        Assert.Equal(0, w.Depenetration.Count);
    }

    [Fact]
    public void SetRules()
    {
        using var w = World();
        BodyId box = Box(w, 1, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 2f, 0), BodyKind.Dynamic);
        Assert.Equal(float.PositiveInfinity, w.Depenetration.Get(box));
        w.Depenetration.Set(box, float.NaN);
        Assert.Equal(float.PositiveInfinity, w.Depenetration.Get(box));
        w.Depenetration.Set(box, float.PositiveInfinity);
        Assert.Equal(float.PositiveInfinity, w.Depenetration.Get(box));
        w.Depenetration.Set(box, 10f);
        Assert.Equal(float.PositiveInfinity, w.Depenetration.Get(box));
        w.Depenetration.Set(box, 25f);
        Assert.Equal(float.PositiveInfinity, w.Depenetration.Get(box));
        w.Depenetration.Set(box, -3f);
        Assert.Equal(0f, w.Depenetration.Get(box));
        Assert.Equal(1, w.Depenetration.Count);
        w.Depenetration.Set(box, 0.5f);
        Assert.Equal(0.5f, w.Depenetration.Get(box));
        Assert.Equal(1, w.Depenetration.Count);
        w.Depenetration.Forget(box);
        Assert.Equal(float.PositiveInfinity, w.Depenetration.Get(box));
        Assert.Equal(0, w.Depenetration.Count);
        w.Depenetration.Set(box, 1f);
        w.Depenetration.Set(box, float.NaN);
        Assert.Equal(0, w.Depenetration.Count);
    }

    sealed class IgnoreFirstEditor : IContactEditor
    {
        public int Calls;
        public void Edit(ref EditableContact contact)
        {
            Interlocked.Increment(ref Calls);
            if (contact.PointCount > 0) contact.Ignore(0);
        }
    }

    [Fact]
    public void LimitAppliesPastIgnoredFirstPoint()
    {
        using var w = World();
        ColliderId floorCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
        ColliderId boxCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
        w.Colliders.SetModifiable(floorCollider, true);
        w.Colliders.SetModifiable(boxCollider, true);
        BodyId floor = Box(w, floorCollider.Value, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        BodyId box = Box(w, boxCollider.Value, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0f, 0), BodyKind.Dynamic);
        w.Context.Colliders.Refresh(floor);
        w.Context.Colliders.Refresh(box);
        w.Depenetration.Set(box, 1f);
        var editor = new IgnoreFirstEditor();
        w.ContactEditor = editor;
        float prevY = w.Bodies.GetPose(box).Position.Y;
        float maxSpeed = 0f;
        for (int i = 0; i < 125; i++)
        {
            w.Step(Dt);
            float y = w.Bodies.GetPose(box).Position.Y;
            float speed = (y - prevY) / Dt;
            if (speed > maxSpeed) maxSpeed = speed;
            prevY = y;
        }
        Assert.True(editor.Calls > 0, "editor never ignored a point");
        Assert.True(maxSpeed <= 1.1f, $"max rise speed {maxSpeed} m/s past ignored point");
        // It tips towards the ignored corner, so it does not end up level on the floor.
        Assert.True(Overlap(w, box) < 0.3f, $"hardly moved: {Overlap(w, box)}");
    }

    [Fact]
    public void CappedStepAllocatesNothingOnCaller()
    {
        using var w = World(workers: 0);
        Box(w, 1, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        BodyId box = Box(w, 2, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0f, 0), BodyKind.Dynamic);
        w.Depenetration.Set(box, 1f);
        long allocated = Allocations.Steady(() => { for (int i = 0; i < 20; i++) w.Step(Dt); });
        Assert.True(allocated == 0, $"capped steps allocated {allocated} bytes on the calling thread");
    }
}
