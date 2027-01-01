using System;
using System.Numerics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Body marks: bit 1 skips C# for plain ongoing contacts, bit 2 skips the sim shape filter.</summary>
public sealed class BodyMarksTests
{
    const float Dt = 0.02f;

    static PhysicsWorld World() => new(new WorldSettings { WorkerThreads = 2 });

    static BodyId Box(PhysicsWorld w, ColliderId collider, Vector3 half, Vector3 at, BodyKind kind = BodyKind.Static,
        bool allowSleep = true)
    {
        BodyDesc d = BodyDesc.Default;
        d.Shape = Evergine.Bindings.JoltPhysics.JoltPhysics.BoxShape_Create(half.ToVec3(), 0.02f);
        d.Kind = kind;
        d.Pose = new Pose(at, Quaternion.Identity);
        d.AllowSleep = allowSleep;
        return w.Bodies.Create(in d, IntPtr.Zero, new[] { collider });
    }

    static ulong Marks(PhysicsWorld w, BodyId body) => w.Context.Colliders.Marks.MarksOf(body);

    static void Steps(PhysicsWorld w, int count) { for (int i = 0; i < count; i++) w.Step(Dt); }

    static int StayCount(PhysicsWorld w, ColliderId a, ColliderId b)
    {
        int n = 0;
        for (int i = 0; i < w.Changes.Count; i++)
        {
            ContactChange c = w.Changes[i];
            if (c.Phase == ContactPhase.Stay && ((c.A.Equals(a) && c.B.Equals(b)) || (c.A.Equals(b) && c.B.Equals(a)))) n++;
        }
        return n;
    }

    // Quiet default box on a quiet default floor: both marks, and the box still rests right.
    [Fact]
    public void QuietDefaultBoxAndFloorGetBothMarksAndRest()
    {
        using var w = World();
        ColliderId floorCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
        BodyId floor = Box(w, floorCollider, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        ColliderId boxCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
        BodyId box = Box(w, boxCollider, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 2f, 0), BodyKind.Dynamic);
        w.Colliders.SetQuiet(boxCollider, true);
        w.Colliders.SetQuiet(floorCollider, true);
        Steps(w, 3);
        Assert.Equal(3UL, Marks(w, box));
        Assert.Equal(3UL, Marks(w, floor));
        Steps(w, 117);
        Assert.InRange(w.Bodies.GetPose(box).Position.Y, 0.45f, 0.65f);
    }

    [Fact]
    public void MarkingOffAndOn()
    {
        using var w = World();
        ColliderId floorCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
        BodyId floor = Box(w, floorCollider, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        ColliderId boxCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
        BodyId box = Box(w, boxCollider, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0.55f, 0), BodyKind.Dynamic, allowSleep: false);
        w.Colliders.SetQuiet(boxCollider, true);
        w.Colliders.SetQuiet(floorCollider, true);
        Steps(w, 5);
        Assert.Equal(3UL, Marks(w, box));

        w.Colliders.SetQuiet(boxCollider, false);
        w.Step(Dt);
        ulong marks = Marks(w, box);
        Assert.True((marks & 1UL) == 0, $"bit 1 still set: {marks}");
        Assert.True(StayCount(w, boxCollider, floorCollider) > 0, "Stay not reported after unquieting");

        var rough = new SurfaceMaterial(0.9f, 0.9f, 0f, CombineMode.Average, CombineMode.Average);
        w.Colliders.SetQuiet(boxCollider, true);
        w.Colliders.SetMaterial(boxCollider, in rough);
        w.Step(Dt);
        marks = Marks(w, box);
        Assert.True((marks & 1UL) == 0, $"bit 1 back with rough material: {marks}");

        w.Colliders.SetMaterial(boxCollider, in SurfaceMaterial.Default);
        w.Step(Dt);
        Assert.True((Marks(w, box) & 1UL) != 0, "bit 1 not back with default material");
    }

    [Fact]
    public void IgnoringThePairDropsBit2AndTheBoxFallsThrough()
    {
        using var w = World();
        ColliderId floorCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
        BodyId floor = Box(w, floorCollider, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        ColliderId boxCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
        BodyId box = Box(w, boxCollider, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0.55f, 0), BodyKind.Dynamic, allowSleep: false);
        w.Colliders.SetQuiet(boxCollider, true);
        w.Colliders.SetQuiet(floorCollider, true);
        Steps(w, 30);
        Assert.Equal(3UL, Marks(w, box));

        w.Ignored.Set(boxCollider, floorCollider, true);
        w.Step(Dt);
        Assert.True((Marks(w, box) & 2UL) == 0, "bit 2 still set on box");
        Assert.True((Marks(w, floor) & 2UL) == 0, "bit 2 still set on floor");
        Steps(w, 59);
        Assert.True(w.Bodies.GetPose(box).Position.Y < -0.5f, $"box did not fall through: {w.Bodies.GetPose(box).Position.Y}");
    }

    [Fact]
    public void LiftingTheIgnoreBringsBit2Back()
    {
        using var w = World();
        ColliderId floorCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
        Box(w, floorCollider, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        ColliderId boxCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
        BodyId box = Box(w, boxCollider, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0.55f, 0), BodyKind.Dynamic, allowSleep: false);
        w.Colliders.SetQuiet(boxCollider, true);
        w.Colliders.SetQuiet(floorCollider, true);
        w.Ignored.Set(boxCollider, floorCollider, true);
        w.Step(Dt);
        Assert.True((Marks(w, box) & 2UL) == 0, "bit 2 set while ignored");

        w.Ignored.Set(boxCollider, floorCollider, false);
        w.Step(Dt);
        Assert.True((Marks(w, box) & 2UL) != 0, "bit 2 not back after lifting the ignore");
    }

    [Fact]
    public void TriggerColliderGetsNeitherBit()
    {
        using var w = World();
        ColliderId floorCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
        Box(w, floorCollider, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        ColliderId triggerCollider = w.Colliders.Allocate(in SurfaceMaterial.Default, 0, true);
        BodyId triggerBody = Box(w, triggerCollider, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 2f, 0), BodyKind.Dynamic);
        w.Colliders.SetQuiet(triggerCollider, true);
        w.Colliders.SetQuiet(floorCollider, true);
        w.Step(Dt);
        Assert.Equal(0UL, Marks(w, triggerBody));
    }

    [Fact]
    public void LayerOverrideDropsBit2()
    {
        using var w = World();
        ColliderId floorCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
        Box(w, floorCollider, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        ColliderId boxCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
        BodyId box = Box(w, boxCollider, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0.55f, 0), BodyKind.Dynamic, allowSleep: false);
        w.Colliders.SetQuiet(boxCollider, true);
        w.Colliders.SetQuiet(floorCollider, true);
        Steps(w, 3);
        Assert.Equal(3UL, Marks(w, box));

        w.Ignored.Overrides.Set(boxCollider, new LayerOverride(0, 1u, 0));
        w.Step(Dt);
        Assert.True((Marks(w, box) & 2UL) == 0, "bit 2 still set with an override");
    }

    [Fact]
    public void JointDropsBit2OnBothBodiesAndRemovalBringsItBack()
    {
        using var w = World();
        ColliderId floorCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
        BodyId floor = Box(w, floorCollider, new Vector3(1f, 0.5f, 1f), new Vector3(0, -0.5f, 0));
        ColliderId boxCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
        BodyId box = Box(w, boxCollider, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0.55f, 0), BodyKind.Dynamic, allowSleep: false);
        w.Colliders.SetQuiet(boxCollider, true);
        w.Colliders.SetQuiet(floorCollider, true);
        Steps(w, 3);
        Assert.Equal(3UL, Marks(w, box));

        var free = new JointAxisDesc(JointAxisMode.Free, 0f, 0f, default);
        JointDesc desc = default;
        desc.BodyA = floor; desc.BodyB = box;
        desc.FrameA = new Pose(new Vector3(0, 0.5f, 0), Quaternion.Identity);
        desc.FrameB = new Pose(new Vector3(0, -0.5f, 0), Quaternion.Identity);
        desc.X = free; desc.Y = free; desc.Z = free;
        desc.TwistX = free; desc.SwingY = free; desc.SwingZ = free;
        desc.BodiesCollide = true;
        JointId joint = w.Joints.Create(in desc);
        w.Step(Dt);
        Assert.True((Marks(w, box) & 2UL) == 0, "bit 2 still set on box with a joint");
        Assert.True((Marks(w, floor) & 2UL) == 0, "bit 2 still set on floor with a joint");

        w.Joints.Destroy(joint);
        w.Step(Dt);
        Assert.True((Marks(w, box) & 2UL) != 0, "bit 2 not back on box after destroy");
        Assert.True((Marks(w, floor) & 2UL) != 0, "bit 2 not back on floor after destroy");
    }

    [Fact]
    public void DestroyedBodySlotReuseStartsWithoutOldMarks()
    {
        using var w = World();
        ColliderId floorCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
        BodyId floor = Box(w, floorCollider, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        w.Colliders.SetQuiet(floorCollider, true);
        ColliderId boxCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
        BodyId box = Box(w, boxCollider, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0.55f, 0), BodyKind.Dynamic, allowSleep: false);
        w.Colliders.SetQuiet(boxCollider, true);
        Steps(w, 3);
        Assert.Equal(3UL, Marks(w, box));

        w.DestroyBody(box);
        // The next body Jolt hands out may reuse the slot; whatever its marks, the old
        // body's written value must not be reported for the new body's id before a step.
        ColliderId freshCollider = w.Colliders.Allocate(new SurfaceMaterial(1f, 1f, 0f, CombineMode.Average, CombineMode.Average));
        BodyId fresh = Box(w, freshCollider, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(5f, 2f, 0), BodyKind.Dynamic);
        // Not quiet and not default, so plain stays off; the pair bit may or may not be set
        // depending on layer state, but the stale value 3 must never show up before Apply.
        Assert.NotEqual(3UL, Marks(w, fresh));
        _ = floor;
    }
}
