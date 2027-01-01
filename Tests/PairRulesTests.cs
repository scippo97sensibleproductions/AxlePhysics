using System;
using System.Collections.Generic;
using System.Numerics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Per-collider layer, trigger and kinematic-body pair rules in the simulation filter.</summary>
public sealed class PairRulesTests
{
    const float Dt = 0.02f;

    static PhysicsWorld World(bool gravity = true)
        => new(new WorldSettings
        {
            WorkerThreads = 2,
            Gravity = gravity ? new Vector3(0, -9.81f, 0) : Vector3.Zero
        });

    static BodyId Box(PhysicsWorld w, ColliderId collider, Vector3 half, Vector3 at, BodyKind kind = BodyKind.Static)
    {
        BodyDesc d = BodyDesc.Default;
        d.Shape = Evergine.Bindings.JoltPhysics.JoltPhysics.BoxShape_Create(half.ToVec3(), 0.02f);
        d.Kind = kind;
        d.Pose = new Pose(at, Quaternion.Identity);
        d.Friction = 0.6f;
        d.Bounce = 0f;
        return w.Bodies.Create(d, IntPtr.Zero, new[] { collider });
    }

    static ColliderId Collider(PhysicsWorld w, int layer = 0, bool trigger = false)
    {
        SurfaceMaterial mat = SurfaceMaterial.Default;
        return w.Colliders.Allocate(in mat, layer, trigger);
    }

    static int CountPhaseFor(IReadOnlyList<ContactChange> changes, ContactPhase phase, ColliderId a, ColliderId b)
    {
        int n = 0;
        for (int i = 0; i < changes.Count; i++)
        {
            ContactChange c = changes[i];
            if (c.Phase != phase) continue;
            if ((c.A.Equals(a) && c.B.Equals(b)) || (c.A.Equals(b) && c.B.Equals(a))) n++;
        }
        return n;
    }

    [Fact]
    public void DynamicBoxRestsUntilColliderLayersStopColliding()
    {
        using var w = World();
        ColliderId floorCollider = Collider(w, 5);
        ColliderId boxCollider = Collider(w, 3);
        Box(w, floorCollider, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        BodyId box = Box(w, boxCollider, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 2f, 0), BodyKind.Dynamic);

        for (int i = 0; i < 120; i++) w.Step(Dt);
        float restingY = w.Bodies.GetPose(box).Position.Y;
        Assert.True(MathF.Abs(restingY - 0.55f) < 0.2f, $"box should rest on the floor, y={restingY}");

        float before = w.Bodies.GetPose(box).Position.Y;
        w.Context.Layers.SetCollides(3, 5, false);
        w.Bodies.Destroy(box);
        BodyId falling = Box(w, boxCollider, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 2f, 0), BodyKind.Dynamic);
        for (int i = 0; i < 60; i++) w.Step(Dt);
        float fallenY = w.Bodies.GetPose(falling).Position.Y;
        Assert.True(fallenY < before - 0.5f, $"box should fall through the floor, before={before}, after={fallenY}");
    }

    [Fact]
    public void KinematicSolidReportsNoContactChangeWithStaticSolid()
    {
        using var w = World(gravity: false);
        ColliderId solidCollider = Collider(w, 0, trigger: false);
        ColliderId floorCollider = Collider(w, 0, trigger: false);
        Box(w, floorCollider, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));

        BodyDesc d = BodyDesc.Default;
        d.Shape = Evergine.Bindings.JoltPhysics.JoltPhysics.BoxShape_Create(new Vector3(0.5f, 0.5f, 0.5f).ToVec3(), 0.02f);
        d.Kind = BodyKind.Kinematic;
        d.Pose = new Pose(new Vector3(0, 2f, 0), Quaternion.Identity);
        d.Friction = 0.6f;
        d.Bounce = 0f;
        BodyId kin = w.Bodies.Create(d, IntPtr.Zero, new[] { solidCollider });
        w.Bodies.SetMeetsNonDynamic(kin, true); // set for a trigger on the same body; solid pairs must stay silent

        Pose target = new(new Vector3(0, 0.4f, 0), Quaternion.Identity);
        w.Bodies.MoveKinematic(kin, target, Dt);
        for (int i = 0; i < 10; i++)
        {
            w.Step(Dt);
            Assert.Empty(w.Changes);
        }
    }

    [Fact]
    public void KinematicTriggerReportsSensorEnterWithStaticSolid()
    {
        using var w = World(gravity: false);
        ColliderId triggerCollider = Collider(w, 0, trigger: true);
        ColliderId floorCollider = Collider(w, 0, trigger: false);
        Box(w, floorCollider, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));

        BodyDesc d = BodyDesc.Default;
        d.Shape = Evergine.Bindings.JoltPhysics.JoltPhysics.BoxShape_Create(new Vector3(0.5f, 0.5f, 0.5f).ToVec3(), 0.02f);
        d.Kind = BodyKind.Kinematic;
        d.Pose = new Pose(new Vector3(0, 2f, 0), Quaternion.Identity);
        d.Friction = 0.6f;
        d.Bounce = 0f;
        BodyId kin = w.Bodies.Create(d, IntPtr.Zero, new[] { triggerCollider });
        w.Bodies.SetMeetsNonDynamic(kin, true);

        Pose target = new(new Vector3(0, 0.4f, 0), Quaternion.Identity);
        w.Bodies.MoveKinematic(kin, target, Dt);

        bool sawEnter = false;
        bool enterSensor = false;
        for (int i = 0; i < 120 && !sawEnter; i++)
        {
            w.Step(Dt);
            for (int j = 0; j < w.Changes.Count; j++)
            {
                ContactChange c = w.Changes[j];
                if (c.Phase != ContactPhase.Enter) continue;
                if ((c.A.Equals(floorCollider) && c.B.Equals(triggerCollider)) || (c.A.Equals(triggerCollider) && c.B.Equals(floorCollider)))
                {
                    sawEnter = true;
                    enterSensor = c.Sensor;
                }
            }
        }

        Assert.True(sawEnter, "no Enter reported for trigger collider");
        Assert.True(enterSensor, "Enter not reported with Sensor = true");
    }

    [Fact]
    public void DynamicBoxRestsIgnoredPairPassesThroughAndClearingCollidesAgain()
    {
        using var w = World();
        ColliderId floorCollider = Collider(w, 0);
        ColliderId boxCollider = Collider(w, 0);
        Box(w, floorCollider, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        BodyId box = Box(w, boxCollider, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 2f, 0), BodyKind.Dynamic);

        for (int i = 0; i < 120; i++) w.Step(Dt);
        Assert.True(MathF.Abs(w.Bodies.GetPose(box).Position.Y - 0.55f) < 0.2f, $"box should rest, y={w.Bodies.GetPose(box).Position.Y}");

        // Ignored pair passes through a fresh floor.
        using (var w2 = World())
        {
            ColliderId f2 = Collider(w2, 0);
            ColliderId b2 = Collider(w2, 0);
            Box(w2, f2, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
            BodyId falling = Box(w2, b2, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 2f, 0), BodyKind.Dynamic);
            w2.Ignored.Set(f2, b2, true);
            for (int i = 0; i < 60; i++) w2.Step(Dt);
            Assert.True(w2.Bodies.GetPose(falling).Position.Y < -0.5f, $"ignored box should fall through, y={w2.Bodies.GetPose(falling).Position.Y}");
            Assert.Equal(0, CountPhaseFor(w2.Changes, ContactPhase.Enter, f2, b2));

            // Clearing the ignored pair collides again: put the box back above the floor.
            w2.Ignored.Set(f2, b2, false);
            w2.Bodies.SetPose(falling, new Pose(new Vector3(0, 2f, 0), Quaternion.Identity));
            for (int i = 0; i < 120; i++) w2.Step(Dt);
            Assert.True(MathF.Abs(w2.Bodies.GetPose(falling).Position.Y - 0.55f) < 0.2f, $"cleared box should rest, y={w2.Bodies.GetPose(falling).Position.Y}");
        }
    }
}
