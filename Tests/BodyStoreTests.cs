using System;
using System.Collections.Generic;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Tests for BodyStore creation, motion and destruction.</summary>
public sealed unsafe class BodyStoreTests : IDisposable
{
    readonly TestWorld world = new();
    readonly BodyStore store;

    public BodyStoreTests() => store = new BodyStore(world.Context);

    public void Dispose()
    {
        store.Dispose();
        world.Dispose();
    }

    static IntPtr BoxShape(Vector3 halfExtents) => JoltPhysics.BoxShape_Create(halfExtents.ToVec3(), 0.02f);
    static IntPtr SphereShape(float radius) => JoltPhysics.SphereShape_Create(radius);

    BodyDesc Desc(IntPtr shape, BodyKind kind, Vector3 at, int layer = 0, bool sensor = false, float gravity = 1f)
    {
        BodyDesc d = BodyDesc.Default;
        d.Shape = shape;
        d.Kind = kind;
        d.Pose = new Pose(at, Quaternion.Identity);
        d.Layer = layer;
        d.Sensor = sensor;
        d.GravityFactor = gravity;
        return d;
    }

    [Fact]
    public void VelocityReadsBackAtOnce()
    {
        IntPtr shape = SphereShape(0.5f);
        BodyId body = store.Create(Desc(shape, BodyKind.Dynamic, Vector3.Zero), IntPtr.Zero, new[] { new ColliderId(1) });

        store.SetVelocity(body, new Vector3(1f, 2f, 3f));
        Assert.Equal(new Vector3(1f, 2f, 3f), store.GetVelocity(body));

        store.SetAngularVelocity(body, new Vector3(0.5f, -1f, 2f));
        Assert.Equal(new Vector3(0.5f, -1f, 2f), store.GetAngularVelocity(body));
        // Shapes are shared handles; BodyStore never destroys them, so nothing to free here.
    }

    [Fact]
    public void PoseReadsBackAtOnce()
    {
        IntPtr shape = BoxShape(new Vector3(0.5f, 0.5f, 0.5f));
        BodyId body = store.Create(Desc(shape, BodyKind.Dynamic, new Vector3(1f, 2f, 3f)), IntPtr.Zero, new[] { new ColliderId(2) });

        Quaternion rotation = Quaternion.CreateFromAxisAngle(Vector3.UnitY, 0.6f);
        var pose = new Pose(new Vector3(-2f, 4f, 0.5f), rotation);
        store.SetPose(body, pose);
        Assert.Equal(pose.Position, store.GetPose(body).Position);
        Assert.Equal(rotation.X, store.GetPose(body).Rotation.X, precision: 5);
        Assert.Equal(rotation.Y, store.GetPose(body).Rotation.Y, precision: 5);
        Assert.Equal(rotation.Z, store.GetPose(body).Rotation.Z, precision: 5);
        Assert.Equal(rotation.W, store.GetPose(body).Rotation.W, precision: 5);
    }

    [Fact]
    public void DynamicToKinematicStopsFallingAndBackFallsAgain()
    {
        IntPtr shape = SphereShape(0.5f);
        BodyId body = store.Create(Desc(shape, BodyKind.Dynamic, Vector3.Zero), IntPtr.Zero, new[] { new ColliderId(3) });

        world.Step(5);
        Assert.True(store.GetVelocity(body).Y < -0.5f, $"expected falling, got {store.GetVelocity(body).Y}");

        store.SetKind(body, BodyKind.Kinematic);
        Assert.Equal(Vector3.Zero, store.GetVelocity(body));
        Assert.Equal(Vector3.Zero, store.GetAngularVelocity(body));
        float y = store.GetPose(body).Position.Y;
        world.Step(5);
        Assert.Equal(y, store.GetPose(body).Position.Y, precision: 5);

        store.SetKind(body, BodyKind.Dynamic);
        world.Step(5);
        Assert.True(store.GetVelocity(body).Y < -0.5f, $"expected falling again, got {store.GetVelocity(body).Y}");
        Assert.True(store.GetPose(body).Position.Y < y, "expected to fall below the kinematic position");
    }

    [Fact]
    public void MoveKinematicOnceStaysAtTarget()
    {
        IntPtr shape = BoxShape(new Vector3(0.5f, 0.5f, 0.5f));
        var target = new Pose(new Vector3(2f, 0f, 3f), Quaternion.Identity);
        BodyId body = store.Create(Desc(shape, BodyKind.Kinematic, Vector3.Zero, gravity: 0f), IntPtr.Zero, new[] { new ColliderId(20) });

        store.MoveKinematic(body, target, 0.02f);
        for (int i = 0; i < 10; i++)
        {
            store.BeginStep();
            world.Context.Step(0.02f);
        }

        Assert.Equal(target.Position, store.GetPose(body).Position);
    }

    [Fact]
    public void MoveKinematicEveryStepFollows()
    {
        IntPtr shape = BoxShape(new Vector3(0.5f, 0.5f, 0.5f));
        BodyId body = store.Create(Desc(shape, BodyKind.Kinematic, Vector3.Zero, gravity: 0f), IntPtr.Zero, new[] { new ColliderId(21) });

        for (int i = 1; i <= 10; i++)
        {
            store.MoveKinematic(body, new Pose(new Vector3(0f, 0f, 0.1f * i), Quaternion.Identity), 0.02f);
            store.BeginStep();
            world.Context.Step(0.02f);
            Assert.Equal(0.1f * i, store.GetPose(body).Position.Z, precision: 3);
        }
    }

    [Fact]
    public void InitialVelocityApplies()
    {
        IntPtr shape = SphereShape(0.5f);
        BodyDesc d = Desc(shape, BodyKind.Dynamic, Vector3.Zero, gravity: 0f);
        d.Velocity = new Vector3(1f, 2f, 3f);
        d.AngularVelocity = new Vector3(0.5f, -1f, 2f);
        d.AllowSleep = false;
        BodyId body = store.Create(d, IntPtr.Zero, new[] { new ColliderId(22) });

        Assert.Equal(d.Velocity, store.GetVelocity(body));
        Assert.Equal(d.AngularVelocity, store.GetAngularVelocity(body));
    }

    [Fact]
    public void DestroyTwiceKeepsCount()
    {
        IntPtr shape = SphereShape(0.5f);
        BodyId body = store.Create(Desc(shape, BodyKind.Dynamic, Vector3.Zero), IntPtr.Zero, new[] { new ColliderId(23) });
        Assert.Equal(1, store.Count);

        store.Destroy(body);
        Assert.Equal(0, store.Count);
        store.Destroy(body);
        Assert.Equal(0, store.Count);
        store.Destroy(BodyId.None);
        Assert.Equal(0, store.Count);
    }

    [Fact]
    public void ManyBodiesCreatedAndDestroyedInRandomOrderLeaveZero()
    {
        IntPtr shape = SphereShape(0.5f);
        var bodies = new List<BodyId>(5000);
        for (int i = 0; i < 5000; i++)
            bodies.Add(store.Create(Desc(shape, BodyKind.Dynamic, new Vector3(i * 2f, 0f, 0f), gravity: 0f), IntPtr.Zero, new[] { new ColliderId((uint)(100 + i)) }));
        Assert.Equal(5000, store.Count);

        var order = new List<BodyId>(bodies);
        var rng = new Random(1234);
        for (int i = order.Count - 1; i > 0; i--)
        {
            int j = rng.Next(i + 1);
            (order[i], order[j]) = (order[j], order[i]);
        }
        foreach (BodyId body in order)
            store.Destroy(body);

        Assert.Equal(0, store.Count);
    }

    [Fact]
    public void StaticToDynamicAndBackStaysUsable()
    {
        IntPtr shape = BoxShape(new Vector3(0.5f, 0.5f, 0.5f));
        BodyId body = store.Create(Desc(shape, BodyKind.Static, Vector3.Zero), IntPtr.Zero, new[] { new ColliderId(24) });

        store.SetKind(body, BodyKind.Dynamic);
        Assert.Equal(MotionType.Dynamic, JoltPhysics.BodyInterface_GetMotionType(world.Context.Bodies, body.Value));
        Assert.Equal(1, (int)JoltPhysics.BodyInterface_GetObjectLayer(world.Context.Bodies, body.Value));

        store.SetKind(body, BodyKind.Static);
        Assert.Equal(MotionType.Static, JoltPhysics.BodyInterface_GetMotionType(world.Context.Bodies, body.Value));
        Assert.Equal(0, (int)JoltPhysics.BodyInterface_GetObjectLayer(world.Context.Bodies, body.Value));
    }

    [Fact]
    public void MoveKinematicOncePushesBallStandingInItsWay()
    {
        IntPtr platformShape = BoxShape(new Vector3(1f, 0.25f, 1f));
        BodyId platform = store.Create(Desc(platformShape, BodyKind.Kinematic, Vector3.Zero, gravity: 0f), IntPtr.Zero, new[] { new ColliderId(4) });

        IntPtr ballShape = SphereShape(0.4f);
        // Ball touching the platform's front face (face at z=1, ball back at z=1).
        BodyId ball = store.Create(Desc(ballShape, BodyKind.Dynamic, new Vector3(0f, 0f, 1.4f), gravity: 0f), IntPtr.Zero, new[] { new ColliderId(5) });

        // One move: the platform slides 0.2m in +Z and must push the ball standing in its way.
        store.MoveKinematic(platform, new Pose(new Vector3(0f, 0f, 0.2f), Quaternion.Identity), 0.02f);
        for (int i = 0; i < 10; i++)
        {
            store.BeginStep();
            world.Context.Step(0.02f);
        }

        Assert.Equal(0.2f, store.GetPose(platform).Position.Z, precision: 3);
        Assert.True(store.GetPose(ball).Position.Z > 1.45f,
            $"expected the platform to push the ball, ball z = {store.GetPose(ball).Position.Z}");
    }

    [Fact]
    public void DestroyedIdsAreNotResolvedByColliderMap()
    {
        IntPtr shape = SphereShape(0.5f);
        var collider = new ColliderId(7);
        BodyId body = store.Create(Desc(shape, BodyKind.Dynamic, Vector3.Zero), IntPtr.Zero, new[] { collider });
        Assert.Equal(collider, world.Context.Colliders.Resolve(body, 0));

        store.Destroy(body);
        Assert.Equal(default, world.Context.Colliders.Resolve(body, 0));
        Assert.Equal(0, store.Count);
    }

    [Fact]
    public void LayerChangeTakesEffect()
    {
        IntPtr shape = SphereShape(0.5f);
        BodyId body = store.Create(Desc(shape, BodyKind.Dynamic, new Vector3(0f, 5f, 0f), layer: 0), IntPtr.Zero, new[] { new ColliderId(8) });

        Assert.Equal(1, (int)JoltPhysics.BodyInterface_GetObjectLayer(world.Context.Bodies, body.Value));
        store.SetLayer(body, 3);
        Assert.Equal(7, (int)JoltPhysics.BodyInterface_GetObjectLayer(world.Context.Bodies, body.Value));
    }

    [Fact]
    public void PointVelocityOfSpinningBody()
    {
        IntPtr shape = SphereShape(0.5f);
        BodyDesc d = Desc(shape, BodyKind.Dynamic, Vector3.Zero, gravity: 0f);
        d.AllowSleep = false;
        BodyId body = store.Create(d, IntPtr.Zero, new[] { new ColliderId(9) });

        store.SetAngularVelocity(body, new Vector3(0f, 2f, 0f));
        Vector3 at = store.GetPointVelocity(body, new Vector3(1f, 0f, 0f));
        Assert.Equal(new Vector3(0f, 0f, -2f), at);
    }

    [Fact]
    public void DisposeLeavesZeroBodies()
    {
        IntPtr shape = SphereShape(0.5f);
        store.Create(Desc(shape, BodyKind.Dynamic, Vector3.Zero), IntPtr.Zero, new[] { new ColliderId(10) });
        store.Create(Desc(shape, BodyKind.Dynamic, new Vector3(3f, 0f, 0f)), IntPtr.Zero, new[] { new ColliderId(11) });
        Assert.Equal(2, store.Count);

        store.Dispose();
        Assert.Equal(0, store.Count);
    }
}
