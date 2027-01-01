using System;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

public sealed class DistanceJointTests
{
    const float Dt = 1f / 60f;
    static readonly JointAxisDesc LockedAxis = new(JointAxisMode.Locked, 0f, 0f, default);

    static BodyId MakeBall(PhysicsWorld world, uint collider, float radius, Vector3 at, bool allowSleep, float gravity = 1f)
    {
        BodyDesc d = BodyDesc.Default;
        d.Shape = JoltPhysics.SphereShape_Create(radius);
        d.Kind = BodyKind.Dynamic;
        d.Pose = new Pose(at, Quaternion.Identity);
        d.GravityFactor = gravity;
        d.AllowSleep = allowSleep;
        return world.Bodies.Create(in d, IntPtr.Zero, new[] { new ColliderId(collider) });
    }

    static void Step(PhysicsWorld world, int times)
    {
        for (int i = 0; i < times; i++) world.Step(Dt);
    }

    static JointDesc DistanceDesc(Vector3 frameA, Vector3 frameB, DistanceRange range)
    {
        JointDesc d = default;
        d.FrameA = new Pose(frameA, Quaternion.Identity);
        d.FrameB = new Pose(frameB, Quaternion.Identity);
        d.Distance = range;
        d.BodiesCollide = false;
        return d;
    }

    static JointDesc LockedDesc(Vector3 frameA, Vector3 frameB)
    {
        JointDesc d = default;
        d.FrameA = new Pose(frameA, Quaternion.Identity);
        d.FrameB = new Pose(frameB, Quaternion.Identity);
        d.X = LockedAxis; d.Y = LockedAxis; d.Z = LockedAxis;
        d.TwistX = LockedAxis; d.SwingY = LockedAxis; d.SwingZ = LockedAxis;
        d.BodiesCollide = false;
        return d;
    }

    static Vector3 WorldPoint(PhysicsWorld world, BodyId body, Vector3 local)
    {
        Pose p = world.Bodies.GetPose(body);
        return p.Position + Vector3.Transform(local, p.Rotation);
    }

    static float DistanceBetween(PhysicsWorld world, BodyId a, Vector3 frameA, BodyId b, Vector3 frameB)
    {
        Vector3 pa = a.IsValid ? WorldPoint(world, a, frameA) : frameA;
        Vector3 pb = b.IsValid ? WorldPoint(world, b, frameB) : frameB;
        return (pb - pa).Length();
    }

    [Fact]
    public void BallOnARopeFallsFreelyThenHangsAtTwoMetres()
    {
        using var world = new PhysicsWorld();
        // Starts at the anchor: a rope starting at exactly 0 length has no direction.
        BodyId ball = MakeBall(world, 1, 0.25f, new Vector3(0f, 6f, 0f), allowSleep: false);
        var anchor = new Vector3(0f, 6f, 0f);
        JointDesc desc = DistanceDesc(anchor, Vector3.Zero, new DistanceRange(0f, 2f, default));
        desc.BodyA = BodyId.None; desc.BodyB = ball;
        world.Joints.Create(in desc);

        Step(world, 30);
        float slack = DistanceBetween(world, BodyId.None, anchor, ball, Vector3.Zero);
        Assert.True(slack > 0.9f && slack < 1.9f, $"free fall after 0.5 s = {slack} m");

        Step(world, 180);
        float hung = DistanceBetween(world, BodyId.None, anchor, ball, Vector3.Zero);
        Assert.InRange(hung, 1.98f, 2.02f);
        Vector3 at = world.Bodies.GetPose(ball).Position;
        Step(world, 60);
        Vector3 later = world.Bodies.GetPose(ball).Position;
        Assert.True((later - at).Length() < 0.005f, $"rope end still moving: {at} -> {later}");
        Assert.True(later.Y < 5f, $"ball not below the anchor: {later}");
    }

    [Fact]
    public void SpringBallFromCoincidentStartSettlesStretchedByItsWeight()
    {
        using var world = new PhysicsWorld();
        // Starts at the anchor with Min = Max = 0: the spring must find its direction from a 0-length start.
        BodyId ball = MakeBall(world, 1, 0.25f, new Vector3(0f, 6f, 0f), allowSleep: false);
        world.Mass.SetMass(ball, 1f);
        var anchor = new Vector3(0f, 6f, 0f);
        JointDesc desc = DistanceDesc(anchor, Vector3.Zero, new DistanceRange(0f, 0f, new JointSpring(200f, 5f)));
        desc.BodyA = BodyId.None; desc.BodyB = ball;
        world.Joints.Create(in desc);

        Step(world, 600);
        float d = DistanceBetween(world, BodyId.None, anchor, ball, Vector3.Zero);
        float expected = 9.81f / 200f;
        Assert.True(MathF.Abs(d - expected) < 0.002f, $"settled at {d} m, expected {expected} m within 2 mm");
    }

    [Fact]
    public void CoincidentStartOnSideASpringSettlesBelowAnchor()
    {
        using var world = new PhysicsWorld();
        BodyId ball = MakeBall(world, 1, 0.25f, new Vector3(0f, 6f, 0f), allowSleep: false);
        world.Mass.SetMass(ball, 1f);
        var anchor = new Vector3(0f, 6f, 0f);
        JointDesc desc = DistanceDesc(Vector3.Zero, anchor, new DistanceRange(0f, 0f, new JointSpring(200f, 5f)));
        desc.BodyA = ball; desc.BodyB = BodyId.None;
        world.Joints.Create(in desc);

        Step(world, 600);
        float d = DistanceBetween(world, ball, Vector3.Zero, BodyId.None, anchor);
        float expected = 9.81f / 200f;
        Assert.True(MathF.Abs(d - expected) < 0.002f, $"settled at {d} m, expected {expected} m within 2 mm");
        Vector3 pos = world.Bodies.GetPose(ball).Position;
        Assert.True(pos.Y < anchor.Y - expected + 0.002f, $"ball not below the anchor: {pos}");
    }

    [Fact]
    public void CoincidentStartWithRotatedBodySettlesBelowAnchor()
    {
        using var world = new PhysicsWorld();
        BodyId ball = MakeBall(world, 1, 0.25f, new Vector3(0f, 6f, 0f), allowSleep: false);
        world.Mass.SetMass(ball, 1f);
        Quaternion turned = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, 0.6f);
        world.Bodies.SetPose(ball, new Pose(new Vector3(0f, 6f, 0f), turned));
        var anchor = new Vector3(0f, 6f, 0f);
        JointDesc desc = DistanceDesc(anchor, Vector3.Zero, new DistanceRange(0f, 0f, new JointSpring(200f, 5f)));
        desc.BodyA = BodyId.None; desc.BodyB = ball;
        world.Joints.Create(in desc);

        Step(world, 600);
        float d = DistanceBetween(world, BodyId.None, anchor, ball, Vector3.Zero);
        float expected = 9.81f / 200f;
        Assert.True(MathF.Abs(d - expected) < 0.002f, $"settled at {d} m, expected {expected} m within 2 mm");
        Vector3 pos = world.Bodies.GetPose(ball).Position;
        Assert.True(pos.Y < anchor.Y - expected + 0.002f, $"ball not below the anchor: {pos}");
    }

    [Fact]
    public void SpringInsideItsRangeLeavesTheBallAlone()
    {
        using var world = new PhysicsWorld();
        var start = new Vector3(0f, 4f, 0f);
        BodyId ball = MakeBall(world, 1, 0.25f, start, allowSleep: false, gravity: 0f);
        JointDesc desc = DistanceDesc(new Vector3(0f, 6f, 0f), Vector3.Zero, new DistanceRange(1f, 3f, new JointSpring(200f, 5f)));
        desc.BodyA = BodyId.None; desc.BodyB = ball;
        world.Joints.Create(in desc);

        Step(world, 120);
        Vector3 pos = world.Bodies.GetPose(ball).Position;
        Assert.True((pos - start).Length() < 0.001f, $"ball moved to {pos}");
    }

    [Fact]
    public void RopeBetweenTwoDynamicBodiesDragsTheOther()
    {
        using var world = new PhysicsWorld();
        BodyId a = MakeBall(world, 1, 0.25f, new Vector3(0f, 10f, 0f), allowSleep: false, gravity: 0f);
        BodyId b = MakeBall(world, 2, 0.25f, new Vector3(1f, 10f, 0f), allowSleep: false, gravity: 0f);
        JointDesc desc = DistanceDesc(Vector3.Zero, Vector3.Zero, new DistanceRange(0f, 2f, default));
        desc.BodyA = a; desc.BodyB = b;
        world.Joints.Create(in desc);
        world.Bodies.SetVelocity(b, new Vector3(3f, 0f, 0f));

        Step(world, 240);
        float d = DistanceBetween(world, a, Vector3.Zero, b, Vector3.Zero);
        Assert.InRange(d, 1.95f, 2.02f);
        Assert.True(world.Bodies.GetPose(a).Position.X > 0.5f, $"A was not dragged: {world.Bodies.GetPose(a).Position}");
    }

    [Fact]
    public void WorldOnSideBAlsoHoldsTheBall()
    {
        using var world = new PhysicsWorld();
        BodyId ball = MakeBall(world, 1, 0.25f, new Vector3(0f, 6f, 0f), allowSleep: false);
        var anchor = new Vector3(0f, 6f, 0f);
        JointDesc desc = DistanceDesc(Vector3.Zero, anchor, new DistanceRange(0f, 2f, default));
        desc.BodyA = ball; desc.BodyB = BodyId.None;
        world.Joints.Create(in desc);
        Assert.True(world.Joints.Connected(ball, BodyId.None));

        Step(world, 240);
        float d = DistanceBetween(world, ball, Vector3.Zero, BodyId.None, anchor);
        Assert.InRange(d, 1.98f, 2.02f);

        world.Joints.RemoveAll(ball);
        Assert.Equal(0, world.Joints.Count);
        Assert.False(world.Joints.Connected(ball, BodyId.None));
    }

    [Fact]
    public void HangingTwoKilogramsLoadsAbout19Point6Newtons()
    {
        using var world = new PhysicsWorld();
        BodyId ball = MakeBall(world, 1, 0.25f, new Vector3(0f, 6f, 0f), allowSleep: false);
        world.Mass.SetMass(ball, 2f);
        JointDesc desc = DistanceDesc(new Vector3(0f, 6f, 0f), Vector3.Zero, new DistanceRange(0f, 2f, default));
        desc.BodyA = BodyId.None; desc.BodyB = ball;
        JointId joint = world.Joints.Create(in desc);

        Step(world, 180);
        (float force, float torque) = world.Joints.LoadOf(joint, Dt);
        Assert.True(force > 18.64f && force < 20.6f, $"load = {force} N");
        Assert.Equal(0f, torque);
    }

    [Fact]
    public void DriveCallsOnADistanceJointDoNothing()
    {
        using var world = new PhysicsWorld();
        var start = new Vector3(0f, 4f, 0f);
        BodyId ball = MakeBall(world, 1, 0.25f, start, allowSleep: false, gravity: 0f);
        JointDesc desc = DistanceDesc(new Vector3(0f, 6f, 0f), Vector3.Zero, new DistanceRange(1f, 3f, new JointSpring(200f, 5f)));
        desc.BodyA = BodyId.None; desc.BodyB = ball;
        JointId joint = world.Joints.Create(in desc);

        world.Joints.SetDriveTarget(joint, new Vector3(5f, 5f, 5f), Quaternion.CreateFromAxisAngle(Vector3.UnitY, 1f));
        world.Joints.SetDriveVelocity(joint, new Vector3(3f, 0f, 0f), new Vector3(1f, 2f, 3f));
        Step(world, 120);

        Pose pose = world.Bodies.GetPose(ball);
        Assert.True((pose.Position - start).Length() < 0.001f, $"drive calls moved the ball to {pose.Position}");
        Assert.True(Quaternion.Dot(pose.Rotation, Quaternion.Identity) > 0.9999995f, $"drive calls rotated the ball: {pose.Rotation}");
    }

    [Fact]
    public void UpdateSwitchesBetweenSixAxisAndDistance()
    {
        using var world = new PhysicsWorld();
        BodyId ball = MakeBall(world, 1, 0.25f, new Vector3(0f, 4f, 0f), allowSleep: false);
        var anchor = new Vector3(0f, 6f, 0f);
        var frameB = new Vector3(0f, 1f, 0f);

        JointDesc locked = LockedDesc(anchor, frameB);
        locked.BodyA = BodyId.None; locked.BodyB = ball;
        JointId joint = world.Joints.Create(in locked);
        Step(world, 120);
        Assert.True((world.Bodies.GetPose(ball).Position - new Vector3(0f, 5f, 0f)).Length() < 0.002f,
            $"locked ball at {world.Bodies.GetPose(ball).Position}");

        // The rope attaches at the ball centre, 1 m below the locked point, so the
        // switch does not start from coincident points (a 0-length rope has no direction).
        JointDesc rope = DistanceDesc(anchor, Vector3.Zero, new DistanceRange(0f, 2f, default));
        rope.BodyA = BodyId.None; rope.BodyB = ball;
        world.Joints.Update(joint, in rope);
        Assert.Equal(1, world.Joints.Count);
        Step(world, 240);
        float d = DistanceBetween(world, BodyId.None, anchor, ball, Vector3.Zero);
        Assert.InRange(d, 1.98f, 2.02f);

        world.Joints.Update(joint, in locked);
        Assert.Equal(1, world.Joints.Count);
        Step(world, 240);
        Assert.True((world.Bodies.GetPose(ball).Position - new Vector3(0f, 5f, 0f)).Length() < 0.005f,
            $"back on six-axis at {world.Bodies.GetPose(ball).Position}");

        world.Joints.Destroy(joint);
        Assert.Equal(0, world.Joints.Count);
    }

    [Fact]
    public void TwoHundredCreateDestroyRounds()
    {
        using var world = new PhysicsWorld();
        BodyId ball = MakeBall(world, 1, 0.25f, new Vector3(0f, 6f, 0f), allowSleep: false);
        JointDesc desc = DistanceDesc(new Vector3(0f, 6f, 0f), Vector3.Zero, new DistanceRange(0f, 2f, default));
        desc.BodyA = BodyId.None; desc.BodyB = ball;

        for (int round = 0; round < 200; round++)
        {
            JointId joint = world.Joints.Create(in desc);
            Assert.Equal(1, world.Joints.Count);
            Step(world, 1);
            world.Joints.Destroy(joint);
            Assert.Equal(0, world.Joints.Count);
        }
    }

    [Fact]
    public void BodiesCollideFalseLetsThemPassThrough()
    {
        using var world = new PhysicsWorld();
        BodyId a = MakeBall(world, 1, 0.5f, new Vector3(0f, 10f, 0f), allowSleep: false, gravity: 0f);
        BodyId b = MakeBall(world, 2, 0.5f, new Vector3(0.8f, 10f, 0f), allowSleep: false, gravity: 0f);
        JointDesc desc = DistanceDesc(Vector3.Zero, Vector3.Zero, new DistanceRange(0f, 10f, default));
        desc.BodyA = a; desc.BodyB = b; desc.BodiesCollide = false;
        JointId joint = world.Joints.Create(in desc);
        Assert.True(world.Joints.Connected(a, b));

        world.Bodies.SetVelocity(b, new Vector3(-2f, 0f, 0f));
        Step(world, 60);
        Vector3 bp = world.Bodies.GetPose(b).Position;
        Assert.True(bp.X < -0.5f, $"B did not pass through A: {bp}");

        world.Joints.Destroy(joint);
        Assert.False(world.Joints.Connected(a, b));
    }
}
