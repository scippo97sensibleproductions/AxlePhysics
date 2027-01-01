using System;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

public sealed unsafe class JointStoreTests
{
    const float Dt = 1f / 60f;
    static readonly JointAxisDesc FreeAxis = new(JointAxisMode.Free, 0f, 0f, default);
    static readonly JointAxisDesc LockedAxis = new(JointAxisMode.Locked, 0f, 0f, default);

    static BodyId MakeBody(PhysicsWorld world, uint collider, Vector3 half, Vector3 at, bool allowSleep, float gravity = 1f)
    {
        BodyDesc d = BodyDesc.Default;
        d.Shape = JoltPhysics.BoxShape_Create(half.ToVec3(), 0.02f);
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

    static JointDesc LockedPair(Vector3 frameA, Vector3 frameB)
    {
        JointDesc d = default;
        d.FrameA = new Pose(frameA, Quaternion.Identity);
        d.FrameB = new Pose(frameB, Quaternion.Identity);
        d.X = LockedAxis; d.Y = LockedAxis; d.Z = LockedAxis;
        d.TwistX = LockedAxis; d.SwingY = LockedAxis; d.SwingZ = LockedAxis;
        d.BodiesCollide = false;
        return d;
    }

    static float AngleBetween(Quaternion q, Vector3 axis)
    {
        float s = Vector3.Dot(new Vector3(q.X, q.Y, q.Z), axis);
        return MathF.IEEERemainder(2f * MathF.Atan2(s, q.W), MathF.Tau);
    }

    [Fact]
    public void AllLockedBoxesStayTogether()
    {
        using var world = new PhysicsWorld();
        BodyId a = MakeBody(world, 1, new Vector3(0.5f), new Vector3(0f, 10f, 0f), allowSleep: false);
        BodyId b = MakeBody(world, 2, new Vector3(0.5f), new Vector3(1f, 10f, 0f), allowSleep: false);
        world.Bodies.SetAngularVelocity(b, new Vector3(0.8f, 0.5f, -0.3f));

        JointDesc desc = LockedPair(new Vector3(0.5f, 0f, 0f), new Vector3(-0.5f, 0f, 0f));
        desc.BodyA = a; desc.BodyB = b;
        JointId joint = world.Joints.Create(in desc);
        Assert.True(joint.IsValid);
        Assert.Equal(1, world.Joints.Count);
        Assert.True(world.Joints.Connected(a, b));
        Assert.True(world.Joints.Connected(b, a));

        Pose startA = world.Bodies.GetPose(a);
        Pose startB = world.Bodies.GetPose(b);
        Vector3 offset = startB.Position - startA.Position;
        Step(world, 120);

        Pose poseA = world.Bodies.GetPose(a);
        Pose poseB = world.Bodies.GetPose(b);
        Vector3 rel = Vector3.Transform(poseB.Position - poseA.Position, Quaternion.Inverse(poseA.Rotation));
        Assert.True((rel - offset).Length() < 0.001f, $"relative position drifted from {offset} to {rel}");
        Quaternion relativeRotation = Quaternion.Inverse(poseA.Rotation) * poseB.Rotation;
        Quaternion expectedRotation = Quaternion.Inverse(startA.Rotation) * startB.Rotation;
        float angle = 2f * MathF.Acos(MathF.Min(1f, MathF.Abs(Quaternion.Dot(relativeRotation, expectedRotation))));
        Assert.True(angle < 0.001f, $"relative rotation drifted by {angle} rad");
    }

    [Fact]
    public void LockedToWorldHangsStill()
    {
        using var world = new PhysicsWorld();
        BodyId b = MakeBody(world, 1, new Vector3(0.5f), new Vector3(2f, 5f, 0f), allowSleep: false);
        JointDesc desc = LockedPair(new Vector3(2f, 6f, 0f), new Vector3(0f, 1f, 0f));
        desc.BodyA = BodyId.None; desc.BodyB = b;
        world.Joints.Create(in desc);
        Assert.Equal(1, world.Joints.Count);
        Step(world, 120);
        Pose pose = world.Bodies.GetPose(b);
        Assert.True((pose.Position - new Vector3(2f, 5f, 0f)).Length() < 0.001f, $"hung at {pose.Position}");
        Assert.True(Quaternion.Dot(pose.Rotation, Quaternion.Identity) > 0.9999995f, $"hung rotated {pose.Rotation}");
        Assert.True(world.Joints.Connected(BodyId.None, b));
    }

    [Fact]
    public void WorldToBodyLockedOnBodyAHangsStill()
    {
        using var world = new PhysicsWorld();
        BodyId a = MakeBody(world, 1, new Vector3(0.5f), new Vector3(-2f, 5f, 0f), allowSleep: false);
        JointDesc desc = LockedPair(new Vector3(0f, 1f, 0f), new Vector3(-2f, 6f, 0f));
        desc.BodyA = a; desc.BodyB = BodyId.None;
        world.Joints.Create(in desc);
        Step(world, 120);
        Pose pose = world.Bodies.GetPose(a);
        Assert.True((pose.Position - new Vector3(-2f, 5f, 0f)).Length() < 0.001f, $"hung at {pose.Position}");
        Assert.True(Quaternion.Dot(pose.Rotation, Quaternion.Identity) > 0.9999995f, $"hung rotated {pose.Rotation}");
    }

    [Fact]
    public void LimitedLinearAxisStopsAtMinAndMax()
    {
        using var world = new PhysicsWorld();
        BodyId a = MakeBody(world, 1, new Vector3(0.5f), new Vector3(0f, 10f, 0f), allowSleep: false, gravity: 0f);
        BodyId b = MakeBody(world, 2, new Vector3(0.5f), new Vector3(0f, 10f, 0f), allowSleep: false, gravity: 0f);
        JointDesc desc = LockedPair(Vector3.Zero, Vector3.Zero);
        desc.BodyA = a; desc.BodyB = b;
        desc.BodiesCollide = false;
        desc.X = new JointAxisDesc(JointAxisMode.Limited, -0.2f, 0.4f, default);
        world.Joints.Create(in desc);
        world.Bodies.SetVelocity(b, new Vector3(2f, 0f, 0f));

        Step(world, 20);
        Step(world, 70);
        float plus = world.Bodies.GetPose(b).Position.X - world.Bodies.GetPose(a).Position.X;
        Assert.InRange(plus, 0.38f, 0.42f);
        Assert.InRange(plus, 0.38f, 0.42f);

        world.Bodies.SetVelocity(b, new Vector3(-2f, 0f, 0f));
        world.Bodies.SetPose(b, new Pose(new Vector3(0.4f, 10f, 0f), Quaternion.Identity), wake: false);
        Step(world, 90);
        float minus = world.Bodies.GetPose(b).Position.X - world.Bodies.GetPose(a).Position.X;
        Assert.InRange(minus, -0.22f, -0.18f);
    }

    [Fact]
    public void TwistLimitIsReachedInBothDirectionsWithRightSign()
    {
        using var world = new PhysicsWorld();
        BodyId a = MakeBody(world, 1, new Vector3(0.5f), new Vector3(0f, 10f, 0f), allowSleep: false, gravity: 0f);
        BodyId b = MakeBody(world, 2, new Vector3(0.5f), new Vector3(0f, 10f, 0f), allowSleep: false, gravity: 0f);
        float min = -20f * MathF.PI / 180f;
        float max = 45f * MathF.PI / 180f;
        JointDesc desc = LockedPair(Vector3.Zero, Vector3.Zero);
        desc.BodyA = a; desc.BodyB = b;
        desc.TwistX = new JointAxisDesc(JointAxisMode.Limited, min, max, default);
        world.Joints.Create(in desc);

        world.Bodies.SetAngularVelocity(b, new Vector3(3f, 0f, 0f));
        Step(world, 60);
        Quaternion relPlus = Quaternion.Inverse(world.Bodies.GetPose(a).Rotation) * world.Bodies.GetPose(b).Rotation;
        float plus = AngleBetween(relPlus, Vector3.UnitX);
        Assert.InRange(plus, max - 0.02f, max + 0.02f);

        world.Bodies.SetPose(b, new Pose(world.Bodies.GetPose(b).Position,
            world.Bodies.GetPose(a).Rotation * Quaternion.CreateFromAxisAngle(Vector3.UnitX, max)), wake: false);
        world.Bodies.SetAngularVelocity(b, new Vector3(-3f, 0f, 0f));
        Step(world, 60);
        Quaternion relMinus = Quaternion.Inverse(world.Bodies.GetPose(a).Rotation) * world.Bodies.GetPose(b).Rotation;
        float minus = AngleBetween(relMinus, Vector3.UnitX);
        Assert.InRange(minus, min - 0.02f, min + 0.02f);
    }

    [Fact]
    public void PositionDriveOnRotationReachesTarget()
    {
        using var world = new PhysicsWorld();
        BodyId a = MakeBody(world, 1, new Vector3(0.5f), new Vector3(0f, 10f, 0f), allowSleep: false, gravity: 0f);
        BodyId b = MakeBody(world, 2, new Vector3(0.5f), new Vector3(0f, 10f, 0f), allowSleep: false, gravity: 0f);
        JointDesc desc = LockedPair(Vector3.Zero, Vector3.Zero);
        desc.BodyA = a; desc.BodyB = b;
        desc.X = new JointAxisDesc(JointAxisMode.Free, 0f, 0f,
            new JointDriveDesc(JointMotor.Position, 20000f, 3000f, 1e6f));
        desc.Y = new JointAxisDesc(JointAxisMode.Free, 0f, 0f,
            new JointDriveDesc(JointMotor.Position, 20000f, 3000f, 1e6f));
        desc.Z = new JointAxisDesc(JointAxisMode.Free, 0f, 0f,
            new JointDriveDesc(JointMotor.Position, 20000f, 3000f, 1e6f));
        desc.TwistX = new JointAxisDesc(JointAxisMode.Free, 0f, 0f,
            new JointDriveDesc(JointMotor.Position, 20000f, 3000f, 1e6f));
        desc.SwingY = new JointAxisDesc(JointAxisMode.Free, 0f, 0f,
            new JointDriveDesc(JointMotor.Position, 20000f, 3000f, 1e6f));
        desc.SwingZ = new JointAxisDesc(JointAxisMode.Free, 0f, 0f,
            new JointDriveDesc(JointMotor.Position, 20000f, 3000f, 1e6f));
        JointId joint = world.Joints.Create(in desc);
        Quaternion target = Quaternion.CreateFromAxisAngle(Vector3.UnitY, 30f * MathF.PI / 180f);
        world.Joints.SetDriveTarget(joint, Vector3.Zero, target);
        Step(world, 240);

        Quaternion relative = Quaternion.Inverse(world.Bodies.GetPose(a).Rotation) * world.Bodies.GetPose(b).Rotation;
        float degrees = AngleBetween(relative, Vector3.UnitY) * 180f / MathF.PI;
        Assert.True(MathF.Abs(degrees - 30f) < 1f, $"relative Y rotation = {degrees} degrees");
        Assert.True((world.Bodies.GetPose(b).Position - world.Bodies.GetPose(a).Position).Length() < 0.002f,
            $"position drifted to {world.Bodies.GetPose(b).Position - world.Bodies.GetPose(a).Position}");
    }

    [Fact]
    public void VelocityDriveMovesTheBody()
    {
        using var world = new PhysicsWorld();
        BodyId a = MakeBody(world, 1, new Vector3(0.5f), new Vector3(0f, 10f, 0f), allowSleep: false, gravity: 0f);
        BodyId b = MakeBody(world, 2, new Vector3(0.5f), new Vector3(0f, 10f, 0f), allowSleep: false, gravity: 0f);
        JointDesc desc = LockedPair(Vector3.Zero, Vector3.Zero);
        desc.BodyA = a; desc.BodyB = b;
        desc.X = new JointAxisDesc(JointAxisMode.Limited, -10f, 10f,
            new JointDriveDesc(JointMotor.Velocity, 1000f, 50f, 1e6f));
        desc.Y = LockedAxis; desc.Z = LockedAxis;
        desc.TwistX = LockedAxis; desc.SwingY = LockedAxis; desc.SwingZ = LockedAxis;
        JointId joint = world.Joints.Create(in desc);
        world.Joints.SetDriveVelocity(joint, new Vector3(1f, 0f, 0f), Vector3.Zero);
        Step(world, 60);
        Vector3 rel = world.Bodies.GetPose(b).Position - world.Bodies.GetPose(a).Position;
        Assert.True(rel.X > 0.7f && rel.X < 1.2f, $"velocity drive reached x = {rel.X}");
        Assert.True(MathF.Abs(rel.Y) < 0.01f && MathF.Abs(rel.Z) < 0.01f, $"drifted to {rel}");
    }

    [Fact]
    public void MaxForceTooSmallCannotHoldTheWeight()
    {
        using var world = new PhysicsWorld();
        BodyId b = MakeBody(world, 1, new Vector3(0.5f), new Vector3(0f, 5f, 0f), allowSleep: false);
        world.Mass.SetMass(b, 10f);
        JointDesc desc = LockedPair(new Vector3(0f, 6f, 0f), new Vector3(0f, 1f, 0f));
        desc.BodyA = BodyId.None; desc.BodyB = b;
        desc.X = new JointAxisDesc(JointAxisMode.Free, 0f, 0f,
            new JointDriveDesc(JointMotor.Position, 1000f, 50f, 10f));
        desc.Y = new JointAxisDesc(JointAxisMode.Free, 0f, 0f,
            new JointDriveDesc(JointMotor.Position, 1000f, 50f, 10f));
        desc.Z = new JointAxisDesc(JointAxisMode.Free, 0f, 0f,
            new JointDriveDesc(JointMotor.Position, 1000f, 50f, 10f));
        JointId joint = world.Joints.Create(in desc);
        world.Joints.SetDriveTarget(joint, Vector3.Zero, Quaternion.Identity);
        Step(world, 120);
        float fall = 5f - world.Bodies.GetPose(b).Position.Y;
        Assert.True(fall > 0.5f, $"weak motor held the body, fall = {fall}");
    }

    [Fact]
    public void CentreOfMassAwayFromOriginKeepsJointPosition()
    {
        using var world = new PhysicsWorld();
        // Two boxes in one body: the centre of mass sits 1 m from the origin.
        var sub = stackalloc CompoundShapeSubShape[2];
        sub[0] = new CompoundShapeSubShape
        {
            Position = new Vector3(0f, 0f, 0f).ToVec3(),
            Rotation = Quaternion.Identity.ToQuat(),
            Shape = JoltPhysics.BoxShape_Create(new Vector3(0.5f).ToVec3(), 0.02f),
            UserData = 0,
        };
        sub[1] = new CompoundShapeSubShape
        {
            Position = new Vector3(2f, 0f, 0f).ToVec3(),
            Rotation = Quaternion.Identity.ToQuat(),
            Shape = JoltPhysics.BoxShape_Create(new Vector3(0.5f).ToVec3(), 0.02f),
            UserData = 1,
        };
        IntPtr compound = JoltPhysics.StaticCompoundShape_Create(sub, 2);
        Assert.NotEqual(IntPtr.Zero, compound);
        BodyDesc d = BodyDesc.Default;
        d.Shape = compound;
        d.Kind = BodyKind.Dynamic;
        d.Pose = new Pose(new Vector3(0f, 5f, 0f), Quaternion.Identity);
        d.AllowSleep = false;
        BodyId b = world.Bodies.Create(in d, compound, new[] { new ColliderId(1), new ColliderId(2) });

        JointDesc desc = LockedPair(new Vector3(1f, 6f, 0f), new Vector3(1f, 1f, 0f));
        desc.BodyA = BodyId.None; desc.BodyB = b;
        world.Joints.Create(in desc);
        Step(world, 120);
        Pose pose = world.Bodies.GetPose(b);
        Assert.True((pose.Position - new Vector3(0f, 5f, 0f)).Length() < 0.001f, $"hung at {pose.Position}");
        Assert.True(Quaternion.Dot(pose.Rotation, Quaternion.Identity) > 0.9999995f, $"hung rotated {pose.Rotation}");
    }

    [Fact]
    public void JoinedBodiesCollideOnlyWhenAsked()
    {
        foreach (bool collide in new[] { false, true })
        {
            using var world = new PhysicsWorld();
            BodyId a = MakeBody(world, world.Colliders.Allocate(SurfaceMaterial.Default).Value, new Vector3(0.5f), new Vector3(0f, 10f, 0f), allowSleep: false, gravity: 0f);
            BodyId b = MakeBody(world, world.Colliders.Allocate(SurfaceMaterial.Default).Value, new Vector3(0.5f), new Vector3(0.8f, 10f, 0f), allowSleep: false, gravity: 0f);
            JointDesc desc = LockedPair(Vector3.Zero, Vector3.Zero);
            desc.BodyA = a; desc.BodyB = b; desc.X = FreeAxis; desc.BodiesCollide = collide;
            world.Joints.Create(in desc);
            Step(world, 60);
            float x = world.Bodies.GetPose(b).Position.X - world.Bodies.GetPose(a).Position.X;
            if (collide) Assert.True(x > 0.95f, $"apart only {x}"); else Assert.InRange(x, 0.79f, 0.81f);
        }
    }

    /// <summary>Jolt would reuse the contact of a pair that lies still, without asking again whether it may collide.</summary>
    [Fact]
    public void JoiningBodiesThatAlreadyTouchEndsTheirContactAndUnjoiningBringsItBack()
    {
        using var world = new PhysicsWorld();
        BodyId floor = MakeBody(world, world.Colliders.Allocate(SurfaceMaterial.Default).Value, new Vector3(0.5f), new Vector3(0f, 0f, 0f), allowSleep: false, gravity: 0f);
        world.Bodies.SetKind(floor, BodyKind.Kinematic);
        BodyId box = MakeBody(world, world.Colliders.Allocate(SurfaceMaterial.Default).Value, new Vector3(0.5f), new Vector3(0f, 1f, 0f), allowSleep: false);
        Step(world, 120);
        Assert.InRange(world.Bodies.GetPose(box).Position.Y, 0.97f, 1.01f);

        JointDesc desc = LockedPair(Vector3.Zero, Vector3.Zero);
        desc.BodyA = floor; desc.BodyB = box; desc.BodiesCollide = false;
        desc.X = desc.Y = desc.Z = desc.TwistX = desc.SwingY = desc.SwingZ = FreeAxis;
        JointId joint = world.Joints.Create(in desc);
        Step(world, 10);
        float inside = world.Bodies.GetPose(box).Position.Y;
        Assert.True(inside < 0.95f, $"still held up at {inside}");

        world.Joints.Destroy(joint);
        world.Bodies.SetVelocity(box, Vector3.Zero);
        Step(world, 120);
        Assert.True(world.Bodies.GetPose(box).Position.Y > 0.95f, $"not pushed out again: {world.Bodies.GetPose(box).Position.Y}");
    }

    [Fact]
    public void DestroyingABodyDestroysItsJoints()
    {
        using var world = new PhysicsWorld();
        BodyId a = MakeBody(world, 1, new Vector3(0.5f), new Vector3(0f, 10f, 0f), allowSleep: false, gravity: 0f);
        BodyId b = MakeBody(world, 2, new Vector3(0.5f), new Vector3(3f, 10f, 0f), allowSleep: false, gravity: 0f);
        BodyId c = MakeBody(world, 3, new Vector3(0.5f), new Vector3(0f, 13f, 0f), allowSleep: false, gravity: 0f);
        JointDesc ab = LockedPair(Vector3.Zero, Vector3.Zero);
        ab.BodyA = a; ab.BodyB = b;
        JointDesc ac = LockedPair(Vector3.Zero, Vector3.Zero);
        ac.BodyA = a; ac.BodyB = c;
        JointId j1 = world.Joints.Create(in ab);
        JointId j2 = world.Joints.Create(in ac);
        Assert.Equal(2, world.Joints.Count);

        world.DestroyBody(b);
        Assert.Equal(1, world.Joints.Count);
        Assert.False(world.Joints.Connected(a, b));
        Assert.True(world.Joints.Connected(a, c));

        world.DestroyBody(BodyId.None);
        Assert.Equal(1, world.Joints.Count);

        world.Joints.Destroy(j2);
        Assert.Equal(0, world.Joints.Count);
        Assert.False(world.Joints.Connected(a, c));
        // Stale ids do nothing.
        world.Joints.Destroy(j1);
        world.Joints.Destroy(j2);
        world.Joints.SetDriveTarget(j1, Vector3.One, Quaternion.Identity);
        world.Joints.SetDriveVelocity(j2, Vector3.One, Vector3.One);
        Assert.Equal(0, world.Joints.Count);
        Assert.Equal((0f, 0f), world.Joints.LoadOf(j1, Dt));
    }

    [Fact]
    public void HangingTenKilogramsLoadsAbout98Newtons()
    {
        using var world = new PhysicsWorld();
        BodyId b = MakeBody(world, 1, new Vector3(0.5f), new Vector3(0f, 5f, 0f), allowSleep: false);
        world.Mass.SetMass(b, 10f);
        JointDesc desc = LockedPair(new Vector3(0f, 6f, 0f), new Vector3(0f, 1f, 0f));
        desc.BodyA = BodyId.None; desc.BodyB = b;
        JointId joint = world.Joints.Create(in desc);
        Step(world, 60);
        (float force, float torque) = world.Joints.LoadOf(joint, Dt);
        Assert.True(force > 93.1f && force < 102.9f, $"load = {force} N, torque = {torque}");
        Assert.True(torque < 5f, $"torque = {torque}");
    }

    [Fact]
    public void UpdateKeepsTheIdAndChangesTheLimit()
    {
        using var world = new PhysicsWorld();
        BodyId a = MakeBody(world, 1, new Vector3(0.5f), new Vector3(0f, 10f, 0f), allowSleep: false, gravity: 0f);
        BodyId b = MakeBody(world, 2, new Vector3(0.5f), new Vector3(0f, 10f, 0f), allowSleep: false, gravity: 0f);
        JointDesc desc = LockedPair(Vector3.Zero, Vector3.Zero);
        desc.BodyA = a; desc.BodyB = b;
        desc.X = new JointAxisDesc(JointAxisMode.Limited, -0.1f, 0.1f, default);
        JointId joint = world.Joints.Create(in desc);

        JointDesc other = desc;
        other.BodyB = a;
        Assert.Throws<ArgumentException>(() => world.Joints.Update(joint, in other));

        desc.X = new JointAxisDesc(JointAxisMode.Limited, -0.2f, 0.8f, default);
        world.Joints.Update(joint, in desc);
        Assert.Equal(1, world.Joints.Count);
        world.Bodies.SetVelocity(b, new Vector3(2f, 0f, 0f));
        Step(world, 90);
        float x = world.Bodies.GetPose(b).Position.X - world.Bodies.GetPose(a).Position.X;
        Assert.InRange(x, 0.78f, 0.82f);
    }

    [Fact]
    public void TwoHundredJointsCreatedAndDestroyedFiftyTimes()
    {
        using var world = new PhysicsWorld();
        BodyId a = MakeBody(world, 1, new Vector3(0.5f), new Vector3(0f, 10f, 0f), allowSleep: false, gravity: 0f);
        var bodies = new BodyId[200];
        for (int i = 0; i < bodies.Length; i++)
            bodies[i] = MakeBody(world, (uint)(100 + i), new Vector3(0.5f), new Vector3(3f + i * 0.1f, 10f, 0f), allowSleep: false, gravity: 0f);

        for (int round = 0; round < 50; round++)
        {
            var ids = new JointId[200];
            for (int i = 0; i < bodies.Length; i++)
            {
                JointDesc desc = LockedPair(Vector3.Zero, Vector3.Zero);
                desc.BodyA = a; desc.BodyB = bodies[i];
                ids[i] = world.Joints.Create(in desc);
            }
            Assert.Equal(200, world.Joints.Count);
            Step(world, 2);
            for (int i = bodies.Length - 1; i >= 0; i--) world.Joints.Destroy(ids[i]);
            Assert.Equal(0, world.Joints.Count);
        }
    }

    [Fact]
    public void TwoWorldJointsSurviveStepAndDispose()
    {
        using var world = new PhysicsWorld();
        BodyId b = MakeBody(world, 1, new Vector3(0.5f), new Vector3(0f, 5f, 0f), allowSleep: false);
        JointDesc desc = LockedPair(new Vector3(0f, 6f, 0f), new Vector3(0f, 1f, 0f));
        desc.BodyA = BodyId.None; desc.BodyB = b;
        world.Joints.Create(in desc);
        Step(world, 10);
        world.Dispose();
    }
}
