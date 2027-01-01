using System;
using System.Collections.Generic;
using System.Numerics;
using Xunit;
namespace AxlePhysics.Tests;

public sealed unsafe class JointListTests
{
    static BodyId MakeBody(PhysicsWorld world, uint collider, Vector3 at)
    {
        BodyDesc d = BodyDesc.Default;
        d.Shape = Evergine.Bindings.JoltPhysics.JoltPhysics.BoxShape_Create(new Vector3(0.1f).ToVec3(), 0.02f);
        d.Kind = BodyKind.Dynamic;
        d.Pose = new Pose(at, Quaternion.Identity);
        d.GravityFactor = 0f;
        d.AllowSleep = false;
        return world.Bodies.Create(in d, IntPtr.Zero, new[] { new ColliderId(collider) });
    }

    static JointDesc Desc(BodyId a, BodyId b, bool collide)
    {
        JointDesc d = default;
        d.BodyA = a; d.BodyB = b;
        d.FrameA = new Pose(Vector3.Zero, Quaternion.Identity);
        d.FrameB = new Pose(Vector3.Zero, Quaternion.Identity);
        JointAxisDesc free = new(JointAxisMode.Free, 0f, 0f, default);
        d.X = free; d.Y = free; d.Z = free; d.TwistX = free; d.SwingY = free; d.SwingZ = free;
        d.BodiesCollide = collide;
        return d;
    }

    [Fact]
    public void RandomJointsMatchReference()
    {
        using var world = new PhysicsWorld();
        const int bodyCount = 300;
        var bodies = new BodyId[bodyCount];
        for (int i = 0; i < bodyCount; i++)
            bodies[i] = MakeBody(world, (uint)(1000 + i), new Vector3(i * 0.01f, 10f, 0f));

        var rnd = new Random(12345);
        var joints = new List<(JointId Id, BodyId A, BodyId B, bool Collide)>();
        int made = 0;

        void Check()
        {
            Assert.Equal(joints.Count, world.Joints.Count);
            foreach ((JointId _, BodyId a, BodyId b, bool collide) in joints)
            {
                if (collide)
                {
                    // A colliding pair may still be linked by another non-colliding joint.
                    bool linked = false;
                    foreach ((JointId _, BodyId x, BodyId y, bool c) in joints)
                    {
                        if (!c && ((x == a && y == b) || (x == b && y == a))) { linked = true; break; }
                    }
                    Assert.Equal(linked, world.Joints.Connected(a, b));
                }
                else
                {
                    Assert.True(world.Joints.Connected(a, b));
                    Assert.True(world.Joints.Connected(b, a));
                }
            }
        }

        for (int step = 0; step < 6000; step++)
        {
            int op = rnd.Next(10);
            if (op < 5 && joints.Count < 1000)
            {
                BodyId a = bodies[rnd.Next(bodyCount)];
                BodyId b = bodies[rnd.Next(bodyCount)];
                if (a == b) continue;
                bool collide = rnd.Next(2) == 0;
                JointDesc desc = Desc(a, b, collide);
                JointId id = world.Joints.Create(in desc);
                joints.Add((id, a, b, collide));
                made++;
            }
            else if (op < 8 && joints.Count > 0)
            {
                int at = rnd.Next(joints.Count);
                (JointId id, BodyId a, BodyId b, bool collide) = joints[at];
                world.Joints.Destroy(id);
                joints.RemoveAt(at);
            }
            else if (op == 8)
            {
                BodyId body = bodies[rnd.Next(bodyCount)];
                world.Joints.RemoveAll(body);
                joints.RemoveAll(j => j.A == body || j.B == body);
            }
            if (step % 37 == 0 || step == 5999) Check();
        }
        Assert.True(made > 0);
        Check();

        BodyId last = bodies[0];
        world.Joints.RemoveAll(last);
        joints.RemoveAll(j => j.A == last || j.B == last);
        Check();
    }

    [Fact]
    public void RemoveAllWithoutJointsDoesNothing()
    {
        using var world = new PhysicsWorld();
        BodyId a = MakeBody(world, 1, Vector3.Zero);
        BodyId b = MakeBody(world, 2, new Vector3(1f, 0f, 0f));
        BodyId c = MakeBody(world, 3, new Vector3(2f, 0f, 0f));
        JointDesc desc = Desc(a, b, false);
        JointId joint = world.Joints.Create(in desc);
        Assert.Equal(1, world.Joints.Count);
        Assert.True(world.Joints.Connected(a, b));

        world.Joints.RemoveAll(c);
        Assert.Equal(1, world.Joints.Count);
        Assert.True(world.Joints.Connected(a, b));

        world.Joints.RemoveAll(BodyId.None);
        Assert.Equal(1, world.Joints.Count);
        Assert.True(world.Joints.Connected(a, b));

        world.Joints.Destroy(joint);
        Assert.Equal(0, world.Joints.Count);
        Assert.False(world.Joints.Connected(a, b));
    }

    [Fact]
    public void JointToWorldIsRemovedWithItsBody()
    {
        using var world = new PhysicsWorld();
        BodyId a = MakeBody(world, 1, Vector3.Zero);
        BodyId b = MakeBody(world, 2, new Vector3(1f, 0f, 0f));
        BodyId c = MakeBody(world, 3, new Vector3(2f, 0f, 0f));

        JointDesc worldA = Desc(BodyId.None, a, false);
        JointId j1 = world.Joints.Create(in worldA);
        JointDesc worldB = Desc(b, BodyId.None, true);
        JointId j2 = world.Joints.Create(in worldB);
        JointDesc ab = Desc(a, b, false);
        JointId j3 = world.Joints.Create(in ab);
        Assert.Equal(3, world.Joints.Count);
        Assert.True(world.Joints.Connected(BodyId.None, a));
        Assert.True(world.Joints.Connected(a, BodyId.None));
        Assert.False(world.Joints.Connected(BodyId.None, b));
        Assert.True(world.Joints.Connected(a, b));

        world.Joints.RemoveAll(a);
        Assert.Equal(1, world.Joints.Count);
        Assert.False(world.Joints.Connected(BodyId.None, a));
        Assert.False(world.Joints.Connected(a, b));
        // The world joint of b is untouched: still counted, still removed with b below.
        Assert.False(world.Joints.Connected(BodyId.None, b));

        world.Joints.RemoveAll(b);
        Assert.Equal(0, world.Joints.Count);

        world.Joints.Destroy(j1);
        world.Joints.Destroy(j2);
        world.Joints.Destroy(j3);
        Assert.Equal(0, world.Joints.Count);
    }

    [Fact]
    public void CreateAndDestroyAllocateNothingAfterWarmUp()
    {
        using var world = new PhysicsWorld();
        const int count = 32;
        var bodies = new BodyId[count];
        for (int i = 0; i < count; i++)
            bodies[i] = MakeBody(world, (uint)(2000 + i), new Vector3(i * 0.1f, 5f, 0f));
        BodyId self = bodies[0];
        var ids = new JointId[64];

        void Cycle()
        {
            for (int round = 0; round < 3; round++)
            {
                for (int i = 0; i < 64; i++)
                {
                    BodyId a = bodies[i % count];
                    BodyId b = bodies[(i + 1) % count];
                    JointDesc desc = Desc(a, b, false);
                    ids[i] = world.Joints.Create(in desc);
                }
                world.Joints.RemoveAll(self);
                for (int i = 63; i >= 0; i--) world.Joints.Destroy(ids[i]);
            }
        }

        Cycle();
        GC.Collect();
        GC.WaitForPendingFinalizers();
        long allocated = Allocations.Steady(Cycle);
        Assert.Equal(0, allocated);
        Assert.Equal(0, world.Joints.Count);
    }
}
