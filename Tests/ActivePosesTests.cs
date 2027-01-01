using System;
using System.Collections.Generic;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
using Xunit;

namespace AxlePhysics.Tests;

/// <summary>Tests for <see cref="ActivePoses"/> snapshots of awake bodies after a step.</summary>
public sealed unsafe class ActivePosesTests
{
    static int IndexOf(ReadOnlySpan<BodyId> bodies, BodyId body)
    {
        for (int i = 0; i < bodies.Length; i++)
            if (bodies[i] == body) return i;
        return -1;
    }

    static bool Contains(ReadOnlySpan<BodyId> bodies, BodyId body) => IndexOf(bodies, body) >= 0;

    [Fact]
    public void FallingBallPoseEqualsTestWorldPosition()
    {
        using var w = new TestWorld();
        BodyId ball = w.Ball(new(1), 0.5f, new(0, 5, 0));
        var poses = new ActivePoses(w.Context);
        w.Step(3);

        int n = poses.Read();
        Assert.True(n > 0);
        int i = IndexOf(poses.Bodies, ball);
        Assert.True(i >= 0, "falling ball should be awake");
        Vector3 expected = w.PositionOf(ball);
        Vector3 actual = poses.Poses[i].Position;
        Assert.True(Vector3.Distance(expected, actual) < 1e-5f,
            $"expected {expected}, got {actual}");
        Assert.True(poses.Velocities[i].Y < 0f, "ball should be falling");
    }

    [Fact]
    public void StaticBoxesAreNotListed()
    {
        using var w = new TestWorld();
        BodyId ground = w.Box(new(1), new(10, 1, 10), default);
        BodyId ball = w.Ball(new(2), 0.5f, new(0, 5, 0));
        var poses = new ActivePoses(w.Context);
        w.Step(2);
        poses.Read();

        Assert.False(Contains(poses.Bodies, ground));
        Assert.True(Contains(poses.Bodies, ball));
    }

    [Fact]
    public void RestingBallAppearsInFellAsleepExactlyOnce()
    {
        using var w = new TestWorld();
        w.Box(new(1), new(5, 1, 5), default);
        BodyId ball = w.Ball(new(2), 0.5f, new(0, 4, 0));
        var poses = new ActivePoses(w.Context);

        // Step and read until the ball sleeps, then keep reading: it must be
        // reported in FellAsleep on exactly one Read.
        int reports = 0;
        bool awake = true;
        for (int step = 0; step < 600 && reports == 0; step++)
        {
            w.Step(1);
            poses.Read();
            awake = Contains(poses.Bodies, ball);
            foreach (BodyId fell in poses.FellAsleep)
                if (fell == ball) reports++;
        }
        Assert.False(awake, "ball should come to rest and sleep");
        Assert.Equal(1, reports);

        for (int step = 0; step < 20; step++)
        {
            w.Step(1);
            poses.Read();
            Assert.False(Contains(poses.FellAsleep, ball));
        }
    }

    [Fact]
    public void TwoThousandBallsParallelMatchesOneByOne()
    {
        using var w = new TestWorld();
        const int count = 2000;
        var bodies = new BodyId[count];
        for (int i = 0; i < count; i++)
        {
            float x = (i % 50) * 3f;
            float z = (i / 50) * 3f;
            bodies[i] = w.Ball(new((uint)(i + 1)), 0.5f, new(x, 10f, z));
        }
        var poses = new ActivePoses(w.Context);
        w.Step(1);
        int n = poses.Read();
        Assert.Equal(count, n);
        Assert.Equal(count, poses.Bodies.Length);

        IntPtr iface = JoltPhysics.PhysicsSystem_GetBodyInterfaceNoLock(w.Context.System);
        for (int i = 0; i < count; i++)
        {
            BodyId body = poses.Bodies[i];
            Vector3 expectedPos = w.PositionOf(body);
            Assert.True(Vector3.Distance(expectedPos, poses.Poses[i].Position) < 1e-5f,
                $"body {body} pose mismatch at index {i}");
            RVec3 pos; Quat rot; Vec3 lin; Vec3 ang;
            JoltPhysics.BodyInterface_GetPositionAndRotation(iface, body.Value, &pos, &rot);
            Assert.True(Vector3.Distance(pos.ToNumerics(), poses.Poses[i].Position) < 1e-5f);
            JoltPhysics.BodyInterface_GetLinearAndAngularVelocity(iface, body.Value, &lin, &ang);
            Assert.True(Vector3.Distance(lin.ToNumerics(), poses.Velocities[i]) < 1e-5f,
                $"body {body} velocity mismatch at index {i}");
            Assert.True(Vector3.Distance(ang.ToNumerics(), poses.AngularVelocities[i]) < 1e-5f,
                $"body {body} angular velocity mismatch at index {i}");
        }

        // Every created ball is present exactly once.
        var seen = new HashSet<BodyId>();
        foreach (BodyId b in poses.Bodies) Assert.True(seen.Add(b));
        foreach (BodyId b in bodies) Assert.Contains(b, seen);
    }

    [Fact]
    public void DestroyedBodyIsNotReported()
    {
        using var w = new TestWorld();
        // Created raw, not via TestWorld: TestWorld.Dispose destroys every
        // body it created, which would double-destroy this one.
        BodyCreationSettings s = default;
        JoltPhysics.BodyCreationSettings_SetDefault(&s);
        s.Shape = JoltPhysics.SphereShape_Create(0.5f);
        s.Position = new Vector3(0, 5, 0).ToRVec3();
        s.MotionType = MotionType.Dynamic;
        s.AllowDynamicOrKinematic = 1;
        uint raw = JoltPhysics.BodyInterface_CreateBody(w.Context.Bodies, &s);
        JoltPhysics.BodyInterface_AddBody(w.Context.Bodies, raw, Activation.Activate);
        var ball = new BodyId(raw);

        var poses = new ActivePoses(w.Context);
        w.Step(2);
        poses.Read();
        Assert.True(Contains(poses.Bodies, ball));

        JoltPhysics.BodyInterface_RemoveBody(w.Context.Bodies, ball.Value);
        JoltPhysics.BodyInterface_DestroyBody(w.Context.Bodies, ball.Value);

        w.Step(1);
        poses.Read();
        Assert.False(Contains(poses.Bodies, ball));
        Assert.False(Contains(poses.FellAsleep, ball));
    }

    [Fact]
    public void ThreeThousandBodiesHalfFallAsleepEachReportedOnce()
    {
        using var w = new TestWorld();
        const int count = 3000;
        var bodies = new BodyId[count];
        for (int i = 0; i < count; i++)
        {
            float x = (i % 100) * 3f;
            float z = (i / 100) * 3f;
            bodies[i] = w.Ball(new((uint)(i + 1)), 0.5f, new(x, 10f, z));
        }
        var poses = new ActivePoses(w.Context);
        w.Step(1);
        Assert.Equal(count, poses.Read());

        var expected = new HashSet<BodyId>();
        for (int i = 0; i < count / 2; i++)
        {
            JoltPhysics.BodyInterface_DeactivateBody(w.Context.Bodies, bodies[i].Value);
            expected.Add(bodies[i]);
        }

        var reported = new List<BodyId>();
        for (int step = 0; step < 5; step++)
        {
            w.Step(1);
            poses.Read();
            foreach (BodyId fell in poses.FellAsleep) reported.Add(fell);
        }
        Assert.Equal(expected, new HashSet<BodyId>(reported));
        Assert.Equal(count / 2, reported.Count);
    }

    [Fact]
    public void DestroyedBodyWithReusedSlotIsNotReportedAsAsleep()
    {
        using var w = new TestWorld();
        BodyCreationSettings s = default;
        JoltPhysics.BodyCreationSettings_SetDefault(&s);
        s.Shape = JoltPhysics.SphereShape_Create(0.5f);
        s.Position = new Vector3(0, 5, 0).ToRVec3();
        s.MotionType = MotionType.Dynamic;
        s.AllowDynamicOrKinematic = 1;
        uint raw = JoltPhysics.BodyInterface_CreateBody(w.Context.Bodies, &s);
        JoltPhysics.BodyInterface_AddBody(w.Context.Bodies, raw, Activation.Activate);
        var oldBody = new BodyId(raw);

        var poses = new ActivePoses(w.Context);
        w.Step(1);
        poses.Read();
        Assert.True(Contains(poses.Bodies, oldBody));

        JoltPhysics.BodyInterface_RemoveBody(w.Context.Bodies, oldBody.Value);
        JoltPhysics.BodyInterface_DestroyBody(w.Context.Bodies, oldBody.Value);
        uint reusedRaw = JoltPhysics.BodyInterface_CreateBody(w.Context.Bodies, &s);
        JoltPhysics.BodyInterface_AddBody(w.Context.Bodies, reusedRaw, Activation.Activate);
        var newBody = new BodyId(reusedRaw);
        Assert.Equal(oldBody.Index, newBody.Index);
        Assert.NotEqual(oldBody.Value, newBody.Value);
        Assert.False(JoltPhysics.BodyInterface_IsAdded(w.Context.Bodies, oldBody.Value));

        w.Step(1);
        poses.Read();
        Assert.False(Contains(poses.FellAsleep, oldBody));
        Assert.True(Contains(poses.Bodies, newBody));

        JoltPhysics.BodyInterface_RemoveBody(w.Context.Bodies, newBody.Value);
        JoltPhysics.BodyInterface_DestroyBody(w.Context.Bodies, newBody.Value);
    }

    [Fact]
    public void BodyThatWakesAndSleepsAgainIsReportedAgain()
    {
        using var w = new TestWorld();
        BodyId ball = w.Ball(new(1), 0.5f, new(0, 5, 0));
        var poses = new ActivePoses(w.Context);
        w.Step(1);
        poses.Read();
        Assert.True(Contains(poses.Bodies, ball));

        JoltPhysics.BodyInterface_DeactivateBody(w.Context.Bodies, ball.Value);
        w.Step(1);
        poses.Read();
        Assert.True(Contains(poses.FellAsleep, ball));

        JoltPhysics.BodyInterface_ActivateBody(w.Context.Bodies, ball.Value);
        w.Step(1);
        poses.Read();
        Assert.True(Contains(poses.Bodies, ball));
        Assert.False(Contains(poses.FellAsleep, ball));

        JoltPhysics.BodyInterface_DeactivateBody(w.Context.Bodies, ball.Value);
        w.Step(1);
        poses.Read();
        Assert.True(Contains(poses.FellAsleep, ball));
    }

    [Fact]
    public void NoAllocationFor100BodiesAfterWarmUp()
    {
        using var w = new TestWorld();
        const int count = 100;
        for (int i = 0; i < count; i++)
        {
            float x = (i % 10) * 3f;
            float z = (i / 10) * 3f;
            w.Ball(new((uint)(i + 1)), 0.5f, new(x, 10f, z));
        }
        var poses = new ActivePoses(w.Context);
        w.Step(1);
        poses.Read();
        Assert.Equal(count, poses.Bodies.Length);

        // Warm-up done: step and read once more so any lazy growth is behind us.
        w.Step(1);
        poses.Read();

        int n = 0;
        long allocated = Allocations.Steady(() =>
        {
            w.Step(1);
            n = poses.Read();
        });
        Assert.Equal(count, n);
        Assert.Equal(0, allocated);
    }
}
