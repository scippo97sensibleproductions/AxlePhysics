using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Contacts recorded from Jolt worker threads: landing, resting, removal, drain, modifiers and a wide parallel drop.</summary>
public sealed class ContactRecorderTests
{
    sealed class SensorModifier : IContactModifier
    {
        public void Modify(in ContactRecord contact, ref ContactTuning tuning) => tuning.Sensor = true;
    }

    sealed class ThrowingModifier : IContactModifier
    {
        public void Modify(in ContactRecord contact, ref ContactTuning tuning) => throw new InvalidOperationException("boom");
    }

    static ContactRecorder NewRecorder(TestWorld world) => new(world.Context);

    [Fact]
    public void BallLandingGivesAddedRecord()
    {
        using var world = new TestWorld(2);
        using var recorder = NewRecorder(world);
        BodyId ground = world.Box(new ColliderId(1), new Vector3(5, 0.5f, 5), new Vector3(0, -0.5f, 0));
        BodyId ball = world.Ball(new ColliderId(2), 0.5f, new Vector3(0, 2, 0));
        var contacts = new List<ContactRecord>();
        var removed = new List<RemovedContact>();

        for (int i = 0; i < 200 && contacts.Count == 0; i++)
        {
            world.Step();
            recorder.Drain(contacts, removed);
        }

        var hit = Assert.Single(contacts, c => c.Added);
        var byBall = hit.BodyA == ball || hit.BodyB == ball;
        Assert.True(byBall);
        Assert.True(hit.BodyA == ground || hit.BodyA == ball);
        Assert.True(hit.BodyB == ground || hit.BodyB == ball);
        var point = hit.P0;
        Assert.True(hit.PointCount > 0);
        Assert.Equal(1f, Math.Abs(point.Normal.Y), 3);
        // Our normal points from B to A. If the ball is A the normal is +Y; if the ball is B it is -Y.
        bool ballIsA = hit.BodyA == ball;
        float expectedNormalY = ballIsA ? 1f : -1f;
        Assert.True(MathF.Sign(point.Normal.Y) == MathF.Sign(expectedNormalY));
        Vector3 ballVelocity = ballIsA ? hit.VelocityA : hit.VelocityB;
        Assert.True(ballVelocity.Y < -0.1f, $"ball velocity before the hit should point down, got {ballVelocity.Y}");
        Assert.Contains(hit.ColliderA, new[] { new ColliderId(1), new ColliderId(2) });
        Assert.Contains(hit.ColliderB, new[] { new ColliderId(1), new ColliderId(2) });
        Assert.NotEqual(default(ColliderId), hit.ColliderA);
        Assert.NotEqual(default(ColliderId), hit.ColliderB);
    }

    [Fact]
    public void RestingBallGivesPersistedRecords()
    {
        using var world = new TestWorld(2);
        using var recorder = NewRecorder(world);
        world.Box(new ColliderId(1), new Vector3(5, 0.5f, 5), new Vector3(0, -0.5f, 0));
        world.Ball(new ColliderId(2), 0.5f, new Vector3(0, 0.51f, 0));
        var contacts = new List<ContactRecord>();
        var removed = new List<RemovedContact>();

        world.Step(30);
        recorder.Drain(contacts, removed);
        Assert.Contains(contacts, c => !c.Added);
    }

    [Fact]
    public void LiftingTheBallGivesOneRemoval()
    {
        using var world = new TestWorld(2);
        using var recorder = new ContactRecorder(world.Context);
        BodyId ground = world.Box(new ColliderId(1), new Vector3(5, 0.5f, 5), new Vector3(0, -0.5f, 0));
        BodyId ball = world.Ball(new ColliderId(2), 0.5f, new Vector3(0, 0.51f, 0));
        var contacts = new List<ContactRecord>();
        var removed = new List<RemovedContact>();

        world.Step(15); // before the ball falls asleep, which also ends a contact in Jolt
        recorder.Drain(contacts, removed);
        Assert.Contains(contacts, c => !c.Added);
        contacts.Clear();
        removed.Clear();

        // Teleport the ball away between steps so the resting contact closes.
        JoltPhysics.BodyInterface_SetPosition(world.Context.Bodies, ball.Value, new Vector3(0, 20, 0).ToRVec3(), Evergine.Bindings.JoltPhysics.Activation.Activate);
        for (int i = 0; i < 10 && removed.Count == 0; i++)
        {
            world.Step();
            recorder.Drain(contacts, removed);
        }

        var hit = Assert.Single(removed);
        Assert.True((hit.BodyA == ball && hit.BodyB == ground) || (hit.BodyA == ground && hit.BodyB == ball),
            $"expected the ball and the ground, got {hit.BodyA} / {hit.BodyB}");

        // No second removal follows for the same closed contact.
        world.Step(5);
        recorder.Drain(contacts, removed);
        Assert.Single(removed);
    }

    [Fact]
    public void DrainTwiceReturnsNothingTheSecondTime()
    {
        using var world = new TestWorld(2);
        using var recorder = new ContactRecorder(world.Context);
        world.Box(new ColliderId(1), new Vector3(5, 0.5f, 5), new Vector3(0, -0.5f, 0));
        world.Ball(new ColliderId(2), 0.5f, new Vector3(0, 0.51f, 0));
        var contacts = new List<ContactRecord>();
        var removed = new List<RemovedContact>();

        world.Step(10);
        recorder.Drain(contacts, removed);
        int firstCount = contacts.Count + removed.Count;
        Assert.True(firstCount > 0);

        var second = new List<ContactRecord>();
        var secondRemoved = new List<RemovedContact>();
        recorder.Drain(second, secondRemoved);
        Assert.Empty(second);
        Assert.Empty(secondRemoved);
    }

    [Fact]
    public void SensorModifierLetsTheBallFallThrough()
    {
        using var world = new TestWorld(2);
        using var recorder = new ContactRecorder(world.Context) { Modifier = new SensorModifier() };
        world.Box(new ColliderId(1), new Vector3(5, 0.5f, 5), new Vector3(0, -0.5f, 0));
        BodyId ball = world.Ball(new ColliderId(2), 0.5f, new Vector3(0, 1.2f, 0));
        var contacts = new List<ContactRecord>();
        var removed = new List<RemovedContact>();

        world.Step(60);
        recorder.Drain(contacts, removed);

        Assert.True(contacts.Any(c => c.Sensor));
        Assert.True(world.PositionOf(ball).Y < -0.5f, $"ball should fall through the floor, y={world.PositionOf(ball).Y}");
    }

    [Fact]
    public void ThrowingModifierDoesNotCrash()
    {
        using var world = new TestWorld(2);
        using var recorder = new ContactRecorder(world.Context) { Modifier = new ThrowingModifier() };
        world.Box(new ColliderId(1), new Vector3(5, 0.5f, 5), new Vector3(0, -0.5f, 0));
        BodyId ball = world.Ball(new ColliderId(2), 0.5f, new Vector3(0, 1.2f, 0));
        var contacts = new List<ContactRecord>();
        var removed = new List<RemovedContact>();

        world.Step(40);
        recorder.Drain(contacts, removed);

        Assert.NotNull(recorder.LastModifierError);
        Assert.True(world.PositionOf(ball).Y < 0.5f, $"ball should rest on the floor, y={world.PositionOf(ball).Y}");
    }

    [Fact]
    public void ManyBallsLosesNoIds()
    {
        using var world = new TestWorld(8);
        using var recorder = new ContactRecorder(world.Context);
        world.Box(new ColliderId(1), new Vector3(40, 0.5f, 40), new Vector3(0, -0.5f, 0));
        var ballIds = new HashSet<BodyId>();
        for (int i = 0; i < 500; i++)
        {
            float x = -11f + (i % 25) * 0.9f;
            float z = -22f + (i / 25) * 2.2f;
            ballIds.Add(world.Ball(new ColliderId(2), 0.4f, new Vector3(x, 1.5f, z)));
        }
        var contacts = new List<ContactRecord>();
        var removed = new List<RemovedContact>();

        world.Step(120);
        recorder.Drain(contacts, removed);

        Assert.NotEmpty(contacts);
        foreach (var c in contacts)
        {
            Assert.True(ballIds.Contains(c.BodyA) || ballIds.Contains(c.BodyB), $"record for unknown ball {c.BodyA} / {c.BodyB}");
            Assert.NotEqual(default(ColliderId), c.ColliderA);
            Assert.NotEqual(default(ColliderId), c.ColliderB);
        }
        var seen = new HashSet<BodyId>();
        foreach (var c in contacts)
        {
            if (ballIds.Contains(c.BodyA)) seen.Add(c.BodyA);
            if (ballIds.Contains(c.BodyB)) seen.Add(c.BodyB);
        }
        Assert.True(seen.Count >= 450, $"expected nearly every ball to be reported, got {seen.Count}");
    }

    [Fact]
    public void WideDropOrderIsStableAcrossRuns()
    {
        var first = CaptureWideDrop();
        var second = CaptureWideDrop();
        Assert.NotEmpty(first);
        Assert.Equal(first.Count, second.Count);
        for (int i = 0; i < first.Count; i++)
        {
            Assert.True(first[i] == second[i],
                $"step {i / 200}: run one has {first[i]}, run two has {second[i]}");
        }
    }

    static List<(BodyId, uint, BodyId, uint)> CaptureWideDrop()
    {
        using var world = new TestWorld(8);
        using var recorder = new ContactRecorder(world.Context);
        world.Box(new ColliderId(1), new Vector3(20, 0.5f, 20), new Vector3(0, -0.5f, 0));
        for (int i = 0; i < 200; i++)
        {
            float x = -4.5f + (i % 20) * 0.475f;
            float z = -4.5f + (i / 20) * 0.95f;
            world.Ball(new ColliderId(2), 0.4f, new Vector3(x, 0.65f + (i % 4) * 0.3f, z));
        }
        var contacts = new List<ContactRecord>();
        var removed = new List<RemovedContact>();
        var keys = new List<(BodyId, uint, BodyId, uint)>();
        for (int step = 0; step < 30; step++)
        {
            world.Step();
            recorder.Drain(contacts, removed);
            foreach (var c in contacts) keys.Add((c.BodyA, c.SubShapeA, c.BodyB, c.SubShapeB));
            foreach (var r in removed) keys.Add((r.BodyA, r.SubShapeA, r.BodyB, r.SubShapeB));
            contacts.Clear();
            removed.Clear();
        }
        return keys;
    }

    [Fact]
    public void DrainAllocatesNothingAfterWarmup()
    {
        using var world = new TestWorld(2);
        using var recorder = new ContactRecorder(world.Context);
        world.Box(new ColliderId(1), new Vector3(20, 0.5f, 20), new Vector3(0, -0.5f, 0));
        for (int i = 0; i < 200; i++)
        {
            float x = -4.5f + (i % 20) * 0.475f;
            float z = -4.5f + (i / 20) * 0.95f;
            world.Ball(new ColliderId(2), 0.4f, new Vector3(x, 0.65f, z));
        }
        var contacts = new List<ContactRecord>(512);
        var removed = new List<RemovedContact>(512);

        world.Step(30);
        for (int warm = 0; warm < 5; warm++)
        {
            world.Step();
            recorder.Drain(contacts, removed);
            contacts.Clear();
            removed.Clear();
        }

        long allocated = Allocations.Steady(() =>
        {
            for (int i = 0; i < 20; i++)
            {
                world.Step();
                recorder.Drain(contacts, removed);
                contacts.Clear();
                removed.Clear();
            }
        });
        Assert.Equal(0, allocated);
    }
}
