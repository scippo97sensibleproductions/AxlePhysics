using System;
using System.Numerics;
using Xunit;

namespace AxlePhysics.Tests;

/// <summary>Tests for <see cref="PoseInterpolator"/> interpolation between fixed steps.</summary>
public class PoseInterpolatorTests
{
    static Pose At(float x, float y, float z) => new(new Vector3(x, y, z), Quaternion.Identity);
    static Pose At(float x) => At(x, 0f, 0f);
    static Quaternion RotY(float degrees) =>
        Quaternion.CreateFromAxisAngle(Vector3.UnitY, degrees * MathF.PI / 180f);

    static void AssertPoseNear(Pose expected, Pose actual)
    {
        Assert.True(Vector3.Distance(expected.Position, actual.Position) < 1e-5f,
            $"Position: expected {expected.Position}, got {actual.Position}");
        Assert.True(MathF.Abs(expected.Rotation.X - actual.Rotation.X) < 1e-5f &&
                    MathF.Abs(expected.Rotation.Y - actual.Rotation.Y) < 1e-5f &&
                    MathF.Abs(expected.Rotation.Z - actual.Rotation.Z) < 1e-5f &&
                    MathF.Abs(expected.Rotation.W - actual.Rotation.W) < 1e-5f,
            $"Rotation: expected {expected.Rotation}, got {actual.Rotation}");
    }

    [Fact]
    public void HalfwayPositionAndRotation()
    {
        var interp = new PoseInterpolator();
        var body = new BodyId(1);
        interp.Track(body, At(0f) with { Rotation = Quaternion.Identity });
        var target = new Pose(new Vector3(10f, 0f, 0f), RotY(90f));
        interp.Push(new[] { body }, new[] { target });

        Assert.Equal(1, interp.Evaluate(0.5f));
        AssertPoseNear(new Pose(new Vector3(5f, 0f, 0f), RotY(45f)), interp.Results[0]);
    }

    [Fact]
    public void AlphaZeroOneAndOutsideRange()
    {
        var interp = new PoseInterpolator();
        var body = new BodyId(2);
        var first = new Pose(new Vector3(1f, 2f, 3f), RotY(30f));
        var second = new Pose(new Vector3(11f, 22f, 33f), RotY(80f));
        interp.Track(body, first);
        interp.Push(new[] { body }, new[] { second });

        interp.Evaluate(0f);
        Assert.Equal(first, interp.Results[0]);
        interp.Evaluate(1f);
        Assert.Equal(second, interp.Results[0]);
        interp.Evaluate(-0.5f);
        Assert.Equal(first, interp.Results[0]);
        interp.Evaluate(1.5f);
        Assert.Equal(second, interp.Results[0]);
    }

    [Fact]
    public void OppositeSignQuaternionsTakeShortWay()
    {
        var interp = new PoseInterpolator();
        var body = new BodyId(3);
        interp.Track(body, At(0f));
        Quaternion q90 = RotY(90f);
        var negated = new Quaternion(-q90.X, -q90.Y, -q90.Z, -q90.W);
        interp.Push(new[] { body }, new[] { new Pose(Vector3.Zero, negated) });

        interp.Evaluate(0.5f);
        AssertPoseNear(new Pose(Vector3.Zero, RotY(45f)), interp.Results[0]);
    }

    [Fact]
    public void TeleportShowsNoInBetweenPose()
    {
        var interp = new PoseInterpolator();
        var body = new BodyId(4);
        interp.Track(body, At(0f));
        var jumped = new Pose(new Vector3(100f, 0f, 0f), RotY(90f));
        interp.Teleport(body, jumped);

        interp.Evaluate(0.5f);
        Assert.Equal(jumped, interp.Results[0]);
        // Both ends show the jumped pose: there is no pose in between.
        interp.Evaluate(0f);
        Assert.Equal(jumped, interp.Results[0]);
        interp.Evaluate(1f);
        Assert.Equal(jumped, interp.Results[0]);
    }

    [Fact]
    public void BodyWithoutNewPoseStopsAfterOneStep()
    {
        var interp = new PoseInterpolator();
        var body = new BodyId(5);
        interp.Track(body, At(0f));
        interp.Push(new[] { body }, new[] { At(10f) });
        interp.Evaluate(0.5f);
        Assert.Equal(5f, interp.Results[0].Position.X);

        interp.Push(ReadOnlySpan<BodyId>.Empty, ReadOnlySpan<Pose>.Empty);
        interp.Evaluate(0f);
        Assert.Equal(At(10f), interp.Results[0]);
        interp.Evaluate(0.5f);
        Assert.Equal(At(10f), interp.Results[0]);
        interp.Evaluate(1f);
        Assert.Equal(At(10f), interp.Results[0]);
    }

    [Fact]
    public void UntrackInMiddleKeepsOthersRight()
    {
        var interp = new PoseInterpolator();
        var a = new BodyId(10);
        var b = new BodyId(11);
        var c = new BodyId(12);
        interp.Track(a, At(0f));
        interp.Track(b, At(10f));
        interp.Track(c, At(20f));
        interp.Push(new[] { a, b, c }, new[] { At(2f), At(12f), At(22f) });

        interp.Untrack(b);
        Assert.Equal(2, interp.Count);
        Assert.Equal(a, interp.Bodies[0]);
        Assert.Equal(c, interp.Bodies[1]);

        interp.Evaluate(0.5f);
        Assert.Equal(new Vector3(1f, 0f, 0f), interp.Results[0].Position);
        Assert.Equal(new Vector3(21f, 0f, 0f), interp.Results[1].Position);
        interp.Evaluate(1f);
        Assert.Equal(At(2f), interp.Results[0]);
        Assert.Equal(At(22f), interp.Results[1]);
    }

    [Fact]
    public void ReusedSlot()
    {
        var interp = new PoseInterpolator();
        var oldId = new BodyId(7);
        // Same slot (low bits) as oldId, different sequence number.
        var newId = new BodyId(7u | (3u << 23));
        Assert.Equal(oldId.Index, newId.Index);

        interp.Track(oldId, At(0f));
        interp.Untrack(oldId);
        interp.Track(newId, At(100f));
        // A stale id for the reused slot must not be applied or removed.
        interp.Push(new[] { oldId, newId }, new[] { At(999f), At(110f) });
        interp.Untrack(oldId);

        Assert.Equal(1, interp.Count);
        Assert.Equal(newId, interp.Bodies[0]);
        interp.Evaluate(0.5f);
        Assert.Equal(new Vector3(105f, 0f, 0f), interp.Results[0].Position);
        interp.Evaluate(1f);
        Assert.Equal(At(110f), interp.Results[0]);
    }

    [Fact]
    public void ManyBodiesParallelMatchesSimpleLoop()
    {
        const int n = 5000;
        var interp = new PoseInterpolator();
        var bodies = new BodyId[n];
        var previous = new Pose[n];
        var current = new Pose[n];
        for (int i = 0; i < n; i++)
        {
            bodies[i] = new BodyId((uint)(i + 1));
            previous[i] = new Pose(new Vector3(i, i * 0.5f, -i), RotY(i % 360));
            current[i] = new Pose(new Vector3(i + 10f, i * 0.25f, -i - 5f), RotY((i + 90) % 360));
            interp.Track(bodies[i], previous[i]);
        }
        interp.Push(bodies, current);

        const float alpha = 0.37f;
        Assert.Equal(n, interp.Evaluate(alpha));
        Assert.Equal(n, interp.Count);

        for (int i = 0; i < n; i++)
        {
            Assert.Equal(bodies[i], interp.Bodies[i]);
            Pose prev = previous[i], curr = current[i];
            Quaternion q0 = prev.Rotation, q1 = curr.Rotation;
            float dot = q0.X * q1.X + q0.Y * q1.Y + q0.Z * q1.Z + q0.W * q1.W;
            if (dot < 0f) q1 = new Quaternion(-q1.X, -q1.Y, -q1.Z, -q1.W);
            var q = new Quaternion(
                q0.X + (q1.X - q0.X) * alpha,
                q0.Y + (q1.Y - q0.Y) * alpha,
                q0.Z + (q1.Z - q0.Z) * alpha,
                q0.W + (q1.W - q0.W) * alpha);
            var expected = new Pose(
                prev.Position + (curr.Position - prev.Position) * alpha,
                Quaternion.Normalize(q));
            AssertPoseNear(expected, interp.Results[i]);
        }
    }

    [Fact]
    public void ABodyInAReusedSlotDoesNotPredict()
    {
        var poses = new PoseInterpolator();
        var old = new BodyId(3u);
        poses.Track(old, new Pose(Vector3.Zero, Quaternion.Identity), ahead: true);
        poses.Untrack(old);
        var body = new BodyId(4u);
        poses.Teleport(body, new Pose(Vector3.Zero, Quaternion.Identity));
        poses.Push([body], [new Pose(Vector3.UnitX, Quaternion.Identity)]);
        poses.Evaluate(0.5f);
        Assert.Equal(0.5f, poses.Results[0].Position.X, 3);
    }
}
