using System;
using System.Collections.Generic;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Recovery in a compound body must only push out of the collider the filter accepts.</summary>
public sealed unsafe class CharacterCompoundTests : IDisposable
{
    sealed class Filter : ICharacterFilter
    {
        public ColliderId Blocked;
        public bool Hits(ColliderId other) => other.Value != Blocked.Value;
    }

    static CharacterShape Shape(bool recover = true) => new()
    {
        Radius = 0.35f,
        Height = 1.8f,
        Skin = 0.02f,
        StepOffset = 0f,
        SlopeLimitDegrees = 45f,
        MinMoveDistance = 0.001f,
        RecoverOverlap = recover,
    };

    // Two unit boxes at x=-2 and x=+2 in body space, body turned 30 degrees about Y.
    // Returns the body, its two collider ids and the pose the test placed it at.
    static (BodyId Body, ColliderId Left, ColliderId Right, Pose Pose) CompoundBody(TestWorld w)
    {
        IntPtr left = PrimitiveShapes.Box(Vector3.One);
        IntPtr right = PrimitiveShapes.Box(Vector3.One);
        var ids = new[] { new ColliderId(771), new ColliderId(772) };
        var parts = new[]
        {
            new CompoundPart { Shape = left, Position = new Vector3(-2f, 0f, 0f), Rotation = Quaternion.Identity },
            new CompoundPart { Shape = right, Position = new Vector3(2f, 0f, 0f), Rotation = Quaternion.Identity },
        };
        BodyShape built = CompoundBuilder.Build(parts);
        var rotation = Quaternion.CreateFromAxisAngle(Vector3.UnitY, 30f * MathF.PI / 180f);
        var pose = new Pose(new Vector3(0f, 1f, 0f), rotation);

        BodyCreationSettings s = default;
        JoltPhysics.BodyCreationSettings_SetDefault(&s);
        s.Shape = built.Root;
        s.Position = pose.Position.ToRVec3();
        s.Rotation = pose.Rotation.ToQuat();
        s.MotionType = MotionType.Static;
        s.ObjectLayer = LayerMatrix.ObjectLayer(0, false);
        s.AllowDynamicOrKinematic = 1;
        uint raw = JoltPhysics.BodyInterface_CreateBody(w.Context.Bodies, &s);
        JoltPhysics.BodyInterface_AddBody(w.Context.Bodies, raw, Activation.DontActivate);
        var body = new BodyId(raw);
        w.Context.Colliders.Set(body, built.Compound, ids);

        // The body holds its own references now, so ours can go.
        JoltPhysics.Shape_Release(left);
        JoltPhysics.Shape_Release(right);
        JoltPhysics.Shape_Release(built.Root);
        return (body, ids[0], ids[1], pose);
    }

    // A point in body space turned into the world by the pose.
    static Vector3 World(Pose pose, Vector3 local) => pose.Position + Vector3.Transform(local, pose.Rotation);

    public void Dispose() { }

    [Fact]
    public void RecoverIgnoresTheRejectedPartAndPushesOutOfTheAcceptedOne()
    {
        using var w = new TestWorld(0);
        var (body, left, right, pose) = CompoundBody(w);
        w.Step();

        using var mover = new CharacterMover(w.Context);
        var shape = Shape();

        // Only the left box counts; a capsule that overlaps just the ignored right box
        // by 0.2 m must move no more than the tiny step it was asked for (zero motion returns early).
        var ignored = new Filter { Blocked = right };
        Vector3 leftCentre = World(pose, new Vector3(-2f, 0f, 0f));
        Vector3 rightCentre = World(pose, new Vector3(2f, 0f, 0f));
        Vector3 approach = Vector3.Transform(Vector3.UnitX, pose.Rotation);
        // Capsule side sunk 0.2 into the ignored box, and 0.2 into the counted box.
        var atIgnored = rightCentre - approach * (shape.Radius - 0.2f);
        atIgnored.Y = pose.Position.Y;
        Vector3 before = atIgnored;
        mover.Move(ref atIgnored, new Vector3(0f, 0.002f, 0f), shape, ignored);
        Assert.True(Vector3.Distance(atIgnored, before) <= 0.0025f,
            $"moved out of the ignored box: {before} -> {atIgnored}");

        // The same sink into the counted box: recovery must push it back out.
        var filter = new Filter { Blocked = right };
        var atCounted = leftCentre + approach * (shape.Radius - 0.2f);
        atCounted.Y = pose.Position.Y;
        mover.Move(ref atCounted, new Vector3(0f, 0.002f, 0f), shape, filter);
        Assert.True(Vector3.Distance(atCounted, leftCentre) > shape.Radius + 0.2f,
            $"not pushed out of the counted box, at {atCounted}, centre {leftCentre}");

        // Afterwards the capsule no longer overlaps that box.
        Assert.False(OverlapAny(w.Context, left, atCounted), "still overlaps the counted box");
    }

    static bool OverlapAny(WorldContext context, ColliderId id, Vector3 center)
    {
        // The same capsule the mover uses, asked against the world's own overlap query.
        IntPtr capsule = PrimitiveShapes.Capsule(1.8f, 0.35f, 1);
        try
        {
            var results = new ColliderId[4];
            int count = OverlapQueries.Shape(context, capsule, new Pose(center, Quaternion.Identity),
                new QueryFilter { Layers = 0xFFFFFFFFu }, results);
            for (int i = 0; i < count; i++)
                if (results[i].Value == id.Value) return true;
            return false;
        }
        finally
        {
            JoltPhysics.Shape_Release(capsule);
        }
    }

    [Fact]
    public void TryPartMatchesWholeBodyWhenTouchingOnlyThatPart()
    {
        using var w = new TestWorld(0);
        var (body, left, right, pose) = CompoundBody(w);
        w.Step();

        IntPtr ball = PrimitiveShapes.Sphere(0.25f);
        try
        {
            // TryPart for the left collider gives that box and its world pose.
            Assert.True(ShapeTools.TryPart(w.Context, left, body, pose, out IntPtr part, out Pose partPose),
                "TryPart should find the left part");
            Assert.NotEqual(IntPtr.Zero, part);
            Assert.Equal(World(pose, new Vector3(-2f, 0f, 0f)).X, partPose.Position.X, 4);
            Assert.Equal(World(pose, new Vector3(-2f, 0f, 0f)).Y, partPose.Position.Y, 4);
            Assert.Equal(World(pose, new Vector3(-2f, 0f, 0f)).Z, partPose.Position.Z, 4);
            Assert.True(Quaternion.Dot(partPose.Rotation, pose.Rotation) > 0.9999f,
                $"part rotation {partPose.Rotation} vs body {pose.Rotation}");

            // A small sphere sunk 0.1 into the left box: the part and the whole body must agree.
            Vector3 leftCentre = World(pose, new Vector3(-2f, 0f, 0f));
            Vector3 approach = Vector3.Transform(Vector3.UnitX, pose.Rotation);
            Vector3 ballPos = leftCentre + approach * (0.5f + 0.25f - 0.1f);
            ballPos.Y = pose.Position.Y;
            var ballPose = new Pose(ballPos, Quaternion.Identity);

            bool partHit = ShapePairs.ComputePenetration(ball, ballPose, part, partPose, out Vector3 partDir, out float partDist);
            IntPtr whole = JoltPhysics.BodyInterface_GetShape(w.Context.HitBodies, body.Value);
            bool wholeHit = ShapePairs.ComputePenetration(ball, ballPose, whole, pose, out Vector3 wholeDir, out float wholeDist);
            Assert.True(partHit && wholeHit, $"part {partHit} whole {wholeHit}");
            Assert.InRange(partDist, 0.09f, 0.11f);
            Assert.InRange(wholeDist, 0.09f, 0.11f);
            Assert.True(Vector3.Distance(partDir, wholeDir) <= 1e-3f,
                $"dirs part {partDir} whole {wholeDir}");
            Assert.True(MathF.Abs(partDist - wholeDist) <= 1e-3f,
                $"dists part {partDist} whole {wholeDist}");

            // The same sphere near the right box sees nothing of the left part.
            Vector3 rightCentre = World(pose, new Vector3(2f, 0f, 0f));
            Vector3 farBall = rightCentre + approach * (0.5f + 0.25f - 0.1f);
            farBall.Y = pose.Position.Y;
            Assert.False(ShapePairs.ComputePenetration(ball, new Pose(farBall, Quaternion.Identity), part, partPose, out _, out _),
                "left part must not reach the right box");
            Assert.True(ShapePairs.ComputePenetration(ball, new Pose(farBall, Quaternion.Identity), whole, pose, out _, out _),
                "whole body does reach the right box");
        }
        finally
        {
            JoltPhysics.Shape_Release(ball);
        }
    }
}
