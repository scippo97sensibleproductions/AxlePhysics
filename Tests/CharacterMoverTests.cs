using System;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>CharacterMover: collide, slide, step and slope behaviour of a capsule character.</summary>
public sealed unsafe class CharacterMoverTests : IDisposable
{
    sealed class Filter : ICharacterFilter
    {
        public uint Blocked;
        public ColliderId Own;
        public bool Hits(ColliderId other) => other.Value != Own.Value && other.Value != Blocked;
    }

    static CharacterShape Shape(float step = 0f, float slope = 45f, bool recover = false, float skin = 0.02f) =>
        new()
        {
            Radius = 0.35f,
            Height = 1.8f,
            Skin = skin,
            StepOffset = step,
            SlopeLimitDegrees = slope,
            MinMoveDistance = 0.001f,
            RecoverOverlap = recover,
        };

    static void AssertNear(Vector3 expected, Vector3 actual, float tol, string what = "")
    {
        Assert.True(MathF.Abs(expected.X - actual.X) <= tol && MathF.Abs(expected.Y - actual.Y) <= tol && MathF.Abs(expected.Z - actual.Z) <= tol,
            $"{what} expected {expected}, got {actual}");
    }

    static bool HasHit(CharacterMover mover, uint collider)
    {
        foreach (CharacterHit h in mover.Hits)
            if (h.Collider.Value == collider) return true;
        return false;
    }

    // Creates a body with a rotated box shape at pose; TestWorld only makes axis-aligned boxes.
    static BodyId RotatedBox(TestWorld w, ColliderId id, Vector3 half, Pose pose, BodyKind kind = BodyKind.Static)
    {
        IntPtr shape = JoltPhysics.BoxShape_Create(half.ToVec3(), 0.02f);
        BodyCreationSettings s = default;
        JoltPhysics.BodyCreationSettings_SetDefault(&s);
        s.Shape = shape;
        s.Position = pose.Position.ToRVec3();
        s.Rotation = pose.Rotation.ToQuat();
        s.MotionType = kind switch { BodyKind.Static => MotionType.Static, BodyKind.Kinematic => MotionType.Kinematic, _ => MotionType.Dynamic };
        s.ObjectLayer = LayerMatrix.ObjectLayer(0, kind != BodyKind.Static);
        s.AllowDynamicOrKinematic = 1;
        uint b = JoltPhysics.BodyInterface_CreateBody(w.Context.Bodies, &s);
        JoltPhysics.BodyInterface_AddBody(w.Context.Bodies, b, Activation.DontActivate);
        var body = new BodyId(b);
        w.Context.Colliders.Set(body, IntPtr.Zero, new[] { id });
        return body;
    }

    static IntPtr StairMesh()
    {
        // 10 steps rising towards +X: tread 0.3 deep, riser 0.18 high, width 4 in Z.
        // Front faces up (+Y) and +X; only the walking surfaces matter.
        var verts = new System.Collections.Generic.List<Vector3>();
        var tris = new System.Collections.Generic.List<int>();
        void Quad(Vector3 a, Vector3 b, Vector3 c, Vector3 d)
        {
            int i = verts.Count;
            verts.Add(a); verts.Add(b); verts.Add(c); verts.Add(d);
            tris.Add(i); tris.Add(i + 1); tris.Add(i + 2);
            tris.Add(i); tris.Add(i + 2); tris.Add(i + 3);
        }
        for (int k = 0; k < 10; k++)
        {
            float x0 = k * 0.3f, x1 = x0 + 0.3f;
            float yTop = (k + 1) * 0.18f, yPrev = k * 0.18f;
            // Tread (front up, CCW seen from above, as in SweepQueriesTests' mesh).
            Quad(new(x0, yTop, -2f), new(x0, yTop, 2f), new(x1, yTop, 2f), new(x1, yTop, -2f));
            // Riser (front -X, facing the climber).
            if (k > 0)
                Quad(new(x0, yPrev, 2f), new(x0, yTop, 2f), new(x0, yTop, -2f), new(x0, yPrev, -2f));
        }
        float topX = 3f, topY = 10 * 0.18f;
        Quad(new(topX, topY, -2f), new(topX, topY, 2f), new(topX + 2f, topY, 2f), new(topX + 2f, topY, -2f));
        return MeshShapes.Mesh(verts.ToArray(), tris.ToArray(), Vector3.One);
    }

    [Fact]
    public void WalksFreelyExactlyMotion()
    {
        using var w = new TestWorld();
        w.Step();
        using var mover = new CharacterMover(w.Context);
        var filter = new Filter();
        var center = new Vector3(0f, 2f, 0f);
        var motion = new Vector3(0.3f, -0.1f, 0.2f);
        CharacterSides sides = mover.Move(ref center, motion, Shape(), filter);
        Assert.Equal(CharacterSides.None, sides);
        AssertNear(new Vector3(0.3f, 1.9f, 0.2f), center, 1e-4f);
        Assert.False(mover.Grounded);
        Assert.True(mover.Hits.Length == 0);
    }

    [Fact]
    public void FallsOntoFloorAndRestsSkinAbove()
    {
        using var w = new TestWorld();
        // Floor top at y=1 (half 1 centred at 0).
        w.Box(new(1), new(5f, 1f, 5f), Vector3.Zero);
        w.Step();
        using var mover = new CharacterMover(w.Context);
        var filter = new Filter();
        var center = new Vector3(0f, 4f, 0f);
        var shape = Shape();
        // Fall just past the floor.
        CharacterSides sides = mover.Move(ref center, new Vector3(0f, -3.2f, 0f), shape, filter);
        Assert.True((sides & CharacterSides.Below) != 0, $"sides {sides}");
        Assert.True(mover.Grounded);
        // Capsule bottom is centre - 0.9; it should rest Skin above the floor top (y=1).
        float bottom = center.Y - 0.9f;
        Assert.InRange(bottom, 1f + shape.Skin - 0.001f, 1f + shape.Skin + 0.001f);
        Assert.True(HasHit(mover, 1u));
        AssertNear(Vector3.UnitY, mover.GroundNormal, 0.01f);
    }

    [Fact]
    public void RestingSmallDownwardMovesStaySameHeight()
    {
        using var w = new TestWorld();
        w.Box(new(1), new(5f, 1f, 5f), Vector3.Zero);
        w.Step();
        using var mover = new CharacterMover(w.Context);
        var filter = new Filter();
        var shape = Shape();
        var center = new Vector3(0f, 1f + shape.Skin + 0.9f, 0f);
        // Settle first.
        mover.Move(ref center, new Vector3(0f, -0.01f, 0f), shape, filter);
        Assert.True(mover.Grounded);
        float y0 = center.Y;
        for (int i = 0; i < 200; i++)
        {
            mover.Move(ref center, new Vector3(0f, -0.002f, 0f), shape, filter);
            Assert.True(mover.Grounded, $"move {i}");
        }
        Assert.True(MathF.Abs(center.Y - y0) <= 0.0001f, $"drifted {center.Y - y0}");
    }

    [Fact]
    public void StopsAtWallSkinAwayAndReturnsSides()
    {
        using var w = new TestWorld();
        // Wall face at x=1.
        w.Box(new(2), new(1f, 3f, 3f), new(2f, 2f, 0f));
        w.Step();
        using var mover = new CharacterMover(w.Context);
        var filter = new Filter();
        var shape = Shape();
        var center = new Vector3(0f, 2f, 0f);
        CharacterSides sides = mover.Move(ref center, new Vector3(2f, 0f, 0f), shape, filter);
        Assert.True((sides & CharacterSides.Sides) != 0, $"sides {sides}");
        float gap = 1f - (center.X + shape.Radius);
        Assert.InRange(gap, shape.Skin - 0.001f, shape.Skin + 0.001f);
        Assert.True(HasHit(mover, 2u));
    }

    [Fact]
    public void SlidesAlongWallAt45Degrees()
    {
        using var w = new TestWorld();
        w.Box(new(1), new(10f, 0.5f, 10f), new(0f, -0.5f, 0f)); // floor top y=0
        w.Box(new(2), new(1f, 3f, 6f), new(2f, 2f, 0f));       // wall face x=1
        w.Step();
        using var mover = new CharacterMover(w.Context);
        var filter = new Filter { Own = new(99) };
        var shape = Shape();
        // Stand on the floor, touching distance from the wall to start: centre x = 1 - radius - skin.
        var center = new Vector3(1f - shape.Radius - shape.Skin, 0.9f + shape.Skin, 0f);
        mover.Move(ref center, new Vector3(0f, -0.01f, 0f), shape, filter);
        Assert.True(mover.Grounded);

        Vector3 start = center;
        // 45 degrees into the wall: +X and +Z equally. Slide keeps the +Z part.
        var motion = new Vector3(0.2f, -0.01f, 0.2f);
        mover.Move(ref center, motion, shape, filter);
        Assert.True(MathF.Abs(center.X - start.X) <= 0.002f, $"x moved {center.X - start.X}");
        Assert.True(MathF.Abs(center.Z - start.Z - 0.2f) <= 0.002f, $"z moved {center.Z - start.Z}");
    }

    [Fact]
    public void StopsInCornerWithoutTrembling()
    {
        using var w = new TestWorld();
        w.Box(new(1), new(10f, 0.5f, 10f), new(0f, -0.5f, 0f)); // floor top y=0
        w.Box(new(2), new(1f, 3f, 6f), new(2f, 2f, 0f));       // wall face x=1
        w.Box(new(3), new(6f, 3f, 1f), new(0f, 2f, 2f));       // wall face z=1
        w.Step();
        using var mover = new CharacterMover(w.Context);
        var filter = new Filter();
        var shape = Shape();
        var center = new Vector3(0f, 0.9f + shape.Skin, 0f);
        mover.Move(ref center, new Vector3(0f, -0.01f, 0f), shape, filter);

        var motion = new Vector3(0.15f, -0.01f, 0.15f);
        for (int i = 0; i < 40; i++)
            mover.Move(ref center, motion, shape, filter);
        Vector3 settled = center;
        for (int i = 0; i < 200; i++)
            mover.Move(ref center, motion, shape, filter);
        Assert.True(Vector3.Distance(center, settled) < 0.001f, $"moved {Vector3.Distance(center, settled)}");
        Assert.True(mover.Grounded);
    }

    [Fact]
    public void ClimbsStepWithinOffsetNotBeyond()
    {
        static (Vector3 end, bool grounded, CharacterSides sides) TryClimb(float ledgeTop)
        {
            using var w = new TestWorld();
            w.Box(new(1), new(6f, 0.5f, 6f), new(0f, -0.5f, 0f)); // floor top y=0
            // Ledge: box whose top is ledgeTop, face at x=0.5.
            float halfY = ledgeTop * 0.5f;
            w.Box(new(2), new(1.5f, halfY, 3f), new(2f, halfY, 0f));
            w.Step();
            using var mover = new CharacterMover(w.Context);
            var filter = new Filter();
            var shape = Shape(step: 0.3f);
            var center = new Vector3(-0.6f, 0.9f + shape.Skin, 0f);
            mover.Move(ref center, new Vector3(0f, -0.01f, 0f), shape, filter);
            CharacterSides sides = CharacterSides.None;
            for (int i = 0; i < 30; i++)
            {
                sides = mover.Move(ref center, new Vector3(0.12f, -0.01f, 0f), shape, filter);
                if (center.X > 1.2f) break;
            }
            return (center, mover.Grounded, sides);
        }

        var (okEnd, okGrounded, _) = TryClimb(0.25f);
        Assert.True(okEnd.X > 1.2f, $"climbed end {okEnd}");
        // Bottom of capsule rests on the ledge top (0.25) plus skin.
        Assert.InRange(okEnd.Y - 0.9f, 0.25f + 0.02f - 0.002f, 0.25f + 0.02f + 0.002f);
        Assert.True(okGrounded);

        var (noEnd, _, _) = TryClimb(0.35f);
        Assert.True(noEnd.X < 1.0f, $"should stay before the tall ledge, got {noEnd}");
    }

    [Fact]
    public void ClimbsStairOfTenSteps()
    {
        using var w = new TestWorld();
        IntPtr mesh = StairMesh();
        w.Add(new(5), mesh, Vector3.Zero, BodyKind.Static);
        JoltPhysics.Shape_Release(mesh); // body holds its own reference; TestWorld.Add does not release ours
        w.Step();
        using var mover = new CharacterMover(w.Context);
        var filter = new Filter();
        var shape = Shape(step: 0.25f);
        // A floor under the stair base so the approach is real ground, then climb from x=-0.8.
        w.Box(new(6), new(3f, 0.5f, 3f), new(-1.5f, -0.5f, 0f));
        w.Step();
        var center = new Vector3(-0.8f, 0.9f + shape.Skin, 0f);
        mover.Move(ref center, new Vector3(0f, -0.01f, 0f), shape, filter);
        Assert.True(mover.Grounded, $"start {center}");
        for (int i = 0; i < 120; i++)
        {
            mover.Move(ref center, new Vector3(0.1f, -0.01f, 0f), shape, filter);
            if (center.X > 3.4f) break;
        }
        Assert.True(center.X > 3.4f, $"reached {center}");
        // Top tread y = 1.8.
        Assert.InRange(center.Y - 0.9f, 1.8f + shape.Skin - 0.01f, 1.8f + shape.Skin + 0.01f);
        Assert.True(mover.Grounded);
    }

    static void RampRounds(float degrees, float limit, bool shouldClimb, float step = 0f)
    {
        using var w = new TestWorld();
        w.Box(new(1), new(6f, 0.5f, 6f), new(-6f, -0.5f, 0f)); // floor top y=0 for x in [-12,0]
        float rad = degrees * MathF.PI / 180f;
        // Ramp rising towards +X: a long box rotated about Z by +degrees (its +X end lifts).
        // Its top face passes through (0,0) rising to the right; centre below its midpoint.
        float length = 8f, thicknessHalf = 0.25f;
        var rot = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, rad);
        Vector3 midTop = new(2f, MathF.Tan(rad) * 2f, 0f);
        Vector3 up = Vector3.Transform(Vector3.UnitY, rot);
        Vector3 centre = midTop - up * thicknessHalf;
        RotatedBox(w, new(2), new(length * 0.5f, thicknessHalf, 3f), new Pose(centre, rot));
        w.Step();

        using var mover = new CharacterMover(w.Context);
        var filter = new Filter();
        var shape = Shape(step, limit);
        var center = new Vector3(-1.5f, 0.9f + shape.Skin, 0f);
        mover.Move(ref center, new Vector3(0f, -0.01f, 0f), shape, filter);
        Assert.True(mover.Grounded, $"ramp {degrees}: start grounded, at {center}");
        float yStartGround = 0f;
        for (int i = 0; i < 80; i++)
        {
            mover.Move(ref center, new Vector3(0.12f, -0.01f, 0f), shape, filter);
            if (center.X > 2f) break;
        }
        if (shouldClimb)
        {
            Assert.True(center.X > 1.5f, $"ramp {degrees}: reached {center}");
            Assert.True(center.Y - 0.9f > yStartGround + 0.3f, $"ramp {degrees}: rose to {center}");
            Assert.True(mover.Grounded);
        }
        else
        {
            Assert.True(center.Y - 0.9f < 0.35f, $"ramp {degrees}: should not climb, at {center}");
            Assert.True(center.X < 1.2f, $"ramp {degrees}: should stay at foot, at {center}");
        }
    }

    [Fact]
    public void WalksUp40WithLimit45Not50() => RampRounds(40f, 45f, shouldClimb: true);

    [Fact]
    public void CannotWalkUp50WithLimit45() => RampRounds(50f, 45f, shouldClimb: false);

    [Fact]
    public void SteppingDoesNotHelpUpATooSteepSlope() => RampRounds(50f, 45f, shouldClimb: false, step: 0.3f);

    [Fact]
    public void SteppingDoesNotHinderOnAWalkableSlope() => RampRounds(40f, 45f, shouldClimb: true, step: 0.3f);

    [Fact]
    public void WalksDownTheStairAgain()
    {
        using var w = new TestWorld();
        IntPtr mesh = StairMesh();
        w.Add(new(5), mesh, Vector3.Zero, BodyKind.Static);
        JoltPhysics.Shape_Release(mesh);
        w.Box(new(6), new(3f, 0.5f, 3f), new(-3f, -0.5f, 0f));
        w.Step();
        using var mover = new CharacterMover(w.Context);
        var shape = Shape(step: 0.25f);
        var center = new Vector3(3.5f, 1.8f + 0.9f + shape.Skin, 0f);
        for (int i = 0; i < 80; i++) mover.Move(ref center, new Vector3(-0.1f, -0.15f, 0f), shape, new Filter());
        Assert.True(center.X < -1f, $"stuck at {center}");
        Assert.InRange(center.Y - 0.9f, shape.Skin - 0.002f, shape.Skin + 0.002f);
    }

    [Fact]
    public void CeilingGivesAbove()
    {
        using var w = new TestWorld();
        // Ceiling slab bottom at y=3.
        w.Box(new(3), new(4f, 0.5f, 4f), new(0f, 3.5f, 0f));
        w.Step();
        using var mover = new CharacterMover(w.Context);
        var filter = new Filter();
        var shape = Shape();
        var center = new Vector3(0f, 1.5f, 0f); // capsule top at 2.4
        CharacterSides sides = mover.Move(ref center, new Vector3(0f, 1f, 0f), shape, filter);
        Assert.True((sides & CharacterSides.Above) != 0, $"sides {sides}");
        float top = center.Y + 0.9f;
        Assert.InRange(3f - top, shape.Skin - 0.001f, shape.Skin + 0.001f);
        Assert.True(HasHit(mover, 3u));
    }

    [Fact]
    public void FastMoveDoesNotPassThinWall()
    {
        using var w = new TestWorld();
        // 5 cm thick wall, face at x=1.
        w.Box(new(2), new(0.05f, 3f, 3f), new(1.05f, 2f, 0f));
        w.Step();
        using var mover = new CharacterMover(w.Context);
        var filter = new Filter();
        var shape = Shape();
        var center = new Vector3(0f, 2f, 0f);
        CharacterSides sides = mover.Move(ref center, new Vector3(50f, 0f, 0f), shape, filter);
        Assert.True((sides & CharacterSides.Sides) != 0);
        Assert.True(center.X < 1f, $"passed through to {center}");
        float gap = 1f - (center.X + shape.Radius);
        Assert.InRange(gap, shape.Skin - 0.001f, shape.Skin + 0.001f);
    }

    [Fact]
    public void FilterAndSensorsRespected()
    {
        using var w = new TestWorld();
        w.Box(new(1), new(5f, 0.5f, 5f), new(0f, -0.5f, 0f)); // floor top y=0
        // A sensor wall the sweep must ignore, then a solid wall behind it.
        w.Box(new(2), new(0.5f, 3f, 3f), new(1.5f, 2f, 0f), sensor: true);
        w.Box(new(3), new(0.5f, 3f, 3f), new(3.5f, 2f, 0f));
        w.Step();
        using var mover = new CharacterMover(w.Context);
        var shape = Shape();

        // Filter blocks collider 3 only: passes the solid wall, stops nowhere (sensor ignored by sweep).
        var center = new Vector3(0f, 0.9f + shape.Skin, 0f);
        var filter = new Filter { Blocked = 3u };
        mover.Move(ref center, new Vector3(0f, -0.01f, 0f), Shape(), filter);
        mover.Move(ref center, new Vector3(5f, -0.01f, 0f), shape, filter);
        Assert.True(center.X > 3.5f, $"passed blocked wall to {center}");

        // Filter accepts everything: stops at the solid wall (face x=3), sensor never blocks.
        var center2 = new Vector3(0f, 0.9f + shape.Skin, 0f);
        var all = new Filter();
        mover.Move(ref center2, new Vector3(0f, -0.01f, 0f), shape, all);
        mover.Move(ref center2, new Vector3(5f, -0.01f, 0f), shape, all);
        Assert.True(center2.X < 3f, $"stopped at {center2}");
        float gap = 3f - (center2.X + shape.Radius);
        Assert.InRange(gap, shape.Skin - 0.002f, shape.Skin + 0.002f);
    }

    [Fact]
    public void StartsOverlappingWallAndGetsOut()
    {
        using var w = new TestWorld();
        w.Box(new(1), new(10f, 0.5f, 10f), new(0f, -0.5f, 0f)); // floor top y=0
        w.Box(new(2), new(1f, 3f, 3f), new(2f, 2f, 0f));       // wall face x=1
        w.Step();
        using var mover = new CharacterMover(w.Context);
        var filter = new Filter();
        var shape = Shape(recover: true);
        // Capsule right edge at centre+0.35; start 10 cm into the wall: edge = 1.1, centre = 0.75.
        var center = new Vector3(0.75f, 0.9f + shape.Skin, 0f);
        mover.Move(ref center, new Vector3(-0.05f, -0.01f, 0f), shape, filter);
        float gap = 1f - (center.X + shape.Radius);
        Assert.True(gap >= -0.001f, $"still inside by {-gap} at {center}");
        Assert.True(center.X <= 0.67f, $"pushed out to {center}");
    }

    [Fact]
    public void NoAllocationInMoveAfterWarmUp()
    {
        using var w = new TestWorld();
        w.Box(new(1), new(10f, 0.5f, 10f), new(0f, -0.5f, 0f));
        w.Box(new(2), new(1f, 3f, 6f), new(2f, 2f, 0f));
        w.Step();
        using var mover = new CharacterMover(w.Context);
        var filter = new Filter();
        var shape = Shape(recover: true);
        var center = new Vector3(0f, 0.9f + shape.Skin, 0f);
        var motion = new Vector3(0.05f, -0.005f, 0.02f);
        Assimilate(mover, ref center, motion, shape, filter);
        long allocated = Allocations.Steady(() =>
        {
            for (int i = 0; i < 200; i++)
                mover.Move(ref center, motion, shape, filter);
        });
        Assert.True(allocated == 0, $"allocated {allocated} bytes in 200 moves");
    }

    static void Assimilate(CharacterMover mover, ref Vector3 center, Vector3 motion, CharacterShape shape, ICharacterFilter filter)
    {
        for (int i = 0; i < 20; i++) mover.Move(ref center, motion, shape, filter);
    }

    [Fact]
    public void DisposingLeaksNoShape()
    {
        using var w = new TestWorld();
        w.Box(new(1), new(5f, 1f, 5f), Vector3.Zero);
        w.Step();
        var mover = new CharacterMover(w.Context);
        var filter = new Filter();
        var shape = Shape();
        var center = new Vector3(0f, 3f, 0f);
        mover.Move(ref center, new Vector3(0f, -0.5f, 0f), shape, filter);
        mover.Dispose();
        mover.Dispose(); // double dispose is harmless
        // A fresh mover still works and the world is undamaged.
        using var mover2 = new CharacterMover(w.Context);
        var c2 = new Vector3(0f, 3f, 0f);
        mover2.Move(ref c2, new Vector3(0f, -2.5f, 0f), shape, filter);
        Assert.True(mover2.Grounded);
    }

    public void Dispose() { }
}
