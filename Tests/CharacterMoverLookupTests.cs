using System;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>ColliderMap.BodyOf: the reverse lookup the character mover's recovery uses instead of a sweep per collider.</summary>
public sealed unsafe class CharacterMoverLookupTests
{
    sealed class Filter : ICharacterFilter
    {
        public bool Hits(ColliderId other) => other.Value != 0u;
    }

    static CharacterShape ShapeOf(bool recover = true) =>
        new()
        {
            Radius = 0.35f,
            Height = 1.8f,
            Skin = 0.02f,
            StepOffset = 0f,
            SlopeLimitDegrees = 45f,
            MinMoveDistance = 0.001f,
            RecoverOverlap = recover,
        };

    static void AssertNear(Vector3 expected, Vector3 actual, float tol, string what = "")
    {
        Assert.True(MathF.Abs(expected.X - actual.X) <= tol && MathF.Abs(expected.Y - actual.Y) <= tol && MathF.Abs(expected.Z - actual.Z) <= tol,
            $"{what} expected {expected}, got {actual}");
    }

    // Six boxes in a row along X, each 2 in size, centred at x = 0, 1.5, 3, 4.5, 6, 7.5 (they overlap by 0.5),
    // as one compound body at the origin. Collider ids 20..25.
    static BodyId CompoundSix(TestWorld w)
    {
        var parts = new CompoundPart[6];
        var handles = new IntPtr[6];
        for (int i = 0; i < 6; i++)
        {
            handles[i] = JoltPhysics.BoxShape_Create(new Vector3(1f, 1f, 1f).ToVec3(), 0.02f);
            parts[i] = new CompoundPart { Shape = handles[i], Position = new Vector3(i * 1.5f, 0f, 0f), Rotation = Quaternion.Identity };
        }
        BodyShape built = CompoundBuilder.Build(parts);
        BodyId body = w.Add(new ColliderId(20), built.Root, Vector3.Zero, BodyKind.Static);
        var ids = new ColliderId[6];
        for (int i = 0; i < 6; i++) ids[i] = new ColliderId((uint)(20 + i));
        w.Context.Colliders.Set(body, built.Compound, ids);
        foreach (IntPtr h in handles) JoltPhysics.Shape_Release(h);
        return body;
    }

    [Fact]
    public void BodyOfAfterCreate()
    {
        using var w = new TestWorld();
        BodyId body = w.Box(new(1), new(1f, 1f, 1f), Vector3.Zero);
        BodyId compound = CompoundSix(w);
        Assert.Equal(body, w.Context.Colliders.BodyOf(new(1)));
        for (uint i = 20; i <= 25; i++)
            Assert.Equal(compound, w.Context.Colliders.BodyOf(new ColliderId(i)));
        Assert.Equal(BodyId.None, w.Context.Colliders.BodyOf(new(0)));
        Assert.Equal(BodyId.None, w.Context.Colliders.BodyOf(new(999)));
    }

    [Fact]
    public void BodyOfAfterColliderSwap()
    {
        using var w = new TestWorld();
        BodyId body = w.Box(new(1), new(1f, 1f, 1f), new(10f, 0f, 0f));
        Assert.Equal(body, w.Context.Colliders.BodyOf(new(1)));
        // Same body, colliders replaced.
        w.Context.Colliders.Set(body, IntPtr.Zero, new[] { new ColliderId(2), new ColliderId(3) });
        Assert.Equal(body, w.Context.Colliders.BodyOf(new(2)));
        Assert.Equal(body, w.Context.Colliders.BodyOf(new(3)));
        Assert.Equal(BodyId.None, w.Context.Colliders.BodyOf(new(1)));
    }

    [Fact]
    public void BodyOfAfterDestroy()
    {
        using var w = new TestWorld();
        BodyId body = w.Box(new(1), new(1f, 1f, 1f), Vector3.Zero);
        BodyId compound = CompoundSix(w);
        w.Context.Colliders.Remove(body);
        Assert.Equal(BodyId.None, w.Context.Colliders.BodyOf(new(1)));
        w.Context.Colliders.Remove(compound);
        for (uint i = 20; i <= 25; i++)
            Assert.Equal(BodyId.None, w.Context.Colliders.BodyOf(new ColliderId(i)));
    }

    [Fact]
    public void BodyOfColliderMovedThenOldBodyDestroyed()
    {
        using var w = new TestWorld();
        BodyId first = w.Box(new(1), new(1f, 1f, 1f), new(10f, 0f, 0f));
        BodyId second = w.Box(new(2), new(1f, 1f, 1f), new(-10f, 0f, 0f));
        // Collider 1 moves to the second body.
        w.Context.Colliders.Set(second, IntPtr.Zero, new[] { new ColliderId(1) });
        Assert.Equal(second, w.Context.Colliders.BodyOf(new(1)));
        // Destroying the old body must not clear the new owner's entry.
        w.Context.Colliders.Remove(first);
        Assert.Equal(second, w.Context.Colliders.BodyOf(new(1)));
    }

    [Fact]
    public void RecoveryInsideCompoundOfSixBoxes()
    {
        using var w = new TestWorld();
        CompoundSix(w);
        w.Step();
        using var mover = new CharacterMover(w.Context);
        var shape = ShapeOf(recover: true);
        // Capsule (radius 0.35, half height 0.9) starts inside box 22, which spans x in [2,4], y in [-1,1], z in [-1,1].
        var center = new Vector3(3f, 0f, 0f);
        mover.Move(ref center, new Vector3(-0.05f, -0.01f, 0f), shape, new Filter());
        // Right out of its box: 4 plus the radius. Y is the requested move: a start overlap only blocks motion that presses further in.
        AssertNear(new Vector3(4.35f, -0.01f, 0f), center, 0.001f, "compound recovery");
    }

    [Fact]
    public void RecoveryDoesNotTouchDynamicBody()
    {
        using var w = new TestWorld();
        // Dynamic ball overlapping the capsule start; recovery must skip it as before.
        w.Ball(new(7), 1f, new Vector3(3f, 0f, 0f), BodyKind.Dynamic);
        using var mover = new CharacterMover(w.Context);
        var shape = ShapeOf(recover: true);
        var center = new Vector3(3f, 0f, 0f);
        mover.Move(ref center, new Vector3(-0.05f, -0.01f, 0f), shape, new Filter());
        // Only the requested motion applies (plus any -Y gravity-free drift of nothing):
        // the sweep against the dynamic ball starts overlapped, so this asserts the centre
        // is not pushed out by more than the motion itself.
        AssertNear(new Vector3(3f - 0.05f, -0.01f, 0f), center, 0.05f, "dynamic untouched");
    }

    [Fact]
    public void FloorThatIsExactlyTouchedIsNoWall()
    {
        using var w = new TestWorld();
        w.Box(new(1), new(10f, 0.5f, 10f), new Vector3(0f, -0.5f, 0f));
        w.Box(new(2), new(0.5f, 2f, 10f), new Vector3(1.85f, 2f, 0f)); // its face is at x = 1.35
        w.Step();
        using var mover = new CharacterMover(w.Context);
        var shape = ShapeOf();
        var center = new Vector3(0f, 0.9f, 0f);
        CharacterSides sides = mover.Move(ref center, new Vector3(0.1f, 0f, 0f), shape, new Filter());
        Assert.Equal(CharacterSides.None, sides & CharacterSides.Sides);
        AssertNear(new Vector3(0.1f, 0.9f, 0f), center, 0.03f, "first step");

        center = new Vector3(1f, 0.92f, 0f); // touches the wall exactly
        sides = mover.Move(ref center, new Vector3(0.5f, 0f, 0f), shape, new Filter());
        Assert.NotEqual(CharacterSides.None, sides & CharacterSides.Sides);
        Assert.InRange(center.X, 0.9f, 1.001f);
    }
}
