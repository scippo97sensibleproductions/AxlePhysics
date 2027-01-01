using System;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>PrimitiveShapes size conventions, checked against Jolt's reported local bounds.</summary>
public sealed class PrimitiveShapesTests
{
    static Vector3 BoundsSize(IntPtr shape)
    {
        AABox b = JoltPhysics.Shape_GetLocalBounds(shape);
        return new Vector3(b.Max.X - b.Min.X, b.Max.Y - b.Min.Y, b.Max.Z - b.Min.Z);
    }

    static void AssertSize(IntPtr shape, Vector3 expected)
    {
        Vector3 actual = BoundsSize(shape);
        Assert.True(MathF.Abs(actual.X - expected.X) <= 0.002f, $"Bounds X {actual.X} != {expected.X}");
        Assert.True(MathF.Abs(actual.Y - expected.Y) <= 0.002f, $"Bounds Y {actual.Y} != {expected.Y}");
        Assert.True(MathF.Abs(actual.Z - expected.Z) <= 0.002f, $"Bounds Z {actual.Z} != {expected.Z}");
    }

    static void Check(IntPtr shape, Vector3 expected)
    {
        try { AssertSize(shape, expected); }
        finally { JoltPhysics.Shape_Release(shape); }
    }

    [Fact]
    public void BoxMatchesSize()
    {
        using var world = new TestWorld();
        Check(PrimitiveShapes.Box(new Vector3(2, 3, 4)), new Vector3(2, 3, 4));
    }

    [Fact]
    public void SphereMatchesRadius()
    {
        using var world = new TestWorld();
        Check(PrimitiveShapes.Sphere(0.5f), new Vector3(1, 1, 1));
    }

    [Fact]
    public void CapsuleAlongY()
    {
        using var world = new TestWorld();
        Check(PrimitiveShapes.Capsule(2, 0.5f, 1), new Vector3(1, 2, 1));
    }

    [Fact]
    public void CapsuleAlongX()
    {
        using var world = new TestWorld();
        Check(PrimitiveShapes.Capsule(2, 0.5f, 0), new Vector3(2, 1, 1));
    }

    [Fact]
    public void CapsuleAlongZ()
    {
        using var world = new TestWorld();
        Check(PrimitiveShapes.Capsule(2, 0.5f, 2), new Vector3(1, 1, 2));
    }

    [Fact]
    public void CapsuleShorterThanCapsBecomesSphere()
    {
        using var world = new TestWorld();
        Check(PrimitiveShapes.Capsule(0.5f, 1, 1), new Vector3(2, 2, 2));
    }

    [Fact]
    public void NaNAndInfinityThrow()
    {
        using var world = new TestWorld();
        Assert.Throws<ArgumentException>(() => PrimitiveShapes.Box(new Vector3(float.NaN, 1, 1)));
        Assert.Throws<ArgumentException>(() => PrimitiveShapes.Sphere(float.NaN));
        Assert.Throws<ArgumentException>(() => PrimitiveShapes.Sphere(float.PositiveInfinity));
        Assert.Throws<ArgumentException>(() => PrimitiveShapes.Capsule(float.NaN, 1, 1));
        Assert.Throws<ArgumentException>(() => PrimitiveShapes.Capsule(2, float.PositiveInfinity, 1));
        Assert.ThrowsAny<ArgumentException>(() => PrimitiveShapes.Capsule(2, 0.5f, 3));
    }

    [Fact]
    public void BallRestsOnBoxFloor()
    {
        using var world = new TestWorld();
        IntPtr floor = PrimitiveShapes.Box(new Vector3(10, 1, 10));
        world.Add(new ColliderId(1), floor, new Vector3(0, -0.5f, 0), BodyKind.Static);
        BodyId ball = world.Add(new ColliderId(2), PrimitiveShapes.Sphere(0.5f), new Vector3(0, 2, 0), BodyKind.Dynamic);
        world.Step(200);
        Vector3 p = world.PositionOf(ball);
        Assert.InRange(p.Y, 0.4f, 0.65f);
        Assert.True(MathF.Abs(p.X) < 0.1f && MathF.Abs(p.Z) < 0.1f, $"Ball drifted to {p}");
    }
}
