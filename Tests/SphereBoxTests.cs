using System;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>A sphere against a box has an exact answer; queries must give it, also with the centre inside the box.</summary>
public sealed unsafe class SphereBoxTests
{
    static readonly QueryFilter All = new() { Layers = 0xFFFFFFFFu, HitSensors = true };

    [Fact]
    public void OverlapAgreesWithTheDistanceToTheBox()
    {
        using var w = new TestWorld(0);
        var half = new Vector3(1f, 0.5f, 2f);
        w.Box(new(5), half, new Vector3(3f, 1f, -2f));
        w.Step();
        var rng = new Random(3);
        var ids = new ColliderId[4];
        for (int i = 0; i < 2000; i++)
        {
            float radius = 0.1f + 2f * rng.NextSingle();
            var local = new Vector3(rng.NextSingle() - 0.5f, rng.NextSingle() - 0.5f, rng.NextSingle() - 0.5f) * 9f;
            float gap = (local - Vector3.Clamp(local, -half, half)).Length() - radius;
            if (MathF.Abs(gap) < 0.06f) continue; // Jolt rounds the corners of a box a little
            int count = OverlapQueries.Sphere(w.Context, local + new Vector3(3f, 1f, -2f), radius, All, ids);
            Assert.Equal(gap < 0f ? 1 : 0, count);
        }
    }

    [Theory]
    [InlineData(0f, 0f, 4.5f)]      // onto the top face: box top at 1, radius 0.5, from y = 6
    [InlineData(1.3f, 0f, 4.6f)]    // onto an edge: 0.3 beyond it, sqrt(0.25 - 0.09) = 0.4 above it
    [InlineData(1.3f, 1.3f, 4.735425f)] // onto a corner: sqrt(0.25 - 0.18) above it
    public void CastStopsWhereTheSphereTouches(float x, float z, float expected)
    {
        using var w = new TestWorld(0);
        w.Box(new(5), Vector3.One, Vector3.Zero);
        w.Step();
        Assert.True(SweepQueries.SphereCast(w.Context, new Vector3(x, 6f, z), 0.5f, -Vector3.UnitY, 20f, All, out RayHit hit));
        Assert.Equal(expected, hit.Distance, 0.002f);
        var closest = Vector3.Clamp(new Vector3(x, 6f - expected, z), -Vector3.One, Vector3.One);
        Assert.True(Vector3.Distance(closest, hit.Point) < 0.01f, $"touches at {hit.Point}, expected {closest}");
        var normal = Vector3.Normalize(new Vector3(x, 6f - expected, z) - closest);
        Assert.True(Vector3.Dot(normal, hit.Normal) > 0.999f, $"normal {hit.Normal}, expected {normal}");
    }

    [Fact]
    public void CastPastACornerMisses()
    {
        using var w = new TestWorld(0);
        w.Box(new(5), Vector3.One, Vector3.Zero);
        w.Step();
        Assert.False(SweepQueries.SphereCast(w.Context, new Vector3(1.4f, 6f, 1.4f), 0.5f, -Vector3.UnitY, 20f, All, out _));
    }
}
