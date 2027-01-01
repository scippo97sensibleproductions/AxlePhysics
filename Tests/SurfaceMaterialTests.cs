using System;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Unity's material combination rules for the one friction value Jolt takes.</summary>
public class SurfaceMaterialTests
{
    const float Tol = 1e-6f;

    static SurfaceMaterial Mat(float s, float d, float b, CombineMode fm = CombineMode.Average, CombineMode bm = CombineMode.Average)
        => new(s, d, b, fm, bm);

    static float Expected(CombineMode mode, float x, float y) => mode switch
    {
        CombineMode.Minimum => MathF.Min(x, y),
        CombineMode.Multiply => x * y,
        CombineMode.Maximum => MathF.Max(x, y),
        _ => (x + y) * 0.5f,
    };

    [Fact]
    public void DefaultValues()
    {
        var d = SurfaceMaterial.Default;
        Assert.Equal(0.6f, d.StaticFriction);
        Assert.Equal(0.6f, d.DynamicFriction);
        Assert.Equal(0f, d.Bounce);
        Assert.Equal(CombineMode.Average, d.FrictionCombine);
        Assert.Equal(CombineMode.Average, d.BounceCombine);
    }

    [Theory]
    [InlineData(CombineMode.Average, CombineMode.Average)]
    [InlineData(CombineMode.Average, CombineMode.Minimum)]
    [InlineData(CombineMode.Average, CombineMode.Multiply)]
    [InlineData(CombineMode.Average, CombineMode.Maximum)]
    [InlineData(CombineMode.Minimum, CombineMode.Average)]
    [InlineData(CombineMode.Minimum, CombineMode.Minimum)]
    [InlineData(CombineMode.Minimum, CombineMode.Multiply)]
    [InlineData(CombineMode.Minimum, CombineMode.Maximum)]
    [InlineData(CombineMode.Multiply, CombineMode.Average)]
    [InlineData(CombineMode.Multiply, CombineMode.Minimum)]
    [InlineData(CombineMode.Multiply, CombineMode.Multiply)]
    [InlineData(CombineMode.Multiply, CombineMode.Maximum)]
    [InlineData(CombineMode.Maximum, CombineMode.Average)]
    [InlineData(CombineMode.Maximum, CombineMode.Minimum)]
    [InlineData(CombineMode.Maximum, CombineMode.Multiply)]
    [InlineData(CombineMode.Maximum, CombineMode.Maximum)]
    public void FrictionAll16ModeCombinations(CombineMode ma, CombineMode mb)
    {
        var a = Mat(0.8f, 0.4f, 0f, ma);
        var b = Mat(0.2f, 0.9f, 0f, mb);
        var winner = ma >= mb ? ma : mb;
        Assert.Equal(Expected(winner, 0.8f, 0.2f), SurfaceMaterial.Friction(a, b, 0f), Tol);
        Assert.Equal(Expected(winner, 0.4f, 0.9f), SurfaceMaterial.Friction(a, b, 1f), Tol);
    }

    [Theory]
    [InlineData(CombineMode.Average, CombineMode.Average)]
    [InlineData(CombineMode.Average, CombineMode.Minimum)]
    [InlineData(CombineMode.Average, CombineMode.Multiply)]
    [InlineData(CombineMode.Average, CombineMode.Maximum)]
    [InlineData(CombineMode.Minimum, CombineMode.Average)]
    [InlineData(CombineMode.Minimum, CombineMode.Minimum)]
    [InlineData(CombineMode.Minimum, CombineMode.Multiply)]
    [InlineData(CombineMode.Minimum, CombineMode.Maximum)]
    [InlineData(CombineMode.Multiply, CombineMode.Average)]
    [InlineData(CombineMode.Multiply, CombineMode.Minimum)]
    [InlineData(CombineMode.Multiply, CombineMode.Multiply)]
    [InlineData(CombineMode.Multiply, CombineMode.Maximum)]
    [InlineData(CombineMode.Maximum, CombineMode.Average)]
    [InlineData(CombineMode.Maximum, CombineMode.Minimum)]
    [InlineData(CombineMode.Maximum, CombineMode.Multiply)]
    [InlineData(CombineMode.Maximum, CombineMode.Maximum)]
    public void RestitutionAll16ModeCombinations(CombineMode ma, CombineMode mb)
    {
        var a = Mat(0f, 0f, 0.8f, CombineMode.Average, ma);
        var b = Mat(0f, 0f, 0.3f, CombineMode.Average, mb);
        var winner = ma >= mb ? ma : mb;
        Assert.Equal(Expected(winner, 0.8f, 0.3f), SurfaceMaterial.Restitution(a, b), Tol);
    }

    [Theory]
    [InlineData(CombineMode.Average, 0.5f)]
    [InlineData(CombineMode.Minimum, 0.2f)]
    [InlineData(CombineMode.Multiply, 0.16f)]
    [InlineData(CombineMode.Maximum, 0.8f)]
    public void FrictionEachFormula(CombineMode mode, float expected)
    {
        var a = Mat(0.8f, 0.8f, 0f, mode);
        var b = Mat(0.2f, 0.2f, 0f, mode);
        Assert.Equal(expected, SurfaceMaterial.Friction(a, b, 0f), Tol);
    }

    [Theory]
    [InlineData(CombineMode.Average, 0.55f)]
    [InlineData(CombineMode.Minimum, 0.3f)]
    [InlineData(CombineMode.Multiply, 0.24f)]
    [InlineData(CombineMode.Maximum, 0.8f)]
    public void RestitutionEachFormula(CombineMode mode, float expected)
    {
        var a = Mat(0f, 0f, 0.8f, CombineMode.Average, mode);
        var b = Mat(0f, 0f, 0.3f, CombineMode.Average, mode);
        Assert.Equal(expected, SurfaceMaterial.Restitution(a, b), Tol);
    }

    [Theory]
    [InlineData(0f, 0.8f)]
    [InlineData(0.02f, 0.8f)]
    [InlineData(0.05f, 0.8f)]
    [InlineData(0.125f, 0.6f)]
    [InlineData(0.2f, 0.4f)]
    [InlineData(1f, 0.4f)]
    [InlineData(10f, 0.4f)]
    public void SlipSpeedBlendsStaticToDynamic(float slip, float expected)
    {
        // Average: static (0.8+0.8)/2 = 0.8, dynamic (0.2+0.6)/2 = 0.4; midpoint of the ramp is 0.6.
        var a = Mat(0.8f, 0.2f, 0f);
        var b = Mat(0.8f, 0.6f, 0f);
        Assert.Equal(expected, SurfaceMaterial.Friction(a, b, slip), Tol);
    }

    [Fact]
    public void BlendIsLinearBetweenRampEnds()
    {
        var a = Mat(1f, 0f, 0f);
        var b = Mat(1f, 0f, 0f);
        Assert.Equal(0.75f, SurfaceMaterial.Friction(a, b, 0.0875f), Tol);
        Assert.Equal(0.5f, SurfaceMaterial.Friction(a, b, 0.125f), Tol);
        Assert.Equal(0.25f, SurfaceMaterial.Friction(a, b, 0.1625f), Tol);
        Assert.Equal(1f - (0.1f - 0.05f) / 0.15f, SurfaceMaterial.Friction(a, b, 0.1f), Tol);
    }

    [Fact]
    public void SymmetricInAAndB()
    {
        var a = Mat(0.9f, 0.3f, 0.7f, CombineMode.Multiply, CombineMode.Maximum);
        var b = Mat(0.4f, 0.8f, 0.2f, CombineMode.Minimum, CombineMode.Average);
        Assert.Equal(SurfaceMaterial.Friction(a, b, 0.03f), SurfaceMaterial.Friction(b, a, 0.03f), Tol);
        Assert.Equal(SurfaceMaterial.Friction(a, b, 0.1f), SurfaceMaterial.Friction(b, a, 0.1f), Tol);
        Assert.Equal(SurfaceMaterial.Friction(a, b, 0.5f), SurfaceMaterial.Friction(b, a, 0.5f), Tol);
        Assert.Equal(SurfaceMaterial.Restitution(a, b), SurfaceMaterial.Restitution(b, a), Tol);
    }

    [Fact]
    public void NaNSlipGivesStaticFriction()
    {
        var a = Mat(0.8f, 0.2f, 0f);
        var b = Mat(0.4f, 0.6f, 0f);
        Assert.Equal(0.6f, SurfaceMaterial.Friction(a, b, float.NaN), Tol);
    }

    [Theory]
    [InlineData(CombineMode.Average)]
    [InlineData(CombineMode.Minimum)]
    [InlineData(CombineMode.Multiply)]
    [InlineData(CombineMode.Maximum)]
    public void NaNMaterialValueGivesZero(CombineMode mode)
    {
        var nan = Mat(float.NaN, float.NaN, float.NaN, mode, mode);
        var ok = Mat(0.5f, 0.5f, 0.5f, mode, mode);
        // NaN counts as 0, then the mode applies: Average/Min see (0, 0.5), Multiply (0, 0.5), Maximum (0, 0.5).
        float expected = Expected(mode, 0f, 0.5f);
        Assert.Equal(expected, SurfaceMaterial.Friction(nan, ok, 0f), Tol);
        Assert.Equal(expected, SurfaceMaterial.Friction(nan, ok, 1f), Tol);
        Assert.Equal(expected, SurfaceMaterial.Restitution(nan, ok), Tol);
    }

    [Fact]
    public void BothNaNGivesZero()
    {
        var a = Mat(float.NaN, float.NaN, float.NaN);
        var b = Mat(float.NaN, float.NaN, float.NaN);
        Assert.Equal(0f, SurfaceMaterial.Friction(a, b, 0f), Tol);
        Assert.Equal(0f, SurfaceMaterial.Friction(a, b, 1f), Tol);
        Assert.Equal(0f, SurfaceMaterial.Restitution(a, b), Tol);
    }

    [Fact]
    public void NegativeValuesAreClampedToZero()
    {
        var a = Mat(-0.5f, -0.5f, -0.5f);
        var b = Mat(0.5f, 0.5f, -0.2f);
        Assert.Equal(0.25f, SurfaceMaterial.Friction(a, b, 0f), Tol);
        Assert.Equal(0.25f, SurfaceMaterial.Restitution(Mat(0f, 0f, -1f), Mat(0f, 0f, 0.5f)), Tol);
    }

    [Fact]
    public void RestitutionIsClampedToOne()
    {
        Assert.Equal(1f, SurfaceMaterial.Restitution(Mat(0f, 0f, 2f), Mat(0f, 0f, 2f)), Tol);
        Assert.Equal(1f, SurfaceMaterial.Restitution(Mat(0f, 0f, 0.9f, CombineMode.Average, CombineMode.Maximum), Mat(0f, 0f, 2f, CombineMode.Average, CombineMode.Maximum)), Tol);
    }

    [Fact]
    public void NegativeSlipIsStatic()
    {
        var a = Mat(0.8f, 0.2f, 0f);
        var b = Mat(0.8f, 0.2f, 0f);
        Assert.Equal(0.8f, SurfaceMaterial.Friction(a, b, -1f), Tol);
    }
}
