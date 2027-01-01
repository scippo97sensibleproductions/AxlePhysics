using System;
using System.Linq;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

/// <summary>The shared mesh and terrain cooking bookkeeping, one short fact each.</summary>
public sealed class CookedAssetsTests : World
{
    public CookedAssetsTests() { _ = PhysicsRuntime.World; }

    static ShapeKey Key(CookedAssets assets, ulong asset, Vector3 scale) => assets.KeyOf(asset, scale.ToCore(), false);

    static IntPtr Sphere() => PrimitiveShapes.Sphere(0.5f);

    [Fact]
    public void TwoAssetsWithTheSameScaleHaveDifferentKeys()
    {
        var assets = new CookedAssets("Test");
        try
        {
            ShapeKey a = Key(assets, 11UL, Vector3.one);
            ShapeKey b = Key(assets, 12UL, Vector3.one);
            Assert.NotEqual(a, b);
            Assert.Equal(a, Key(assets, 11UL, Vector3.one));
        }
        finally { assets.Clear(); }
    }

    [Fact]
    public void InvalidateGivesANewKeyAndForgetsAFailure()
    {
        var assets = new CookedAssets("Test");
        try
        {
            ulong asset = 21UL;
            ShapeKey first = Key(assets, asset, Vector3.one);
            int cooks = 0;
            Assert.True(assets.TryGet(first, () => { cooks++; return Sphere(); }, out IntPtr shape1, out Exception error));
            Assert.Null(error);
            Assert.NotEqual(IntPtr.Zero, shape1);
            ShapeTools.Release(shape1); // only the cache holds it now

            assets.Invalidate(asset);
            ShapeKey second = Key(assets, asset, Vector3.one);
            Assert.NotEqual(first, second);
            Assert.False(assets.IsFailed(second));
            Assert.True(assets.TryGet(second, () => { cooks++; return Sphere(); }, out IntPtr shape2, out _));
            Assert.Equal(2, cooks);
            Assert.NotEqual(IntPtr.Zero, shape2);
            ShapeTools.Release(shape2);

            assets.Fail(second);
            Assert.True(assets.IsFailed(second));
            Assert.False(assets.Start(second));
            assets.Invalidate(asset);
            ShapeKey third = Key(assets, asset, Vector3.one);
            Assert.False(assets.IsFailed(third));
            Assert.True(assets.Start(third));
        }
        finally { assets.Clear(); }
    }

    [Fact]
    public void AFailingCookIsReportedOnceAndNotCookedAgainUntilInvalidate()
    {
        ErrorsExpected = true;
        var assets = new CookedAssets("Test");
        try
        {
            ulong asset = 31UL;
            ShapeKey key = Key(assets, asset, Vector3.one);
            int calls = 0;
            Assert.False(assets.TryGet(key, () => { calls++; throw new InvalidOperationException("boom"); }, out IntPtr shape, out Exception error));
            Assert.Equal(IntPtr.Zero, shape);
            Assert.IsType<InvalidOperationException>(error);
            Assert.Equal("boom", error.Message);
            Assert.True(assets.IsFailed(key));

            assets.ReportOnce(asset, "could not be cooked: boom");
            Assert.False(assets.Start(key));
            Assert.False(assets.TryGet(key, () => { calls++; return Sphere(); }, out _, out _));
            assets.ReportOnce(asset, "could not be cooked: boom");
            Assert.Equal(1, calls);

            string[] errors = Debug.Entries.Where(e => e.Kind != "Log").Select(e => e.Text).ToArray();
            Assert.Single(errors);
            Assert.Contains("Test: could not be cooked: boom.", errors[0]);

            assets.Invalidate(asset);
            ShapeKey fresh = Key(assets, asset, Vector3.one);
            Assert.False(assets.IsFailed(fresh));
            Assert.True(assets.TryGet(fresh, () => { calls++; return Sphere(); }, out IntPtr cooked, out _));
            Assert.Equal(2, calls);
            ShapeTools.Release(cooked);
        }
        finally { assets.Clear(); }
    }

    [Fact]
    public void ClearThenReuseKeepsVersionsCountingUp()
    {
        var assets = new CookedAssets("Test");
        try
        {
            ulong asset = 41UL;
            ShapeKey before = Key(assets, asset, Vector3.one);
            Assert.True(assets.TryGet(before, Sphere, out IntPtr shape1, out _));
            ShapeTools.Release(shape1);

            assets.Clear();
            ShapeKey after = Key(assets, asset, Vector3.one);
            Assert.NotEqual(before, after);
            Assert.False(assets.IsFailed(after));
            Assert.True(assets.Start(after));

            int cooks = 0;
            ShapeKey key = Key(assets, asset, new Vector3(2f, 1f, 1f));
            Assert.True(assets.TryGet(key, () => { cooks++; return Sphere(); }, out IntPtr shape2, out _));
            Assert.Equal(1, cooks);
            Assert.NotEqual(IntPtr.Zero, shape2);
            ShapeTools.Release(shape2);
        }
        finally { assets.Clear(); }
    }
}
