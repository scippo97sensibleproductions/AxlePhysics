using System;
using System.Numerics;
using Xunit;
namespace AxlePhysics.Tests;

public sealed class LayerOverridesTests
{
    const float Dt = 0.02f;

    static uint Bit(int layer) => 1u << layer;

    static LayerOverrides Overrides(WorldContext c) => new(c);

    [Fact]
    public void NoOverridesFallsBackToMatrix()
    {
        using var w = new TestWorld();
        var o = Overrides(w.Context);
        var a = new ColliderId(1);
        var b = new ColliderId(2);
        Assert.True(o.Collides(w.Context.Layers, a, 0, b, 1));
        w.Context.Layers.SetCollides(0, 1, false);
        Assert.False(o.Collides(w.Context.Layers, a, 0, b, 1));
        Assert.Equal(0, o.Count);
    }

    [Fact]
    public void OneOverrideDecides()
    {
        using var w = new TestWorld();
        var o = Overrides(w.Context);
        var a = new ColliderId(1);
        var b = new ColliderId(2);
        // Include forces a collision the matrix forbids.
        w.Context.Layers.SetCollides(0, 1, false);
        o.Set(a, new LayerOverride(Bit(1), 0, 0));
        Assert.True(o.Collides(w.Context.Layers, a, 0, b, 1));
        // Exclude forbids a collision the matrix allows.
        o.Set(a, new LayerOverride(0, Bit(1), 0));
        Assert.False(o.Collides(w.Context.Layers, a, 0, b, 1));
        // Side symmetric: B's decision alone is used.
        o.Forget(a);
        o.Set(b, new LayerOverride(Bit(0), 0, 0));
        Assert.True(o.Collides(w.Context.Layers, a, 0, b, 1));
    }

    [Fact]
    public void ExcludeWinsOverInclude()
    {
        using var w = new TestWorld();
        var o = Overrides(w.Context);
        var a = new ColliderId(1);
        var b = new ColliderId(2);
        o.Set(a, new LayerOverride(Bit(1), Bit(1), 0));
        Assert.False(o.Collides(w.Context.Layers, a, 0, b, 1));
        // Winning over a forbidding matrix too.
        w.Context.Layers.SetCollides(0, 1, false);
        Assert.False(o.Collides(w.Context.Layers, a, 0, b, 1));
    }

    [Fact]
    public void OverrideThatDoesNotMentionTheOtherLayerFallsBack()
    {
        using var w = new TestWorld();
        var o = Overrides(w.Context);
        var a = new ColliderId(1);
        var b = new ColliderId(2);
        // A is about layer 2 only; the pair is with layer 1, so it does not count.
        o.Set(a, new LayerOverride(Bit(2), Bit(2), 5));
        Assert.True(o.Collides(w.Context.Layers, a, 0, b, 1));
        w.Context.Layers.SetCollides(0, 1, false);
        Assert.False(o.Collides(w.Context.Layers, a, 0, b, 1));
        // B mentions it, A does not: B alone decides.
        o.Set(b, new LayerOverride(Bit(0), 0, 0));
        Assert.True(o.Collides(w.Context.Layers, a, 0, b, 1));
    }

    [Fact]
    public void BothDecideSameThatWins()
    {
        using var w = new TestWorld();
        var o = Overrides(w.Context);
        var a = new ColliderId(1);
        var b = new ColliderId(2);
        o.Set(a, new LayerOverride(Bit(1), 0, 0));
        o.Set(b, new LayerOverride(Bit(0), 0, 0));
        Assert.True(o.Collides(w.Context.Layers, a, 0, b, 1));
        o.Set(a, new LayerOverride(0, Bit(1), 0));
        o.Set(b, new LayerOverride(0, Bit(0), 0));
        Assert.False(o.Collides(w.Context.Layers, a, 0, b, 1));
    }

    [Fact]
    public void BothDecideDifferentlyHigherPriorityWins()
    {
        using var w = new TestWorld();
        var o = Overrides(w.Context);
        var a = new ColliderId(1);
        var b = new ColliderId(2);
        var includeA = new LayerOverride(Bit(1), 0, 10);
        var excludeB = new LayerOverride(0, Bit(0), 5);
        o.Set(a, includeA);
        o.Set(b, excludeB);
        // A includes (priority 10) over B's exclude (priority 5).
        Assert.True(o.Collides(w.Context.Layers, a, 0, b, 1));
        // Raise B above A: B's exclude now wins.
        o.Set(b, new LayerOverride(0, Bit(0), 20));
        Assert.False(o.Collides(w.Context.Layers, a, 0, b, 1));
        // Same priorities give false, whichever way round.
        o.Set(b, new LayerOverride(0, Bit(0), 10));
        Assert.False(o.Collides(w.Context.Layers, a, 0, b, 1));
        o.Set(a, new LayerOverride(0, Bit(1), 5));
        o.Set(b, new LayerOverride(Bit(0), 0, 5));
        Assert.False(o.Collides(w.Context.Layers, a, 0, b, 1));
    }

    [Fact]
    public void DefaultSetRemovesAndCountTracks()
    {
        using var w = new TestWorld();
        var o = Overrides(w.Context);
        var a = new ColliderId(1);
        var b = new ColliderId(2);
        Assert.Equal(default, o.Get(a));
        o.Set(a, new LayerOverride(Bit(1), 0, 1));
        Assert.Equal(1, o.Count);
        o.Set(a, new LayerOverride(0, Bit(1), 2));
        Assert.Equal(1, o.Count);
        Assert.Equal(new LayerOverride(0, Bit(1), 2), o.Get(a));
        o.Set(a, default);
        Assert.Equal(0, o.Count);
        Assert.Equal(default, o.Get(a));
        // Removing an already absent entry is a no-op for the count.
        o.Set(a, default);
        Assert.Equal(0, o.Count);
        o.Set(a, new LayerOverride(Bit(1), 0, 1));
        o.Set(b, new LayerOverride(0, Bit(0), 1));
        Assert.Equal(2, o.Count);
        o.Forget(a);
        Assert.Equal(1, o.Count);
        Assert.Equal(default, o.Get(a));
        o.Forget(a);
        Assert.Equal(1, o.Count);
        o.Forget(new ColliderId(0));
        Assert.Equal(1, o.Count);
    }

    [Fact]
    public void ReleasedIdsOverrideDoesNotApplyToNextColliderInSlot()
    {
        using var w = new TestWorld();
        var table = new ColliderTable(64);
        using var ignored = new IgnoredPairs(w.Context);
        var a = new ColliderId(1);
        var b = new ColliderId(2);
        ColliderId first = table.Allocate(in SurfaceMaterial.Default, 1);
        ignored.Overrides.Set(first, new LayerOverride(0, Bit(0), 0));
        // Released without forgetting through IgnoredPairs: the stale entry stays.
        table.Release(first);
        ColliderId second = table.Allocate(in SurfaceMaterial.Default, 1);
        Assert.Equal(first.Value & 0xFFFFFu, second.Value & 0xFFFFFu);
        Assert.NotEqual(first.Value, second.Value);
        // The new collider in the same slot is unaffected: the matrix decides.
        Assert.True(ignored.Overrides.Collides(w.Context.Layers, a, 0, second, 1));
        // But the stale id still reports its own override.
        Assert.Equal(new LayerOverride(0, Bit(0), 0), ignored.Overrides.Get(first));
    }

    [Fact]
    public void CollidesAllocatesNothing()
    {
        using var w = new TestWorld();
        var o = Overrides(w.Context);
        var a = new ColliderId(1);
        var b = new ColliderId(2);
        o.Set(a, new LayerOverride(Bit(1), 0, 1));
        o.Set(b, new LayerOverride(0, Bit(0), 2));
        // Warm up so any lazy state is settled.
        for (int i = 0; i < 1000; i++) o.Collides(w.Context.Layers, a, 0, b, 1);
        bool result = false;
        long allocated = Allocations.Steady(() =>
        {
            for (int i = 0; i < 100_000; i++) result = o.Collides(w.Context.Layers, a, 0, b, 1);
        });
        Assert.False(result);
        Assert.Equal(0, allocated);
    }

    [Fact]
    public void BallFallsThroughFloorItExcludes()
    {
        using var w = new TestWorld();
        var table = new ColliderTable(64);
        w.Context.Colliders.Table = table;
        ColliderId ballCollider = table.Allocate(in SurfaceMaterial.Default, 0);
        ColliderId floorCollider = table.Allocate(in SurfaceMaterial.Default, 1);
        using var ignored = new IgnoredPairs(w.Context);
        // All bodies ride on Jolt layer 0, so this filter is the only thing deciding.
        ignored.Overrides.Set(ballCollider, new LayerOverride(0, Bit(1), 0));
        w.Box(floorCollider, new Vector3(5, 0.5f, 5), new Vector3(0, 0, 0));
        var ball = w.Ball(ballCollider, 0.5f, new Vector3(0, 2.2f, 0));
        w.Step(120);
        Assert.True(w.PositionOf(ball).Y < -2f, $"ball should fall through, y={w.PositionOf(ball).Y}");
    }

    [Fact]
    public void BallLandsOnFloorTheMatrixForbidsButBallIncludes()
    {
        using var w = new TestWorld();
        var table = new ColliderTable(64);
        w.Context.Colliders.Table = table;
        ColliderId ballCollider = table.Allocate(in SurfaceMaterial.Default, 0);
        ColliderId floorCollider = table.Allocate(in SurfaceMaterial.Default, 1);
        w.Context.Layers.SetCollides(0, 1, false);
        using var ignored = new IgnoredPairs(w.Context);
        ignored.Overrides.Set(ballCollider, new LayerOverride(Bit(1), 0, 0));
        w.Box(floorCollider, new Vector3(5, 0.5f, 5), new Vector3(0, 0, 0));
        var ball = w.Ball(ballCollider, 0.5f, new Vector3(0, 2.2f, 0));
        w.Step(200);
        Assert.InRange(w.PositionOf(ball).Y, 0.93f, 1.05f);
    }

    [Fact]
    public void ChangingBetweenStepsTakesEffectOnceAwake()
    {
        using var w = new TestWorld();
        var table = new ColliderTable(64);
        w.Context.Colliders.Table = table;
        ColliderId ballCollider = table.Allocate(in SurfaceMaterial.Default, 0);
        ColliderId floorCollider = table.Allocate(in SurfaceMaterial.Default, 1);
        using var ignored = new IgnoredPairs(w.Context);
        w.Box(floorCollider, new Vector3(5, 0.5f, 5), new Vector3(0, 0, 0));
        var ball = w.Ball(ballCollider, 0.5f, new Vector3(0, 2.2f, 0));
        w.Step(200);
        Assert.InRange(w.PositionOf(ball).Y, 0.93f, 1.05f);
        Assert.True(w.IsAtRest(ball));
        // Change the override between steps and wake the ball.
        ignored.Overrides.Set(ballCollider, new LayerOverride(0, Bit(1), 0));
        w.Wake(ball);
        w.Step(120);
        Assert.True(w.PositionOf(ball).Y < -2f, $"ball should fall after the change, y={w.PositionOf(ball).Y}");
    }
}
