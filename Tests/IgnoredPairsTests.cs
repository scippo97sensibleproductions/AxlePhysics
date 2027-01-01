using System;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

public sealed unsafe class IgnoredPairsTests
{
    const float Dt = 0.02f;

    [Fact]
    public void BallFallsThroughIgnoredBoxAndLandsOnOther()
    {
        using var w = new TestWorld();
        w.Box(new(3), new(5, 0.5f, 5), new(0, 0, 0));
        w.Box(new(4), new(5, 0.5f, 5), new(0, -2.5f, 0));
        var ball = w.Ball(new(2), 0.5f, new(0, 2.2f, 0));
        using var ignored = new IgnoredPairs(w.Context);
        ignored.Set(new(2), new(3), true);
        Assert.True(ignored.IsIgnored(new(2), new(3)));
        for (int i = 0; i < 200; i++) w.Step();
        Assert.InRange(w.PositionOf(ball).Y, -1.95f, -1.42f);
    }

    [Fact]
    public void UnIgnoringMakesItLandAgain()
    {
        using var w = new TestWorld();
        var top = w.Box(new(3), new(5, 0.5f, 5), new(0, 0, 0));
        var ball = w.Ball(new(2), 0.5f, new(0, 4, 0));
        using var ignored = new IgnoredPairs(w.Context);
        ignored.Set(new(2), new(3), true);
        w.Step(10);
        ignored.Set(new(2), new(3), false);
        Assert.False(ignored.IsIgnored(new(2), new(3)));
        Assert.Equal(0, ignored.Count);
        // Give it a fresh fall from above the box so the re-enabled pair is exercised.
        JoltPhysics.BodyInterface_SetPosition(w.Context.Bodies, ball.Value, new Vector3(0, 4, 0).ToRVec3(), Activation.Activate);
        JoltPhysics.BodyInterface_SetLinearVelocity(w.Context.Bodies, ball.Value, Vector3.Zero.ToVec3());
        Assert.Equal(new ColliderId(3), w.Context.Colliders.Resolve(top, 0));
        w.Step(200);
        Assert.InRange(w.PositionOf(ball).Y, 0.93f, 1.05f);
    }

    [Fact]
    public void CompoundIgnoredFirstChildIsPassableAndSecondLands()
    {
        using var w = new TestWorld();
        var compound = BuildTwoPartCompound(w);
        var ball = w.Ball(new(2), 0.5f, new(0, 2.2f, 0));
        using var ignored = new IgnoredPairs(w.Context);
        ignored.Set(new(2), new(10), true);
        w.Step(200);
        Assert.InRange(w.PositionOf(ball).Y, -1.05f, -0.93f);
    }

    [Fact]
    public void CompoundIgnoredSecondChildIsPassableAndFirstLands()
    {
        using var w = new TestWorld();
        var compound = BuildTwoPartCompound(w);
        var ball = w.Ball(new(2), 0.5f, new(0, 2.2f, 0));
        using var ignored = new IgnoredPairs(w.Context);
        ignored.Set(new(2), new(11), true);
        w.Step(200);
        Assert.InRange(w.PositionOf(ball).Y, 0.93f, 1.05f);
    }

    [Fact]
    public void OrderOfAAndBDoesNotMatter()
    {
        using var w = new TestWorld();
        w.Box(new(3), new(5, 0.5f, 5), new(0, 0, 0));
        var ball = w.Ball(new(2), 0.5f, new(0, 2.2f, 0));
        using var ignored = new IgnoredPairs(w.Context);
        ignored.Set(new(3), new(2), true);
        Assert.True(ignored.IsIgnored(new(2), new(3)));
        Assert.True(ignored.IsIgnored(new(3), new(2)));
        Assert.Equal(1, ignored.Count);
        w.Step(120);
        Assert.True(w.PositionOf(ball).Y < -2);
    }

    [Fact]
    public void ForgetClearsAllPairsForACollider()
    {
        using var w = new TestWorld();
        using var ignored = new IgnoredPairs(w.Context);
        ignored.Set(new(2), new(3), true);
        ignored.Set(new(2), new(4), true);
        ignored.Set(new(4), new(5), true);
        ignored.Set(new(2), new(3), true); // duplicate is a no-op for count
        Assert.Equal(3, ignored.Count);
        ignored.Forget(new(2));
        Assert.False(ignored.IsIgnored(new(2), new(3)));
        Assert.False(ignored.IsIgnored(new(2), new(4)));
        Assert.True(ignored.IsIgnored(new(4), new(5)));
        Assert.Equal(1, ignored.Count);
        ignored.Forget(new(4));
        Assert.Equal(0, ignored.Count);
        Assert.False(ignored.IsIgnored(new(4), new(5)));
    }

    [Fact]
    public void WorksWithEightWorkersAndThreeHundredBalls()
    {
        using var w = new TestWorld(workers: 8);
        // Ground at y=-2.5 (top -2), ignored floor at y=0 (top 0.5).
        w.Box(new(3), new(200, 0.5f, 200), new(0, 0, 0));
        w.Box(new(4), new(200, 0.5f, 200), new(0, -2.5f, 0));
        var balls = new BodyId[300];
        for (int i = 0; i < balls.Length; i++)
        {
            int gx = i % 20, gz = i / 20;
            balls[i] = w.Ball(new((uint)(100 + i)), 0.5f, new(-9.5f + gx, 2.2f, -7.5f + gz));
            ignoredSet(w, balls[i], i);
        }
        static void ignoredSet(TestWorld world, BodyId b, int i) { /* replaced below via field */ }
        // Materialize the ignore set through a dedicated instance sharing the same world.
        // (The loop above only places bodies; the filter below is the real one.)
        using var ignored = new IgnoredPairs(w.Context);
        for (int i = 0; i < balls.Length; i++) ignored.Set(new((uint)(100 + i)), new(3), true);
        w.Step(200);
        bool allDown = true;
        for (int i = 0; i < balls.Length; i++)
        {
            float y = w.PositionOf(balls[i]).Y;
            if (y < -2.0f || y > -1.42f) allDown = false;
        }
        Assert.True(allDown);
    }

    static BodyId BuildTwoPartCompound(TestWorld w)
    {
        // Index 0: top slab centred at y=top*0.5, half height 0.5, spans y in [-0.5, 0.5] relative to body origin.
        // Index 1: lower slab centred 2 below, spans y in [-2.5, -1.5].
        // Child 0 (id 10) is the upper slab; child 1 (id 11) is the lower slab.
        // The brief's phrasing ("only the ignored part is passable") means: when 10 is ignored
        // the ball passes the top and lands on the bottom (rest ~ -1.0, checked loosely);
        // when 11 is ignored the ball lands on the top (rest ~ 1.0).
        var sub = stackalloc CompoundShapeSubShape[2];
        sub[0] = new CompoundShapeSubShape
        {
            Position = new Vector3(0, 0, 0).ToVec3(),
            Rotation = Quaternion.Identity.ToQuat(),
            Shape = JoltPhysics.BoxShape_Create(new Vector3(5, 0.5f, 5).ToVec3(), 0.02f),
            UserData = 0
        };
        sub[1] = new CompoundShapeSubShape
        {
            Position = new Vector3(0, -2, 0).ToVec3(),
            Rotation = Quaternion.Identity.ToQuat(),
            Shape = JoltPhysics.BoxShape_Create(new Vector3(5, 0.5f, 5).ToVec3(), 0.02f),
            UserData = 1
        };
        IntPtr compound = JoltPhysics.StaticCompoundShape_Create(sub, 2);
        Assert.NotEqual(IntPtr.Zero, compound);
        var body = w.Add(new(10), compound, Vector3.Zero, BodyKind.Static);
        w.Context.Colliders.Set(body, compound, new[] { new ColliderId(10), new ColliderId(11) });
        // Sanity: resolve both children back.
        Assert.Equal(new ColliderId(10), w.Context.Colliders.Resolve(body, 0));
        uint rem;
        uint idx1 = JoltPhysics.CompoundShape_GetSubShapeIndexFromID(compound, 1, &rem);
        Assert.Equal(1u, idx1);
        Assert.Equal(new ColliderId(11), w.Context.Colliders.Resolve(body, 1));
        return body;
    }
}
