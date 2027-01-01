using System;
using System.Numerics;
using System.Threading;
using System.Threading.Tasks;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Per-collider bodies and layer 0, joints that let a partner go, cooks that outlive their entry, interpolation without garbage.</summary>
public sealed class ReviewFixesTests
{
    static BodyId Box(PhysicsWorld world, Vector3 position, BodyKind kind, int layer)
    {
        IntPtr shape = PrimitiveShapes.Box(Vector3.One);
        BodyDesc desc = BodyDesc.Default;
        desc.Shape = shape; desc.Kind = kind; desc.Layer = layer; desc.Pose = new Pose(position, Quaternion.Identity);
        BodyId body = world.Bodies.Create(desc, IntPtr.Zero, new[] { world.Colliders.Allocate(SurfaceMaterial.Default, 3, false) });
        ShapeTools.Release(shape);
        return body;
    }

    [Theory]
    [InlineData(LayerMatrix.PerCollider, true)]
    [InlineData(0, false)]
    public void SwitchingLayerZeroOffSparesBodiesThatDecidePerCollider(int layer, bool held)
    {
        using var world = new PhysicsWorld();
        world.Context.Layers.SetCollides(0, 0, false);
        Box(world, Vector3.Zero, BodyKind.Static, layer);
        BodyId box = Box(world, new Vector3(0f, 1f, 0f), BodyKind.Dynamic, layer);
        for (int i = 0; i < 60; i++) world.Step(1f / 60f);
        Assert.Equal(held, world.Bodies.GetPose(box).Position.Y > 0.9f);
    }

    [Fact]
    public void RemovingAllJointsWakesThePartner()
    {
        using var world = new PhysicsWorld();
        BodyId anchor = Box(world, new Vector3(0f, 5f, 0f), BodyKind.Static, 0), box = Box(world, new Vector3(0f, 2f, 0f), BodyKind.Dynamic, 0);
        world.Joints.Create(new JointDesc { BodyA = anchor, BodyB = box, FrameA = new Pose(Vector3.Zero, Quaternion.Identity), FrameB = new Pose(Vector3.Zero, Quaternion.Identity), Distance = new DistanceRange(3f, 3f, default) });
        for (int i = 0; i < 200; i++) world.Step(1f / 60f);
        float before = world.Bodies.GetPose(box).Position.Y;
        Assert.InRange(before, 1.9f, 2.1f);
        world.Joints.RemoveAll(anchor);
        for (int i = 0; i < 30; i++) world.Step(1f / 60f);
        Assert.True(world.Bodies.GetPose(box).Position.Y < before - 0.5f);
    }

    [Fact]
    public void DisposeWaitsForTheCookOfARemovedShape()
    {
        using var world = new PhysicsWorld();
        var cache = new ShapeCache();
        var key = new ShapeKey(1, Vector3.One, true);
        bool done = false;
        using var started = new ManualResetEventSlim();
        _ = cache.GetOrCook(key, () => { started.Set(); Thread.Sleep(200); IntPtr s = PrimitiveShapes.Sphere(1f); Volatile.Write(ref done, true); return s; });
        started.Wait();
        cache.Remove(key);
        cache.Dispose();
        Assert.True(Volatile.Read(ref done));
        Assert.Throws<ObjectDisposedException>(() => { cache.GetNow(key, () => PrimitiveShapes.Sphere(1f)); });
    }

    [Fact]
    public void InterpolatingManyBodiesAllocatesNothing()
    {
        var poses = new PoseInterpolator();
        for (int i = 0; i < 2000; i++) poses.Track(new BodyId((uint)i), new Pose(new Vector3(i, 0f, 0f), Quaternion.Identity));
        for (int i = 0; i < 20; i++) poses.Evaluate(0.5f);
        long allocated = Allocations.Steady(() =>
        {
            for (int i = 0; i < 50; i++) poses.Evaluate(0.5f);
        });
        Assert.Equal(0, allocated);
        Assert.Equal(1999f, poses.Results[1999].Position.X);
    }
}
