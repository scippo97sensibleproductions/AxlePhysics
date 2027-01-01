using System;
using System.Numerics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Objects may come and go while the simulation is paused; Jolt must not run out of tree nodes meanwhile.</summary>
public sealed class AddWithoutStepTests
{
    [Fact]
    public void ManyBodiesComeAndGoWithoutAStep()
    {
        using var w = new PhysicsWorld(new WorldSettings { WorkerThreads = 0, MaxBodies = 1024 });
        BodyDesc desc = BodyDesc.Default;
        desc.Shape = PrimitiveShapes.Box(Vector3.One);
        desc.Kind = BodyKind.Static;
        BodyId kept = w.Bodies.Create(desc, IntPtr.Zero, new[] { new ColliderId(1) });
        desc.Kind = BodyKind.Dynamic;
        desc.Pose = new Pose(new Vector3(50f, 0f, 0f), Quaternion.Identity);
        var ids = new[] { new ColliderId(2) };
        for (int i = 0; i < 20000; i++) w.DestroyBody(w.Bodies.Create(desc, IntPtr.Zero, ids));
        Assert.Equal(1, w.Bodies.Count);
        Assert.True(RayQueries.Raycast(w.Context, new Vector3(0f, 5f, 0f), -Vector3.UnitY, 10f, QueryFilter.Everything, out RayHit hit));
        Assert.Equal(kept, hit.Body);
        w.Step(0.02f);
    }
}
