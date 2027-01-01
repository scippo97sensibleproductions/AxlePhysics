using System;
using System.Numerics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>A scene with more contacts than the world has room for goes on and says what was missing.</summary>
public sealed class OutOfRoomTests
{
    [Fact]
    public void AStepWithTooManyContactsGoesOnAndSaysSo()
    {
        using var w = new PhysicsWorld(new WorldSettings { WorkerThreads = 0, MaxContacts = 64 });
        BodyDesc desc = BodyDesc.Default;
        desc.Shape = PrimitiveShapes.Box(new Vector3(200f, 1f, 100f));
        desc.Kind = BodyKind.Static;
        w.Bodies.Create(desc, IntPtr.Zero, new[] { new ColliderId(1) });
        w.Step(0.02f);
        Assert.Null(w.Context.OutOfRoom);

        desc.Shape = PrimitiveShapes.Box(Vector3.One * 0.5f);
        desc.Kind = BodyKind.Dynamic;
        BodyId last = default;
        for (int i = 0; i < 400; i++)
        {
            desc.Pose = new Pose(new Vector3(i % 20 * 3f - 30f, 0.74f, i / 20 * 3f - 30f), Quaternion.Identity);
            last = w.Bodies.Create(desc, IntPtr.Zero, new[] { new ColliderId((uint)(2 + i)) });
        }
        w.Step(0.02f);
        Assert.NotNull(w.Context.OutOfRoom);
        desc.Pose = new Pose(new Vector3(0f, 50f, 0f), Quaternion.Identity);
        BodyId falling = w.Bodies.Create(desc, IntPtr.Zero, new[] { new ColliderId(1000) });
        for (int i = 0; i < 10; i++) w.Step(0.02f);
        Assert.True(w.Bodies.GetPose(falling).Position.Y < 50f);
    }
}
