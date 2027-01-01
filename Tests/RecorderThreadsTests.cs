using System;
using System.Collections.Generic;
using System.Numerics;
using System.Threading;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Two recorders on the same worker threads, merged error reporting, drain order and allocation.</summary>
public sealed class RecorderThreadsTests
{
    sealed class ThrowingModifier : IContactModifier
    {
        readonly string _message;
        public int Calls;
        public ThrowingModifier(string message) => _message = message;
        public void Modify(in ContactRecord contact, ref ContactTuning tuning)
        {
            Interlocked.Increment(ref Calls);
            throw new InvalidOperationException(_message);
        }
    }

    sealed class ThrowingEditor : IContactEditor
    {
        public int Calls;
        public void Edit(ref EditableContact contact)
        {
            Interlocked.Increment(ref Calls);
            throw new InvalidOperationException("editor boom");
        }
    }

    static void BallScene(TestWorld world)
    {
        world.Box(new ColliderId(1), new Vector3(20, 0.5f, 20), new Vector3(0, -0.5f, 0));
        for (int i = 0; i < 120; i++)
        {
            float x = -4.5f + (i % 20) * 0.475f;
            float z = -4.5f + (i / 20) * 0.95f;
            world.Ball(new ColliderId(2), 0.4f, new Vector3(x, 0.65f + (i % 4) * 0.3f, z));
        }
    }

    static List<(BodyId, uint, BodyId, uint)> Keys(List<RemovedContact> removed, List<ContactRecord> contacts)
    {
        var keys = new List<(BodyId, uint, BodyId, uint)>(contacts.Count + removed.Count);
        foreach (var r in removed) keys.Add((r.BodyA, r.SubShapeA, r.BodyB, r.SubShapeB));
        foreach (var c in contacts) keys.Add((c.BodyA, c.SubShapeA, c.BodyB, c.SubShapeB));
        return keys;
    }

    [Fact]
    public void AlternatingWorldsDoNotGrowBuffers()
    {
        using var worldA = new TestWorld(4);
        using var worldB = new TestWorld(4);
        using var recorderA = new ContactRecorder(worldA.Context);
        using var recorderB = new ContactRecorder(worldB.Context);
        BallScene(worldA);
        BallScene(worldB);
        var contacts = new List<ContactRecord>();
        var removed = new List<RemovedContact>();

        for (int i = 0; i < 200; i++)
        {
            worldA.Step();
            recorderA.Drain(contacts, removed);
            contacts.Clear();
            removed.Clear();
            worldB.Step();
            recorderB.Drain(contacts, removed);
            contacts.Clear();
            removed.Clear();
        }

        int countA = recorderA.BufferCount;
        int countB = recorderB.BufferCount;
        Assert.True(countA > 0, "recorder A recorded on no thread");
        Assert.True(countB > 0, "recorder B recorded on no thread");

        for (int i = 0; i < 200; i++)
        {
            worldA.Step();
            recorderA.Drain(contacts, removed);
            contacts.Clear();
            removed.Clear();
            worldB.Step();
            recorderB.Drain(contacts, removed);
            contacts.Clear();
            removed.Clear();
        }

        Assert.Equal(countA, recorderA.BufferCount);
        Assert.Equal(countB, recorderB.BufferCount);
    }

    [Fact]
    public void TwoFailingModifiersGiveFirstErrorOnce()
    {
        using var world = new TestWorld(4);
        using var recorder = new ContactRecorder(world.Context);
        var first = new ThrowingModifier("modifier boom");
        recorder.Modifier = first;
        BallScene(world);
        var contacts = new List<ContactRecord>();
        var removed = new List<RemovedContact>();

        world.Step(30);
        recorder.Drain(contacts, removed);
        Assert.True(first.Calls >= 2, $"modifier calls {first.Calls}");
        Exception kept = recorder.LastModifierError;
        Assert.NotNull(kept);

        world.Step(10);
        recorder.Drain(contacts, removed);
        Assert.Same(kept, recorder.LastModifierError);

        Exception error = recorder.TakeEditorError();
        Assert.Same(kept, error);
        Assert.Equal("modifier boom", error.Message);
        Assert.Null(recorder.TakeEditorError());
        Assert.Null(recorder.LastModifierError);

        recorder.Modifier = null;
        contacts.Clear();
        removed.Clear();
        world.Step(5);
        recorder.Drain(contacts, removed);
        Assert.Null(recorder.TakeEditorError());
    }

    [Fact]
    public void EditorAndModifierErrorsBothComeOut()
    {
        using var world = new PhysicsWorld(new WorldSettings { WorkerThreads = 2 });
        ColliderId floorCollider = world.Colliders.Allocate(in SurfaceMaterial.Default);
        ColliderId boxCollider = world.Colliders.Allocate(in SurfaceMaterial.Default);
        world.Colliders.SetModifiable(floorCollider, true);
        world.Colliders.SetModifiable(boxCollider, true);
        BodyDesc floorDesc = BodyDesc.Default;
        floorDesc.Shape = Evergine.Bindings.JoltPhysics.JoltPhysics.BoxShape_Create(new Vector3(10, 0.5f, 10).ToVec3(), 0.02f);
        floorDesc.Kind = BodyKind.Static;
        floorDesc.Pose = new Pose(new Vector3(0, -0.5f, 0), Quaternion.Identity);
        BodyId floor = world.Bodies.Create(floorDesc, IntPtr.Zero, new[] { floorCollider });
        BodyDesc boxDesc = BodyDesc.Default;
        boxDesc.Shape = Evergine.Bindings.JoltPhysics.JoltPhysics.BoxShape_Create(new Vector3(0.5f, 0.5f, 0.5f).ToVec3(), 0.02f);
        boxDesc.Kind = BodyKind.Dynamic;
        boxDesc.Pose = new Pose(new Vector3(0, 0.6f, 0), Quaternion.Identity);
        boxDesc.AllowSleep = false;
        BodyId box = world.Bodies.Create(boxDesc, IntPtr.Zero, new[] { boxCollider });
        world.Context.Colliders.Refresh(floor);
        world.Context.Colliders.Refresh(box);
        var modifier = new ThrowingModifier("modifier boom");
        world.Modifier = modifier;
        var editor = new ThrowingEditor();
        world.ContactEditor = editor;

        for (int i = 0; i < 20 && (modifier.Calls == 0 || editor.Calls == 0); i++) world.Step(0.02f);
        Assert.True(modifier.Calls > 0, $"modifier calls {modifier.Calls}");
        Assert.True(editor.Calls > 0, $"editor calls {editor.Calls}");

        Exception firstError = world.TakeEditorError();
        Exception secondError = world.TakeEditorError();
        Assert.NotNull(firstError);
        Assert.NotNull(secondError);
        Assert.Equal("editor boom", firstError.Message);
        Assert.Equal("modifier boom", secondError.Message);
        Assert.Null(world.TakeEditorError());
    }

    [Fact]
    public void DrainedOrderEqualsSortedReference()
    {
        using var world = new TestWorld(4);
        using var recorder = new ContactRecorder(world.Context);
        BallScene(world);
        var contacts = new List<ContactRecord>();
        var removed = new List<RemovedContact>();

        for (int step = 0; step < 30; step++)
        {
            world.Step();
            recorder.Drain(contacts, removed);
            var expectedContacts = new List<ContactRecord>(contacts);
            expectedContacts.Sort((a, b) =>
            {
                int c = a.BodyA.Value.CompareTo(b.BodyA.Value);
                if (c != 0) return c;
                c = a.SubShapeA.CompareTo(b.SubShapeA);
                if (c != 0) return c;
                c = a.BodyB.Value.CompareTo(b.BodyB.Value);
                if (c != 0) return c;
                return a.SubShapeB.CompareTo(b.SubShapeB);
            });
            var expectedRemoved = new List<RemovedContact>(removed);
            expectedRemoved.Sort((a, b) =>
            {
                int c = a.BodyA.Value.CompareTo(b.BodyA.Value);
                if (c != 0) return c;
                c = a.SubShapeA.CompareTo(b.SubShapeA);
                if (c != 0) return c;
                c = a.BodyB.Value.CompareTo(b.BodyB.Value);
                if (c != 0) return c;
                return a.SubShapeB.CompareTo(b.SubShapeB);
            });
            Assert.Equal(Keys(expectedRemoved, expectedContacts), Keys(removed, contacts));
            contacts.Clear();
            removed.Clear();
        }
    }

    [Fact]
    public void DrainAllocatesNothingAfterWarmup()
    {
        using var world = new TestWorld(4);
        using var recorder = new ContactRecorder(world.Context);
        BallScene(world);
        var contacts = new List<ContactRecord>(512);
        var removed = new List<RemovedContact>(512);

        world.Step(30);
        for (int warm = 0; warm < 5; warm++)
        {
            world.Step();
            recorder.Drain(contacts, removed);
            contacts.Clear();
            removed.Clear();
        }

        long allocated = Allocations.Steady(() =>
        {
            for (int i = 0; i < 20; i++)
            {
                world.Step();
                recorder.Drain(contacts, removed);
                contacts.Clear();
                removed.Clear();
            }
        });
        Assert.Equal(0, allocated);
    }
}
