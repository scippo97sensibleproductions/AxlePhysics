using System;
using System.Linq;
using UnityEngine;
using Xunit;
[assembly: CollectionBehavior(DisableTestParallelization = true)]
namespace AxlePhysics.Unity.Tests;

/// <summary>Base of every scenario test: an empty scene in Play mode before, no logged errors and no leaked native memory after.</summary>
public abstract class World : IDisposable
{
    protected World()
    {
        FakeEngine.Reset();
        PhysicsLoop.Install();
    }

    /// <summary>Set by tests that provoke an error on purpose.</summary>
    protected bool ErrorsExpected;

    public virtual void Dispose()
    {
        string[] errors = Debug.Entries.Where(e => e.Kind != "Log").Select(e => e.Text).ToArray();
        GameObject.DestroyAll();
        PhysicsRuntime.Shutdown();
        if (!ErrorsExpected) Assert.Empty(errors);
        Assert.Equal(0, global::Unity.Collections.NativeMemory.Live);
    }

    /// <summary>Runs frames of one fixed step each.</summary>
    protected static void Steps(int count) { for (int i = 0; i < count; i++) FakeEngine.Frame(0.02f); }

    protected static BoxCollider Box(string name, Vector3 position, Vector3 size)
    {
        var go = new GameObject(name);
        go.transform.position = position;
        var box = go.AddComponent<BoxCollider>();
        box.size = size;
        return box;
    }

    /// <summary>A 100 m wide floor whose top is at height 0.</summary>
    protected static BoxCollider Floor() => Box("Floor", new Vector3(0, -0.5f, 0), new Vector3(100, 1, 100));

    protected static Rigidbody DynamicBox(string name, Vector3 position, float size = 1f) =>
        Box(name, position, Vector3.one * size).gameObject.AddComponent<Rigidbody>();

    protected static void Near(Vector3 expected, Vector3 actual, float tolerance) =>
        Assert.True((expected - actual).magnitude <= tolerance, $"expected ({expected.x}, {expected.y}, {expected.z}), got ({actual.x}, {actual.y}, {actual.z})");
}
