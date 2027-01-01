using System;
using System.Collections.Generic;
using Unity.Collections;
using UnityEngine;
using UnityEngine.LowLevel;
using UnityEngine.Rendering;
using Xunit;

namespace AxlePhysics.Unity.Tests;

/// <summary>The fake engine half: frame stepping, the player loop, mesh data, native arrays.</summary>
public sealed class FakeEngineTests
{
    sealed class Recorder : MonoBehaviour
    {
        public readonly List<string> Events = new();
        public void FixedUpdate() => Events.Add("FixedUpdate");
        public void Update() => Events.Add("Update");
    }

    [Fact]
    public void FrameRunsFixedTwiceAndUpdateOnceInOrder()
    {
        FakeEngine.Reset();
        var go = new GameObject("recorder");
        var recorder = go.AddComponent<Recorder>();
        FakeEngine.Frame(0.05f);
        Assert.Equal(new[] { "FixedUpdate", "FixedUpdate", "Update" }, recorder.Events);
        Assert.Equal(0.05f, Time.time, 5);
        Assert.Equal(0.04f, Time.fixedTime, 5);
        Assert.Equal(0.02f, Time.fixedDeltaTime, 5);
    }

    [Fact]
    public void ReplacedLoopSystemIsCalledInstead()
    {
        FakeEngine.Reset();
        var order = new List<string>();
        var loop = PlayerLoop.GetCurrentPlayerLoop();
        loop.subSystemList = new[]
        {
            MakePhase(typeof(UnityEngine.PlayerLoop.EarlyUpdate), () => order.Add("early")),
            MakePhase(typeof(UnityEngine.PlayerLoop.FixedUpdate), () => order.Add("fixed")),
            MakePhase(typeof(UnityEngine.PlayerLoop.PreUpdate), () => order.Add("pre")),
            MakePhase(typeof(UnityEngine.PlayerLoop.Update), () => order.Add("update")),
        };
        PlayerLoop.SetPlayerLoop(loop);
        FakeEngine.Frame(0.05f);
        Assert.Equal(new[] { "early", "fixed", "fixed", "pre", "update" }, order);
    }

    static PlayerLoopSystem MakePhase(Type phase, PlayerLoopSystem.UpdateFunction fn) =>
        new() { type = phase, subSystemList = new[] { new PlayerLoopSystem { type = phase, updateDelegate = fn } } };

    [Fact]
    public void MeshDataCopiesVerticesAndIndices()
    {
        FakeEngine.Reset();
        var mesh = new Mesh
        {
            vertices = new[] { new Vector3(0, 0, 0), new Vector3(1, 0, 0), new Vector3(0, 1, 0) },
        };
        mesh.triangles = new[] { 0, 1, 2 };
        mesh.AddSubMesh(new[] { 2, 1, 0 }, MeshTopology.Lines);
        using (var data = Mesh.AcquireReadOnlyMeshData(mesh))
        {
            Assert.Equal(1, data.Length);
            var md = data[0];
            Assert.Equal(3, md.vertexCount);
            Assert.Equal(2, md.subMeshCount);
            Assert.Equal(MeshTopology.Triangles, md.GetSubMesh(0).topology);
            Assert.Equal(3, md.GetSubMesh(0).indexCount);
            Assert.Equal(MeshTopology.Lines, md.GetSubMesh(1).topology);
            var vertices = new NativeArray<Vector3>(md.vertexCount, Allocator.Temp);
            try
            {
                md.GetVertices(vertices);
                Assert.Equal(new Vector3(1, 0, 0), vertices[1]);
                var indices = new NativeArray<int>(md.GetSubMesh(0).indexCount, Allocator.Temp);
                try
                {
                    md.GetIndices(indices, 0, true);
                    Assert.Equal(new[] { 0, 1, 2 }, indices.ToArray());
                }
                finally { indices.Dispose(); }
            }
            finally { vertices.Dispose(); }
        }
        var tooSmall = new NativeArray<Vector3>(1, Allocator.Temp);
        try
        {
            using var data = Mesh.AcquireReadOnlyMeshData(mesh);
            Assert.Throws<ArgumentException>(() => data[0].GetVertices(tooSmall));
        }
        finally { tooSmall.Dispose(); }
        Assert.Equal(0, NativeMemory.Live);
    }

    [Fact]
    public void CopyFromUnequalLengthThrows()
    {
        FakeEngine.Reset();
        var target = new NativeArray<int>(2, Allocator.Temp);
        try
        {
            Assert.Throws<ArgumentException>(() => target.CopyFrom(new[] { 1, 2, 3 }));
            var source = new NativeArray<int>(3, Allocator.Temp);
            try { Assert.Throws<ArgumentException>(() => target.CopyFrom(source)); }
            finally { source.Dispose(); }
            target.CopyFrom(new[] { 7, 8 });
            Assert.Equal(7, target[0]);
        }
        finally { target.Dispose(); }
        Assert.Equal(0, NativeMemory.Live);
    }

    [Fact]
    public void LiveCountReturnsToZero()
    {
        FakeEngine.Reset();
        var arrays = new NativeArray<int>[4];
        for (int i = 0; i < arrays.Length; i++) arrays[i] = new NativeArray<int>(i + 1, Allocator.Persistent);
        var transforms = new UnityEngine.Jobs.TransformAccessArray(2, 0);
        Assert.Equal(5, NativeMemory.Live);
        for (int i = 0; i < arrays.Length; i++) arrays[i].Dispose();
        transforms.Dispose();
        Assert.Equal(0, NativeMemory.Live);
    }

    [Fact]
    public void DebugEntriesAreRecorded()
    {
        FakeEngine.Reset();
        Debug.Log("hello");
        Debug.LogError("bad", new GameObject("ctx"));
        Debug.LogException(new InvalidOperationException("boom"));
        Assert.Equal(3, Debug.Entries.Count);
        Assert.Equal("Log", Debug.Entries[0].Kind);
        Assert.Equal("hello", Debug.Entries[0].Text);
        Assert.Equal("Error", Debug.Entries[1].Kind);
        Assert.Contains("bad", Debug.Entries[1].Text);
        Assert.Equal("Exception", Debug.Entries[2].Kind);
    }
}
