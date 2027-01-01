using System;
using System.Collections.Generic;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>WorldSnapshot: save/restore replays bit-identically, including through CopyTo/Load into a second snapshot on the same world.</summary>
public sealed class WorldSnapshotTests : IDisposable
{
    readonly TestWorld _world = new(workers: 8);
    readonly List<BodyId> _balls = new();
    readonly WorldSnapshot _snapshot;

    public WorldSnapshotTests()
    {
        // Ground plus twenty balls: the first five stacked, the rest falling at different offsets.
        _world.Box(new ColliderId(1), new Vector3(30, 1, 30), new Vector3(0, -1, 0));
        for (int i = 0; i < 20; i++)
        {
            float x = (i % 5 - 2) * 1.2f, z = (i / 5 - 2) * 1.2f;
            if (i < 5) _balls.Add(_world.Ball(new ColliderId((uint)(100 + i)), 0.5f, new Vector3(0, 0.5f + i * 1.02f, 0)));
            else _balls.Add(_world.Ball(new ColliderId((uint)(100 + i)), 0.5f, new Vector3(x, 8f + i * 0.7f, z)));
        }
        _snapshot = new WorldSnapshot(_world.Context);
    }

    public void Dispose()
    {
        _snapshot.Dispose();
        _world.Dispose();
    }

    (Vector3 Pos, Quaternion Rot)[] Poses()
    {
        var poses = new (Vector3, Quaternion)[_balls.Count];
        for (int i = 0; i < _balls.Count; i++)
        {
            RVec3 p = JoltPhysics.BodyInterface_GetPosition(_world.Context.Bodies, _balls[i].Value);
            Quaternion q = JoltPhysics.BodyInterface_GetRotation(_world.Context.Bodies, _balls[i].Value).ToNumerics();
            poses[i] = (p.ToNumerics(), q);
        }
        return poses;
    }

    static void AssertBitIdentical((Vector3 Pos, Quaternion Rot)[] a, (Vector3 Pos, Quaternion Rot)[] b)
    {
        Assert.Equal(a.Length, b.Length);
        for (int i = 0; i < a.Length; i++)
        {
            Assert.True(BitConverter.SingleToInt32Bits(a[i].Pos.X) == BitConverter.SingleToInt32Bits(b[i].Pos.X), $"ball {i} pos X");
            Assert.True(BitConverter.SingleToInt32Bits(a[i].Pos.Y) == BitConverter.SingleToInt32Bits(b[i].Pos.Y), $"ball {i} pos Y");
            Assert.True(BitConverter.SingleToInt32Bits(a[i].Pos.Z) == BitConverter.SingleToInt32Bits(b[i].Pos.Z), $"ball {i} pos Z");
            Assert.True(BitConverter.SingleToInt32Bits(a[i].Rot.X) == BitConverter.SingleToInt32Bits(b[i].Rot.X), $"ball {i} rot X");
            Assert.True(BitConverter.SingleToInt32Bits(a[i].Rot.Y) == BitConverter.SingleToInt32Bits(b[i].Rot.Y), $"ball {i} rot Y");
            Assert.True(BitConverter.SingleToInt32Bits(a[i].Rot.Z) == BitConverter.SingleToInt32Bits(b[i].Rot.Z), $"ball {i} rot Z");
            Assert.True(BitConverter.SingleToInt32Bits(a[i].Rot.W) == BitConverter.SingleToInt32Bits(b[i].Rot.W), $"ball {i} rot W");
        }
    }

    [Fact]
    public void SaveStepRestoreStepIsBitIdentical()
    {
        _snapshot.Save();
        Assert.True(_snapshot.Size > 0);
        _world.Step(60);
        var expected = Poses();
        Assert.True(_snapshot.Restore());
        _world.Step(60);
        AssertBitIdentical(expected, Poses());
    }

    [Fact]
    public void CopyToLoadIntoSecondSnapshotIsBitIdentical()
    {
        _snapshot.Save();
        byte[] bytes = new byte[_snapshot.Size];
        int n = _snapshot.CopyTo(bytes);
        Assert.Equal(_snapshot.Size, n);
        Assert.Equal((long)n, _snapshot.Size);
        using var second = new WorldSnapshot(_world.Context);
        second.Load(bytes);
        Assert.Equal(_snapshot.Size, second.Size);
        _world.Step(60);
        var expected = Poses();
        Assert.True(second.Restore());
        _world.Step(60);
        AssertBitIdentical(expected, Poses());
    }

    [Fact]
    public void RestoreTwiceWorks()
    {
        _snapshot.Save();
        _world.Step(60);
        var expected = Poses();
        Assert.True(_snapshot.Restore());
        _world.Step(60);
        AssertBitIdentical(expected, Poses());
        Assert.True(_snapshot.Restore());
        _world.Step(60);
        AssertBitIdentical(expected, Poses());
    }

    [Fact]
    public void RestoreWithoutSaveThrows()
    {
        using var fresh = new WorldSnapshot(_world.Context);
        Assert.Throws<InvalidOperationException>(() => fresh.Restore());
    }

    [Fact]
    public void CopyToTooSmallThrows()
    {
        _snapshot.Save();
        byte[] small = new byte[Math.Max(0, (int)_snapshot.Size - 1)];
        Assert.Throws<ArgumentException>(() => _snapshot.CopyTo(small));
    }

    [Fact]
    public void CopyToWithoutSaveReturnsZero()
    {
        using var fresh = new WorldSnapshot(_world.Context);
        Assert.Equal(0, fresh.Size);
        Assert.Equal(0, fresh.CopyTo(new byte[16]));
    }
}
