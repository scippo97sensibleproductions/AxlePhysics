using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using UnityEngine;
using NVector3 = System.Numerics.Vector3;
namespace AxlePhysics.Unity;

/// <summary>Turns Unity terrain data into shared physics shapes, cooked on worker threads.</summary>
internal static class TerrainCooking
{
    static readonly CookedAssets _assets = new("TerrainCollider");
    static readonly HashSet<ulong> _allHoles = new();

    /// <summary>Main thread. Copies the heights and holes and starts cooking if this version is not cooked yet.</summary>
    public static void Prewarm(TerrainData data)
    {
        _ = PhysicsRuntime.World;
        if (data == null) return;
        ShapeKey key = _assets.KeyOf(EntityId.ToULong(data.GetEntityId()), data.size.ToCore(), false);
        if (!_assets.Start(key)) return;
        var ground = Read(data);
        if (ground != null) _assets.Cook(key, ground);
    }

    /// <summary>Main thread. Waits if needed. Adds one reference for the caller; zero when the terrain cannot be used.</summary>
    public static IntPtr Get(TerrainData data)
    {
        if (data == null) return IntPtr.Zero;
        ulong id = EntityId.ToULong(data.GetEntityId());
        ShapeKey key = _assets.KeyOf(id, data.size.ToCore(), false);
        if (_assets.IsFailed(key)) return IntPtr.Zero;
        if (_allHoles.Contains(id)) return IntPtr.Zero;
        _ = PhysicsRuntime.World;
        Func<IntPtr> cook = null;
        if (_assets.Start(key))
        {
            cook = Read(data);
            if (cook == null) return IntPtr.Zero;
        }
        if (_assets.TryGet(key, cook ?? (() => Read(data)?.Invoke() ?? IntPtr.Zero), out IntPtr shape, out Exception error))
            return shape;
        ReportOnce(data, $"could not be cooked: {error.Message}");
        return IntPtr.Zero;
    }

    /// <summary>Main thread. The heightmap changed: the next Get cooks again. Also clears failures for the terrain.</summary>
    public static void Invalidate(TerrainData data)
    {
        if (data == null) return;
        ulong id = EntityId.ToULong(data.GetEntityId());
        _assets.Invalidate(id);
        _allHoles.Remove(id);
    }

    public static void Clear()
    {
        _assets.Clear();
        _allHoles.Clear();
    }

    // Main thread. The returned cook runs anywhere; null when everything is a hole. Unity hands out fresh arrays, so nothing is copied again.
    static Func<IntPtr> Read(TerrainData data)
    {
        int samples = data.heightmapResolution, cells = data.holesResolution;
        float[,] heights = data.GetHeights(0, 0, samples, samples);
        bool[,] solid = data.GetHoles(0, 0, cells, cells);
        bool holes = Flat(solid).Contains(false);
        if (holes && !Flat(solid).Contains(true))
        {
            _allHoles.Add(EntityId.ToULong(data.GetEntityId()));
            return null;
        }
        NVector3 size = data.size.ToCore();
        return () => TerrainShapes.Ground(Flat(heights), samples, size, holes ? Flat(solid) : default);
    }

    static ReadOnlySpan<T> Flat<T>(T[,] values) => MemoryMarshal.CreateReadOnlySpan(ref values[0, 0], values.Length);

    static void ReportOnce(TerrainData data, string reason)
    {
        ulong id = data == null ? 0UL : EntityId.ToULong(data.GetEntityId());
        string name = data == null ? "<null terrain>" : $"'{data.name}'";
        _assets.ReportOnce(id, $"terrain data {name} {reason}");
    }
}
