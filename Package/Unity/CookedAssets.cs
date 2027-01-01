using System;
using System.Collections.Generic;
using UnityEngine;
using NVector3 = System.Numerics.Vector3;
namespace AxlePhysics.Unity;

/// <summary>The bookkeeping meshes and terrains share: which asset, scale and kind is started, failed or cooked.</summary>
internal sealed class CookedAssets(string label)
{
    ShapeCache _cache = new();
    readonly HashSet<ShapeKey> _started = new();
    readonly HashSet<ShapeKey> _failed = new();
    readonly Dictionary<ulong, long> _versions = new();
    readonly Dictionary<long, List<ShapeKey>> _keysByVersion = new();
    readonly HashSet<ulong> _reported = new();
    long _nextVersion = 1;

    public ShapeKey KeyOf(ulong asset, NVector3 scale, bool convex)
    {
        if (!_versions.TryGetValue(asset, out long version))
        {
            version = _nextVersion++;
            _versions[asset] = version;
        }
        var key = new ShapeKey(version, scale, convex);
        if (!_started.Contains(key) && !_failed.Contains(key))
        {
            if (!_keysByVersion.TryGetValue(version, out var list))
            {
                list = new List<ShapeKey>();
                _keysByVersion[version] = list;
            }
            if (!list.Contains(key)) list.Add(key);
        }
        return key;
    }

    public bool IsFailed(ShapeKey key) => _failed.Contains(key);

    public void Fail(ShapeKey key) => _failed.Add(key);

    public bool Start(ShapeKey key) => !_failed.Contains(key) && _started.Add(key);

    public void Cook(ShapeKey key, Func<IntPtr> cook) => _cache.GetOrCook(key, cook);

    public bool TryGet(ShapeKey key, Func<IntPtr> cook, out IntPtr shape, out Exception error)
    {
        shape = IntPtr.Zero;
        error = null;
        if (_failed.Contains(key)) return false;
        try
        {
            shape = _cache.GetNow(key, cook);
            ShapeTools.AddRef(shape);
            return true;
        }
        catch (Exception e)
        {
            _failed.Add(key);
            error = e;
            return false;
        }
    }

    public void Invalidate(ulong asset)
    {
        if (_versions.TryGetValue(asset, out long oldVersion))
        {
            _versions[asset] = _nextVersion++;
            if (_keysByVersion.TryGetValue(oldVersion, out var keys))
            {
                _keysByVersion.Remove(oldVersion);
                foreach (ShapeKey k in keys)
                {
                    _cache.Remove(k);
                    _started.Remove(k);
                    _failed.Remove(k);
                }
            }
        }
        else
        {
            _versions[asset] = _nextVersion++;
        }
    }

    public void ReportOnce(ulong asset, string message)
    {
        if (!_reported.Add(asset)) return;
        Debug.LogError($"{label}: {message}.");
    }

    public void Clear()
    {
        _cache.Dispose();
        _cache = new ShapeCache();
        _started.Clear();
        _failed.Clear();
        _versions.Clear();
        _keysByVersion.Clear();
        _reported.Clear();
        // Versions keep counting up: a key from before Clear must never name a new asset.
    }
}
