using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Threading;
using System.Threading.Tasks;
using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>Identifies one cooked shape: mesh, scale and convex-or-not.</summary>
public readonly record struct ShapeKey(long MeshId, Vector3 Scale, bool Convex);

/// <summary>Cooks expensive shapes once and shares them. The cache owns one reference per shape; callers that keep a shape longer must Shape_AddRef it.</summary>
public sealed class ShapeCache : IDisposable
{
    readonly ConcurrentDictionary<ShapeKey, Lazy<Task<IntPtr>>> _cache = new();
    /// <summary>Releases of removed shapes that still cook. Dispose waits for them too: Jolt must outlive every cook.</summary>
    readonly List<Task> _removed = new();
    readonly Lock _gate = new();
    int _disposed;

    /// <summary>Returns the shared cook for <paramref name="key"/>, running it on the thread pool once per key.</summary>
    public Task<IntPtr> GetOrCook(ShapeKey key, Func<IntPtr> cook)
    {
        ThrowIfDisposed();
        ArgumentNullException.ThrowIfNull(cook);
        if (!_cache.TryGetValue(key, out var lazy)) lazy = Add(key, cook, onPool: true);
        return lazy.Value;
    }

    /// <summary>Blocking form of <see cref="GetOrCook"/>. The creator cooks inline on the calling thread instead of queueing a pool task, so GetNow from every pool thread cannot starve the pool and deadlock.</summary>
    public IntPtr GetNow(ShapeKey key, Func<IntPtr> cook)
    {
        ThrowIfDisposed();
        ArgumentNullException.ThrowIfNull(cook);
        if (!_cache.TryGetValue(key, out var lazy)) lazy = Add(key, cook, onPool: false);
        return lazy.Value.GetAwaiter().GetResult();
    }

    /// <summary>Under the lock, so that nothing is added behind the back of Dispose.</summary>
    Lazy<Task<IntPtr>> Add(ShapeKey key, Func<IntPtr> cook, bool onPool)
    {
        lock (_gate)
        {
            ThrowIfDisposed();
            return _cache.GetOrAdd(key, MakeEntry(key, cook, onPool));
        }
    }

    public int Count => _cache.Count;

    /// <summary>Removes the entry for <paramref name="key"/> and releases the cache's reference. A still-running cook releases its shape on completion. Removing an unknown key does nothing.</summary>
    public void Remove(ShapeKey key)
    {
        lock (_gate)
        {
            if (!_cache.TryRemove(key, out var lazy)) return;
            Task<IntPtr> task;
            try { task = lazy.Value; }
            catch { return; } // a failed cook owns no shape
            if (task.IsCompletedSuccessfully) { ShapeTools.Release(task.Result); return; }
            if (task.IsCompleted) return;
            _removed.RemoveAll(t => t.IsCompleted);
            _removed.Add(task.ContinueWith(
                t => { if (t.Status == TaskStatus.RanToCompletion) ShapeTools.Release(t.Result); },
                CancellationToken.None, TaskContinuationOptions.ExecuteSynchronously, TaskScheduler.Default));
        }
    }

    /// <summary>Waits for running cooks, then releases every cached shape.</summary>
    public void Dispose()
    {
        Task[] removed;
        lock (_gate)
        {
            if (_disposed != 0) return;
            Volatile.Write(ref _disposed, 1);
            removed = _removed.ToArray();
        }
        Task.WaitAll(removed);
        foreach (var lazy in _cache.Values.ToArray())
        {
            IntPtr shape = IntPtr.Zero;
            try { shape = lazy.Value.GetAwaiter().GetResult(); }
            catch { /* a failed cook owns no shape */ }
            if (shape != IntPtr.Zero) JoltPhysics.Shape_Release(shape);
        }
        _cache.Clear();
    }

    Lazy<Task<IntPtr>> MakeEntry(ShapeKey key, Func<IntPtr> cook, bool onPool)
    {
        Lazy<Task<IntPtr>> lazy = null!;
        lazy = new Lazy<Task<IntPtr>>(() => onPool
            ? Task.Run(() => CookOnce(key, lazy, cook))
            : Task.FromResult(CookOnce(key, lazy, cook)));
        return lazy;
    }

    // A failed cook removes its own entry before the exception reaches any waiter, so the next request cooks again.
    IntPtr CookOnce(ShapeKey key, Lazy<Task<IntPtr>> self, Func<IntPtr> cook)
    {
        IntPtr shape;
        try { shape = cook(); }
        catch { RemoveSelf(key, self); throw; }
        if (shape == IntPtr.Zero)
        {
            RemoveSelf(key, self);
            throw new InvalidOperationException("A shape cook returned IntPtr.Zero.");
        }
        return shape;
    }

    void RemoveSelf(ShapeKey key, Lazy<Task<IntPtr>> self) =>
        ((ICollection<KeyValuePair<ShapeKey, Lazy<Task<IntPtr>>>>)_cache)
            .Remove(new KeyValuePair<ShapeKey, Lazy<Task<IntPtr>>>(key, self));

    void ThrowIfDisposed()
    {
        if (Volatile.Read(ref _disposed) != 0) throw new ObjectDisposedException(nameof(ShapeCache));
    }
}
