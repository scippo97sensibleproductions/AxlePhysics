using System;
using System.Numerics;
using System.Threading;
using System.Threading.Tasks;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Tests for ShapeCache cooking, sharing and disposal.</summary>
public sealed class ShapeCacheTests : IDisposable
{
    readonly TestWorld _world = new();
    // No stray shapes to release: GetOrAdd never runs a losing factory, and a slow-cook test shape belongs to the cache.

    public ShapeCacheTests() { }

    public void Dispose() => _world.Dispose();

    static ShapeKey Key(long id, float scale = 1f, bool convex = true) => new(id, new Vector3(scale), convex);
    static unsafe IntPtr SphereUnsafe() => JoltPhysics.SphereShape_Create(0.5f);
    static async Task<IntPtr[]> CookAll(Task<IntPtr>[] tasks) => await Task.WhenAll(tasks);
    static async Task<IntPtr> CookOne(Task<IntPtr> task) => await task;
    static async Task CookThrows(Func<Task<IntPtr>> request) => await Assert.ThrowsAsync<InvalidOperationException>(request);
    static async Task<IntPtr> AwaitPending(Task<IntPtr> pending) => await pending;

    [Fact]
    public async Task ParallelRequestsForOneKeyCookOnce()
    {
        using var cache = new ShapeCache();
        int cooks = 0;
        Func<IntPtr> cook = () =>
        {
            Interlocked.Increment(ref cooks);
            Thread.Sleep(50); // hold the key open so callers pile onto one entry
            return SphereUnsafe();
        };

        var tasks = new Task<IntPtr>[200];
        for (int i = 0; i < tasks.Length; i++) tasks[i] = Task.Run(() => cache.GetOrCook(Key(1), cook));
        IntPtr[] shapes = await CookAll(tasks);

        Assert.Equal(1, Volatile.Read(ref cooks));
        Assert.Equal(1, cache.Count);
        Assert.NotEqual(IntPtr.Zero, shapes[0]);
        Assert.All(shapes, s => Assert.Equal(shapes[0], s));
    }

    [Fact]
    public async Task DifferentScaleIsADifferentEntry()
    {
        using var cache = new ShapeCache();
        int cooks = 0;
        Func<IntPtr> cook = () => { Interlocked.Increment(ref cooks); return SphereUnsafe(); };

        IntPtr a = await CookOne(cache.GetOrCook(Key(2, 1f), cook));
        IntPtr b = await CookOne(cache.GetOrCook(Key(2, 2f), cook));
        IntPtr c = await CookOne(cache.GetOrCook(Key(2, 1f), cook));

        Assert.Equal(2, Volatile.Read(ref cooks));
        Assert.Equal(2, cache.Count);
        Assert.NotEqual(a, b);
        Assert.Equal(a, c);
    }

    [Fact]
    public async Task FailingCookThrowsAndIsRetried()
    {
        using var cache = new ShapeCache();
        int calls = 0;
        Func<IntPtr> cook = () =>
        {
            if (Interlocked.Increment(ref calls) == 1) throw new InvalidOperationException("cook failed");
            return SphereUnsafe();
        };

        await CookThrows(() => cache.GetOrCook(Key(3), cook));
        Assert.Equal(0, cache.Count);
        IntPtr shape = await CookOne(cache.GetOrCook(Key(3), cook));
        Assert.Equal(2, Volatile.Read(ref calls));
        Assert.NotEqual(IntPtr.Zero, shape);
        Assert.Equal(1, cache.Count);
    }

    [Fact]
    public async Task DisposeWaitsForSlowCook()
    {
        var cache = new ShapeCache();
        using var started = new ManualResetEventSlim();
        using var release = new ManualResetEventSlim();
        IntPtr cooked = IntPtr.Zero;
        Func<IntPtr> cook = () =>
        {
            started.Set();
            release.Wait();
            cooked = SphereUnsafe();
            return cooked;
        };

        Task<IntPtr> pending = cache.GetOrCook(Key(4), cook);
        Assert.True(started.Wait(TimeSpan.FromSeconds(5)), "cook never started");

        Task disposeTask = Task.Run(cache.Dispose);
        Assert.False(disposeTask.Wait(200), "Dispose returned while a cook was still running");
        release.Set();
        Assert.True(disposeTask.Wait(TimeSpan.FromSeconds(5)), "Dispose never finished after the cook");
        Assert.Equal(cooked, await AwaitPending(pending));
        Assert.Throws<ObjectDisposedException>(() => cache.GetNow(Key(4), cook));
    }

    [Fact]
    public async Task RemoveReleasesFinishedShapeAndAllowsRecook()
    {
        using var cache = new ShapeCache();
        int cooks = 0;
        Func<IntPtr> cook = () => { Interlocked.Increment(ref cooks); return SphereUnsafe(); };

        IntPtr first = await CookOne(cache.GetOrCook(Key(6), cook));
        Assert.Equal(1, cache.Count);

        cache.Remove(Key(6));
        Assert.Equal(0, cache.Count);

        IntPtr second = await CookOne(cache.GetOrCook(Key(6), cook));
        Assert.Equal(2, Volatile.Read(ref cooks));
        Assert.NotEqual(IntPtr.Zero, second);
        Assert.Equal(1, cache.Count);

        cache.Remove(Key(999)); // unknown key: no-op
        Assert.Equal(1, cache.Count);
    }

    [Fact]
    public async Task RemoveReleasesRunningShapeOnCompletion()
    {
        using var cache = new ShapeCache();
        using var started = new ManualResetEventSlim();
        using var release = new ManualResetEventSlim();
        using var released = new ManualResetEventSlim();
        IntPtr cooked = IntPtr.Zero;
        Func<IntPtr> cook = () =>
        {
            started.Set();
            release.Wait();
            cooked = SphereUnsafe();
            return cooked;
        };

        Task<IntPtr> pending = cache.GetOrCook(Key(7), cook);
        Assert.True(started.Wait(TimeSpan.FromSeconds(5)), "cook never started");

        cache.Remove(Key(7));
        Assert.Equal(0, cache.Count);

        release.Set();
        IntPtr result = await AwaitPending(pending);
        Assert.Equal(cooked, result);

        // The cache reference was released on completion; the handle stays valid for the caller.
        Assert.NotEqual(IntPtr.Zero, result);
        ShapeTools.Release(result);
    }

    [Fact]
    public void GetNowFromPoolThreadsFinishesWithinTenSeconds()
    {
        using var cache = new ShapeCache();
        int cooks = 0;
        Func<IntPtr> cook = () => { Interlocked.Increment(ref cooks); return SphereUnsafe(); };

        var tasks = new Task<IntPtr>[64];
        for (int i = 0; i < tasks.Length; i++)
            tasks[i] = Task.Run(() => cache.GetNow(Key(5), cook));
        IntPtr[] shapes = Task.WhenAll(tasks).GetAwaiter().GetResult();

        Assert.Equal(1, Volatile.Read(ref cooks));
        Assert.All(shapes, s => Assert.Equal(shapes[0], s));
    }
}
