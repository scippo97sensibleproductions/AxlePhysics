using System;
using System.Collections.Generic;
using System.Numerics;
using System.Threading;
using System.Threading.Tasks;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>ReleaseAll while benches are in use must never break a running call.</summary>
public sealed unsafe class BenchReleaseTests : IDisposable
{
    readonly TestWorld world = new(0);
    readonly List<IntPtr> owned = new();

    IntPtr Own(IntPtr shape) { owned.Add(shape); return shape; }
    static Pose At(Vector3 p) => new(p, Quaternion.Identity);

    public void Dispose()
    {
        foreach (IntPtr s in owned) if (s != IntPtr.Zero) JoltPhysics.Shape_Release(s);
        owned.Clear();
        world.Dispose();
    }

    [Fact]
    public void ReleaseAllWhileInUse_ResultsStayRight()
    {
        IntPtr a = Own(PrimitiveShapes.Box(new Vector3(2f)));
        IntPtr b = Own(PrimitiveShapes.Box(new Vector3(2f)));
        var pa = At(Vector3.Zero);
        var pb = At(new Vector3(1.9f, 0f, 0f));

        // Expected answer from a calm single call.
        Assert.True(ShapePairs.ComputePenetration(a, pa, b, pb, out Vector3 expectedDir, out float expectedDist));
        Assert.True(expectedDist > 0.099f && expectedDist < 0.101f, $"depth {expectedDist}");
        Assert.True(expectedDir.X < -0.999f, $"direction {expectedDir}");

        using var stop = new ManualResetEventSlim(false);
        Exception failure = null;
        var workers = new Task[4];
        for (int t = 0; t < workers.Length; t++)
        {
            workers[t] = Task.Run(() =>
            {
                try
                {
                    // Boxes overlap by 0.1 on X: every call must give that same answer.
                    while (!stop.IsSet)
                    {
                        bool ok = ShapePairs.ComputePenetration(a, pa, b, pb, out Vector3 dir, out float dist);
                        if (!ok || dist < 0.099f || dist > 0.101f || dir.X > -0.999f)
                            throw new InvalidOperationException($"wrong result ok={ok} dir={dir} dist={dist}");
                    }
                }
                catch (Exception ex)
                {
                    Interlocked.CompareExchange(ref failure, ex, null);
                    stop.Set();
                }
            });
        }

        // Release benches again and again while the workers are using them.
        for (int i = 0; i < 50; i++)
            ShapePairs.ReleaseAll();

        stop.Set();
        Task.WaitAll(workers);
        Assert.True(failure == null, failure?.ToString());

        // And a normal call still works afterwards.
        Assert.True(ShapePairs.ComputePenetration(a, pa, b, pb, out Vector3 dir, out float dist));
        Assert.True(dist > 0.099f && dist < 0.101f, $"depth {dist}");
        Assert.True(dir.X < -0.999f, $"direction {dir}");
    }
}
