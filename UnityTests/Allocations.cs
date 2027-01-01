using System;
using Xunit;

namespace AxlePhysics.Unity.Tests;

// A cost that comes back every round is never hidden; a one-time cost is not a failure.
internal static class Allocations
{
    public static long Steady(Action round)
    {
        long least = long.MaxValue;
        for (int attempt = 0; attempt < 8; attempt++)
        {
            long before = GC.GetAllocatedBytesForCurrentThread();
            round();
            long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
            if (allocated == 0) return 0;
            least = Math.Min(least, allocated);
        }
        return least;
    }
}

public sealed class AllocationsTests
{
    [Fact]
    public void RoundThatAllocatesEveryTimeReportsMoreThanZero()
    {
        long allocated = Allocations.Steady(() => { _ = new object(); _ = new object(); });
        Assert.True(allocated > 0, $"allocated {allocated}");
    }

    [Fact]
    public void RoundThatAllocatesOnlyAtFirstReportsZero()
    {
        int calls = 0;
        long allocated = Allocations.Steady(() =>
        {
            calls++;
            if (calls <= 2) _ = new object();
        });
        Assert.Equal(0, allocated);
    }
}
