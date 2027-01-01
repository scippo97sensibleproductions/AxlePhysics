using System;
using System.Threading;
using Xunit;

namespace AxlePhysics.Tests;

/// <summary>Zero-allocation parallel splitting in <see cref="ParallelRanges"/>.</summary>
public sealed class ParallelRangesTests
{
    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(100)]
    [InlineData(10_000)]
    public void EveryIndexExactlyOnce(int count)
    {
        var ranges = new ParallelRanges();
        var seen = new int[count];
        ranges.Run(count, 16, (from, to) =>
        {
            for (int i = from; i < to; i++) Interlocked.Increment(ref seen[i]);
        });
        for (int i = 0; i < count; i++) Assert.Equal(1, seen[i]);
    }

    [Fact]
    public void ManyConsecutiveRunsOfDifferentLengths()
    {
        var ranges = new ParallelRanges();
        var rng = new Random(1234);
        for (int run = 0; run < 20_000; run++)
        {
            int count = rng.Next(0, 4097);
            var seen = new int[count];
            ranges.Run(count, 16, (from, to) =>
            {
                for (int i = from; i < to; i++) seen[i] = 1;
            });
            for (int i = 0; i < count; i++)
                Assert.True(seen[i] == 1, $"run {run}, count {count}: index {i} not covered");
        }
    }

    [Fact]
    public void ExceptionInBodyIsRethrown()
    {
        var ranges = new ParallelRanges();
        var boom = new InvalidOperationException("boom");
        var ex = Assert.Throws<InvalidOperationException>(() => ranges.Run(10_000, 16, (from, to) =>
        {
            if (from <= 5000 && 5000 < to) throw boom;
        }));
        Assert.Same(boom, ex);
        // The pool is usable again after an exception.
        int covered = 0;
        ranges.Run(100, 16, (from, to) => Interlocked.Add(ref covered, to - from));
        Assert.Equal(100, covered);
    }

    [Fact]
    public void NestedRunRunsSerially()
    {
        var ranges = new ParallelRanges();
        var innerSeen = new int[200];
        bool innerRan = false;
        ranges.Run(10_000, 16, (from, to) =>
        {
            if (!innerRan)
            {
                innerRan = true;
                ranges.Run(200, 16, (a, b) =>
                {
                    for (int i = a; i < b; i++) innerSeen[i] = 1;
                });
            }
        });
        Assert.True(innerRan);
        for (int i = 0; i < innerSeen.Length; i++) Assert.Equal(1, innerSeen[i]);
    }

    [Fact]
    public void SeveralThreadsTakePartAndAllHaveLeftWhenRunReturns()
    {
        var ranges = new ParallelRanges(4); int inside = 0; bool leftBehind = false;
        var threads = new System.Collections.Concurrent.ConcurrentDictionary<int, bool>();
        System.Action<int, int> body = (from, to) =>
        {
            System.Threading.Interlocked.Increment(ref inside);
            threads[System.Environment.CurrentManagedThreadId] = true;
            System.Threading.Thread.SpinWait(20_000);
            System.Threading.Interlocked.Decrement(ref inside);
        };
        for (int run = 0; run < 500; run++) { ranges.Run(64, 1, body); leftBehind |= System.Threading.Volatile.Read(ref inside) != 0; }
        Assert.False(leftBehind);
        Assert.True(threads.Count >= 2, $"only {threads.Count} thread");
    }
}
