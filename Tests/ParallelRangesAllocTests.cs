using System;
using System.Threading;
using Xunit;

namespace AxlePhysics.Tests;

/// <summary>Not beside other tests: their work in the shared thread pool grows its queues on whichever thread adds to them.</summary>
[CollectionDefinition("Serial", DisableParallelization = true)]
public sealed class SerialCollection { }

[Collection("Serial")]
public sealed class ParallelRangesAllocTests
{
    [Fact]
    public void WarmedUpRunsWithHelpersAllocateNothingOnTheCaller()
    {
        var ranges = new ParallelRanges(4);
        int done = 0;
        Action<int, int> body = (from, to) => Interlocked.Add(ref done, to - from);
        // Warm up so the pool's queues are steady before measuring.
        for (int i = 0; i < 50; i++) ranges.Run(10_000, 16, body);
        done = 0;
        // The pool's own queue may grow once in a while; a run that allocates would do so in every attempt.
        int rounds = 0;
        long least = Allocations.Steady(() =>
        {
            rounds++;
            for (int i = 0; i < 200; i++) ranges.Run(10_000, 16, body);
        });
        Assert.Equal(rounds * 2000000, done);
        Assert.Equal(0, least);
    }
}
