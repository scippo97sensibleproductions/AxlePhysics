using System;
using System.Threading;

namespace AxlePhysics;

/// <summary>Splits a loop over the thread pool without allocating per call.</summary>
public sealed class ParallelRanges
{
    const int Open = 1 << 30;

    readonly Helper[] _helpers;
    int _running;
    // Open while a run accepts helpers; the low bits count the helpers inside. The fields below only change while it is zero.
    int _gate;
    int _next, _count, _chunk;
    Action<int, int> _body;
    Exception _error;

    sealed class Helper(ParallelRanges owner) : IThreadPoolWorkItem
    {
        public void Execute() => owner.Help();
    }

    /// <param name="maxWorkers">Including the caller; 0 means all cores but two.</param>
    public ParallelRanges(int maxWorkers = 0)
    {
        int workers = maxWorkers > 0 ? maxWorkers : Math.Max(1, Environment.ProcessorCount - 2);
        _helpers = new Helper[workers - 1];
        for (int i = 0; i < _helpers.Length; i++) _helpers[i] = new Helper(this);
    }

    /// <summary>Runs body(from, to) over [0, count), the caller taking part. Returns when all is done and rethrows the first exception.</summary>
    public void Run(int count, int minPerWorker, Action<int, int> body)
    {
        ArgumentNullException.ThrowIfNull(body);
        ArgumentOutOfRangeException.ThrowIfNegative(count);
        if (count == 0) return;
        if (count <= minPerWorker || _helpers.Length == 0 || Interlocked.CompareExchange(ref _running, 1, 0) != 0) { body(0, count); return; }
        _body = body; _count = count; _next = 0; _error = null;
        _chunk = Math.Max(Math.Max(1, minPerWorker), count / ((_helpers.Length + 1) * 4));
        Volatile.Write(ref _gate, Open);
        int wanted = Math.Min(_helpers.Length, (count - 1) / _chunk);
        for (int i = 0; i < wanted; i++) ThreadPool.UnsafeQueueUserWorkItem(_helpers[i], preferLocal: false);
        Work();
        // No helper gets in from here on, so one that starts late holds nothing up. It may join a later run instead, which is fine.
        Interlocked.Add(ref _gate, -Open);
        var spinner = new SpinWait();
        while (Volatile.Read(ref _gate) != 0) spinner.SpinOnce(sleep1Threshold: -1);
        Exception error = _error;
        _body = null; _error = null;
        Volatile.Write(ref _running, 0);
        if (error != null) System.Runtime.ExceptionServices.ExceptionDispatchInfo.Throw(error);
    }

    void Help()
    {
        int gate = Volatile.Read(ref _gate);
        while (true)
        {
            if ((gate & Open) == 0) return;
            int seen = Interlocked.CompareExchange(ref _gate, gate + 1, gate);
            if (seen == gate) break;
            gate = seen;
        }
        Work();
        Interlocked.Decrement(ref _gate);
    }

    void Work()
    {
        try
        {
            // Checked before adding, so that many idle workers cannot push the index past int.MaxValue.
            while (Volatile.Read(ref _next) < _count)
            {
                int from = Interlocked.Add(ref _next, _chunk) - _chunk;
                if (from >= _count) return;
                _body(from, Math.Min(_count, from + _chunk));
            }
        }
        catch (Exception ex) { Interlocked.CompareExchange(ref _error, ex, null); }
    }
}
