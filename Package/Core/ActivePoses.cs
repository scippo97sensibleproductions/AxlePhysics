using System;
using System.Collections.Generic;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;

namespace AxlePhysics;

/// <summary>Snapshot of every awake rigid body after a step: ids, poses and velocities in flat arrays.</summary>
public sealed unsafe class ActivePoses
{
    const int ParallelThreshold = 256;
    const int ChunkSize = 128;

    readonly WorldContext _context;
    readonly ParallelRanges _ranges = new();
    readonly Action<int, int> _rangeDelegate;

    uint[] _rawIds = Array.Empty<uint>();
    BodyId[] _bodies = Array.Empty<BodyId>();
    BodyId[] _prevBodies = Array.Empty<BodyId>();
    Pose[] _poses = Array.Empty<Pose>();
    Vector3[] _velocities = Array.Empty<Vector3>();
    Vector3[] _angularVelocities = Array.Empty<Vector3>();
    BodyId[] _fellAsleep = Array.Empty<BodyId>();
    int _count;
    int _prevCount;
    int _fellCount;

    // _seen[BodyId.Index] = number of the last Read in which that slot was awake.
    int[] _seen = Array.Empty<int>();
    int _readNumber;

    public ActivePoses(WorldContext context)
    {
        _context = context ?? throw new ArgumentNullException(nameof(context));
        _rangeDelegate = ReadRange;
        EnsureSeen(context.Settings.MaxBodies);
    }

    public ReadOnlySpan<BodyId> Bodies => _bodies.AsSpan(0, _count);
    public ReadOnlySpan<Pose> Poses => _poses.AsSpan(0, _count);
    public ReadOnlySpan<Vector3> Velocities => _velocities.AsSpan(0, _count);
    public ReadOnlySpan<Vector3> AngularVelocities => _angularVelocities.AsSpan(0, _count);
    public ReadOnlySpan<BodyId> FellAsleep => _fellAsleep.AsSpan(0, _fellCount);

    /// <summary>Reads all awake rigid bodies and their velocities. Call after each step.</summary>
    public int Read()
    {
        _context.ThrowIfStepping();
        IntPtr system = _context.System;
        IntPtr iface = _context.BodiesNoLock;

        bool cleared = false;
        _readNumber++;
        if (_readNumber == int.MaxValue)
        {
            Array.Clear(_seen, 0, _seen.Length);
            _readNumber = 1;
            cleared = true;
        }

        // Roll the buffers: last snapshot becomes previous, spare becomes current.
        ( _bodies, _prevBodies) = (_prevBodies, _bodies);
        _prevCount = cleared ? 0 : _count;
        _count = 0;

        uint total = JoltPhysics.PhysicsSystem_GetNumActiveBodies(system, BodyType.Rigid);
        if (total == 0)
        {
            ComputeFellAsleep(iface);
            return 0;
        }

        EnsureCapacity((int)total);
        uint written;
        fixed (uint* dst = _rawIds)
            written = JoltPhysics.PhysicsSystem_GetActiveBodies(system, 0, dst, (uint)_rawIds.Length);
        int n = written < total ? (int)written : (int)total;
        if (n == 0)
        {
            ComputeFellAsleep(iface);
            return 0;
        }

        // Bodies can sleep between the count query and this fill; what was not
        // written this time may still be active next step, so treat n as truth.
        // Stamp each awake slot with this Read's number while copying its id.
        for (int i = 0; i < n; i++)
        {
            BodyId body = new(_rawIds[i]);
            _bodies[i] = body;
            int idx = body.Index;
            if ((uint)idx >= (uint)_seen.Length) EnsureSeen(idx + 1);
            _seen[idx] = _readNumber;
        }
        _count = n;

        if (n < ParallelThreshold)
        {
            for (int i = 0; i < n; i++) ReadOne(iface, i);
        }
        else
        {
            _ranges.Run(n, ChunkSize, _rangeDelegate);
        }

        ComputeFellAsleep(iface);
        return n;
    }

    /// <summary>True when the last <see cref="Read"/> saw this body's slot awake; sequence numbers are ignored.</summary>
    internal bool IsAwake(BodyId body)
    {
        if (_readNumber == 0) return false;
        int idx = body.Index;
        return (uint)idx < (uint)_seen.Length && _seen[idx] == _readNumber;
    }

    void ReadRange(int from, int to)
    {
        IntPtr iface = _context.BodiesNoLock;
        for (int i = from; i < to; i++) ReadOne(iface, i);
    }

    void ReadOne(IntPtr iface, int i)
    {
        uint id = _bodies[i].Value;
        RVec3 pos; Quat rot; Vec3 lin; Vec3 ang;
        JoltPhysics.BodyInterface_GetPositionAndRotation(iface, id, &pos, &rot);
        JoltPhysics.BodyInterface_GetLinearAndAngularVelocity(iface, id, &lin, &ang);
        _poses[i] = new Pose(pos.ToNumerics(), rot.ToNumerics());
        _velocities[i] = lin.ToNumerics();
        _angularVelocities[i] = ang.ToNumerics();
    }

    void ComputeFellAsleep(IntPtr iface)
    {
        _fellCount = 0;
        EnsureFellCapacity(_prevCount);
        for (int p = 0; p < _prevCount; p++)
        {
            BodyId prev = _prevBodies[p];
            int idx = prev.Index;
            // Still awake this Read (stamped) or replaced by a body reusing the
            // slot: either way the stamp is current, so it did not fall asleep.
            if ((uint)idx < (uint)_seen.Length && _seen[idx] == _readNumber) continue;
            // IsAdded on the full id rejects destroyed bodies and bodies whose
            // slot was reused with a newer sequence number.
            if (JoltPhysics.BodyInterface_IsAdded(iface, prev.Value))
                _fellAsleep[_fellCount++] = prev;
        }
    }

    void EnsureSeen(int needed)
    {
        if (_seen.Length >= needed) return;
        int n = _seen.Length == 0 ? 1024 : _seen.Length;
        while (n < needed) n *= 2;
        Array.Resize(ref _seen, n);
    }

    void EnsureFellCapacity(int needed)
    {
        if (_fellAsleep.Length >= needed) return;
        int n = _fellAsleep.Length == 0 ? 256 : _fellAsleep.Length;
        while (n < needed) n *= 2;
        Array.Resize(ref _fellAsleep, n);
    }

    void EnsureCapacity(int needed)
    {
        if (_rawIds.Length >= needed && _bodies.Length >= needed && _prevBodies.Length >= needed
            && _poses.Length >= needed && _velocities.Length >= needed && _angularVelocities.Length >= needed) return;
        int n = _rawIds.Length;
        if (_bodies.Length > n) n = _bodies.Length;
        if (_prevBodies.Length > n) n = _prevBodies.Length;
        if (_poses.Length > n) n = _poses.Length;
        if (_velocities.Length > n) n = _velocities.Length;
        if (_angularVelocities.Length > n) n = _angularVelocities.Length;
        if (n == 0) n = 256;
        while (n < needed) n *= 2;
        if (_rawIds.Length < n) _rawIds = GC.AllocateUninitializedArray<uint>(n, pinned: true);
        if (_bodies.Length < n) Array.Resize(ref _bodies, n);
        if (_prevBodies.Length < n) Array.Resize(ref _prevBodies, n);
        if (_poses.Length < n) Array.Resize(ref _poses, n);
        if (_velocities.Length < n) Array.Resize(ref _velocities, n);
        if (_angularVelocities.Length < n) Array.Resize(ref _angularVelocities, n);
    }
}
