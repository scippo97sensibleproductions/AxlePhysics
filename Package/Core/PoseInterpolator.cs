using System;
using System.Numerics;

namespace AxlePhysics;

/// <summary>Smooths body poses between fixed steps, filling a result pose per tracked body.</summary>
public sealed class PoseInterpolator
{
    BodyId[] _ids = Array.Empty<BodyId>();
    Pose[] _previous = Array.Empty<Pose>();
    Pose[] _current = Array.Empty<Pose>();
    Pose[] _result = Array.Empty<Pose>();
    bool[] _ahead = Array.Empty<bool>();
    int[] _slotByIndex = Array.Empty<int>();
    int _count;
    // Alpha of the Evaluate call in progress, so the cached range delegate needs no per-call allocation.
    float _alpha;
    readonly Action<int, int> _rangeDelegate;
    readonly ParallelRanges _ranges = new();

    public PoseInterpolator() => _rangeDelegate = EvaluateRange;

    public int Count => _count;
    public ReadOnlySpan<BodyId> Bodies => _ids.AsSpan(0, _count);
    public ReadOnlySpan<Pose> Results => _result.AsSpan(0, _count);

    /// <param name="ahead">Predict from the last step's movement instead of blending the last two poses.</param>
    public void Track(BodyId body, Pose pose, bool ahead = false)
    {
        Set(body, pose);
        int slot = Find(body);
        if (slot >= 0) _ahead[slot] = ahead;
    }

    public void Teleport(BodyId body, Pose pose) => Set(body, pose);

    /// <summary>
    /// Replaces the last step's pose and keeps the one before it, so a body moved by hand every step is blended too.
    /// A predicting body is teleported: its jump would otherwise be carried on.
    /// </summary>
    public void Place(BodyId body, Pose pose)
    {
        int slot = Find(body);
        if (slot < 0 || _ahead[slot]) Set(body, pose);
        else _current[slot] = pose;
    }

    public void Untrack(BodyId body)
    {
        int slot = Find(body);
        if (slot < 0) return;
        int last = --_count;
        if (slot != last)
        {
            BodyId moved = _ids[last];
            _ids[slot] = moved;
            _previous[slot] = _previous[last];
            _current[slot] = _current[last];
            _result[slot] = _result[last];
            _ahead[slot] = _ahead[last];
            _slotByIndex[moved.Index] = slot;
        }
        _slotByIndex[body.Index] = -1;
        _ids[last] = default;
        _previous[last] = default;
        _current[last] = default;
        _result[last] = default;
    }

    public void Push(ReadOnlySpan<BodyId> bodies, ReadOnlySpan<Pose> poses)
    {
        if (bodies.Length != poses.Length)
            throw new ArgumentException("Bodies and poses must have the same length.", nameof(poses));
        for (int i = 0; i < _count; i++) _previous[i] = _current[i];
        for (int i = 0; i < bodies.Length; i++)
        {
            int slot = Find(bodies[i]);
            if (slot >= 0) _current[slot] = poses[i];
        }
    }

    public int Evaluate(float alpha)
    {
        if (float.IsNaN(alpha) || alpha < 0f) alpha = 0f;
        else if (alpha > 1f) alpha = 1f;
        if (_count <= 512)
        {
            for (int i = 0; i < _count; i++) EvaluateOne(i, alpha);
        }
        else
        {
            _alpha = alpha;
            _ranges.Run(_count, 256, _rangeDelegate);
        }
        return _count;
    }

    void Set(BodyId body, Pose pose)
    {
        if (!body.IsValid) return;
        int slot = Find(body);
        if (slot >= 0)
        {
            // Already tracked: act as a teleport, so no pose in between is ever produced.
            _previous[slot] = pose;
            _current[slot] = pose;
            _result[slot] = pose;
            return;
        }
        int raw = RawSlot(body);
        if (raw >= 0)
        {
            // The slot was reused by a new body; take the entry over.
            _ids[raw] = body;
            _previous[raw] = pose;
            _current[raw] = pose;
            _result[raw] = pose;
            _ahead[raw] = false;
            return;
        }
        EnsureSlot(body.Index);
        EnsureDense(_count + 1);
        int s = _count++;
        _slotByIndex[body.Index] = s;
        _ids[s] = body;
        _previous[s] = pose;
        _current[s] = pose;
        _result[s] = pose;
        _ahead[s] = false;
    }

    int RawSlot(BodyId body)
    {
        if (!body.IsValid) return -1;
        int index = body.Index;
        if (index >= _slotByIndex.Length) return -1;
        int slot = _slotByIndex[index];
        return slot >= 0 && slot < _count ? slot : -1;
    }

    // Slots are reused, so the full id (sequence number included) must match.
    int Find(BodyId body)
    {
        int slot = RawSlot(body);
        return slot >= 0 && _ids[slot] == body ? slot : -1;
    }

    void EvaluateRange(int from, int to)
    {
        float alpha = _alpha;
        for (int i = from; i < to; i++) EvaluateOne(i, alpha);
    }

    void EvaluateOne(int i, float alpha)
    {
        if (_ahead[i]) alpha += 1f;
        if (alpha == 1f)
        {
            _result[i] = _current[i];
            return;
        }
        if (alpha <= 0f)
        {
            _result[i] = _previous[i];
            return;
        }
        Pose prev = _previous[i], curr = _current[i];
        if (prev == curr) { _result[i] = curr; return; }
        Vector3 position = prev.Position + (curr.Position - prev.Position) * alpha;
        Quaternion q0 = prev.Rotation, q1 = curr.Rotation;
        float dot = q0.X * q1.X + q0.Y * q1.Y + q0.Z * q1.Z + q0.W * q1.W;
        if (dot < 0f) q1 = new Quaternion(-q1.X, -q1.Y, -q1.Z, -q1.W);
        var q = new Quaternion(
            q0.X + (q1.X - q0.X) * alpha,
            q0.Y + (q1.Y - q0.Y) * alpha,
            q0.Z + (q1.Z - q0.Z) * alpha,
            q0.W + (q1.W - q0.W) * alpha);
        float lengthSq = q.X * q.X + q.Y * q.Y + q.Z * q.Z + q.W * q.W;
        q = lengthSq > 1e-12f ? Quaternion.Normalize(q) : q0;
        _result[i] = new Pose(position, q);
    }

    void EnsureDense(int needed)
    {
        if (_ids.Length >= needed) return;
        int n = _ids.Length == 0 ? 16 : _ids.Length;
        while (n < needed) n *= 2;
        Array.Resize(ref _ids, n);
        Array.Resize(ref _previous, n);
        Array.Resize(ref _current, n);
        Array.Resize(ref _result, n);
        Array.Resize(ref _ahead, n);
    }

    void EnsureSlot(int index)
    {
        if (_slotByIndex.Length > index) return;
        int old = _slotByIndex.Length;
        int n = old == 0 ? 16 : old;
        while (n <= index) n *= 2;
        Array.Resize(ref _slotByIndex, n);
        Array.Fill(_slotByIndex, -1, old, n - old);
    }
}
