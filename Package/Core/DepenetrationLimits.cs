using System;
namespace AxlePhysics;

/// <summary>
/// Per-body cap on depenetration speed, read from Jolt worker threads during a step, so changes are only allowed between steps.
/// </summary>
public sealed class DepenetrationLimits
{
    struct Entry { public uint Id; public float Limit; }

    readonly WorldContext _context;
    Entry[] _entries;
    int _count;

    public DepenetrationLimits(WorldContext context)
    {
        _context = context ?? throw new ArgumentNullException(nameof(context));
        _entries = new Entry[16];
    }

    public int Count => _count;

    public void Set(BodyId body, float metresPerSecond)
    {
        _context.ThrowIfStepping();
        if (!body.IsValid) return;
        uint raw = body.Value;
        int index = body.Index;
        if (!float.IsFinite(metresPerSecond) || metresPerSecond >= 10f)
        {
            Remove(index, raw);
            return;
        }
        float limit = metresPerSecond < 0f ? 0f : metresPerSecond;
        Ensure(index);
        ref Entry e = ref _entries[index];
        if (e.Id == 0) _count++;
        e.Id = raw;
        e.Limit = limit;
        _context.Colliders.Marks.Changed(body);
    }

    public float Get(BodyId body) => TryGet(body, out float limit) ? limit : float.PositiveInfinity;

    public void Forget(BodyId body)
    {
        _context.ThrowIfStepping();
        if (!body.IsValid) return;
        Remove(body.Index, body.Value);
    }

    // Workers only read; the full id must match, so a new body in the same slot has no limit.
    internal bool TryGet(BodyId body, out float limit)
    {
        limit = float.PositiveInfinity;
        if (!body.IsValid) return false;
        int index = body.Index;
        if (index >= _entries.Length) return false;
        ref Entry e = ref _entries[index];
        if (e.Id != body.Value) return false;
        limit = e.Limit;
        return true;
    }

    void Remove(int index, uint raw)
    {
        if (index >= _entries.Length) return;
        ref Entry e = ref _entries[index];
        if (e.Id != raw) return;
        e.Id = 0;
        e.Limit = 0f;
        _count--;
        _context.Colliders.Marks.Changed(new BodyId(raw));
    }

    void Ensure(int index)
    {
        if (index < _entries.Length) return;
        int size = _entries.Length;
        while (size <= index) size *= 2;
        Array.Resize(ref _entries, size);
    }
}
