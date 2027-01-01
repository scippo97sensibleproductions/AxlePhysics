using System;
namespace AxlePhysics;

/// <summary>One collider's own layer decision. Zero in both masks means there is no override.</summary>
public readonly record struct LayerOverride(uint Include, uint Exclude, int Priority);

/// <summary>
/// Per-collider layer overrides, read from Jolt worker threads during a step, so changes are only allowed between steps.
/// </summary>
public sealed class LayerOverrides
{
    struct Entry { public uint Id; public LayerOverride Override; }

    readonly WorldContext _context;
    Entry[] _entries;
    int _count;

    public LayerOverrides(WorldContext context)
    {
        _context = context ?? throw new ArgumentNullException(nameof(context));
        _entries = new Entry[16];
    }

    public int Count => _count;

    public void Set(ColliderId id, in LayerOverride value)
    {
        _context.ThrowIfStepping();
        uint raw = id.Value;
        if (raw == 0) return;
        int index = (int)(raw & 0xFFFFF);
        if (IsNone(value))
        {
            if (Remove(index, raw)) MarkChanged(id);
            return;
        }
        Ensure(index);
        ref Entry e = ref _entries[index];
        if (e.Id == raw && e.Override.Equals(value)) return;
        if (IsNone(e.Override)) _count++;
        e.Id = raw;
        e.Override = value;
        MarkChanged(id);
    }

    public LayerOverride Get(ColliderId id) => TryGet(id.Value, out LayerOverride o) ? o : default;

    public void Forget(ColliderId id)
    {
        _context.ThrowIfStepping();
        if (id.Value == 0) return;
        if (Remove((int)(id.Value & 0xFFFFF), id.Value)) MarkChanged(id);
    }

    /// <summary>True when the collider has a layer override of its own.</summary>
    internal bool Has(ColliderId id) => TryGet(id.Value, out _);

    void MarkChanged(ColliderId id)
    {
        BodyId body = _context.Colliders.BodyOf(id);
        if (body.IsValid) _context.Colliders.Marks.Changed(body);
    }

    public bool Collides(LayerMatrix matrix, ColliderId a, int layerA, ColliderId b, int layerB)
    {
        bool m = matrix.Collides(layerA, layerB);
        if (_count == 0) return m;
        bool hasA = TryGet(a.Value, out LayerOverride oa) && Mentions(in oa, layerB);
        bool hasB = TryGet(b.Value, out LayerOverride ob) && Mentions(in ob, layerA);
        if (!hasA && !hasB) return m;
        if (hasA && hasB)
        {
            bool da = Decide(in oa, layerB, m), db = Decide(in ob, layerA, m);
            if (da == db) return da;
            if (oa.Priority > ob.Priority) return da;
            if (ob.Priority > oa.Priority) return db;
            return false;
        }
        return hasA ? Decide(in oa, layerB, m) : Decide(in ob, layerA, m);
    }

    bool TryGet(uint raw, out LayerOverride o)
    {
        o = default;
        if (raw == 0) return false;
        int index = (int)(raw & 0xFFFFF);
        if (index >= _entries.Length) return false;
        ref Entry e = ref _entries[index];
        // Full id must match, so a released collider's override never applies to the next one in its slot.
        if (e.Id != raw) return false;
        o = e.Override;
        return true;
    }

    bool Remove(int index, uint raw)
    {
        if (index >= _entries.Length) return false;
        ref Entry e = ref _entries[index];
        if (e.Id != raw) return false;
        e.Id = 0;
        e.Override = default;
        _count--;
        return true;
    }

    void Ensure(int index)
    {
        if (index < _entries.Length) return;
        int size = _entries.Length;
        while (size <= index) size *= 2;
        Array.Resize(ref _entries, size);
    }

    static bool IsNone(in LayerOverride o) => (o.Include | o.Exclude) == 0;

    static bool Mentions(in LayerOverride o, int layer)
    {
        if ((uint)layer > 31) return false;
        uint bit = 1u << layer;
        return (o.Include & bit) != 0 || (o.Exclude & bit) != 0;
    }

    // Exclude wins over include; a layer neither mask mentions falls back to the matrix.
    static bool Decide(in LayerOverride o, int layer, bool matrix)
    {
        if ((uint)layer > 31) return matrix;
        uint bit = 1u << layer;
        if ((o.Exclude & bit) != 0) return false;
        return (o.Include & bit) != 0 || matrix;
    }
}
