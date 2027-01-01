using System;
using System.Collections.Generic;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>Finds which collider a hit sub-shape belongs to. Written only between steps, so worker threads read it without locks.</summary>
public sealed unsafe class ColliderMap
{
    struct Entry { public uint Body; public IntPtr Compound; public ColliderId[] Ids; public uint SolidLayers, TriggerLayers; public int ModifiableIndex; }
    readonly Entry[] _entries;
    readonly Dictionary<uint, uint> _bodyOf = new();
    int _bare; // bodies without any collider: no query may hit their placeholder shape
    internal readonly List<uint> ModifiableBodies = new();
    /// <summary>Pending body-mark changes, applied by <see cref="PhysicsWorld"/> before each step.</summary>
    internal BodyMarks Marks { get; } = new();
    internal ColliderMap(int maxBodies)
    {
        _entries = new Entry[maxBodies];
        for (int i = 0; i < _entries.Length; i++) _entries[i].ModifiableIndex = -1;
    }
    /// <summary>Layer and trigger flag of each collider. Without it, queries only know the body's own layer and sensor flag.</summary>
    public ColliderTable Table { get; internal set; }
    /// <param name="compound">The compound shape whose children match <paramref name="ids"/> by index; zero when there is one collider.</param>
    public void Set(BodyId body, IntPtr compound, ColliderId[] ids)
    {
        ref Entry e = ref _entries[body.Index];
        if (e.Ids != null)
        {
            foreach (ColliderId old in e.Ids)
                if (_bodyOf.TryGetValue(old.Value, out uint owner) && owner == e.Body)
                    _bodyOf.Remove(old.Value);
        }
        if (ids != null)
        {
            foreach (ColliderId id in ids)
                if (id.Value != 0) _bodyOf[id.Value] = body.Value;
        }
        if (e.Ids is { Length: 0 }) _bare--;
        if (ids is { Length: 0 }) _bare++;
        int modifiableIndex = e.Body == body.Value ? e.ModifiableIndex : -1;
        e = new Entry { Body = body.Value, Compound = compound, Ids = ids, ModifiableIndex = modifiableIndex };
        Refresh(body);
        Marks.Changed(body);
    }
    /// <summary>The body that owns a collider, or <see cref="BodyId.None"/> when unknown.</summary>
    public BodyId BodyOf(ColliderId id)
    {
        if (id.Value == 0) return BodyId.None;
        return _bodyOf.TryGetValue(id.Value, out uint body) ? new BodyId(body) : BodyId.None;
    }
    /// <summary>Recomputes the body's summary after a collider changed layer or trigger flag.</summary>
    public void Refresh(BodyId body)
    {
        ref Entry e = ref _entries[body.Index]; e.SolidLayers = e.TriggerLayers = 0;
        bool modifiable = false;
        if (Table != null && e.Ids != null)
        {
            foreach (ColliderId id in e.Ids)
            {
                uint bit = 1u << Table.LayerOf(id);
                if (Table.IsTrigger(id)) e.TriggerLayers |= bit; else e.SolidLayers |= bit;
                if (Table.IsModifiable(id)) modifiable = true;
            }
        }
        UpdateModifiableBodies(ref e, body, modifiable);
        Marks.Changed(body);
    }
    /// <summary>The one layer shared by all colliders of the body, or PerCollider when there are several, none, or a stale entry.</summary>
    internal int UniformLayer(BodyId body)
    {
        ref Entry e = ref _entries[body.Index];
        if (e.Body != body.Value) return LayerMatrix.PerCollider;
        uint all = e.SolidLayers | e.TriggerLayers;
        if (all == 0 || (all & (all - 1)) != 0) return LayerMatrix.PerCollider;
        return BitOperations.TrailingZeroCount(all);
    }
    /// <summary>Colliders of the body, or empty when the entry belongs to another body.</summary>
    internal ReadOnlySpan<ColliderId> IdsOf(BodyId body)
    {
        ref Entry e = ref _entries[body.Index];
        if (e.Body != body.Value || e.Ids == null) return ReadOnlySpan<ColliderId>.Empty;
        return e.Ids.AsSpan();
    }
    /// <summary>False when no collider of the body can match, so the whole body is skipped.</summary>
    public bool AnyPasses(BodyId body, uint layers, bool triggers)
    {
        ref Entry e = ref _entries[body.Index];
        return e.Body != body.Value || e.Ids == null || ((e.SolidLayers | (triggers ? e.TriggerLayers : 0)) & layers) != 0;
    }
    /// <summary>Number of entry slots, for bounds checks on a raw body id.</summary>
    internal int EntryCount => _entries.Length;
    /// <summary>Every body that has an entry, stale or not; callers check liveness themselves.</summary>
    internal void ForEachBody(Action<BodyId> body)
    {
        for (int i = 0; i < _entries.Length; i++)
            if (_entries[i].Body != 0 && _entries[i].Body != 0xFFFFFFFF) body(new BodyId(_entries[i].Body));
    }
    /// <summary>True when this filter cannot turn away anything there is, so Jolt need not ask.</summary>
    internal bool AllPass(uint layers, bool triggers) => Table != null && _bare == 0 && Table.AllPass(layers, triggers);
    public bool Passes(ColliderId id, uint layers, bool triggers) =>
        Table == null || id.Value == 0 || ((layers >> Table.LayerOf(id)) & 1) != 0 && (triggers || !Table.IsTrigger(id));
    public void Remove(BodyId body)
    {
        ref Entry e = ref _entries[body.Index];
        if (e.Body == body.Value && e.Ids != null)
        {
            foreach (ColliderId id in e.Ids)
                if (_bodyOf.TryGetValue(id.Value, out uint owner) && owner == body.Value)
                    _bodyOf.Remove(id.Value);
        }
        UpdateModifiableBodies(ref e, body, false);
        if (e.Ids is { Length: 0 }) _bare--;
        e = default;
        e.ModifiableIndex = -1;
        Marks.Changed(body);
        Marks.Forget(body);
    }
    void UpdateModifiableBodies(ref Entry entry, BodyId body, bool modifiable)
    {
        bool isCurrent = entry.Body == body.Value;
        int index = isCurrent ? entry.ModifiableIndex : -1;
        if (modifiable && isCurrent)
        {
            if (index < 0)
            {
                entry.ModifiableIndex = ModifiableBodies.Count;
                ModifiableBodies.Add(body.Value);
            }
        }
        else if (index >= 0 && isCurrent)
        {
            int lastIndex = ModifiableBodies.Count - 1;
            if (index != lastIndex)
            {
                uint movedBody = ModifiableBodies[lastIndex];
                ModifiableBodies[index] = movedBody;
                _entries[new BodyId(movedBody).Index].ModifiableIndex = index;
            }
            ModifiableBodies.RemoveAt(lastIndex);
            entry.ModifiableIndex = -1;
        }
    }
    public ColliderId Resolve(BodyId body, uint subShape)
    {
        ref Entry e = ref _entries[body.Index];
        if (e.Ids == null || e.Ids.Length == 0 || e.Body != body.Value) return default;
        if (e.Compound == IntPtr.Zero) return e.Ids[0];
        uint rest; uint i = JoltPhysics.CompoundShape_GetSubShapeIndexFromID(e.Compound, subShape, &rest);
        return i < e.Ids.Length ? e.Ids[i] : default;
    }
}
