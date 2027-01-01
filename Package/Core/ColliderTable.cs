using System;
using System.Numerics;
namespace AxlePhysics;

/// <summary>Hands out collider ids and applies each collider's surface material on Jolt's worker threads.</summary>
public sealed class ColliderTable : IContactModifier
{
    // Id layout: (generation << 20) | slot. 12 bits of generation, never 0; 20 bits of slot.
    const int SlotBits = 20;
    const uint SlotMask = (1u << SlotBits) - 1u;
    const int MaxSlots = 1 << SlotBits;
    const uint GenerationMask = 0xFFFu;

    SurfaceMaterial[] _materials;
    // Layer in the low 5 bits, trigger in bit 5, modifiable in bit 6.
    byte[] _flags;
    uint[] _generations;
    bool[] _allocated;
    bool[] _isDefault;
    int[] _freeSlots;
    int _freeCount;
    int _nextSlot;
    int _count;
    readonly int[] _layerUse = new int[32];
    uint _usedLayers;
    int _triggers;

    public ColliderTable(int capacity = 4096)
    {
        if (capacity <= 0) throw new ArgumentOutOfRangeException(nameof(capacity));
        if (capacity > MaxSlots) throw new ArgumentOutOfRangeException(nameof(capacity), "More than 2^20 - 1 slots is not supported.");
        int size = Math.Max(16, capacity);
        _materials = new SurfaceMaterial[size]; _flags = new byte[size];
        _generations = new uint[size];
        _allocated = new bool[size];
        _isDefault = new bool[size];
        _freeSlots = new int[size];
        for (int i = 0; i < size; i++)
        {
            _generations[i] = 1;
            _materials[i] = SurfaceMaterial.Default;
            _isDefault[i] = true;
        }
    }

    /// <summary>Overflow gain below this approach speed (Unity's Physics.bounceThreshold): bounce is set to zero.</summary>
    public float BounceThreshold { get; set; } = 2f;

    IContactModifier _next;
    /// <summary>Body marks to notify about flag and material changes; null for a bare table.</summary>
    internal BodyMarks Marks { get; set; }
    /// <summary>Runs after the materials are applied; may override them.</summary>
    public IContactModifier Next
    {
        get => _next;
        set
        {
            if (ReferenceEquals(_next, value)) return;
            _next = value;
            Marks?.AllChanged(); // a modifier of its own takes the plain-contact mark away everywhere
        }
    }

    public int Count => _count;

    public ColliderId Allocate(in SurfaceMaterial material, int layer = 0, bool trigger = false)
    {
        int slot;
        if (_freeCount > 0)
        {
            slot = _freeSlots[--_freeCount];
        }
        else
        {
            if (_nextSlot >= _materials.Length)
            {
                if (_materials.Length >= MaxSlots) throw new InvalidOperationException("Collider table is full.");
                Grow();
            }
            slot = _nextSlot++;
        }
        _allocated[slot] = true; _flags[slot] = Flags(layer, trigger);
        Tally(_flags[slot], +1);
        _materials[slot] = material;
        _isDefault[slot] = material == SurfaceMaterial.Default;
        _count++;
        uint generation = _generations[slot] & GenerationMask;
        return new ColliderId((generation << SlotBits) | (uint)slot);
    }

    public void Release(ColliderId id)
    {
        if (!TrySlot(id, out int slot)) return;
        Tally(_flags[slot], -1);
        _allocated[slot] = false;
        _materials[slot] = SurfaceMaterial.Default;
        _isDefault[slot] = true;
        _count--;
        uint generation = (_generations[slot] + 1) & GenerationMask;
        if (generation == 0) generation = 1;
        _generations[slot] = generation;
        PushFree(slot);
    }

    static byte Flags(int layer, bool trigger) => (byte)((layer & 31) | (trigger ? 32 : 0));

    /// <summary>Call <see cref="ColliderMap.Refresh"/> for the owning body afterwards.</summary>
    public void SetFlags(ColliderId id, int layer, bool trigger)
    {
        if (!TrySlot(id, out int slot)) return;
        byte next = (byte)(Flags(layer, trigger) | (_flags[slot] & (64 | 128)));
        if (next == _flags[slot]) return;
        Tally(_flags[slot], -1);
        _flags[slot] = next;
        Tally(_flags[slot], +1);
        Marks?.Changed(id);
    }
    public void SetModifiable(ColliderId id, bool on)
    {
        if (!TrySlot(id, out int slot)) return;
        byte next = on ? (byte)(_flags[slot] | 64) : (byte)(_flags[slot] & ~64);
        if (next == _flags[slot]) return;
        _flags[slot] = next;
        Marks?.Changed(id);
    }
    public bool IsModifiable(ColliderId id) => TrySlot(id, out int slot) && (_flags[slot] & 64) != 0;
    /// <summary>Nobody listens to this collider's ongoing contacts. A pair of two quiet colliders reports when it starts and ends, and no Stay in between.</summary>
    public void SetQuiet(ColliderId id, bool on)
    {
        if (!TrySlot(id, out int slot)) return;
        byte next = on ? (byte)(_flags[slot] | 128) : (byte)(_flags[slot] & ~128);
        if (next == _flags[slot]) return; // called for many colliders each step: no change, no mark work
        _flags[slot] = next;
        Marks?.Changed(id);
    }
    public bool IsQuiet(ColliderId id) => TrySlot(id, out int slot) && (_flags[slot] & 128) != 0;
    /// <summary>The plain default surface, by its stored flag.</summary>
    internal bool IsDefaultSurface(ColliderId id) => IsDefault(id);
    /// <summary>Nothing but the default surface acts on this contact, so its settings do not depend on the contact's details.</summary>
    internal bool IsPlain(ColliderId a, ColliderId b) =>
        Next == null && IsDefault(a) && IsDefault(b) && !IsTrigger(a) && !IsTrigger(b);
    public int LayerOf(ColliderId id) => TrySlot(id, out int slot) ? _flags[slot] & 31 : 0;
    public bool IsTrigger(ColliderId id) => TrySlot(id, out int slot) && (_flags[slot] & 32) != 0;

    void Tally(byte flags, int delta)
    {
        int layer = flags & 31;
        int use = _layerUse[layer] + delta;
        _layerUse[layer] = use;
        if (use > 0) _usedLayers |= 1u << layer;
        else _usedLayers &= ~(1u << layer);
        if ((flags & 32) != 0) _triggers += delta;
    }

    /// <summary>No collider there is could fail this filter.</summary>
    internal bool AllPass(uint layers, bool triggers) => (_usedLayers & ~layers) == 0 && (triggers || _triggers == 0);

    public bool IsAllocated(ColliderId id) => TrySlot(id, out _);

    public void SetMaterial(ColliderId id, in SurfaceMaterial material)
    {
        if (!TrySlot(id, out int slot)) return;
        if (_materials[slot].Equals(material)) return;
        _materials[slot] = material;
        _isDefault[slot] = material == SurfaceMaterial.Default;
        Marks?.Changed(id);
    }

    public SurfaceMaterial GetMaterial(ColliderId id)
    {
        return TrySlot(id, out int slot) ? _materials[slot] : SurfaceMaterial.Default;
    }

    internal const float PlainFriction = 0.6f;

    public void Modify(in ContactRecord contact, ref ContactTuning tuning)
    {
        // Linear velocities only: the record carries no body centre, so the angular part of the point velocity is skipped.
        Vector3 relative = contact.VelocityA - contact.VelocityB;
        Vector3 normal = contact.P0.Normal;
        float normalSpeed = Vector3.Dot(relative, normal);
        Vector3 tangential = relative - normal * normalSpeed;
        float slip = tangential.Length();

        bool aDefault = IsDefault(contact.ColliderA);
        bool bDefault = IsDefault(contact.ColliderB);
        if (aDefault && bDefault)
        {
            tuning.Friction = PlainFriction;
            tuning.Bounce = 0f;
        }
        else
        {
            SurfaceMaterial a = MaterialOf(contact.ColliderA);
            SurfaceMaterial b = MaterialOf(contact.ColliderB);
            tuning.Friction = SurfaceMaterial.Friction(in a, in b, slip);
            // Approach speed along the normal: how fast A moves toward B.
            // Normal points from B to A, so approach speed is -dot(relative, normal) when A approaches B.
            float approach = -normalSpeed;
            if (approach < BounceThreshold)
            {
                tuning.Bounce = 0f;
            }
            else
            {
                tuning.Bounce = SurfaceMaterial.Restitution(in a, in b);
            }
        }

        if (IsTrigger(contact.ColliderA) || IsTrigger(contact.ColliderB)) tuning.Sensor = true;
        Next?.Modify(in contact, ref tuning);
    }

    bool IsDefault(ColliderId id)
    {
        if (!TrySlot(id, out int slot)) return true;
        return _isDefault[slot];
    }

    SurfaceMaterial MaterialOf(ColliderId id)
    {
        return TrySlot(id, out int slot) ? _materials[slot] : SurfaceMaterial.Default;
    }

    bool TrySlot(ColliderId id, out int slot)
    {
        slot = -1;
        uint value = id.Value;
        if (value == 0) return false;
        int candidate = (int)(value & SlotMask);
        if (candidate < 0 || candidate >= _materials.Length) return false;
        if (!_allocated[candidate]) return false;
        uint generation = (value >> SlotBits) & GenerationMask;
        if (generation == 0) return false;
        if (generation != (_generations[candidate] & GenerationMask)) return false;
        slot = candidate;
        return true;
    }

    void PushFree(int slot)
    {
        if (_freeCount >= _freeSlots.Length) GrowFreeSlots();
        _freeSlots[_freeCount++] = slot;
    }

    void GrowFreeSlots()
    {
        int capacity = Math.Max(16, _freeSlots.Length * 2);
        if (capacity > MaxSlots) capacity = MaxSlots;
        var next = new int[capacity];
        Array.Copy(_freeSlots, next, _freeCount);
        _freeSlots = next;
    }

    void Grow()
    {
        int oldLength = _materials.Length;
        int capacity = Math.Min(MaxSlots, Math.Max(16, oldLength * 2));
        if (capacity <= oldLength) throw new InvalidOperationException("Collider table is full.");
        Array.Resize(ref _materials, capacity); Array.Resize(ref _flags, capacity);
        Array.Resize(ref _generations, capacity);
        Array.Resize(ref _allocated, capacity);
        Array.Resize(ref _isDefault, capacity);
        for (int i = oldLength; i < capacity; i++)
        {
            _generations[i] = 1;
            _materials[i] = SurfaceMaterial.Default;
            _isDefault[i] = true;
        }
        if (_freeSlots.Length < capacity)
        {
            var next = new int[Math.Max(16, capacity)];
            Array.Copy(_freeSlots, next, _freeCount);
            _freeSlots = next;
        }
    }
}
