using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>Tells one Jolt world that chosen pairs of single colliders must not collide; checked from Jolt worker threads.</summary>
public sealed unsafe class IgnoredPairs : IDisposable
{
    readonly WorldContext _context;
    readonly HashSet<ulong> _pairs = new();
    readonly Dictionary<uint, List<uint>> _partners = new();
    readonly SimShapeFilterFn _callback;
    readonly GCHandle _self;
    IntPtr _filter;
    bool _disposed;

    public IgnoredPairs(WorldContext context)
    {
        _context = context ?? throw new ArgumentNullException(nameof(context));
        _callback = ShouldCollide;
        Overrides = new LayerOverrides(context);
        _self = GCHandle.Alloc(this, GCHandleType.Normal);
        _filter = JoltPhysics.SimShapeFilter_Create(Marshal.GetFunctionPointerForDelegate(_callback), (void*)GCHandle.ToIntPtr(_self));
        JoltPhysics.PhysicsSystem_SetSimShapeFilter(context.System, _filter);
    }
    public int Count => _pairs.Count;
    /// <summary>Joined bodies do not collide either, unless their joint says so.</summary>
    public JointStore Joints { get; set; }

    public void Set(ColliderId a, ColliderId b, bool ignore)
    {
        ObjectDisposedException.ThrowIf(_disposed, this);
        _context.ThrowIfStepping();
        uint x = a.Value, y = b.Value;
        if (x == 0 || y == 0) return;
        ulong key = Key(x, y);
        if (!ignore)
        {
            if (_pairs.Remove(key))
            {
                Unlink(x, y);
                MarkChanged(a);
                MarkChanged(b);
            }
            return;
        }
        if (!_pairs.Add(key)) return;
        Link(x, y);
        MarkChanged(a);
        MarkChanged(b);
    }
    public bool IsIgnored(ColliderId a, ColliderId b)
    {
        if (a.Value == 0 || b.Value == 0) return false;
        return _pairs.Contains(Key(a.Value, b.Value));
    }
    public void Forget(ColliderId collider)
    {
        ObjectDisposedException.ThrowIf(_disposed, this);
        _context.ThrowIfStepping();
        Overrides.Forget(collider);
        uint id = collider.Value;
        if (id == 0) return;
        if (!_partners.TryGetValue(id, out var list)) return;
        _partners.Remove(id);
        MarkChanged(collider);
        foreach (uint other in list)
        {
            _pairs.Remove(Key(id, other));
            if (_partners.TryGetValue(other, out var ol))
            {
                ol.Remove(id);
                if (ol.Count == 0) _partners.Remove(other);
            }
            MarkChanged(new ColliderId(other));
        }
    }
    /// <summary>True when the collider takes part in any ignored pair.</summary>
    internal bool Mentions(ColliderId id) => id.Value != 0 && _partners.TryGetValue(id.Value, out var list) && list.Count > 0;

    void MarkChanged(ColliderId id)
    {
        BodyId body = _context.Colliders.BodyOf(id);
        if (body.IsValid) _context.Colliders.Marks.Changed(body);
    }

    /// <summary>Per-collider layer overrides, consulted before the layer matrix in <see cref="ShouldCollide"/>.</summary>
    public LayerOverrides Overrides { get; }

    public void Dispose()
    {
        if (_disposed) return;
        _context.ThrowIfStepping();
        _disposed = true;
        JoltPhysics.PhysicsSystem_SetSimShapeFilter(_context.System, IntPtr.Zero);
        if (_filter != IntPtr.Zero) { JoltPhysics.SimShapeFilter_Destroy(_filter); _filter = IntPtr.Zero; }
        if (_self.IsAllocated) _self.Free();
        _pairs.Clear();
        _partners.Clear();
    }

    static ulong Key(uint x, uint y) => x < y ? ((ulong)x << 32) | y : ((ulong)y << 32) | x;
    void Link(uint x, uint y)
    {
        if (!_partners.TryGetValue(x, out var lx)) _partners[x] = lx = new List<uint>();
        if (!lx.Contains(y)) lx.Add(y);
        if (!_partners.TryGetValue(y, out var ly)) _partners[y] = ly = new List<uint>();
        if (!ly.Contains(x)) ly.Add(x);
    }
    void Unlink(uint x, uint y)
    {
        if (_partners.TryGetValue(x, out var lx)) { lx.Remove(y); if (lx.Count == 0) _partners.Remove(x); }
        if (x != y && _partners.TryGetValue(y, out var ly)) { ly.Remove(x); if (ly.Count == 0) _partners.Remove(y); }
    }

    bool ShouldCollide(void* userData, IntPtr body1, IntPtr shape1, uint subShapeID1, IntPtr body2, IntPtr shape2, uint subShapeID2)
    {
        try
        {
            ColliderTable table = _context.Colliders.Table;
            JointStore joints = Joints;
            if (_pairs.Count == 0 && table == null && joints == null) return true;
            if (shape1 == IntPtr.Zero || shape2 == IntPtr.Zero) return true;
            ShapeType t1 = JoltPhysics.Shape_GetType(shape1);
            if (t1 == ShapeType.Compound || t1 == ShapeType.Decorated) return true;
            ShapeType t2 = JoltPhysics.Shape_GetType(shape2);
            if (t2 == ShapeType.Compound || t2 == ShapeType.Decorated) return true;
            var b1 = new BodyId(JoltPhysics.Body_GetID(body1));
            var b2 = new BodyId(JoltPhysics.Body_GetID(body2));
            if (!b1.IsValid || !b2.IsValid) return true;
            if (joints != null && joints.Count != 0 && joints.Connected(b1, b2)) return false;
            ColliderId c1 = _context.Colliders.Resolve(b1, subShapeID1);
            if (c1.Value == 0) return true;
            ColliderId c2 = _context.Colliders.Resolve(b2, subShapeID2);
            if (c2.Value == 0) return true;
            if (table != null)
            {
                int layerA = table.LayerOf(c1);
                int layerB = table.LayerOf(c2);
                if (!Overrides.Collides(_context.Layers, c1, layerA, c2, layerB)) return false;
                if (!table.IsTrigger(c1) && !table.IsTrigger(c2) &&
                    JoltPhysics.Body_IsDynamic(body1) == 0 && JoltPhysics.Body_IsDynamic(body2) == 0 &&
                    JoltPhysics.Body_IsSensor(body1) == 0 && JoltPhysics.Body_IsSensor(body2) == 0)
                    return false;
            }
            return !_pairs.Contains(Key(c1.Value, c2.Value));
        }
        catch
        {
            return true;
        }
    }
}
