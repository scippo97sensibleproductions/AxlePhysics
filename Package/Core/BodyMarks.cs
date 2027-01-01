using System;
using System.Collections.Generic;
using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>
/// Writes the two marks our Jolt fork reads from a body's user data (Documentation~/jolt-fork.md). When both bodies carry it,
/// bit 1 spares the C# call for every ongoing plain contact and bit 2 the one of the sim shape filter. Only ever touched
/// from the main thread between steps, like the rest of the world's bookkeeping.
/// </summary>
internal sealed class BodyMarks
{
    readonly List<BodyId> _pendingBodies = new();
    readonly List<ColliderId> _pendingColliders = new();
    byte[] _written = Array.Empty<byte>();
    uint[] _writtenBody = Array.Empty<uint>();
    bool _all;
    // Set only while Apply runs, so the ForEachBody callback needs no closure.
    PhysicsWorld _applyWorld;

    internal void Changed(BodyId body)
    {
        if (!body.IsValid) return;
        if (_pendingBodies.Count > 0 && _pendingBodies[_pendingBodies.Count - 1].Equals(body)) return;
        _pendingBodies.Add(body);
    }

    internal void Changed(ColliderId id)
    {
        if (id.Value == 0) return;
        _pendingColliders.Add(id);
    }

    internal void AllChanged() => _all = true;

    /// <summary>Forgets the last written value, so a body reusing the slot starts from 0 like Jolt's own user data.</summary>
    internal void Forget(BodyId body)
    {
        if (!body.IsValid) return;
        int index = body.Index;
        if (index < 0 || index >= _written.Length) return;
        _written[index] = 0;
        _writtenBody[index] = 0;
    }

    /// <summary>The last value written for this exact body, or 0 when the slot holds another body.</summary>
    internal ulong MarksOf(BodyId body)
    {
        if (!body.IsValid) return 0;
        int index = body.Index;
        if (index < 0 || index >= _written.Length || _writtenBody[index] != body.Value) return 0;
        return _written[index];
    }

    internal void Apply(PhysicsWorld world)
    {
        if (!_all && _pendingBodies.Count == 0 && _pendingColliders.Count == 0) return;
        _applyWorld = world;
        try
        {
            ColliderMap map = world.Context.Colliders;
            if (!_all)
            {
                for (int i = 0; i < _pendingColliders.Count; i++)
                {
                    BodyId body = map.BodyOf(_pendingColliders[i]);
                    if (body.IsValid) Changed(body);
                }
            }
            _pendingColliders.Clear();
            if (_all)
            {
                _all = false;
                map.ForEachBody(RecomputeBody);
            }
            else
            {
                for (int i = 0; i < _pendingBodies.Count; i++) RecomputeBody(_pendingBodies[i]);
            }
            _pendingBodies.Clear();
        }
        finally { _applyWorld = null; }
    }

    void RecomputeBody(BodyId body)
    {
        PhysicsWorld world = _applyWorld;
        if (world == null || !body.IsValid) return;
        ColliderMap map = world.Context.Colliders;
        if (body.Index < 0 || body.Index >= map.EntryCount) return;
        IntPtr bodies = world.Context.HitBodies;
        if (!JoltPhysics.BodyInterface_IsAdded(bodies, body.Value)) return;
        ulong marks = Compute(world, map, body);
        ulong old = MarksOf(body);
        if (marks != old)
        {
            JoltPhysics.BodyInterface_SetUserData(bodies, body.Value, marks);
            SetWritten(body, marks);
            // A body losing a mark may be asleep or holding a cached contact Jolt would keep reusing.
            if ((old & ~marks) != 0) JoltPhysics.BodyInterface_InvalidateContactCache(bodies, body.Value);
        }
        if ((marks & 1UL) != 0)
        {
            // Jolt solves these contacts itself, so the body's own surface must be the plain one.
            JoltPhysics.BodyInterface_SetFriction(bodies, body.Value, ColliderTable.PlainFriction);
            JoltPhysics.BodyInterface_SetRestitution(bodies, body.Value, 0f);
        }
    }

    static ulong Compute(PhysicsWorld world, ColliderMap map, BodyId body)
    {
        ReadOnlySpan<ColliderId> ids = map.IdsOf(body);
        if (ids.Length == 0) return 0;
        ColliderTable table = world.Colliders;
        bool plain = table.Next == null && world.CollidersAreRecorderModifier && !world.ReportQuietContacts
            && !world.Depenetration.TryGet(body, out _);
        int uniform = map.UniformLayer(body);
        bool pair = uniform != LayerMatrix.PerCollider && uniform == world.Bodies.LayerOf(body)
            && !world.Joints.HasJoints(body) && !world.Bodies.MeetsNonDynamic(body);
        for (int i = 0; i < ids.Length; i++)
        {
            ColliderId id = ids[i];
            if (plain && (id.Value == 0 || !table.IsAllocated(id) || !table.IsQuiet(id) || table.IsTrigger(id)
                || table.IsModifiable(id) || !table.IsDefaultSurface(id)))
                plain = false;
            if (pair && (table.IsTrigger(id) || world.Ignored.Mentions(id) || world.Ignored.Overrides.Has(id)))
                pair = false;
            if (!plain && !pair) break;
        }
        ulong marks = 0;
        if (plain) marks |= 1UL;
        if (pair) marks |= 2UL;
        return marks;
    }

    void SetWritten(BodyId body, ulong marks)
    {
        int index = body.Index;
        if (index >= _written.Length)
        {
            int size = _written.Length == 0 ? 16 : _written.Length;
            while (size <= index) size *= 2;
            Array.Resize(ref _written, size);
            Array.Resize(ref _writtenBody, size);
        }
        _writtenBody[index] = body.Value;
        _written[index] = (byte)marks;
    }
}
