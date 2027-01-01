using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.InteropServices;
using System.Threading;
using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>Mutable per-contact solver settings handed to a <see cref="IContactModifier"/> on a worker thread.</summary>
public struct ContactTuning { public float Friction, Bounce, InverseMassScaleA, InverseMassScaleB; public bool Sensor; }

/// <summary>Rewrites solver settings for one contact. Called from Jolt worker threads; plain data only.</summary>
public interface IContactModifier { void Modify(in ContactRecord contact, ref ContactTuning tuning); }

/// <summary>One contact closed by Jolt, identified by body and sub-shape ids without touching the bodies.</summary>
public readonly record struct RemovedContact(BodyId BodyA, uint SubShapeA, BodyId BodyB, uint SubShapeB);

/// <summary>Installs the world's enhanced contact listener and buffers contacts from the worker threads for a later <see cref="Drain"/>.</summary>
public sealed unsafe class ContactRecorder : IDisposable
{
    sealed class ThreadBuffer
    {
        public readonly Thread Thread = Thread.CurrentThread;
        public ContactRecord[] Records = Array.Empty<ContactRecord>();
        public int RecordCount;
        public RemovedContact[] Removed = Array.Empty<RemovedContact>();
        public int RemovedCount;
        public void EnsureRecord(int i)
        {
            if (i < Records.Length) return;
            var next = new ContactRecord[Math.Max(16, Records.Length * 2)];
            Array.Copy(Records, next, Records.Length);
            Records = next;
        }
        public void EnsureRemoved(int i)
        {
            if (i < Removed.Length) return;
            var next = new RemovedContact[Math.Max(16, Removed.Length * 2)];
            Array.Copy(Removed, next, Removed.Length);
            Removed = next;
        }
    }

    [ThreadStatic] static ThreadBuffer t_buffer;
    [ThreadStatic] static object t_owner;

    readonly WorldContext _context;
    readonly IntPtr _listener;

    // Native code keeps these pointers, so the delegates must stay rooted in fields.
    readonly OnContactAddedEnhancedFn _added;
    readonly OnContactPersistedEnhancedFn _persisted;
    readonly OnContactRemovedEnhancedFn _removed;

    readonly Lock _gate = new();
    readonly List<ThreadBuffer> _buffers = new();
    volatile bool _disposed;

    long[] _contactOrder = Array.Empty<long>();
    long[] _removedOrder = Array.Empty<long>();

    // Cached: sorting with an IComparer allocates a delegate on every call.
    readonly Comparison<long> _byContactKey, _byRemovedKey;

    Exception _lastModifierError, _lastEditorError, _recordingError;

    public IContactModifier Modifier { get; set; }
    public IContactEditor Editor { get; set; }
    internal DepenetrationLimits Depenetration { get; set; }
    /// <summary>Records ongoing contacts of quiet colliders too.</summary>
    internal bool KeepQuiet { get; set; }
    internal float StepSeconds { get; set; }
    internal float PenetrationSlop { get; set; }
    public Exception LastModifierError => Volatile.Read(ref _lastModifierError);
    public Exception LastEditorError => Volatile.Read(ref _lastEditorError);
    public Exception RecordingError => Volatile.Read(ref _recordingError);
    /// <summary>The first unreported error, once, so a single failure does not stop every later step.</summary>
    internal Exception TakeRecordingError() => Interlocked.Exchange(ref _recordingError, null);
    internal Exception TakeEditorError()
    {
        Exception error = Interlocked.Exchange(ref _lastEditorError, null);
        return error ?? Interlocked.Exchange(ref _lastModifierError, null);
    }
    internal int BufferCount { get { lock (_gate) return _buffers.Count; } }

    public ContactRecorder(WorldContext context)
    {
        _context = context ?? throw new ArgumentNullException(nameof(context));
        _added = (userData, body1, body2, manifold, settings) => RecordAdded(body1, body2, manifold, settings, true);
        _persisted = (userData, body1, body2, manifold, settings) => RecordAdded(body1, body2, manifold, settings, false);
        _removed = (userData, pair) => RecordRemoved(pair);
        _byContactKey = (x, y) => ComparePackedContacts(x, y);
        _byRemovedKey = (x, y) => ComparePackedRemoved(x, y);
        // Zero validate callback: Jolt accepts every pair without calling into managed code.
        _listener = JoltPhysics.ContactListener_CreateEnhanced(
            IntPtr.Zero,
            Marshal.GetFunctionPointerForDelegate(_added),
            Marshal.GetFunctionPointerForDelegate(_persisted),
            Marshal.GetFunctionPointerForDelegate(_removed),
            null);
        if (_listener == IntPtr.Zero) throw new InvalidOperationException("Jolt refused to create the contact listener.");
        JoltPhysics.PhysicsSystem_SetContactListener(context.System, _listener);
    }

    void RecordRemoved(SubShapeIDPair* pair)
    {
        if (pair == null) return;
        try
        {
            ThreadBuffer buffer = GetThreadBuffer();
            int slot = buffer.RemovedCount;
            buffer.EnsureRemoved(slot);
            buffer.Removed[slot] = new RemovedContact(new BodyId(pair->Body1ID), pair->SubShapeID1, new BodyId(pair->Body2ID), pair->SubShapeID2);
            buffer.RemovedCount = slot + 1;
        }
        catch (Exception ex)
        {
            Interlocked.CompareExchange(ref _recordingError, ex, null);
        }
    }

    void RecordAdded(IntPtr body1, IntPtr body2, IntPtr manifold, ContactSettings* settings, bool added)
    {
        try
        {
            if (manifold == IntPtr.Zero || body1 == IntPtr.Zero || body2 == IntPtr.Zero) return;
            BodyId idA = new(JoltPhysics.Body_GetID(body1));
            BodyId idB = new(JoltPhysics.Body_GetID(body2));
            var view = new ManifoldView(manifold);
            uint subA = view.SubShapeId1;
            uint subB = view.SubShapeId2;
            ColliderId colliderA = _context.Colliders.Resolve(idA, subA);
            ColliderId colliderB = _context.Colliders.Resolve(idB, subB);
            ColliderTable table = _context.Colliders.Table;
            bool quiet = !added && !KeepQuiet && table != null && table.IsQuiet(colliderA) && table.IsQuiet(colliderB);
            // By far the most common contact in a big pile: nobody hears about it and nothing but the default surface acts on it.
            if (quiet && settings != null && ReferenceEquals(Modifier, table) && table.IsPlain(colliderA, colliderB) &&
                (Depenetration == null || Depenetration.Count == 0) &&
                !(Editor != null && (table.IsModifiable(colliderA) || table.IsModifiable(colliderB))))
            {
                settings->CombinedFriction = ColliderTable.PlainFriction;
                settings->CombinedRestitution = 0f;
                return;
            }
            Vector3 normal = view.Normal;
            Vector3 joltNormal = view.JoltNormal;
            uint pointCount = view.PointCount;
            int kept = (int)Math.Min(pointCount, 4u);
            var p0 = default(ContactPoint);
            var p1 = default(ContactPoint);
            var p2 = default(ContactPoint);
            var p3 = default(ContactPoint);
            for (int i = 0; i < kept; i++)
            {
                Vector3 onA = view.ReadOn1(i);
                Vector3 onB = view.ReadOn2(i);
                // Each point has its own depth: a tilted box touches deeper at one end.
                var point = new ContactPoint { Point = (onA + onB) * 0.5f, Normal = normal, Separation = Vector3.Dot(onB - onA, joltNormal) };
                if (i == 0) p0 = point;
                else if (i == 1) p1 = point;
                else if (i == 2) p2 = point;
                else p3 = point;
            }
            Vec3 linA; JoltPhysics.Body_GetLinearVelocity(body1, &linA);
            Vec3 linB; JoltPhysics.Body_GetLinearVelocity(body2, &linB);
            Vec3 angA; JoltPhysics.Body_GetAngularVelocity(body1, &angA);
            Vec3 angB; JoltPhysics.Body_GetAngularVelocity(body2, &angB);
            var record = new ContactRecord
            {
                BodyA = idA,
                BodyB = idB,
                ColliderA = colliderA,
                ColliderB = colliderB,
                SubShapeA = subA,
                SubShapeB = subB,
                Added = added,
                Sensor = settings != null && settings->IsSensor != 0,
                PointCount = kept,
                P0 = p0,
                P1 = p1,
                P2 = p2,
                P3 = p3,
                VelocityA = linA.ToNumerics(),
                VelocityB = linB.ToNumerics(),
                AngularVelocityA = angA.ToNumerics(),
                AngularVelocityB = angB.ToNumerics(),
            };
            if (settings != null)
            {
                IContactModifier modifier = Modifier;
                if (modifier != null)
                {
                    var tuning = new ContactTuning
                    {
                        Friction = settings->CombinedFriction,
                        Bounce = settings->CombinedRestitution,
                        InverseMassScaleA = settings->InvMassScale1,
                        InverseMassScaleB = settings->InvMassScale2,
                        Sensor = settings->IsSensor != 0,
                    };
                    try
                    {
                        modifier.Modify(in record, ref tuning);
                        settings->CombinedFriction = tuning.Friction;
                        settings->CombinedRestitution = tuning.Bounce;
                        settings->InvMassScale1 = tuning.InverseMassScaleA;
                        settings->InvMassScale2 = tuning.InverseMassScaleB;
                        settings->IsSensor = tuning.Sensor ? 1 : 0;
                        record.Sensor = tuning.Sensor;
                    }
                    catch (Exception ex)
                    {
                        Interlocked.CompareExchange(ref _lastModifierError, ex, null);
                    }
                }
            }
            IContactEditor editor = Editor;
            if (editor != null && settings != null && !record.Sensor && table != null &&
                (table.IsModifiable(colliderA) || table.IsModifiable(colliderB)))
            {
                try
                {
                    var editable = new EditableContact(body1, body2, manifold, settings, in record);
                    editor.Edit(ref editable);
                    ReadEditedPoints(view, ref record);
                }
                catch (Exception ex)
                {
                    Interlocked.CompareExchange(ref _lastEditorError, ex, null);
                }
            }
            // Cap the overlap the solver sees; the record keeps the true separation read above.
            DepenetrationLimits limits = Depenetration;
            if (limits != null && limits.Count > 0 && settings != null && !record.Sensor)
            {
                try
                {
                    float limitA = limits.TryGet(idA, out float la) ? la : float.PositiveInfinity;
                    float limitB = limits.TryGet(idB, out float lb) ? lb : float.PositiveInfinity;
                    float limit = Math.Min(limitA, limitB);
                    if (float.IsFinite(limit))
                    {
                        // The position solver leaves the slop alone and never removes more than the rest of what it is shown.
                        float shown = PenetrationSlop + limit * StepSeconds;
                        // Over the manifold's own points, not the record's, which leaves ignored ones out. An ignored point has a large positive separation, which the limit leaves alone.
                        int count = (int)Math.Min(view.PointCount, 4u);
                        for (int i = 0; i < count; i++)
                        {
                            if (-view.GetSeparation(i) > shown)
                            {
                                Vector3 middle = view.GetPoint(i);
                                Vector3 half = view.JoltNormal * (-shown * 0.5f);
                                view.WriteOn1(i, middle - half);
                                view.WriteOn2(i, middle + half);
                            }
                        }
                    }
                }
                catch (Exception ex)
                {
                    Interlocked.CompareExchange(ref _lastEditorError, ex, null);
                }
            }
            if (quiet) return;
            ThreadBuffer buffer = GetThreadBuffer();
            int slot = buffer.RecordCount;
            buffer.EnsureRecord(slot);
            buffer.Records[slot] = record;
            buffer.RecordCount = slot + 1;
        }
        catch (Exception ex)
        {
            Interlocked.CompareExchange(ref _recordingError, ex, null);
        }
    }

    static void ReadEditedPoints(ManifoldView view, ref ContactRecord record)
    {
        Vector3 normal = view.Normal;
        Vector3 joltNormal = view.JoltNormal;
        uint pointCount = view.PointCount;
        int kept = (int)Math.Min(pointCount, 4u);
        var p0 = default(ContactPoint);
        var p1 = default(ContactPoint);
        var p2 = default(ContactPoint);
        var p3 = default(ContactPoint);
        int count = 0;
        for (int i = 0; i < kept; i++)
        {
            Vector3 onA = view.ReadOn1(i);
            Vector3 onB = view.ReadOn2(i);
            float separation = Vector3.Dot(onB - onA, joltNormal);
            if (separation >= 9f) continue;
            var point = new ContactPoint { Point = (onA + onB) * 0.5f, Normal = normal, Separation = separation };
            if (count == 0) p0 = point;
            else if (count == 1) p1 = point;
            else if (count == 2) p2 = point;
            else p3 = point;
            count++;
        }
        record.PointCount = count;
        record.P0 = p0;
        record.P1 = p1;
        record.P2 = p2;
        record.P3 = p3;
    }

    ThreadBuffer GetThreadBuffer()
    {
        if (ReferenceEquals(t_owner, this) && t_buffer != null) return t_buffer;
        Thread current = Thread.CurrentThread;
        lock (_gate)
        {
            for (int i = 0; i < _buffers.Count; i++)
            {
                ThreadBuffer buffer = _buffers[i];
                if (ReferenceEquals(buffer.Thread, current))
                {
                    t_buffer = buffer;
                    t_owner = this;
                    return buffer;
                }
            }
            var fresh = new ThreadBuffer();
            _buffers.Add(fresh);
            t_buffer = fresh;
            t_owner = this;
            return fresh;
        }
    }

    static int CompareContactKeys(in ContactRecord a, in ContactRecord b)
    {
        int c = a.BodyA.Value.CompareTo(b.BodyA.Value);
        if (c != 0) return c;
        c = a.SubShapeA.CompareTo(b.SubShapeA);
        if (c != 0) return c;
        c = a.BodyB.Value.CompareTo(b.BodyB.Value);
        if (c != 0) return c;
        return a.SubShapeB.CompareTo(b.SubShapeB);
    }

    static int CompareRemovedKeys(in RemovedContact a, in RemovedContact b)
    {
        int c = a.BodyA.Value.CompareTo(b.BodyA.Value);
        if (c != 0) return c;
        c = a.SubShapeA.CompareTo(b.SubShapeA);
        if (c != 0) return c;
        c = a.BodyB.Value.CompareTo(b.BodyB.Value);
        if (c != 0) return c;
        return a.SubShapeB.CompareTo(b.SubShapeB);
    }

    static long Pack(int buffer, int index) => ((long)(uint)buffer << 32) | (uint)index;

    int ComparePackedContacts(long x, long y)
    {
        ref readonly ContactRecord a = ref _buffers[(int)(x >> 32)].Records[(int)(uint)x];
        ref readonly ContactRecord b = ref _buffers[(int)(y >> 32)].Records[(int)(uint)y];
        return CompareContactKeys(in a, in b);
    }

    int ComparePackedRemoved(long x, long y)
    {
        ref readonly RemovedContact a = ref _buffers[(int)(x >> 32)].Removed[(int)(uint)x];
        ref readonly RemovedContact b = ref _buffers[(int)(y >> 32)].Removed[(int)(uint)y];
        return CompareRemovedKeys(in a, in b);
    }

    void EnsureOrderCapacity(int count)
    {
        if (_contactOrder.Length < count)
        {
            int capacity = Math.Max(16, Math.Max(_contactOrder.Length * 2, count));
            Array.Resize(ref _contactOrder, capacity);
        }
        if (_removedOrder.Length < count)
        {
            int capacity = Math.Max(16, Math.Max(_removedOrder.Length * 2, count));
            Array.Resize(ref _removedOrder, capacity);
        }
    }

    /// <summary>Copies everything recorded since the last drain into the lists and clears the internal buffers. Call after the step finishes.</summary>
    public void Drain(List<ContactRecord> contacts, List<RemovedContact> removed)
    {
        ArgumentNullException.ThrowIfNull(contacts);
        ArgumentNullException.ThrowIfNull(removed);
        lock (_gate)
        {
            int totalContacts = 0;
            int totalRemoved = 0;
            for (int b = 0; b < _buffers.Count; b++)
            {
                totalContacts += _buffers[b].RecordCount;
                totalRemoved += _buffers[b].RemovedCount;
            }
            EnsureOrderCapacity(Math.Max(totalContacts, totalRemoved));
            if (totalContacts > 0)
            {
                int staged = 0;
                for (int b = 0; b < _buffers.Count; b++)
                {
                    int count = _buffers[b].RecordCount;
                    for (int i = 0; i < count; i++) _contactOrder[staged++] = Pack(b, i);
                }
                _contactOrder.AsSpan(0, staged).Sort(_byContactKey);
                int start = contacts.Count;
                CollectionsMarshal.SetCount(contacts, start + staged);
                Span<ContactRecord> destination = CollectionsMarshal.AsSpan(contacts).Slice(start, staged);
                for (int i = 0; i < staged; i++)
                {
                    long key = _contactOrder[i];
                    destination[i] = _buffers[(int)(key >> 32)].Records[(int)(uint)key];
                }
            }
            if (totalRemoved > 0)
            {
                int staged = 0;
                for (int b = 0; b < _buffers.Count; b++)
                {
                    int count = _buffers[b].RemovedCount;
                    for (int i = 0; i < count; i++) _removedOrder[staged++] = Pack(b, i);
                }
                _removedOrder.AsSpan(0, staged).Sort(_byRemovedKey);
                int start = removed.Count;
                CollectionsMarshal.SetCount(removed, start + staged);
                Span<RemovedContact> destination = CollectionsMarshal.AsSpan(removed).Slice(start, staged);
                for (int i = 0; i < staged; i++)
                {
                    long key = _removedOrder[i];
                    destination[i] = _buffers[(int)(key >> 32)].Removed[(int)(uint)key];
                }
            }
            for (int b = 0; b < _buffers.Count; b++)
            {
                _buffers[b].RecordCount = 0;
                _buffers[b].RemovedCount = 0;
            }
        }
    }

    public void Dispose()
    {
        if (_disposed) return;
        _context.ThrowIfStepping();
        _disposed = true;
        JoltPhysics.PhysicsSystem_SetContactListener(_context.System, IntPtr.Zero);
        JoltPhysics.ContactListener_Destroy(_listener);
        lock (_gate)
        {
            for (int b = 0; b < _buffers.Count; b++)
            {
                _buffers[b].Records = Array.Empty<ContactRecord>();
                _buffers[b].RecordCount = 0;
                _buffers[b].Removed = Array.Empty<RemovedContact>();
                _buffers[b].RemovedCount = 0;
            }
            _buffers.Clear();
        }
    }
}
