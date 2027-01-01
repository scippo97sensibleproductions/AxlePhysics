using System;
using System.Collections.Generic;
using Unity.Collections;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>Builds the step's contacts into persistent native buffers and hands them to Physics.ContactEvent.</summary>
internal static unsafe class ContactEvents
{
    const byte AllPhases = 3;
    const byte EnterExitOnly = 1;

    static NativeArray<ContactPairHeader> s_headers;
    static NativeArray<ContactPair> s_pairs;
    static NativeArray<ContactPairPoint> s_points;

    static readonly Dictionary<ColliderId, byte> s_want = new();
    static readonly Dictionary<BodyPairKey, int> s_headerMap = new();
    static readonly List<MonoBehaviour> s_components = new();

    static int[] s_rawChange = Array.Empty<int>();
    static int[] s_rawHeader = Array.Empty<int>();
    static int[] s_rawRecord = Array.Empty<int>();
    static byte[] s_rawPoints = Array.Empty<byte>();
    static int[] s_headerSwapState = Array.Empty<int>();
    static int[] s_headerPairCount = Array.Empty<int>();
    static int[] s_headerStart = Array.Empty<int>();
    static int[] s_headerCursor = Array.Empty<int>();
    static int[] s_order = Array.Empty<int>();

    static Delegate[] s_snapshot;
    static Physics.ContactEventDelegate s_snapshotSource;

    readonly struct BodyPairKey : IEquatable<BodyPairKey>
    {
        readonly BodyId _a, _b;
        public BodyPairKey(BodyId a, BodyId b)
        {
            if (a.Value <= b.Value) { _a = a; _b = b; }
            else { _a = b; _b = a; }
        }
        public bool Equals(BodyPairKey other) => _a.Equals(other._a) && _b.Equals(other._b);
        public override bool Equals(object obj) => obj is BodyPairKey other && Equals(other);
        public override int GetHashCode() { unchecked { return (int)(_a.Value * 397u ^ _b.Value); } }
    }

    internal static void Send(PhysicsWorld world)
    {
        Physics.ContactEventDelegate handlers = Physics.ContactEventHandlers;
        if (handlers == null)
        {
            s_snapshot = null;
            s_snapshotSource = null;
            return;
        }
        if (world == null) return;
        IReadOnlyList<ContactChange> changes = world.Changes;
        if (changes.Count == 0) return;

        s_want.Clear();
        s_headerMap.Clear();
        int rawCount = 0;
        int headerCount = 0;
        int totalPoints = 0;

        for (int i = 0; i < changes.Count; i++)
        {
            ContactChange change = changes[i];
            if (change.Sensor) continue;
            byte wantA = Want(change.A);
            byte wantB = Want(change.B);
            if (!WantsPhase(wantA, change.Phase) && !WantsPhase(wantB, change.Phase)) continue;

            int recordIndex = -1;
            int pointCount = 0;
            if (change.Phase != ContactPhase.Exit && change.RecordIndex >= 0)
            {
                pointCount = Math.Clamp(world.Record(change.RecordIndex).PointCount, 0, 4);
                recordIndex = change.RecordIndex;
            }

            BodyPairKey key = new(change.BodyA, change.BodyB);
            if (!s_headerMap.TryGetValue(key, out int header))
            {
                header = headerCount++;
                s_headerMap.Add(key, header);
                EnsureHeaders(headerCount);
                s_headerSwapState[header] = 0;
                s_headerPairCount[header] = 0;
            }
            EnsureRaw(rawCount + 1);
            s_rawChange[rawCount] = i;
            s_rawHeader[rawCount] = header;
            s_rawRecord[rawCount] = recordIndex;
            s_rawPoints[rawCount] = (byte)pointCount;

            bool needSwap = IsConcave(change.A) && !IsConcave(change.B);
            int state = s_headerSwapState[header];
            int wanted = needSwap ? 1 : 0;
            if (s_headerPairCount[header] == 0) s_headerSwapState[header] = wanted;
            else if (state != 2 && state != wanted) s_headerSwapState[header] = 2;

            s_headerPairCount[header]++;
            rawCount++;
            totalPoints += pointCount;
        }

        if (headerCount == 0) return;

        EnsureBuffer(ref s_headers, headerCount);
        EnsureBuffer(ref s_pairs, rawCount);
        EnsureBuffer(ref s_points, totalPoints);

        EnsurePrefix(headerCount, rawCount);
        int start = 0;
        for (int h = 0; h < headerCount; h++)
        {
            s_headerStart[h] = start;
            s_headerCursor[h] = start;
            start += s_headerPairCount[h];
        }
        for (int p = 0; p < rawCount; p++)
        {
            int h = s_rawHeader[p];
            s_order[s_headerCursor[h]++] = p;
        }

        fixed (ContactPairHeader* headerBase = s_headers.AsSpan())
        fixed (ContactPair* pairBase = s_pairs.AsSpan())
        fixed (ContactPairPoint* pointBase = s_points.AsSpan())
        {
            Fill(world, changes, headerCount, rawCount, headerBase, pairBase, pointBase);
        }

        if (!ReferenceEquals(handlers, s_snapshotSource) || s_snapshot == null)
        {
            s_snapshot = handlers.GetInvocationList();
            s_snapshotSource = handlers;
        }
        NativeArray<ContactPairHeader>.ReadOnly view = s_headers.GetSubArray(0, headerCount).AsReadOnly();
        PhysicsScene scene = Physics.defaultPhysicsScene;
        for (int i = 0; i < s_snapshot.Length; i++)
        {
            var callback = (Physics.ContactEventDelegate)s_snapshot[i];
            try { callback(scene, view); }
            catch (Exception ex) { Debug.LogException(ex); }
        }
    }

    static void Fill(PhysicsWorld world, IReadOnlyList<ContactChange> changes, int headerCount, int pairCount, ContactPairHeader* headers, ContactPair* pairs, ContactPairPoint* points)
    {
        int pointCursor = 0;
        for (int h = 0; h < headerCount; h++)
        {
            int start = s_headerStart[h];
            int count = s_headerPairCount[h];
            bool swap = s_headerSwapState[h] == 1;
            int firstRaw = s_order[start];
            ContactChange firstChange = changes[s_rawChange[firstRaw]];
            ColliderId bodyColliderId = swap ? firstChange.B : firstChange.A;
            ColliderId otherColliderId = swap ? firstChange.A : firstChange.B;
            BodyId bodyId = swap ? firstChange.BodyB : firstChange.BodyA;
            BodyId otherBodyId = swap ? firstChange.BodyA : firstChange.BodyB;

            Collider bodyCollider = PhysicsRuntime.Find(bodyColliderId);
            Collider otherCollider = PhysicsRuntime.Find(otherColliderId);
            Rigidbody bodyRigidbody = bodyCollider != null ? bodyCollider.attachedRigidbody : null;
            Rigidbody otherRigidbody = otherCollider != null ? otherCollider.attachedRigidbody : null;

            Vector3 bodyVelocity = Vector3.zero, bodyAngular = Vector3.zero;
            Vector3 otherVelocity = Vector3.zero, otherAngular = Vector3.zero;
            int firstRecord = s_rawRecord[firstRaw];
            if (firstRecord >= 0)
            {
                ContactRecord record = world.Record(firstRecord);
                bool flip = !(record.ColliderA == bodyColliderId);
                if (bodyRigidbody != null)
                {
                    bodyVelocity = (flip ? record.VelocityB : record.VelocityA).ToUnity();
                    bodyAngular = (flip ? record.AngularVelocityB : record.AngularVelocityA).ToUnity();
                }
                if (otherRigidbody != null)
                {
                    otherVelocity = (flip ? record.VelocityA : record.VelocityB).ToUnity();
                    otherAngular = (flip ? record.AngularVelocityA : record.AngularVelocityB).ToUnity();
                }
            }
            else
            {
                if (bodyRigidbody != null && bodyId.IsValid)
                {
                    bodyVelocity = world.Bodies.GetVelocity(bodyId).ToUnity();
                    bodyAngular = world.Bodies.GetAngularVelocity(bodyId).ToUnity();
                }
                if (otherRigidbody != null && otherBodyId.IsValid)
                {
                    otherVelocity = world.Bodies.GetVelocity(otherBodyId).ToUnity();
                    otherAngular = world.Bodies.GetAngularVelocity(otherBodyId).ToUnity();
                }
            }

            headers[h] = new ContactPairHeader(
                bodyRigidbody != null ? bodyRigidbody.GetEntityId() : default,
                otherRigidbody != null ? otherRigidbody.GetEntityId() : default,
                bodyColliderId, otherColliderId,
                bodyVelocity, bodyAngular, otherVelocity, otherAngular,
                count, pairs + start);

            for (int k = 0; k < count; k++)
            {
                int slot = start + k;
                int raw = s_order[slot];
                ContactChange change = changes[s_rawChange[raw]];
                ColliderId firstId = swap ? change.B : change.A;
                ColliderId secondId = swap ? change.A : change.B;
                Collider firstCollider = PhysicsRuntime.Find(firstId);
                Collider secondCollider = PhysicsRuntime.Find(secondId);
                Rigidbody firstRigidbody = firstCollider != null ? firstCollider.attachedRigidbody : null;
                Rigidbody secondRigidbody = secondCollider != null ? secondCollider.attachedRigidbody : null;

                int recordIndex = s_rawRecord[raw];
                bool hasRecord = recordIndex >= 0;
                ContactRecord record = default;
                if (hasRecord) record = world.Record(recordIndex);
                int n = hasRecord ? s_rawPoints[raw] : 0;
                bool flip = hasRecord && !(record.ColliderA == firstId);
                float sign = flip ? -1f : 1f;

                Vector3 impulseSum = default;
                if (hasRecord && n > 0)
                {
                    Vector3 normal = record.P0.Normal.ToUnity() * sign;
                    Vector3 firstSpeed = firstRigidbody != null ? (flip ? record.VelocityB : record.VelocityA).ToUnity() : Vector3.zero;
                    Vector3 secondSpeed = secondRigidbody != null ? (flip ? record.VelocityA : record.VelocityB).ToUnity() : Vector3.zero;
                    float invThis = Collision.InverseMass(firstCollider, firstRigidbody);
                    float invOther = Collision.InverseMass(secondCollider, secondRigidbody);
                    float invSum = invThis + invOther;
                    float approach = Vector3.Dot(secondSpeed - firstSpeed, normal);
                    float total = approach > 0f && invSum > 0f ? approach / invSum : 0f;
                    impulseSum = normal * total;
                }

                ContactPairPoint* firstPoint = n > 0 ? points + pointCursor : null;
                for (int i = 0; i < n; i++)
                {
                    AxlePhysics.ContactPoint src = i switch { 0 => record.P0, 1 => record.P1, 2 => record.P2, _ => record.P3 };
                    Vector3 pointNormal = src.Normal.ToUnity() * sign;
                    Vector3 pointImpulse = impulseSum / n;
                    points[pointCursor++] = new ContactPairPoint(src.Point.ToUnity(), src.Separation, pointNormal, pointImpulse);
                }

                uint faceIndex = 0xFFFFFFFFu;
                if (hasRecord)
                {
                    bool firstConcave = firstCollider != null && firstCollider.IsConcave;
                    bool secondConcave = secondCollider != null && secondCollider.IsConcave;
                    ColliderId faceColliderId = secondConcave ? secondId : firstConcave ? firstId : default;
                    if (faceColliderId.Value != 0)
                    {
                        bool faceIsRecordA = record.ColliderA == faceColliderId;
                        BodyId faceBody = faceIsRecordA ? record.BodyA : record.BodyB;
                        uint faceSubShape = faceIsRecordA ? record.SubShapeA : record.SubShapeB;
                        int triangle = ShapeTools.TriangleIndex(world.Context, new RayHit { Body = faceBody, SubShape = faceSubShape });
                        if (triangle >= 0) faceIndex = (uint)triangle;
                    }
                }

                pairs[slot] = new ContactPair(
                    firstCollider != null ? firstCollider.Entity : default,
                    secondCollider != null ? secondCollider.Entity : default,
                    firstId, secondId, n, impulseSum,
                    change.Phase == ContactPhase.Enter,
                    change.Phase == ContactPhase.Stay,
                    change.Phase == ContactPhase.Exit,
                    faceIndex, firstPoint);
            }
        }
    }

    static byte Want(ColliderId id)
    {
        if (s_want.TryGetValue(id, out byte cached)) return cached;
        byte flags = 0;
        Collider collider = PhysicsRuntime.Find(id);
        if (collider != null)
        {
            if (collider.providesContacts) flags = AllPhases;
            else
            {
                bool stay = false, enterExit = false;
                Scan(collider.gameObject, ref stay, ref enterExit);
                Rigidbody body = collider.Host != null ? collider.Host.Rigidbody : null;
                if (body != null && body.gameObject != null && body.gameObject != collider.gameObject)
                    Scan(body.gameObject, ref stay, ref enterExit);
                if (stay) flags = AllPhases;
                else if (enterExit) flags = EnterExitOnly;
            }
        }
        s_want[id] = flags;
        return flags;
    }

    static void Scan(GameObject go, ref bool stay, ref bool enterExit)
    {
        if (go == null || !go.activeInHierarchy) return;
        s_components.Clear();
        go.GetComponents(s_components);
        for (int i = 0; i < s_components.Count; i++)
        {
            MonoBehaviour script = s_components[i];
            if (script == null) continue;
            if (script.gameObject == null || !script.gameObject.activeInHierarchy) continue;
            Type type = script.GetType();
            if (type == null) continue;
            if (MessageHandlers.Handles(type, PhysicsMessage.CollisionStay)) stay = true;
            if (MessageHandlers.Handles(type, PhysicsMessage.CollisionEnter) ||
                MessageHandlers.Handles(type, PhysicsMessage.CollisionExit)) enterExit = true;
        }
    }

    static bool WantsPhase(byte flags, ContactPhase phase)
    {
        if (flags == 0) return false;
        return phase == ContactPhase.Stay ? flags == AllPhases : true;
    }

    static bool IsConcave(ColliderId id)
    {
        Collider collider = PhysicsRuntime.Find(id);
        return collider != null && collider.IsConcave;
    }

    static void EnsureRaw(int needed)
    {
        if (s_rawChange.Length >= needed) return;
        int size = s_rawChange.Length == 0 ? 16 : s_rawChange.Length;
        while (size < needed) size *= 2;
        Array.Resize(ref s_rawChange, size);
        Array.Resize(ref s_rawHeader, size);
        Array.Resize(ref s_rawRecord, size);
        Array.Resize(ref s_rawPoints, size);
    }

    static void EnsureHeaders(int needed)
    {
        if (s_headerSwapState.Length >= needed) return;
        int size = s_headerSwapState.Length == 0 ? 16 : s_headerSwapState.Length;
        while (size < needed) size *= 2;
        Array.Resize(ref s_headerSwapState, size);
        Array.Resize(ref s_headerPairCount, size);
    }

    static void EnsurePrefix(int headers, int pairs)
    {
        if (s_headerStart.Length < headers)
        {
            int size = s_headerStart.Length == 0 ? 16 : s_headerStart.Length;
            while (size < headers) size *= 2;
            Array.Resize(ref s_headerStart, size);
            Array.Resize(ref s_headerCursor, size);
        }
        if (s_order.Length < pairs)
        {
            int size = s_order.Length == 0 ? 16 : s_order.Length;
            while (size < pairs) size *= 2;
            Array.Resize(ref s_order, size);
        }
    }

    static void EnsureBuffer<T>(ref NativeArray<T> array, int needed) where T : struct
    {
        if (array.IsCreated && array.Length >= needed) return;
        int size = array.IsCreated ? array.Length * 2 : 16;
        while (size < needed) size *= 2;
        if (array.IsCreated) array.Dispose();
        array = new NativeArray<T>(size, Allocator.Persistent);
    }

    internal static void Shutdown()
    {
        if (s_headers.IsCreated) s_headers.Dispose();
        if (s_pairs.IsCreated) s_pairs.Dispose();
        if (s_points.IsCreated) s_points.Dispose();
        s_headers = default;
        s_pairs = default;
        s_points = default;
        s_want.Clear();
        s_headerMap.Clear();
        s_components.Clear();
        s_snapshot = null;
        s_snapshotSource = null;
    }
}
