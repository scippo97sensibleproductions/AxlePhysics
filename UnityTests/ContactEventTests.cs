using System;
using System.Collections.Generic;
using Unity.Collections;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

/// <summary>Unity's Physics.ContactEvent: all collisions of a step in one native buffer.</summary>
public sealed class ContactEventTests : World
{
    public ContactEventTests() => Physics.reuseCollisionCallbacks = false;

    static void KeptHandler(PhysicsScene scene, NativeArray<ContactPairHeader>.ReadOnly headers) { }

    public override void Dispose()
    {
        Physics.reuseCollisionCallbacks = true;
        try { base.Dispose(); }
        finally { Physics.ContactEvent -= KeptHandler; }
    }

    sealed class Capture
    {
        public int Calls;
        public int Headers, Pairs, Enters, Stays, Exits;
        public ContactPairHeader? FirstHeader;
        public ContactPair? FirstPair;
        public void Handler(PhysicsScene scene, NativeArray<ContactPairHeader>.ReadOnly headers)
        {
            Calls++;
            Headers += headers.Length;
            for (int h = 0; h < headers.Length; h++)
            {
                ContactPairHeader header = headers[h];
                if (FirstHeader == null) FirstHeader = header;
                Pairs += header.pairCount;
                for (int p = 0; p < header.pairCount; p++)
                {
                    ContactPair pair = header.GetContactPair(p);
                    if (FirstPair == null) FirstPair = pair;
                    if (pair.isCollisionEnter) Enters++;
                    else if (pair.isCollisionStay) Stays++;
                    else if (pair.isCollisionExit) Exits++;
                }
            }
        }
    }

    sealed class Recorder : MonoBehaviour
    {
        internal int Enters, Stays, Exits;
        internal Collision Last;
        void OnCollisionEnter(Collision c) { Enters++; Last = c; }
        void OnCollisionStay(Collision c) { Stays++; }
        void OnCollisionExit(Collision c) { Exits++; }
    }

    sealed class EnterOnly : MonoBehaviour
    {
        internal int Enters;
        void OnCollisionEnter(Collision c) => Enters++;
    }

    static Mesh FlatQuad(float half) => new Mesh
    {
        vertices = new[]
        {
            new Vector3(-half, 0f, -half), new Vector3(half, 0f, -half),
            new Vector3(half, 0f, half), new Vector3(-half, 0f, half),
        },
        triangles = new[] { 0, 2, 1, 0, 3, 2 },
    };

    [Fact]
    public void EnterStayExitCountsMatchMessages()
    {
        Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 2, 0));
        Recorder rec = body.gameObject.AddComponent<Recorder>();
        var cap = new Capture();
        Physics.ContactEvent += cap.Handler;
        try { Steps(150); body.transform.position = new Vector3(0, 5, 0); Steps(5); }
        finally { Physics.ContactEvent -= cap.Handler; }

        Assert.Equal(rec.Enters, cap.Enters);
        Assert.Equal(rec.Stays, cap.Stays);
        Assert.Equal(rec.Exits, cap.Exits);
        Assert.Equal(1, cap.Enters);
        Assert.Equal(1, cap.Exits);
        Assert.True(cap.Stays > 0);
        Assert.True(cap.Calls > 0);
    }

    [Fact]
    public void OnlyProvidesContactsOrMessageScripts()
    {
        Floor();
        Rigidbody plain = DynamicBox("Plain", new Vector3(-10, 0.6f, 0));
        Rigidbody flagged = DynamicBox("Flagged", new Vector3(10, 0.6f, 0));
        flagged.GetComponent<BoxCollider>().providesContacts = true;
        Rigidbody enterOnly = DynamicBox("EnterOnly", new Vector3(20, 0.6f, 0));
        EnterOnly enterRec = enterOnly.gameObject.AddComponent<EnterOnly>();

        EntityId flaggedEntity = flagged.GetComponent<BoxCollider>().GetEntityId();
        EntityId plainEntity = plain.GetComponent<BoxCollider>().GetEntityId();
        EntityId enterEntity = enterOnly.GetComponent<BoxCollider>().GetEntityId();
        var seen = new HashSet<EntityId>();
        int stays = 0;
        void Handler(PhysicsScene scene, NativeArray<ContactPairHeader>.ReadOnly headers)
        {
            for (int h = 0; h < headers.Length; h++)
                for (int p = 0; p < headers[h].pairCount; p++)
                {
                    ContactPair pair = headers[h].GetContactPair(p);
                    seen.Add(pair.colliderEntityId);
                    seen.Add(pair.otherColliderEntityId);
                    if (pair.isCollisionStay) stays++;
                }
        }
        Physics.ContactEvent += Handler;
        try { Steps(20); } finally { Physics.ContactEvent -= Handler; }

        Assert.DoesNotContain(plainEntity, seen);
        Assert.Contains(flaggedEntity, seen);
        Assert.Contains(enterEntity, seen);
        Assert.True(stays > 0, "flagged box stays reported");
        Assert.True(enterRec.Enters >= 1);
    }

    [Fact]
    public void EnterOnlyScriptGetsNoStay()
    {
        Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 0.6f, 0));
        EnterOnly rec = body.gameObject.AddComponent<EnterOnly>();
        int enters = 0, stays = 0, exits = 0;
        void Handler(PhysicsScene scene, NativeArray<ContactPairHeader>.ReadOnly headers)
        {
            for (int h = 0; h < headers.Length; h++)
                for (int p = 0; p < headers[h].pairCount; p++)
                {
                    ContactPair pair = headers[h].GetContactPair(p);
                    if (pair.isCollisionEnter) enters++;
                    else if (pair.isCollisionStay) stays++;
                    else if (pair.isCollisionExit) exits++;
                }
        }
        Physics.ContactEvent += Handler;
        try { Steps(15); body.transform.position = new Vector3(0, 5, 0); Steps(3); }
        finally { Physics.ContactEvent -= Handler; }

        Assert.Equal(1, rec.Enters);
        Assert.Equal(1, enters);
        Assert.Equal(0, stays);
        Assert.Equal(1, exits);
    }

    [Fact]
    public void TriggersNeverAppear()
    {
        BoxCollider trigger = Box("Trigger", new Vector3(0, 0, 0), new Vector3(10, 2, 10));
        trigger.isTrigger = true;
        trigger.providesContacts = true;
        Rigidbody body = DynamicBox("Through", new Vector3(0, 5, 0));
        body.GetComponent<BoxCollider>().providesContacts = true;
        bool called = false;
        void Handler(PhysicsScene scene, NativeArray<ContactPairHeader>.ReadOnly headers) => called = true;
        Physics.ContactEvent += Handler;
        try { Steps(120); } finally { Physics.ContactEvent -= Handler; }
        Assert.False(called);
    }

    [Fact]
    public void PointsOnFloorPlaneNormalUpSeparationNearZero()
    {
        Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 0.6f, 0));
        body.GetComponent<BoxCollider>().providesContacts = true;
        ContactPair? found = null;
        void Handler(PhysicsScene scene, NativeArray<ContactPairHeader>.ReadOnly headers)
        {
            for (int h = 0; h < headers.Length; h++)
                for (int p = 0; p < headers[h].pairCount && found == null; p++)
                {
                    ContactPair pair = headers[h].GetContactPair(p);
                    if (pair.contactCount > 0) found = pair;
                }
        }
        Physics.ContactEvent += Handler;
        try { Steps(10); } finally { Physics.ContactEvent -= Handler; }

        Assert.NotNull(found);
        ContactPair pair0 = found.Value;
        Assert.True(pair0.contactCount > 0);
        // normal points from the second collider to the first; orient it seen from the box
        bool boxFirst = pair0.collider != null && pair0.collider == body.GetComponent<BoxCollider>();
        ref readonly ContactPairPoint point = ref pair0.GetContactPoint(0);
        Vector3 towardBox = boxFirst ? point.normal : -point.normal;
        Near(Vector3.up, towardBox, 0.2f);
        Assert.InRange(MathF.Abs(point.position.y), 0f, 0.05f);
        Assert.InRange(MathF.Abs(point.separation), 0f, 0.05f);
    }

    [Fact]
    public void ImpulseSumEqualsCollisionImpulse()
    {
        Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 1.2f, 0));
        body.useGravity = false;
        body.mass = 2f;
        Recorder rec = body.gameObject.AddComponent<Recorder>();
        body.linearVelocity = new Vector3(0, -5f, 0);
        Vector3? pairImpulse = null;
        void Handler(PhysicsScene scene, NativeArray<ContactPairHeader>.ReadOnly headers)
        {
            for (int h = 0; h < headers.Length; h++)
                for (int p = 0; p < headers[h].pairCount; p++)
                {
                    ContactPair pair = headers[h].GetContactPair(p);
                    if (!pair.isCollisionEnter) continue;
                    bool boxFirst = pair.collider == body.GetComponent<BoxCollider>();
                    Vector3 impulse = boxFirst ? pair.impulseSum : -pair.impulseSum;
                    Vector3 pointSum = Vector3.zero;
                    for (int i = 0; i < pair.contactCount; i++) pointSum += pair.GetContactPoint(i).impulse;
                    // point impulses point toward the pair's first collider; orient them like impulseSum
                    pairImpulse = boxFirst ? pointSum : -pointSum;
                    Assert.True((impulse - pairImpulse.Value).magnitude <= 0.01f, $"sum {impulse} vs points {pairImpulse}");
                }
        }
        Physics.ContactEvent += Handler;
        try { Steps(20); } finally { Physics.ContactEvent -= Handler; }

        Assert.Equal(1, rec.Enters);
        Assert.NotNull(rec.Last);
        Assert.NotNull(pairImpulse);
        Near(rec.Last.impulse, pairImpulse.Value, 0.5f);
    }

    [Fact]
    public void TwoCollidersOneBodyOneHeaderTwoPairs()
    {
        Floor();
        var parent = new GameObject("Compound");
        parent.transform.position = new Vector3(0, 0.6f, 0);
        Rigidbody rb = parent.AddComponent<Rigidbody>();
        var a = new GameObject("A"); a.transform.SetParent(parent.transform, true); a.transform.position = new Vector3(-0.4f, 0.6f, 0);
        BoxCollider boxA = a.AddComponent<BoxCollider>(); boxA.size = Vector3.one; boxA.providesContacts = true;
        var b = new GameObject("B"); b.transform.SetParent(parent.transform, true); b.transform.position = new Vector3(0.4f, 0.6f, 0);
        BoxCollider boxB = b.AddComponent<BoxCollider>(); boxB.size = Vector3.one; boxB.providesContacts = true;

        int headers = -1, pairs = -1;
        void Handler(PhysicsScene scene, NativeArray<ContactPairHeader>.ReadOnly hs)
        {
            for (int h = 0; h < hs.Length; h++)
            {
                ContactPairHeader header = hs[h];
                bool involvesCompound = false;
                for (int p = 0; p < header.pairCount; p++)
                {
                    ContactPair pair = header.GetContactPair(p);
                    if (pair.collider == boxA || pair.otherCollider == boxA || pair.collider == boxB || pair.otherCollider == boxB) involvesCompound = true;
                }
                if (involvesCompound) { headers = hs.Length; pairs = header.pairCount; }
            }
        }
        Physics.ContactEvent += Handler;
        try { Steps(15); } finally { Physics.ContactEvent -= Handler; }

        Assert.Equal(1, headers);
        Assert.Equal(2, pairs);
        Assert.True(rb != null);
    }

    [Fact]
    public void EntityIdsBodyColliderAndStaticFloor()
    {
        BoxCollider floorBox = Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 0.6f, 0));
        BoxCollider boxCollider = body.GetComponent<BoxCollider>();
        boxCollider.providesContacts = true;

        ContactPairHeader? seenHeader = null;
        ContactPair? seenPair = null;
        void Handler(PhysicsScene scene, NativeArray<ContactPairHeader>.ReadOnly headers)
        {
            for (int h = 0; h < headers.Length; h++)
                for (int p = 0; p < headers[h].pairCount; p++)
                {
                    ContactPair pair = headers[h].GetContactPair(p);
                    if (pair.colliderEntityId == boxCollider.GetEntityId() || pair.otherColliderEntityId == boxCollider.GetEntityId())
                    {
                        seenHeader = headers[h];
                        seenPair = pair;
                    }
                }
        }
        Physics.ContactEvent += Handler;
        try { Steps(10); } finally { Physics.ContactEvent -= Handler; }

        Assert.NotNull(seenPair);
        Assert.NotNull(seenHeader);
        ContactPair pair0 = seenPair.Value;
        ContactPairHeader header0 = seenHeader.Value;
        Assert.True(pair0.colliderEntityId == boxCollider.GetEntityId() || pair0.otherColliderEntityId == boxCollider.GetEntityId());
        Assert.True(pair0.colliderEntityId == floorBox.GetEntityId() || pair0.otherColliderEntityId == floorBox.GetEntityId());
        Assert.Same(boxCollider, pair0.colliderEntityId == boxCollider.GetEntityId() ? pair0.collider : pair0.otherCollider);
        Assert.Same(floorBox, pair0.colliderEntityId == floorBox.GetEntityId() ? pair0.collider : pair0.otherCollider);
        // floor body: default entity id, null body component
        bool floorFirst = pair0.colliderEntityId == floorBox.GetEntityId();
        EntityId floorBodyEntity = floorFirst ? header0.bodyEntityId : header0.otherBodyEntityId;
        Component floorBody = floorFirst ? header0.body : header0.otherBody;
        Assert.Equal(default(EntityId), floorBodyEntity);
        Assert.Null(floorBody);
        Component boxBody = floorFirst ? header0.otherBody : header0.body;
        Assert.Same(body, boxBody);
    }

    [Fact]
    public void FaceIndexMeshFloorAndBoxFloor()
    {
        // box landing on a two-triangle MeshCollider floor: 0 or 1
        var meshGo = new GameObject("MeshFloor");
        MeshCollider meshFloor = meshGo.AddComponent<MeshCollider>();
        meshFloor.sharedMesh = FlatQuad(5f);
        Rigidbody box1 = DynamicBox("Box1", new Vector3(0, 2, 0));
        box1.GetComponent<BoxCollider>().providesContacts = true;
        uint? face = null;
        void Handler(PhysicsScene scene, NativeArray<ContactPairHeader>.ReadOnly headers)
        {
            for (int h = 0; h < headers.Length; h++)
                for (int p = 0; p < headers[h].pairCount; p++)
                {
                    ContactPair pair = headers[h].GetContactPair(p);
                    if ((pair.collider == box1.GetComponent<BoxCollider>() || pair.otherCollider == box1.GetComponent<BoxCollider>()) && pair.contactCount > 0)
                        face = pair.GetContactPointFaceIndex(0);
                }
        }
        Physics.ContactEvent += Handler;
        try { Steps(120); } finally { Physics.ContactEvent -= Handler; }
        Assert.NotNull(face);
        Assert.True(face.Value == 0u || face.Value == 1u, $"face index {face.Value}");

        // and 0xFFFFFFFF on a box floor
        Floor();
        Rigidbody box2 = DynamicBox("Box2", new Vector3(30, 0.6f, 0));
        box2.GetComponent<BoxCollider>().providesContacts = true;
        uint? face2 = null;
        void Handler2(PhysicsScene scene, NativeArray<ContactPairHeader>.ReadOnly headers)
        {
            for (int h = 0; h < headers.Length; h++)
                for (int p = 0; p < headers[h].pairCount; p++)
                {
                    ContactPair pair = headers[h].GetContactPair(p);
                    if ((pair.collider == box2.GetComponent<BoxCollider>() || pair.otherCollider == box2.GetComponent<BoxCollider>()) && pair.contactCount > 0)
                        face2 = pair.GetContactPointFaceIndex(0);
                }
        }
        Physics.ContactEvent += Handler2;
        try { Steps(15); } finally { Physics.ContactEvent -= Handler2; }
        Assert.NotNull(face2);
        Assert.Equal(0xFFFFFFFFu, face2.Value);
    }

    [Fact]
    public void SubscriberMayKeepArrayAndReadAfterStep()
    {
        Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 0.6f, 0));
        body.GetComponent<BoxCollider>().providesContacts = true;
        NativeArray<ContactPairHeader>.ReadOnly kept = default;
        bool called = false;
        void Handler(PhysicsScene scene, NativeArray<ContactPairHeader>.ReadOnly headers)
        {
            kept = headers;
            called = true;
        }
        Physics.ContactEvent += Handler;
        try { Steps(10); } finally { Physics.ContactEvent -= Handler; }

        Assert.True(called);
        Assert.True(kept.Length >= 1);
        Assert.True(kept[0].pairCount >= 1);
        Assert.True(kept[0].GetContactPair(0).contactCount > 0);
    }

    [Fact]
    public void ThrowingSubscriberDoesNotStopSecond()
    {
        ErrorsExpected = true;
        Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 0.6f, 0));
        body.GetComponent<BoxCollider>().providesContacts = true;
        int second = 0;
        void Boom(PhysicsScene scene, NativeArray<ContactPairHeader>.ReadOnly headers) => throw new InvalidOperationException("boom");
        void Second(PhysicsScene scene, NativeArray<ContactPairHeader>.ReadOnly headers) => second++;
        Physics.ContactEvent += Boom;
        Physics.ContactEvent += Second;
        try { Steps(10); } finally { Physics.ContactEvent -= Boom; Physics.ContactEvent -= Second; }

        Assert.True(second > 0);
        bool logged = false;
        foreach (var e in Debug.Entries) if (e.Kind == "Exception" && e.Text.Contains("boom")) logged = true;
        Assert.True(logged);
    }

    [Fact]
    public void NoAllocationPerStepAfterWarmUp()
    {
        Floor();
        for (int i = 0; i < 50; i++)
        {
            var box = DynamicBox("B" + i, new Vector3(i * 2f - 50f, 0.5f, 0));
            box.GetComponent<BoxCollider>().providesContacts = true;
        }
        void Handler(PhysicsScene scene, NativeArray<ContactPairHeader>.ReadOnly headers) { }
        Physics.ContactEvent += Handler;
        try
        {
            Steps(60);
            long withHandler = Allocations.Steady(() => { for (int i = 0; i < 30; i++) FakeEngine.Frame(0.02f); });
            Physics.ContactEvent -= Handler;
            long without = Allocations.Steady(() => { for (int i = 0; i < 30; i++) FakeEngine.Frame(0.02f); });
            Assert.True(withHandler <= without + 1024, $"with {withHandler} bytes, without {without} bytes in 30 steps");
        }
        finally { Physics.ContactEvent -= Handler; }
    }

    [Fact]
    public void UnsubscribingStopsIt()
    {
        Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 0.6f, 0));
        body.GetComponent<BoxCollider>().providesContacts = true;
        int calls = 0;
        void Handler(PhysicsScene scene, NativeArray<ContactPairHeader>.ReadOnly headers) => calls++;
        Physics.ContactEvent += Handler;
        Steps(10);
        int after = calls;
        Assert.True(after > 0);
        Physics.ContactEvent -= Handler;
        Steps(10);
        Assert.Equal(after, calls);
    }

    [Fact]
    public void NoLeaksAfterShutdownWithHandlerSubscribed()
    {
        Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 0.6f, 0));
        body.GetComponent<BoxCollider>().providesContacts = true;
        Physics.ContactEvent += KeptHandler;
        Steps(10);
        // KeptHandler stays subscribed; Dispose runs Shutdown and asserts no native leaks
    }

    [Fact]
    public void OutOfRangeThrowsAndUnknownFaceIsMax()
    {
        Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 0.6f, 0));
        body.GetComponent<BoxCollider>().providesContacts = true;
        ContactPair? found = null;
        void Handler(PhysicsScene scene, NativeArray<ContactPairHeader>.ReadOnly headers)
        {
            for (int h = 0; h < headers.Length; h++)
                for (int p = 0; p < headers[h].pairCount && found == null; p++)
                {
                    ContactPair pair = headers[h].GetContactPair(p);
                    if (pair.contactCount > 0) found = pair;
                }
        }
        Physics.ContactEvent += Handler;
        try { Steps(10); } finally { Physics.ContactEvent -= Handler; }

        Assert.NotNull(found);
        ContactPair pair0 = found.Value;
        Assert.Throws<ArgumentOutOfRangeException>(() => { ref readonly ContactPairPoint _ = ref pair0.GetContactPoint(pair0.contactCount); });
        Assert.Equal(0xFFFFFFFFu, pair0.GetContactPointFaceIndex(pair0.contactCount));
        Assert.Equal(0xFFFFFFFFu, pair0.GetContactPointFaceIndex(-1));
    }
}
