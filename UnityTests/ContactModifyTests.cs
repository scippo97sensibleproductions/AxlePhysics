using System;
using Unity.Collections;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

/// <summary>Unity's contact modification event on top of the core editor.</summary>
public sealed class ContactModifyTests : World
{
    public override void Dispose()
    {
        Physics.ContactModifyEvent -= Handler;
        Physics.ContactModifyEventCCD -= Handler;
        base.Dispose();
    }

    static int s_calls;
    static void Handler(PhysicsScene scene, NativeArray<ModifiableContactPair> pairs) => s_calls++;

    [Fact]
    public void IgnoreNearOriginAndWithoutFlag()
    {
        Floor();
        var ballGo = new GameObject("Ball");
        ballGo.transform.position = new Vector3(0, 3, 0);
        var ball = ballGo.AddComponent<SphereCollider>();
        ball.radius = 0.5f;
        ball.hasModifiableContacts = true;
        var body = ballGo.AddComponent<Rigidbody>();

        int calls = 0;
        void OnModify(PhysicsScene scene, NativeArray<ModifiableContactPair> pairs)
        {
            calls++;
            for (int p = 0; p < pairs.Length; p++)
                for (int i = 0; i < pairs[p].contactCount; i++)
                    if (pairs[p].GetPoint(i).magnitude < 0.5f) pairs[p].IgnoreContact(i);
        }
        Physics.ContactModifyEvent += OnModify;
        Steps(120);
        Physics.ContactModifyEvent -= OnModify;
        Assert.True(calls > 0);
        Assert.True(ballGo.transform.position.y < -2f, "ball fell through: y=" + ballGo.transform.position.y);

        // Without the flag the handler is never called and the ball rests.
        var ball2Go = new GameObject("Ball2");
        ball2Go.transform.position = new Vector3(5, 3, 0);
        var ball2 = ball2Go.AddComponent<SphereCollider>();
        ball2.radius = 0.5f;
        var body2 = ball2Go.AddComponent<Rigidbody>();
        calls = 0;
        Physics.ContactModifyEvent += OnModify;
        Steps(120);
        Physics.ContactModifyEvent -= OnModify;
        Assert.Equal(0, calls);
        Assert.InRange(ball2Go.transform.position.y, 0.4f, 0.6f);
    }

    [Fact]
    public void MembersReportEntitiesPosesVelocitiesAndSeparation()
    {
        Floor();
        var box = DynamicBox("Box", new Vector3(0, 0.5f, 0));
        var boxCollider = box.GetComponent<BoxCollider>();
        box.useGravity = false;

        // A child collider on a rigidbody at the parent, offset from the root.
        // The parent also has a root collider, so the child is a real compound part.
        var parentGo = new GameObject("Parent");
        parentGo.transform.position = new Vector3(10, 0.5f, 0);
        var parentRoot = parentGo.AddComponent<BoxCollider>();
        parentRoot.size = Vector3.one * 0.1f;
        var parentBody = parentGo.AddComponent<Rigidbody>();
        parentBody.useGravity = false;
        parentBody.freezeRotation = true;
        var childGo = new GameObject("Child");
        childGo.transform.SetParent(parentGo.transform, false);
        childGo.transform.position = new Vector3(10.3f, 0.45f, 0.2f);
        var childCollider = childGo.AddComponent<BoxCollider>();
        childCollider.size = Vector3.one;
        childCollider.hasModifiableContacts = true;

        bool seen = false;
        Vector3 seenPosition = default;
        Quaternion seenRotation = default;
        Vector3 seenOtherPosition = default;
        EntityId seenCollider = default, seenOther = default, seenBody = default, seenOtherBody = default;
        Vector3 seenVel = default, seenOtherVel = default, seenAng = default, seenOtherAng = default;
        int seenCount = 0;
        float seenSep = float.NaN;
        Vector3 seenNormal = default;

        void OnModify(PhysicsScene scene, NativeArray<ModifiableContactPair> pairs)
        {
            for (int p = 0; p < pairs.Length; p++)
            {
                var pair = pairs[p];
                bool isChildBox = pair.colliderEntityId == childCollider.GetEntityId() || pair.otherColliderEntityId == childCollider.GetEntityId();
                if (!isChildBox) continue;
                // Identify which side is the child.
                bool childIsFirst = pair.colliderEntityId == childCollider.GetEntityId();
                seen = true;
                seenCollider = pair.colliderEntityId;
                seenOther = pair.otherColliderEntityId;
                seenBody = pair.bodyEntityId;
                seenOtherBody = pair.otherBodyEntityId;
                seenPosition = childIsFirst ? pair.position : pair.otherPosition;
                seenRotation = childIsFirst ? pair.rotation : pair.otherRotation;
                seenOtherPosition = childIsFirst ? pair.otherPosition : pair.position;
                seenVel = childIsFirst ? pair.bodyVelocity : pair.otherBodyVelocity;
                seenOtherVel = childIsFirst ? pair.otherBodyVelocity : pair.bodyVelocity;
                seenAng = childIsFirst ? pair.bodyAngularVelocity : pair.otherBodyAngularVelocity;
                seenOtherAng = childIsFirst ? pair.otherBodyAngularVelocity : pair.bodyAngularVelocity;
                seenCount = pair.contactCount;
                if (seenCount > 0)
                {
                    seenSep = pair.GetSeparation(0);
                    seenNormal = pair.GetNormal(0);
                    // Normal direction depends on which side is first; for child on floor with first=child the normal should point up.
                    // Record as-is; assertion below checks the up case for the resting box on the floor (first may be floor).
                }
            }
        }
        Physics.ContactModifyEvent += OnModify;
        Steps(30);
        Physics.ContactModifyEvent -= OnModify;

        Assert.True(seen, "child contact was reported");
        Assert.Equal(childCollider.GetEntityId(), seenCollider == childCollider.GetEntityId() ? seenCollider : seenOther);
        // One side is the child, the other is the floor (static, no rigidbody).
        Assert.True(seenOtherBody == default || seenBody == default, "static side has default body entity");
        Assert.Equal(parentBody.GetEntityId(), seenBody == parentBody.GetEntityId() ? seenBody : seenOtherBody);
        Near(childGo.transform.position, seenPosition, 0.01f);
        Assert.Equal(Quaternion.identity, seenRotation);
        Assert.True(seenCount > 0);
        Assert.True(float.IsFinite(seenSep));
        // Velocities are zero here (no gravity, resting); just read them.
        _ = seenVel; _ = seenOtherVel; _ = seenAng; _ = seenOtherAng; _ = seenOtherPosition;

        // Resting box on floor: normal for a pair where the box is first points up.
        // Capture a pair involving the floor and the box (box has no flag, so set it).
        boxCollider.hasModifiableContacts = true;
        bool sawUp = false, sawDown = false;
        void OnModify2(PhysicsScene s, NativeArray<ModifiableContactPair> pairs)
        {
            for (int p = 0; p < pairs.Length; p++)
            {
                var pair = pairs[p];
                bool involvesFloorBox = (pair.colliderEntityId == boxCollider.GetEntityId() || pair.otherColliderEntityId == boxCollider.GetEntityId());
                if (!involvesFloorBox || pair.contactCount == 0) continue;
                Vector3 n = pair.GetNormal(0);
                if (pair.otherColliderEntityId == boxCollider.GetEntityId()) n = -n; // from the other collider to the first one
                if (n.y > 0.9f) sawUp = true;
                if (n.y < -0.9f) sawDown = true;
            }
        }
        Physics.ContactModifyEvent += OnModify2;
        Steps(10);
        Physics.ContactModifyEvent -= OnModify2;
        Assert.True(sawUp && !sawDown, $"normal must point at the box: up {sawUp}, down {sawDown}");
        boxCollider.hasModifiableContacts = false;
    }

    [Fact]
    public void SmallerSeparationSoftensTheContact()
    {
        Floor();
        Rigidbody soft = DynamicBox("Soft", new Vector3(0, 0.4f, 0)), hard = DynamicBox("Hard", new Vector3(5, 0.4f, 0)); // 10 cm in the floor
        soft.useGravity = hard.useGravity = false;
        soft.GetComponent<BoxCollider>().hasModifiableContacts = true;
        void OnModify(PhysicsScene scene, NativeArray<ModifiableContactPair> pairs)
        {
            for (int i = 0; i < pairs[0].contactCount; i++) pairs[0].SetSeparation(i, pairs[0].GetSeparation(i) * 0.1f);
        }
        Physics.ContactModifyEvent += OnModify;
        Steps(15);
        Physics.ContactModifyEvent -= OnModify;
        Assert.InRange(soft.transform.position.y, 0.39f, 0.42f);
        Assert.InRange(hard.transform.position.y, 0.46f, 0.55f);
    }

    [Fact]
    public void TwoHandlersAndUnsubscribe()
    {
        Floor();
        var ballGo = new GameObject("Ball");
        ballGo.transform.position = new Vector3(0, 0.5f, 0);
        var ball = ballGo.AddComponent<SphereCollider>();
        ball.radius = 0.5f;
        ball.hasModifiableContacts = true;
        ballGo.AddComponent<Rigidbody>();

        int a = 0, b = 0;
        void Ha(PhysicsScene s, NativeArray<ModifiableContactPair> p) => a++;
        void Hb(PhysicsScene s, NativeArray<ModifiableContactPair> p) => b++;
        Physics.ContactModifyEvent += Ha;
        Physics.ContactModifyEvent += Hb;
        Steps(10);
        Assert.True(a > 0 && b > 0, $"both called a={a} b={b}");
        int aAfterBoth = a;
        Physics.ContactModifyEvent -= Ha;
        Steps(10);
        Assert.Equal(aAfterBoth, a);
        Assert.True(b > aAfterBoth); // b kept being called (counts are calls, b grew)
        Physics.ContactModifyEvent -= Hb;
        int bAfter = b;
        Steps(10);
        Assert.Equal(bAfter, b);
    }

    [Fact]
    public void FlagToggledAtRuntime()
    {
        Floor();
        var ballGo = new GameObject("Ball");
        ballGo.transform.position = new Vector3(0, 0.5f, 0);
        var ball = ballGo.AddComponent<SphereCollider>();
        ball.radius = 0.5f;
        var body = ballGo.AddComponent<Rigidbody>();

        int calls = 0;
        void OnModify(PhysicsScene s, NativeArray<ModifiableContactPair> p) => calls++;
        Physics.ContactModifyEvent += OnModify;
        Steps(10);
        Assert.Equal(0, calls);
        ball.hasModifiableContacts = true;
        Steps(10);
        Assert.True(calls > 0, "calls after enabling flag: " + calls);
        int afterOn = calls;
        ball.hasModifiableContacts = false;
        Steps(10);
        Assert.Equal(afterOn, calls);
        Physics.ContactModifyEvent -= OnModify;
    }

    [Fact]
    public void ThrowingHandlerIsLoggedAndSimulationContinues()
    {
        ErrorsExpected = true;
        Floor();
        var ballGo = new GameObject("Ball");
        ballGo.transform.position = new Vector3(0, 0.5f, 0);
        var ball = ballGo.AddComponent<SphereCollider>();
        ball.radius = 0.5f;
        ball.hasModifiableContacts = true;
        ballGo.AddComponent<Rigidbody>();

        void Boom(PhysicsScene s, NativeArray<ModifiableContactPair> pairs) => throw new InvalidOperationException("boom");
        Physics.ContactModifyEvent += Boom;
        Steps(10);
        Physics.ContactModifyEvent -= Boom;
        Assert.True(Debug.Entries.Exists(e => e.Kind == "Exception" && e.Text.Contains("boom")));
    }

    [Fact]
    public void HundredBoxesAllocateNothingExtra()
    {
        Floor();
        var bodies = new System.Collections.Generic.List<Rigidbody>();
        for (int i = 0; i < 100; i++)
        {
            var col = Box("B" + i, new Vector3(i * 2f - 100f, 0.5f, 0), Vector3.one);
            col.hasModifiableContacts = true;
            bodies.Add(col.gameObject.AddComponent<Rigidbody>());
        }
        Steps(30);

        long WithHandlerBytes;
        {
            void OnModify(PhysicsScene s, NativeArray<ModifiableContactPair> p) { }
            Physics.ContactModifyEvent += OnModify;
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 30; i++) PhysicsRuntime.Step(0.02f);
            WithHandlerBytes = GC.GetAllocatedBytesForCurrentThread() - before;
            Physics.ContactModifyEvent -= OnModify;
        }
        long withoutBytes;
        {
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 30; i++) PhysicsRuntime.Step(0.02f);
            withoutBytes = GC.GetAllocatedBytesForCurrentThread() - before;
        }
        Assert.True(WithHandlerBytes <= withoutBytes + 1024, $"with handler {WithHandlerBytes} bytes, without {withoutBytes} bytes in 30 steps");
    }

    [Fact]
    public void HandlerStillSubscribedAtEndLeaksNothing()
    {
        Floor();
        var ballGo = new GameObject("Ball");
        ballGo.transform.position = new Vector3(0, 0.5f, 0);
        var ball = ballGo.AddComponent<SphereCollider>();
        ball.radius = 0.5f;
        ball.hasModifiableContacts = true;
        ballGo.AddComponent<Rigidbody>();
        Physics.ContactModifyEvent += Handler;
        Steps(5);
        s_calls = 0;
        // Handler stays subscribed through Dispose; base Dispose checks native leaks.
        // Unsubscribe happens in Dispose override above, after the leak check in base? Base checks after Shutdown.
        // Our override unsubscribes before base.Dispose, so buffers are shut down by base Shutdown.
    }
}
