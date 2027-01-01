using System;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

public sealed class ColliderOwnershipTests : World
{
    // Nearest Rigidbody at or above a collider owns it; statics belong to no body and
    // the nearest Rigidbody wins over a farther one.

    static BoxCollider ChildBox(string name, Transform parent, Vector3 worldPosition, Vector3 size)
    {
        var go = new GameObject(name);
        go.transform.SetParent(parent, false);
        go.transform.position = worldPosition;
        var box = go.AddComponent<BoxCollider>();
        box.size = size;
        return box;
    }

    static GameObject ChildGo(string name, Transform parent, Vector3 worldPosition)
    {
        var go = new GameObject(name);
        go.transform.SetParent(parent, false);
        go.transform.position = worldPosition;
        return go;
    }

    [Fact]
    public void ChildColliders_BelongToNearestRigidbody_AndNullWithoutOne()
    {
        Rigidbody outer = DynamicBox("Outer", new Vector3(0, 5, 0));
        GameObject mid = ChildGo("Mid", outer.transform, Vector3.zero);
        BoxCollider grandchild = ChildBox("Grandchild", mid.transform, Vector3.zero, Vector3.one);
        Assert.Same(outer, grandchild.attachedRigidbody);

        Rigidbody inner = mid.AddComponent<Rigidbody>(); // nearest above now the inner body
        Assert.Same(inner, grandchild.attachedRigidbody);

        BoxCollider loose = Box("Loose", new Vector3(10, 5, 0), Vector3.one);
        Assert.Null(loose.attachedRigidbody);
    }

    [Fact]
    public void RigidbodyAddedToParent_TakesOverChildren_AndDestroyingItFreesThem()
    {
        Floor();
        var parent = new GameObject("Parent");
        parent.transform.position = new Vector3(0, 2, 0);
        BoxCollider child = ChildBox("Child", parent.transform, new Vector3(0, 2, 0), Vector3.one);
        Assert.Null(child.attachedRigidbody);

        Rigidbody body = parent.AddComponent<Rigidbody>();
        Assert.Same(body, child.attachedRigidbody);
        Steps(120); // held by the dynamic body, settles on the floor: cube centre 0.5
        Near(new Vector3(0, 0.5f, 0), parent.transform.position, 0.05f);
        Near(new Vector3(0, 0.5f, 0), child.transform.position, 0.05f);

        Object.DestroyImmediate(body);
        Assert.Null(child.attachedRigidbody); // static again, still at the resting place
        Assert.True(Physics.Raycast(new Vector3(0, 5, 0), Vector3.down, out RaycastHit hit, 10f));
        Assert.Same(child, hit.collider);
        Near(new Vector3(0, 1f, 0), hit.point, 0.05f); // top of the freed cube, centre 0.5 + half 0.5

        Rigidbody other = DynamicBox("Other", new Vector3(0, 4, 0));
        Steps(120); // must come to rest on the freed static child, centre 1.5
        Near(new Vector3(0, 1.5f, 0), other.transform.position, 0.05f);
    }

    [Fact]
    public void MovedChildBox_NewSpotAfterStep_AndAtOnceAfterSyncTransforms()
    {
        var parent = new GameObject("Parent");
        parent.transform.position = Vector3.zero;
        Rigidbody body = parent.AddComponent<Rigidbody>();
        body.useGravity = false;
        BoxCollider child = ChildBox("Child", parent.transform, new Vector3(5, 0, 0), Vector3.one);
        Assert.True(Physics.Raycast(new Vector3(5, 5, 0), Vector3.down, out RaycastHit before, 10f));
        Assert.Same(child, before.collider);

        child.transform.localPosition = new Vector3(9, 0, 0);
        Assert.False(Physics.Raycast(new Vector3(9, 5, 0), Vector3.down, out _, 10f)); // not yet pulled
        Steps(1);
        Assert.True(Physics.Raycast(new Vector3(9, 5, 0), Vector3.down, out RaycastHit afterStep, 10f));
        Assert.Same(child, afterStep.collider);
        Assert.Equal(4.5f, afterStep.distance, 3); // top at y = 0.5

        child.transform.localPosition = new Vector3(20, 0, 0);
        Physics.SyncTransforms();
        Assert.False(Physics.Raycast(new Vector3(9, 5, 0), Vector3.down, out _, 10f));
        Assert.True(Physics.Raycast(new Vector3(20, 5, 0), Vector3.down, out RaycastHit afterSync, 10f));
        Assert.Same(child, afterSync.collider);
    }

    [Fact]
    public void UniformAndNonUniformScale_OnSelfAndOnParent_DoubleTheCollider()
    {
        // localScale 2 on the collider itself: a 1 m box reaches 1 m each side, top at y = 1.
        BoxCollider scaled = Box("Scaled", Vector3.zero, Vector3.one);
        scaled.transform.localScale = new Vector3(2, 2, 2);
        Assert.True(Physics.Raycast(new Vector3(0, 5, 0), Vector3.down, out RaycastHit hit1, 10f));
        Assert.Same(scaled, hit1.collider);
        Assert.Equal(4f, hit1.distance, 3);
        Assert.True(Physics.Raycast(new Vector3(0, 5, 0.9f), Vector3.down, out RaycastHit hit1b, 10f));
        Assert.Same(scaled, hit1b.collider);
        Object.DestroyImmediate(scaled.gameObject);

        // (2,1,3): top stays 0.5, z reaches +-1.5, so z = 1.4 hits and z = 1.6 misses.
        BoxCollider stretched = Box("Stretched", Vector3.zero, Vector3.one);
        stretched.transform.localScale = new Vector3(2, 1, 3);
        Assert.True(Physics.Raycast(new Vector3(0, 5, 1.4f), Vector3.down, out RaycastHit hit2, 10f));
        Assert.Same(stretched, hit2.collider);
        Assert.Equal(4.5f, hit2.distance, 3);
        Assert.False(Physics.Raycast(new Vector3(0, 5, 1.6f), Vector3.down, out _, 10f));
        Object.DestroyImmediate(stretched.gameObject);

        // The scale of a parent grows the child the same way.
        var parent = new GameObject("Parent");
        parent.transform.position = Vector3.zero;
        parent.transform.localScale = new Vector3(2, 2, 2);
        BoxCollider child = ChildBox("Child", parent.transform, Vector3.zero, Vector3.one);
        Assert.True(Physics.Raycast(new Vector3(0, 5, 0.9f), Vector3.down, out RaycastHit hit3, 10f));
        Assert.Same(child, hit3.collider);
        Assert.Equal(4f, hit3.distance, 3);
    }

    [Fact]
    public void ReparentingCollider_MovesItBetweenBodies_AndBothKeepSimulating()
    {
        Floor();
        Rigidbody a = DynamicBox("A", new Vector3(-10, 3, 0));
        Rigidbody b = DynamicBox("B", new Vector3(10, 3, 0));
        BoxCollider child = ChildBox("Child", a.transform, new Vector3(-9, 3, 0), Vector3.one);
        Assert.Same(a, child.attachedRigidbody);

        child.transform.SetParent(b.transform, false); // keeps local offset: lands right of B at (11, 3, 0)
        Assert.Same(b, child.attachedRigidbody);
        Steps(150);
        Near(new Vector3(-10, 0.5f, 0), a.transform.position, 0.05f); // A still simulated, now
        Near(new Vector3(10, 0.5f, 0), b.transform.position, 0.05f); // B still simulated too
        Near(new Vector3(11, 0.5f, 0), child.transform.position, 0.05f); // the reparented cube rides with B
        Assert.True(Physics.Raycast(new Vector3(11, 5, 0), Vector3.down, out RaycastHit hit, 10f));
        Assert.Same(child, hit.collider);
        Near(new Vector3(11, 1f, 0), hit.point, 0.05f); // child cube centre 0.5, top at y = 1
    }

    [Fact]
    public void DisablingOneCollider_TheOtherStillHoldsTheBodyUp()
    {
        Floor();
        var parent = new GameObject("Parent");
        parent.transform.position = new Vector3(0, 3, 0);
        Rigidbody body = parent.AddComponent<Rigidbody>();
        BoxCollider low = ChildBox("Low", parent.transform, new Vector3(0, 2, 0), Vector3.one); // -1 below root
        BoxCollider high = ChildBox("High", parent.transform, new Vector3(0, 4, 0), Vector3.one); // +1 above root
        Steps(5);
        Assert.True(parent.transform.position.y < 3f); // falling

        low.enabled = false;
        Steps(150); // only the high cube (bottom 0.5 above root) touches: root rests at y = -0.5
        Near(new Vector3(0, -0.5f, 0), parent.transform.position, 0.05f);
        Assert.True(Physics.Raycast(new Vector3(0, 5, 0), Vector3.down, out RaycastHit hit, 10f));
        Assert.Same(high, hit.collider);
    }

    [Fact]
    public void BodyWithNoColliders_StillFalls()
    {
        var go = new GameObject("Empty");
        go.transform.position = new Vector3(0, 3, 0);
        Rigidbody body = go.AddComponent<Rigidbody>();
        Steps(40); // 0.8 s of free fall: 0.5 * 9.81 * 0.8^2 = 3.14 m, ends below the start
        Assert.True(body.transform.position.y < 0f, $"y = {body.transform.position.y}");
        Assert.False(Physics.Raycast(new Vector3(0, 5, 0), Vector3.down, out _, 10f));
    }

    [Fact]
    public void RigidbodyOnChild_IsItsOwnBody_AndEndsAtTheRightWorldPlace()
    {
        Floor();
        Rigidbody parent = DynamicBox("Parent", new Vector3(0, 3, 0));
        GameObject childGo = ChildGo("Child", parent.transform, new Vector3(3, 3, 0));
        BoxCollider childCollider = childGo.AddComponent<BoxCollider>();
        childCollider.size = Vector3.one;
        Rigidbody child = childGo.AddComponent<Rigidbody>();
        Assert.Same(child, childCollider.attachedRigidbody);
        Steps(150); // both rest on the floor, side by side, 3 m apart
        Near(new Vector3(0, 0.5f, 0), parent.transform.position, 0.05f);
        Near(new Vector3(3, 0.5f, 0), child.transform.position, 0.05f);
        Near(new Vector3(3, 0, 0), child.transform.localPosition, 0.05f); // its own place relative to the parent body
    }

    [Fact]
    public void InactiveObject_HasNoCollider_UntilActivated_AndInactiveRigidbodyAbove_DeactivatesChildren()
    {
        BoxCollider box = Box("Box", Vector3.zero, Vector3.one);
        box.gameObject.SetActive(false);
        Assert.False(Physics.Raycast(new Vector3(0, 5, 0), Vector3.down, out _, 10f));
        box.gameObject.SetActive(true);
        Assert.True(Physics.Raycast(new Vector3(0, 5, 0), Vector3.down, out RaycastHit hit, 10f));
        Assert.Same(box, hit.collider);

        Rigidbody body = DynamicBox("Body", new Vector3(10, 5, 0));
        BoxCollider child = ChildBox("Child", body.transform, new Vector3(10, 5, 0), Vector3.one);
        body.gameObject.SetActive(false);
        Assert.False(child.gameObject.activeInHierarchy);
        Assert.False(child.isActiveAndEnabled);
        Assert.False(Physics.Raycast(new Vector3(10, 8, 0), Vector3.down, out _, 10f));
        body.gameObject.SetActive(true);
        Assert.True(Physics.Raycast(new Vector3(10, 8, 0), Vector3.down, out RaycastHit hit2, 10f));
        Assert.Same(child, hit2.collider);
    }

    [Fact]
    public void DestroyingHalfTheStaticsInOneFrame_LeavesExactlyTheRest()
    {
        var boxes = new BoxCollider[600];
        for (int i = 0; i < 600; i++)
            boxes[i] = Box("B" + i, new Vector3(i * 2, 0, 0), Vector3.one);
        Steps(1);
        for (int i = 0; i < 600; i += 2) Object.Destroy(boxes[i].gameObject);
        FakeEngine.Frame(0.02f); // end of frame: the deferred destroys take effect
        for (int k = 0; k < 20; k++)
        {
            int i = 101 + k * 26; // odd indices: survivors, hand-picked across the row
            Assert.True(Physics.Raycast(new Vector3(i * 2, 5, 0), Vector3.down, out RaycastHit hit, 10f), $"survivor {i} not hit");
            Assert.Same(boxes[i], hit.collider);
            Assert.Equal(4.5f, hit.distance, 3);
            Assert.False(Physics.Raycast(new Vector3((i + 1) * 2, 5, 0), Vector3.down, out _, 10f), $"destroyed {i + 1} still hit");
        }
    }

    [Fact]
    public void RotatingCarBody_KeepsItsBodyAndShapeOverFortyRuns()
    {
        Floor();
        var car = new GameObject("Car");
        car.transform.position = new Vector3(0, 3, 0);
        car.transform.localRotation = new Quaternion(0, 0, 0.7071068f, 0.7071068f); // 90 deg about Z
        Rigidbody body = car.AddComponent<Rigidbody>();
        body.useGravity = false;
        body.angularVelocity = new Vector3(0, 0, 5f);
        for (int i = 0; i < 30; i++)
            ChildBox("Part" + i, car.transform, new Vector3(i, 3, 0), Vector3.one * 0.5f);

        PhysicsRuntime.PrepareQuery();
        BodyId first = body.Host.Body;
        Assert.True(first.IsValid);
        BodyHost host = body.Host;
        for (int run = 0; run < 40; run++)
        {
            Steps(25); // a quarter turn per run
            Assert.Same(host, PhysicsRuntime.Find(body.Host.Body));
            Assert.Equal(first, body.Host.Body);
            PoseSync.Pull(); // rotation alone must not mark the host dirty (a rebuild would)
            Assert.False(host.Queued, $"run {run}: host queued after rotation-only step");
        }
    }

    [Fact]
    public void NestedBodies_ChildBodyFollowsMovingParent()
    {
        Floor();
        Rigidbody parent = DynamicBox("Parent", new Vector3(0, 3, 0), 2f);
        GameObject childGo = ChildGo("Child", parent.transform, new Vector3(5, 3, 0));
        BoxCollider childCollider = childGo.AddComponent<BoxCollider>();
        childCollider.size = Vector3.one;
        Rigidbody child = childGo.AddComponent<Rigidbody>();
        child.useGravity = false;
        parent.useGravity = false;

        parent.linearVelocity = new Vector3(2, 0, 0);
        Steps(50); // 1 s: the parent travels 2 m; the child's body has no reason to move
        Near(new Vector3(2, 3, 0), parent.transform.position, 0.05f);
        Near(new Vector3(5, 3, 0), child.transform.position, 0.05f); // not carried along by the moving parent
    }
}
