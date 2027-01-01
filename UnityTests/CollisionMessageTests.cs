using System;
using System.Collections;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

public sealed class CollisionMessageTests : World
{
    // The recorders keep the Collision after the callback, which needs an object of its own per message.
    public CollisionMessageTests() => Physics.reuseCollisionCallbacks = false;

    public override void Dispose() { Physics.reuseCollisionCallbacks = true; base.Dispose(); }

    sealed class Recorder : MonoBehaviour
    {
        internal int Enters;
        internal int Stays;
        internal int Exits;
        internal Collision Last;
        void OnCollisionEnter(Collision c) { Enters++; Last = c; }
        void OnCollisionStay(Collision c) { Stays++; }
        void OnCollisionExit(Collision c) { Exits++; }
    }

    sealed class NoArgRecorder : MonoBehaviour
    {
        internal int Enters;
        void OnCollisionEnter() { Enters++; }
    }

    sealed class CoroutineRecorder : MonoBehaviour
    {
        internal bool Started;
        internal IEnumerator OnCollisionEnter(Collision c)
        {
            Started = true;
            yield break;
        }
    }

    sealed class Thrower : MonoBehaviour
    {
        void OnCollisionEnter(Collision c) => throw new InvalidOperationException("boom");
    }

    sealed class SelfDestroyer : MonoBehaviour
    {
        void OnCollisionEnter(Collision c) => Destroy(gameObject);
    }

    sealed class OtherDestroyer : MonoBehaviour
    {
        internal GameObject Target;
        void OnCollisionEnter(Collision c) => Destroy(Target);
    }

    sealed class SimulateCaller : MonoBehaviour
    {
        internal Exception Caught;
        void OnCollisionEnter(Collision c)
        {
            try { Physics.Simulate(0.02f); }
            catch (Exception ex) { Caught = ex; }
        }
    }

    [Fact]
    public void ScriptAddedDuringAContactHearsTheRestOfIt()
    {
        Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 0.5f, 0));
        body.sleepThreshold = 0f;
        Steps(20); // nobody listens: the contact is quiet by now
        Recorder late = body.gameObject.AddComponent<Recorder>();
        Steps(60);
        Assert.Equal(0, late.Enters);
        Assert.True(late.Stays > 0, "no Stay within 60 steps");
        body.position = new Vector3(0, 5, 0);
        Steps(2);
        Assert.Equal(1, late.Exits);
    }

    [Fact]
    public void ScriptAddedBeforeTheFirstTouchHearsItAfterAQuietContact()
    {
        Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 0.5f, 0));
        Steps(20);
        body.position = new Vector3(0, 3, 0);
        Steps(2);
        Recorder recorder = body.gameObject.AddComponent<Recorder>();
        Steps(100);
        Assert.Equal(1, recorder.Enters);
        Assert.True(recorder.Stays > 0);
    }

    [Fact]
    public void QuietContactsAreNotReportedButStillHold()
    {
        Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 0.5f, 0));
        body.sleepThreshold = 0f;
        Steps(20);
        Assert.Empty(PhysicsRuntime.World.Changes);
        Steps(100);
        Assert.InRange(body.position.y, 0.45f, 0.52f);
    }

    [Fact]
    public void EnterStayExitAndBothSides()
    {
        BoxCollider floorBox = Floor();
        Recorder floorRec = floorBox.gameObject.AddComponent<Recorder>();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 2, 0));
        Recorder boxRec = body.gameObject.AddComponent<Recorder>();
        Steps(150);
        Assert.Equal(1, boxRec.Enters);
        Assert.Equal(1, floorRec.Enters);
        Assert.True(boxRec.Stays > 0, $"box stays {boxRec.Stays}");
        Assert.True(floorRec.Stays > 0, $"floor stays {floorRec.Stays}");
        body.transform.position = new Vector3(0, 5, 0);
        Steps(5);
        Assert.Equal(1, boxRec.Exits);
        Assert.Equal(1, floorRec.Exits);
    }

    [Fact]
    public void ChildColliderAndRigidbodyObjectBothGetMessages()
    {
        Floor();
        var parent = new GameObject("Parent");
        Rigidbody rb = parent.AddComponent<Rigidbody>();
        Recorder parentRec = parent.AddComponent<Recorder>();
        var child = new GameObject("Child");
        child.transform.SetParent(parent.transform, true);
        child.transform.position = new Vector3(0, 0.5f, 0);
        BoxCollider childBox = child.AddComponent<BoxCollider>();
        childBox.size = Vector3.one;
        Recorder childRec = child.AddComponent<Recorder>();
        Steps(10);
        Assert.Equal(1, parentRec.Enters);
        Assert.Equal(1, childRec.Enters);
        Assert.True(rb != null);
    }

    [Fact]
    public void CollisionFieldsIdentifyOtherSide()
    {
        BoxCollider floorBox = Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 0.6f, 0));
        Recorder rec = body.gameObject.AddComponent<Recorder>();
        Steps(10);
        Assert.Equal(1, rec.Enters);
        Assert.NotNull(rec.Last);
        Assert.Same(floorBox, rec.Last.collider);
        Assert.Same(floorBox.gameObject, rec.Last.gameObject);
        Assert.Null(rec.Last.rigidbody);
        Assert.Same(body, rec.Last.thisRigidbody);
    }

    [Fact]
    public void RelativeVelocityIsOtherMinusThisBeforeImpact()
    {
        Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 1.2f, 0));
        body.useGravity = false;
        body.mass = 2f;
        Recorder rec = body.gameObject.AddComponent<Recorder>();
        body.linearVelocity = new Vector3(0, -5f, 0);
        Steps(20);
        Assert.Equal(1, rec.Enters);
        Assert.NotNull(rec.Last);
        Near(new Vector3(0, 5f, 0), rec.Last.relativeVelocity, 0.3f);
    }

    [Fact]
    public void ContactNormalsAndPoints()
    {
        BoxCollider floorBox = Floor();
        Recorder floorRec = floorBox.gameObject.AddComponent<Recorder>();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 0.6f, 0));
        Recorder boxRec = body.gameObject.AddComponent<Recorder>();
        Steps(10);
        Assert.Equal(1, boxRec.Enters);
        Assert.Equal(1, floorRec.Enters);
        Assert.NotNull(boxRec.Last);
        Assert.NotNull(floorRec.Last);
        Assert.True(boxRec.Last.contactCount > 0);
        Assert.True(floorRec.Last.contactCount > 0);
        Near(Vector3.up, boxRec.Last.GetContact(0).normal, 0.2f);
        Near(Vector3.down, floorRec.Last.GetContact(0).normal, 0.2f);
        Assert.InRange(MathF.Abs(boxRec.Last.GetContact(0).point.y), 0f, 0.05f);
        Assert.InRange(MathF.Abs(floorRec.Last.GetContact(0).point.y), 0f, 0.05f);
    }

    [Fact]
    public void ImpulseForTwoKilogramBoxLandingAtFive()
    {
        Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 1.2f, 0));
        body.useGravity = false;
        body.mass = 2f;
        Recorder rec = body.gameObject.AddComponent<Recorder>();
        body.linearVelocity = new Vector3(0, -5f, 0);
        Steps(20);
        Assert.Equal(1, rec.Enters);
        Assert.NotNull(rec.Last);
        float alongNormal = Vector3.Dot(rec.Last.impulse, Vector3.up);
        Assert.InRange(alongNormal, 9f, 12f);
        Assert.True(rec.Last.contactCount > 0);
        float sumImpulse = 0f;
        for (int i = 0; i < rec.Last.contactCount; i++) sumImpulse += Vector3.Dot(rec.Last.GetContact(i).impulse, Vector3.up);
        Assert.InRange(sumImpulse, 9f, 12f);
    }

    [Fact]
    public void DisabledScriptGetsMessagesInactiveObjectDoesNot()
    {
        Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 0.6f, 0));
        Recorder off = body.gameObject.AddComponent<Recorder>();
        off.enabled = false;
        Recorder on = body.gameObject.AddComponent<Recorder>();
        Steps(10);
        Assert.Equal(1, off.Enters);
        Assert.Equal(1, on.Enters);

        var hidden = new GameObject("Hidden");
        hidden.transform.position = new Vector3(5, 0.6f, 0);
        BoxCollider hiddenBox = hidden.AddComponent<BoxCollider>();
        hiddenBox.size = Vector3.one;
        Recorder hiddenRec = hidden.AddComponent<Recorder>();
        Rigidbody hiddenBody = new GameObject("HiddenBody").AddComponent<Rigidbody>();
        hiddenBody.gameObject.transform.position = new Vector3(5, 0.6f, 0);
        BoxCollider hiddenBodyBox = hiddenBody.gameObject.AddComponent<BoxCollider>();
        hiddenBodyBox.size = Vector3.one;
        Recorder hiddenBodyRec = hiddenBody.gameObject.AddComponent<Recorder>();
        hidden.SetActive(false);
        Steps(5);
        Assert.Equal(0, hiddenRec.Enters);
        Assert.Equal(0, hiddenBodyRec.Enters);
    }

    [Fact]
    public void DestroyingSelfInEnterStillLetsOtherSideGetEnter()
    {
        BoxCollider floorBox = Floor();
        Recorder floorRec = floorBox.gameObject.AddComponent<Recorder>();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 0.6f, 0));
        body.gameObject.AddComponent<SelfDestroyer>();
        Steps(10);
        Object.FlushDestroyed();
        Assert.Equal(1, floorRec.Enters);
    }

    [Fact]
    public void DestroyingOtherInEnterDoesNotError()
    {
        BoxCollider floorBox = Floor();
        Recorder floorRec = floorBox.gameObject.AddComponent<Recorder>();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 0.6f, 0));
        OtherDestroyer od = body.gameObject.AddComponent<OtherDestroyer>();
        od.Target = floorBox.gameObject;
        Steps(10);
        Object.FlushDestroyed();
        Assert.True(floorBox.gameObject == null);
        Assert.Equal(1, floorRec.Enters);
    }

    [Fact]
    public void ExceptionInHandlerIsLoggedAndOthersStillRun()
    {
        ErrorsExpected = true;
        Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 0.6f, 0));
        body.gameObject.AddComponent<Thrower>();
        Recorder rec = body.gameObject.AddComponent<Recorder>();
        Steps(10);
        Assert.Equal(1, rec.Enters);
        bool logged = false;
        foreach (var e in Debug.Entries) if (e.Kind == "Exception" && e.Text.Contains("boom")) logged = true;
        Assert.True(logged);
    }

    [Fact]
    public void NoArgAndCoroutineHandlersWork()
    {
        Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 0.6f, 0));
        NoArgRecorder noArg = body.gameObject.AddComponent<NoArgRecorder>();
        CoroutineRecorder co = body.gameObject.AddComponent<CoroutineRecorder>();
        Steps(10);
        Assert.Equal(1, noArg.Enters);
        Assert.True(co.Started);
    }

    [Fact]
    public void CompoundBodiesGetPerColliderPairMessages()
    {
        Floor();
        var parent = new GameObject("Compound");
        parent.transform.position = new Vector3(0, 0.6f, 0);
        Rigidbody rb = parent.AddComponent<Rigidbody>();
        Recorder rec = parent.AddComponent<Recorder>();
        var childA = new GameObject("A");
        childA.transform.SetParent(parent.transform, true);
        childA.transform.position = new Vector3(-0.4f, 0.6f, 0);
        BoxCollider boxA = childA.AddComponent<BoxCollider>();
        boxA.size = Vector3.one;
        var childB = new GameObject("B");
        childB.transform.SetParent(parent.transform, true);
        childB.transform.position = new Vector3(0.4f, 0.6f, 0);
        BoxCollider boxB = childB.AddComponent<BoxCollider>();
        boxB.size = Vector3.one;
        Steps(10);
        Assert.True(rec.Enters >= 2, $"expected at least 2 enters, got {rec.Enters}");
        Assert.True(rb != null);
    }

    [Fact]
    public void SimulateInsideHandlerThrows()
    {
        var prev = Physics.simulationMode;
        try
        {
            Physics.simulationMode = SimulationMode.Script;
            Floor();
            Rigidbody body = DynamicBox("Box", new Vector3(0, 0.6f, 0));
            SimulateCaller caller = body.gameObject.AddComponent<SimulateCaller>();
            for (int i = 0; i < 10; i++) Physics.Simulate(0.02f);
            Assert.NotNull(caller.Caught);
            Assert.Equal(typeof(InvalidOperationException), caller.Caught.GetType());
        }
        finally { Physics.simulationMode = prev; }
    }
}
