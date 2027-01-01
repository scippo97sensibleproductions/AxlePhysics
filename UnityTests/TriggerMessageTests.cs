using System;
using System.Collections.Generic;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

/// <summary>Unity trigger-message behaviour against the Jolt-backed runtime.</summary>
public sealed class TriggerMessageTests : World
{
    sealed class Recorder : MonoBehaviour
    {
        public readonly List<Collider> TriggerEnterOthers = new();
        public readonly List<Collider> TriggerStayOthers = new();
        public readonly List<Collider> TriggerExitOthers = new();
        public readonly List<Collider> CollisionEnterOthers = new();
        public readonly List<Collider> CollisionStayOthers = new();
        public readonly List<Collider> CollisionExitOthers = new();
        public int TriggerEnters => TriggerEnterOthers.Count;
        public int TriggerStays => TriggerStayOthers.Count;
        public int TriggerExits => TriggerExitOthers.Count;
        public int CollisionEnters => CollisionEnterOthers.Count;
        public int CollisionStays => CollisionStayOthers.Count;
        public int CollisionExits => CollisionExitOthers.Count;
        public void OnCollisionEnter(Collision c) => CollisionEnterOthers.Add(c.collider);
        public void OnCollisionStay(Collision c) => CollisionStayOthers.Add(c.collider);
        public void OnCollisionExit(Collision c) => CollisionExitOthers.Add(c.collider);
        public void OnTriggerEnter(Collider other) => TriggerEnterOthers.Add(other);
        public void OnTriggerStay(Collider other) => TriggerStayOthers.Add(other);
        public void OnTriggerExit(Collider other) => TriggerExitOthers.Add(other);
    }

    [Fact]
    public void DynamicBoxFallsThroughTriggerBoxWithoutSlowing()
    {
        BoxCollider trigger = Box("Trigger", new Vector3(0, 0, 0), new Vector3(10, 2, 10));
        trigger.isTrigger = true;
        Recorder triggerRec = trigger.gameObject.AddComponent<Recorder>();

        Rigidbody through = DynamicBox("Through", new Vector3(0, 5, 0));
        Rigidbody control = DynamicBox("Control", new Vector3(20, 5, 0));
        Recorder throughRec = through.gameObject.AddComponent<Recorder>();

        Steps(120);

        Assert.Equal(1, throughRec.TriggerEnters);
        Assert.Same(trigger, throughRec.TriggerEnterOthers[0]);
        Assert.Equal(1, triggerRec.TriggerEnters);
        Assert.Same(through.transform == null ? null : through.GetComponent<BoxCollider>(), triggerRec.TriggerEnterOthers[0]);
        Assert.True(throughRec.TriggerStays >= 1, $"expected at least one TriggerStay for Through, got {throughRec.TriggerStays}");
        Assert.True(triggerRec.TriggerStays >= 1, $"expected at least one TriggerStay for Trigger, got {triggerRec.TriggerStays}");
        Assert.Equal(1, throughRec.TriggerExits);
        Assert.Same(trigger, throughRec.TriggerExitOthers[0]);
        Assert.Equal(1, triggerRec.TriggerExits);
        Assert.Equal(0, throughRec.CollisionEnters);
        Assert.Equal(0, triggerRec.CollisionEnters);
        Assert.True(MathF.Abs(control.transform.position.y - through.transform.position.y) <= 0.05f,
            $"expected equal fall heights, control y={control.transform.position.y}, through y={through.transform.position.y}");
    }

    [Fact]
    public void NoTriggerMessagesForSolidPairAndNoCollisionMessagesForTrigger()
    {
        BoxCollider trigger = Box("Trigger", new Vector3(0, 0, 0), new Vector3(10, 2, 10));
        trigger.isTrigger = true;
        Recorder triggerRec = trigger.gameObject.AddComponent<Recorder>();
        Rigidbody through = DynamicBox("Through", new Vector3(0, 5, 0));
        Recorder throughRec = through.gameObject.AddComponent<Recorder>();

        Box("SideFloor", new Vector3(30, -0.5f, 0), new Vector3(10, 1, 10));
        Rigidbody onFloor = DynamicBox("OnFloor", new Vector3(30, 2, 0));
        Recorder onFloorRec = onFloor.gameObject.AddComponent<Recorder>();

        Steps(120);

        Assert.Equal(0, throughRec.CollisionEnters);
        Assert.Equal(0, throughRec.CollisionStays);
        Assert.Equal(0, triggerRec.CollisionEnters);
        Assert.Equal(0, triggerRec.CollisionStays);
        Assert.Equal(0, triggerRec.CollisionExits);
        Assert.Equal(0, onFloorRec.TriggerEnters);
        Assert.Equal(0, onFloorRec.TriggerStays);
        Assert.Equal(0, onFloorRec.TriggerExits);
        Assert.Equal(1, throughRec.TriggerEnters);
        Assert.True(onFloorRec.CollisionEnters >= 1, $"expected at least one OnCollisionEnter for OnFloor, got {onFloorRec.CollisionEnters}");
    }

    [Fact]
    public void StaticTriggerIgnoresStaticCollider()
    {
        BoxCollider trigger = Box("Trigger", new Vector3(0, 0, 0), new Vector3(4, 4, 4));
        trigger.isTrigger = true;
        Recorder triggerRec = trigger.gameObject.AddComponent<Recorder>();
        BoxCollider inside = Box("Inside", Vector3.zero, Vector3.one) ;
        Recorder insideRec = inside.gameObject.AddComponent<Recorder>();

        Steps(10);

        Assert.Equal(0, triggerRec.TriggerEnters);
        Assert.Equal(0, triggerRec.TriggerStays);
        Assert.Equal(0, triggerRec.TriggerExits);
        Assert.Equal(0, insideRec.TriggerEnters);
        Assert.Equal(0, insideRec.TriggerStays);
        Assert.Equal(0, insideRec.TriggerExits);
    }

    [Fact]
    public void KinematicMovedIntoStaticTriggerReportsEnterStayAndSleepStay()
    {
        BoxCollider trigger = Box("Trigger", new Vector3(0, 0, 0), new Vector3(4, 4, 4));
        trigger.isTrigger = true;
        Recorder triggerRec = trigger.gameObject.AddComponent<Recorder>();

        Rigidbody body = DynamicBox("Kinematic", new Vector3(20, 0, 0));
        body.isKinematic = true;
        Recorder rec = body.gameObject.AddComponent<Recorder>();

        Steps(5);
        Assert.Equal(0, rec.TriggerEnters);

        body.MovePosition(new Vector3(0, 0, 0));
        Steps(3);
        Assert.Equal(1, rec.TriggerEnters);
        Assert.Same(trigger, rec.TriggerEnterOthers[0]);
        Assert.Equal(1, triggerRec.TriggerEnters);
        Assert.True(rec.TriggerStays >= 1, $"expected at least one TriggerStay after entering, got {rec.TriggerStays}");

        int entersAfterMove = rec.TriggerEnters;
        int staysAfterMove = rec.TriggerStays;
        Steps(5);
        Assert.Equal(entersAfterMove, rec.TriggerEnters);
        Assert.True(rec.TriggerStays > staysAfterMove, $"expected Stay to continue while standing in the trigger, got stays {staysAfterMove} -> {rec.TriggerStays}");

        body.Sleep();
        Assert.True(body.IsSleeping());
        int staysWhileAwake = rec.TriggerStays;
        Steps(5);
        Assert.True(body.IsSleeping());
        Assert.True(rec.TriggerStays > staysWhileAwake, $"expected Stay to continue while sleeping in the trigger, got stays {staysWhileAwake} -> {rec.TriggerStays}");
        Assert.Equal(entersAfterMove, rec.TriggerEnters);
        Assert.Equal(0, rec.TriggerExits);
    }

    [Fact]
    public void TriggerAndSolidOnSameRigidbodyReportSeparately()
    {
        Floor();
        Rigidbody body = DynamicBox("Body", new Vector3(0, 3, 0));
        Recorder rec = body.gameObject.AddComponent<Recorder>();
        var childGo = new GameObject("TriggerChild");
        childGo.transform.SetParent(body.transform, false);
        childGo.transform.localPosition = new Vector3(0, 2, 0);
        BoxCollider triggerChild = childGo.AddComponent<BoxCollider>();
        triggerChild.size = new Vector3(4, 6, 4); // reaches 1 m below the body's centre
        triggerChild.isTrigger = true;
        Recorder childRec = childGo.AddComponent<Recorder>();

        Steps(150);

        Near(new Vector3(0, 0.5f, 0), body.transform.position, 0.03f);
        Assert.True(rec.CollisionEnters >= 1, $"expected OnCollisionEnter from the solid part, got {rec.CollisionEnters}");
        Assert.Equal(1, childRec.TriggerEnters);
        Assert.Equal(childRec.TriggerEnters, rec.TriggerEnters);
        Assert.True(childRec.TriggerStays >= 1, $"expected at least one TriggerStay on the trigger child, got {childRec.TriggerStays}");
        Assert.True(rec.TriggerStays >= 1, $"expected at least one TriggerStay on the Rigidbody object, got {rec.TriggerStays}");
        Assert.Same(childRec.TriggerEnterOthers[0], rec.TriggerEnterOthers[0]);
    }

    [Fact]
    public void TurningFloorIntoTriggerLetsRestingBoxFallThrough()
    {
        BoxCollider floor = Floor();
        Rigidbody box = DynamicBox("Box", new Vector3(0, 2, 0));
        Steps(150);
        Near(new Vector3(0, 0.5f, 0), box.transform.position, 0.03f);

        floor.isTrigger = true;
        Steps(60);
        Assert.True(box.transform.position.y < 0f, $"expected box below the floor after turning on isTrigger, got y={box.transform.position.y}");

        floor.isTrigger = false;
        Rigidbody newBox = DynamicBox("NewBox", new Vector3(30, 2, 0));
        Steps(150);
        Near(new Vector3(30, 0.5f, 0), newBox.transform.position, 0.03f);
    }

    [Fact]
    public void DisablingColliderInsideTriggerSendsNoExitAndReenableSendsNewEnter()
    {
        BoxCollider trigger = Box("Trigger", new Vector3(0, 0, 0), new Vector3(4, 4, 4));
        trigger.isTrigger = true;
        Recorder triggerRec = trigger.gameObject.AddComponent<Recorder>();
        Rigidbody body = DynamicBox("Inside", Vector3.zero);
        Recorder rec = body.gameObject.AddComponent<Recorder>();

        Steps(10);
        Assert.Equal(1, rec.TriggerEnters);
        Assert.Equal(1, triggerRec.TriggerEnters);
        Assert.Equal(0, rec.TriggerExits);

        trigger.enabled = false;
        Steps(10);
        Assert.Equal(0, rec.TriggerExits);
        Assert.Equal(0, triggerRec.TriggerExits);

        trigger.enabled = true;
        Steps(10);
        Assert.Equal(2, rec.TriggerEnters);
        Assert.Equal(2, triggerRec.TriggerEnters);
        Assert.Equal(0, rec.TriggerExits);
    }

    [Fact]
    public void DestroyingColliderInsideTriggerSendsNoExit()
    {
        BoxCollider trigger = Box("Trigger", new Vector3(0, 0, 0), new Vector3(4, 4, 4));
        trigger.isTrigger = true;
        Recorder triggerRec = trigger.gameObject.AddComponent<Recorder>();
        Rigidbody body = DynamicBox("Inside", Vector3.zero);
        Recorder rec = body.gameObject.AddComponent<Recorder>();

        Steps(10);
        Assert.Equal(1, rec.TriggerEnters);

        UnityEngine.Object.DestroyImmediate(trigger);
        Steps(10);
        Assert.Equal(0, rec.TriggerExits);
        Assert.Equal(1, rec.TriggerEnters);
    }

    [Fact]
    public void DeactivatingObjectInsideTriggerSendsNoExit()
    {
        BoxCollider trigger = Box("Trigger", new Vector3(0, 0, 0), new Vector3(4, 4, 4));
        trigger.isTrigger = true;
        Recorder triggerRec = trigger.gameObject.AddComponent<Recorder>();
        Rigidbody body = DynamicBox("Inside", Vector3.zero);
        Recorder rec = body.gameObject.AddComponent<Recorder>();

        Steps(10);
        Assert.Equal(1, rec.TriggerEnters);
        Assert.Equal(1, triggerRec.TriggerEnters);

        body.gameObject.SetActive(false);
        Steps(10);
        Assert.Equal(0, rec.TriggerExits);
        Assert.Equal(0, triggerRec.TriggerExits);
    }

    [Fact]
    public void IgnoredLayerPairSuppressesTriggerMessagesUntilEnabledAgain()
    {
        int layerA = 1, layerB = 2;
        BoxCollider trigger = Box("Trigger", new Vector3(0, 0, 0), new Vector3(4, 4, 4));
        trigger.isTrigger = true;
        trigger.gameObject.layer = layerA;
        Recorder triggerRec = trigger.gameObject.AddComponent<Recorder>();

        Rigidbody body = DynamicBox("Inside", Vector3.zero);
        body.gameObject.layer = layerB;
        Recorder rec = body.gameObject.AddComponent<Recorder>();

        Physics.IgnoreLayerCollision(layerA, layerB, true);
        try
        {
            Steps(10);
            Assert.Equal(0, rec.TriggerEnters);
            Assert.Equal(0, rec.TriggerStays);
            Assert.Equal(0, triggerRec.TriggerEnters);

            Physics.IgnoreLayerCollision(layerA, layerB, false);
            Steps(10);
            Assert.Equal(1, rec.TriggerEnters);
            Assert.Equal(1, triggerRec.TriggerEnters);
            Assert.Same(trigger, rec.TriggerEnterOthers[0]);
        }
        finally
        {
            Physics.IgnoreLayerCollision(layerA, layerB, false);
        }
    }

    [Fact]
    public void IgnoreCollisionSuppressesTriggerMessages()
    {
        BoxCollider trigger = Box("Trigger", new Vector3(0, 0, 0), new Vector3(4, 4, 4));
        trigger.isTrigger = true;
        Recorder triggerRec = trigger.gameObject.AddComponent<Recorder>();
        Rigidbody body = DynamicBox("Inside", Vector3.zero);
        Recorder rec = body.gameObject.AddComponent<Recorder>();
        BoxCollider bodyCollider = body.GetComponent<BoxCollider>();

        Physics.IgnoreCollision(trigger, bodyCollider, true);
        try
        {
            Steps(10);
            Assert.Equal(0, rec.TriggerEnters);
            Assert.Equal(0, rec.TriggerStays);
            Assert.Equal(0, rec.TriggerExits);
            Assert.Equal(0, triggerRec.TriggerEnters);
            Assert.Equal(0, triggerRec.TriggerStays);
        }
        finally
        {
            Physics.IgnoreCollision(trigger, bodyCollider, false);
        }
    }

    [Fact]
    public void FallingBoxReportsStayOnEveryStepInsideTrigger()
    {
        // Trigger centre y=0, half height 5: inside spans y in [-5,5]. Box (size 1)
        // starts at y=8. Free fall distance after n steps: 0.5*g*(n*dt)^2, dt=0.02, g=9.81.
        // y(n) = 8 - 0.004 * n^2 * 0.981 /... computed below per step in the loop; the
        // assertion is structural: Stays arrive on consecutive steps with no gaps, and
        // the Enter/Exit pair brackets them exactly once each.
        BoxCollider trigger = Box("Trigger", new Vector3(0, 0, 0), new Vector3(10, 10, 10));
        trigger.isTrigger = true;
        Recorder triggerRec = trigger.gameObject.AddComponent<Recorder>();
        Rigidbody body = DynamicBox("Falling", new Vector3(0, 8, 0));
        Recorder rec = body.gameObject.AddComponent<Recorder>();

        int guard = 0;
        bool sawGap = false;
        int lastStayStep = -10;
        int stepIndex = 0;
        while (rec.TriggerExits == 0 && guard < 400)
        {
            guard++;
            stepIndex++;
            int before = rec.TriggerStays;
            Steps(1);
            if (rec.TriggerStays > before)
            {
                if (lastStayStep >= 0 && stepIndex != lastStayStep + 1) sawGap = true;
                lastStayStep = stepIndex;
            }
        }
        Assert.True(rec.TriggerExits == 1, $"expected exactly one TriggerExit, got {rec.TriggerExits}");
        Assert.Equal(1, rec.TriggerEnters);
        Assert.True(rec.TriggerStays >= 3, $"expected several TriggerStays while falling through, got {rec.TriggerStays}");
        Assert.False(sawGap, "expected a TriggerStay on every step inside the trigger (no gaps)");
        Assert.Equal(1, triggerRec.TriggerEnters);
        Assert.Equal(1, triggerRec.TriggerExits);
    }
}
