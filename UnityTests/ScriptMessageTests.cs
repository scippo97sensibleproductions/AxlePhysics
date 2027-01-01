using System;
using System.Collections;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

/// <summary>Direct tests of the shared message lookup: private, inherited, hiding, no-arg, base-typed, coroutine, bad-signature and allocation behaviour.</summary>
public sealed class ScriptMessageTests : World
{
    sealed class PrivateRecorder : MonoBehaviour
    {
        internal int Count;
        internal Collision Last;
        void OnCollisionEnter(Collision collision) { Count++; Last = collision; }
    }

    class InheritedBase : MonoBehaviour
    {
        internal int Count;
        internal Collision Last;
        private void OnCollisionEnter(Collision collision) { Count++; Last = collision; }
    }

    sealed class InheritedRecorder : InheritedBase { }

    class HidingBase : MonoBehaviour
    {
        internal int BaseCount;
        void OnCollisionEnter(Collision collision) { BaseCount++; }
    }

    sealed class HidingRecorder : HidingBase
    {
        internal int Count;
        void OnCollisionEnter(Collision collision) { Count++; }
    }

    sealed class NoArgRecorder : MonoBehaviour
    {
        internal int Count;
        void OnCollisionEnter() { Count++; }
    }

    sealed class ObjectRecorder : MonoBehaviour
    {
        internal int Count;
        internal object Last;
        void OnCollisionEnter(object collision) { Count++; Last = collision; }
    }

    sealed class CoroutineRecorder : MonoBehaviour
    {
        internal int Count;
        internal IEnumerator OnCollisionEnter(Collision collision)
        {
            Count++;
            yield break;
        }
    }

    sealed class BadSignature : MonoBehaviour
    {
        internal int Count;
        void OnCollisionEnter(int collision) { Count++; }
    }

    sealed class AllocationRecorder : MonoBehaviour
    {
        internal int Count;
        void OnCollisionEnter(Collision collision) { Count++; }
    }

    private static Collision NewCollision() => new Collision();

    [Fact]
    public void PrivateMethodIsFoundAndCalled()
    {
        var go = new GameObject("PrivateMessage");
        PrivateRecorder rec = go.AddComponent<PrivateRecorder>();
        var message = new ScriptMessage<Collision>("OnCollisionEnter");
        Collision collision = NewCollision();
        Assert.True(message.Handles(typeof(PrivateRecorder)));
        message.Send(rec, collision);
        Assert.Equal(1, rec.Count);
        Assert.Same(collision, rec.Last);
    }

    [Fact]
    public void InheritedPrivateMethodOfBaseClassIsFound()
    {
        var go = new GameObject("InheritedMessage");
        InheritedRecorder rec = go.AddComponent<InheritedRecorder>();
        var message = new ScriptMessage<Collision>("OnCollisionEnter");
        Collision collision = NewCollision();
        Assert.True(message.Handles(typeof(InheritedRecorder)));
        message.Send(rec, collision);
        Assert.Equal(1, rec.Count);
        Assert.Same(collision, rec.Last);
    }

    [Fact]
    public void NewHidingMethodWinsOverBadBaseSignature()
    {
        ErrorsExpected = true;
        var go = new GameObject("HidingMessage");
        HidingRecorder rec = go.AddComponent<HidingRecorder>();
        var message = new ScriptMessage<Collision>("OnCollisionEnter");
        message.Send(rec, NewCollision());
        Assert.Equal(1, rec.Count);
        Assert.Equal(0, rec.BaseCount);
    }

    [Fact]
    public void ZeroParameterFormIsCalled()
    {
        var go = new GameObject("NoArgMessage");
        NoArgRecorder rec = go.AddComponent<NoArgRecorder>();
        var message = new ScriptMessage<Collision>("OnCollisionEnter");
        Assert.True(message.Handles(typeof(NoArgRecorder)));
        message.Send(rec, NewCollision());
        Assert.Equal(1, rec.Count);
    }

    [Fact]
    public void ObjectParameterFormReceivesClassArgument()
    {
        var go = new GameObject("ObjectMessage");
        ObjectRecorder rec = go.AddComponent<ObjectRecorder>();
        var message = new ScriptMessage<Collision>("OnCollisionEnter");
        Collision collision = NewCollision();
        Assert.True(message.Handles(typeof(ObjectRecorder)));
        message.Send(rec, collision);
        Assert.Equal(1, rec.Count);
        Assert.Same(collision, rec.Last);
    }

    [Fact]
    public void CoroutineFormRunsOnlyWhenActiveAndEnabled()
    {
        var activeGo = new GameObject("ActiveCoroutineMessage");
        CoroutineRecorder active = activeGo.AddComponent<CoroutineRecorder>();
        var disabledGo = new GameObject("DisabledCoroutineMessage");
        CoroutineRecorder disabled = disabledGo.AddComponent<CoroutineRecorder>();
        disabled.enabled = false;
        var inactiveGo = new GameObject("InactiveCoroutineMessage");
        CoroutineRecorder inactive = inactiveGo.AddComponent<CoroutineRecorder>();
        inactiveGo.SetActive(false);

        var message = new ScriptMessage<Collision>("OnCollisionEnter");
        Collision collision = NewCollision();
        message.Send(active, collision);
        message.Send(disabled, collision);
        message.Send(inactive, collision);

        Assert.Equal(1, active.Count);
        Assert.Equal(0, disabled.Count);
        Assert.Equal(0, inactive.Count);
    }

    [Fact]
    public void WrongParameterLogsOnceAndNeverAgain()
    {
        ErrorsExpected = true;
        var go = new GameObject("WrongMessage");
        BadSignature bad = go.AddComponent<BadSignature>();
        var message = new ScriptMessage<Collision>("OnCollisionEnter");
        Collision collision = NewCollision();

        message.Send(bad, collision);
        message.Send(bad, collision);
        message.Send(bad, collision);

        Assert.Equal(0, bad.Count);
        Assert.False(message.Handles(typeof(BadSignature)));
        int logged = 0;
        foreach (var e in Debug.Entries) if (e.Kind == "Error" && e.Text.Contains("OnCollisionEnter")) logged++;
        Assert.Equal(1, logged);
    }

    [Fact]
    public void ThousandSendsAllocateNothingAfterTheFirst()
    {
        var go = new GameObject("AllocationMessage");
        AllocationRecorder rec = go.AddComponent<AllocationRecorder>();
        var message = new ScriptMessage<Collision>("OnCollisionEnter");
        Collision collision = NewCollision();
        message.Send(rec, collision);
        Assert.Equal(1, rec.Count);

        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 1000; i++) message.Send(rec, collision);
        long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
        Assert.Equal(0, allocated);
        Assert.Equal(1001, rec.Count);
    }
}
