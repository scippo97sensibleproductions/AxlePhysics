using System;
using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

public sealed class JointBreakMessageTests : World
{
    sealed class FloatRecorder : MonoBehaviour
    {
        internal int Count;
        internal float Last;
        void OnJointBreak(float force) { Count++; Last = force; }
    }

    sealed class NoArgRecorder : MonoBehaviour
    {
        internal int Count;
        void OnJointBreak() { Count++; }
    }

    sealed class CoroutineRecorder : MonoBehaviour
    {
        internal int Count;
        internal float Last;
        internal IEnumerator OnJointBreak(float force)
        {
            Count++;
            Last = force;
            yield break;
        }
    }

    sealed class PublicRecorder : MonoBehaviour
    {
        internal int Count;
        public void OnJointBreak(float force) { Count++; }
    }

    class InheritedBase : MonoBehaviour
    {
        internal int Count;
        internal float Last;
        protected void OnJointBreak(float force) { Count++; Last = force; }
    }

    sealed class InheritedRecorder : InheritedBase { }

    sealed class Thrower : MonoBehaviour
    {
        void OnJointBreak(float force) => throw new InvalidOperationException("boom");
    }

    sealed class BadSignature : MonoBehaviour
    {
        internal int Count;
        void OnJointBreak(int force) { Count++; }
    }

    sealed class AllocationRecorder : MonoBehaviour
    {
        internal int Count;
        void OnJointBreak(float force) { Count++; }
    }

    sealed class MultiSender : MonoBehaviour
    {
        internal MonoBehaviour[] Targets;
        internal void SendAll(float force)
        {
            for (int i = 0; i < Targets.Length; i++) MessageHandlers.SendJointBreak(Targets[i], force);
        }
    }

    [Fact]
    public void VoidFloatHandlerReceivesForceValue()
    {
        var go = new GameObject("VoidBreak");
        FloatRecorder rec = go.AddComponent<FloatRecorder>();
        MessageHandlers.SendJointBreak(rec, 42.5f);
        Assert.Equal(1, rec.Count);
        Assert.Equal(42.5f, rec.Last);
    }

    [Fact]
    public void NoArgumentHandlerReceivesBreak()
    {
        var go = new GameObject("NoArgBreak");
        NoArgRecorder rec = go.AddComponent<NoArgRecorder>();
        MessageHandlers.SendJointBreak(rec, 99f);
        Assert.Equal(1, rec.Count);
    }

    [Fact]
    public void CoroutineHandlerIsStarted()
    {
        var go = new GameObject("CoroutineBreak");
        CoroutineRecorder rec = go.AddComponent<CoroutineRecorder>();
        MessageHandlers.SendJointBreak(rec, 7f);
        Assert.Equal(1, rec.Count);
        Assert.Equal(7f, rec.Last);
    }

    [Fact]
    public void PrivateHandlerReceivesBreak()
    {
        var go = new GameObject("PrivateBreak");
        FloatRecorder rec = go.AddComponent<FloatRecorder>();
        MessageHandlers.SendJointBreak(rec, 3f);
        Assert.Equal(1, rec.Count);
        Assert.Equal(3f, rec.Last);
    }

    [Fact]
    public void InheritedHandlerReceivesBreak()
    {
        var go = new GameObject("InheritedBreak");
        InheritedRecorder rec = go.AddComponent<InheritedRecorder>();
        MessageHandlers.SendJointBreak(rec, 11f);
        Assert.Equal(1, rec.Count);
        Assert.Equal(11f, rec.Last);
    }

    [Fact]
    public void PublicHandlerReceivesBreak()
    {
        var go = new GameObject("PublicBreak");
        PublicRecorder rec = go.AddComponent<PublicRecorder>();
        MessageHandlers.SendJointBreak(rec, 5f);
        Assert.Equal(1, rec.Count);
    }

    [Fact]
    public void InactiveObjectGetsNothingDisabledScriptStillGetsIt()
    {
        var activeGo = new GameObject("ActiveBreak");
        FloatRecorder disabled = activeGo.AddComponent<FloatRecorder>();
        disabled.enabled = false;
        var inactiveGo = new GameObject("InactiveBreak");
        FloatRecorder inactive = inactiveGo.AddComponent<FloatRecorder>();
        inactiveGo.SetActive(false);

        MessageHandlers.SendJointBreak(disabled, 1f);
        MessageHandlers.SendJointBreak(inactive, 1f);

        Assert.Equal(1, disabled.Count);
        Assert.Equal(0, inactive.Count);
    }

    [Fact]
    public void ExceptionInOneScriptDoesNotStopNext()
    {
        ErrorsExpected = true;
        var go = new GameObject("ExceptionBreak");
        Thrower thrower = go.AddComponent<Thrower>();
        FloatRecorder rec = go.AddComponent<FloatRecorder>();

        MessageHandlers.SendJointBreak(thrower, 1f);
        MessageHandlers.SendJointBreak(rec, 2f);

        Assert.Equal(1, rec.Count);
        Assert.Equal(2f, rec.Last);
        bool logged = false;
        foreach (var e in Debug.Entries) if (e.Kind == "Exception" && e.Text.Contains("boom")) logged = true;
        Assert.True(logged);
    }

    [Fact]
    public void MultiScriptSendContinuesPastThrower()
    {
        ErrorsExpected = true;
        var go = new GameObject("MultiBreak");
        MultiSender sender = go.AddComponent<MultiSender>();
        Thrower thrower = go.AddComponent<Thrower>();
        FloatRecorder rec = go.AddComponent<FloatRecorder>();
        sender.Targets = new MonoBehaviour[] { thrower, rec };

        sender.SendAll(4f);

        Assert.Equal(1, rec.Count);
        Assert.Equal(4f, rec.Last);
    }

    [Fact]
    public void BadSignatureLogsErrorAndDoesNotCall()
    {
        ErrorsExpected = true;
        var go = new GameObject("BadBreak");
        BadSignature bad = go.AddComponent<BadSignature>();
        MessageHandlers.SendJointBreak(bad, 1f);
        Assert.Equal(0, bad.Count);
        bool logged = false;
        foreach (var e in Debug.Entries) if (e.Kind == "Error" && e.Text.Contains("OnJointBreak")) logged = true;
        Assert.True(logged);
    }

    [Fact]
    public void SecondCallOfVoidHandlerAllocatesNothing()
    {
        var go = new GameObject("AllocBreak");
        AllocationRecorder rec = go.AddComponent<AllocationRecorder>();
        MessageHandlers.SendJointBreak(rec, 1f);
        Assert.Equal(1, rec.Count);

        long allocated = Allocations.Steady(() => MessageHandlers.SendJointBreak(rec, 2f));
        Assert.Equal(0, allocated);
        Assert.True(rec.Count >= 2, $"rec.Count {rec.Count}");
    }

    sealed class NoHandler : MonoBehaviour { }

    [Fact]
    public void MissingHandlerDoesNothing()
    {
        var go = new GameObject("MissingBreak");
        NoHandler rec = go.AddComponent<NoHandler>();
        MessageHandlers.SendJointBreak(rec, 1f);
        MessageHandlers.SendJointBreak(null, 1f);
    }
}
