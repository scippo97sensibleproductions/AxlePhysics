using System;
using System.Collections.Generic;
using System.Diagnostics;
using UnityEngine;
using Xunit;
using Xunit.Abstractions;
namespace AxlePhysics.Unity.Tests;

/// <summary>Step cost and allocation facts for our layer. Timing is reported, never asserted; allocations are asserted.</summary>
public sealed class StepCostTests : World
{
    readonly ITestOutputHelper _output;

    public StepCostTests(ITestOutputHelper output) => _output = output;

    sealed class StayRecorder : MonoBehaviour
    {
        public int Stays;
        void OnCollisionStay(Collision collision) => Stays++;
    }

    [Fact]
    public void Scene1_FreeFallThousandInterpolated()
    {
        var bodies = new List<Rigidbody>(1000);
        for (int i = 0; i < 1000; i++)
        {
            Rigidbody body = DynamicBox("Fall" + i, new Vector3(i * 3f, 100f + (i % 10) * 3f, (i % 25) * 3f));
            body.interpolation = RigidbodyInterpolation.Interpolate;
            bodies.Add(body);
        }
        Steps(60);
        Measure("Scene1 1000 falling interpolated", bodies, true);
    }

    [Fact]
    public void Scene2_RestingStacksWithStayCallbacks()
    {
        Floor();
        var bodies = new List<Rigidbody>(400);
        for (int s = 0; s < 100; s++)
        {
            float x = (s % 25) * 4f - 50f;
            float z = (s / 25) * 4f - 6f;
            for (int level = 0; level < 4; level++)
            {
                Rigidbody body = DynamicBox("Stack" + s + "_" + level, new Vector3(x, 0.5f + level * 1.005f, z));
                body.sleepThreshold = 0f;
                bodies.Add(body);
                if ((s * 4 + level) % 2 == 0) body.gameObject.AddComponent<StayRecorder>();
            }
        }
        Steps(150);
        for (int i = 0; i < bodies.Count; i++)
            if (!bodies[i].IsSleeping()) bodies[i].WakeUp();
        Steps(5);
        OutputSleeping(bodies, "Scene2 before measure");
        Measure("Scene2 400 resting stacks half Stay", bodies, true);
        OutputSleeping(bodies, "Scene2 after measure");
    }

    [Fact]
    public void Scene3_StaticFieldAndCars()
    {
        Floor();
        for (int i = 0; i < 5000; i++)
        {
            float x = (i % 100) * 3f - 150f;
            float z = (i / 100) * 3f - 75f;
            Box("Static" + i, new Vector3(x, 0.25f, z), new Vector3(1f, 0.5f, 1f));
        }
        var bodies = new List<Rigidbody>(50);
        for (int c = 0; c < 50; c++)
        {
            float x = c * 5f - 125f;
            float z = (c % 5) * 6f - 12f;
            var parent = new GameObject("Car" + c);
            parent.transform.position = new Vector3(x, 0.8f, z);
            Rigidbody body = parent.AddComponent<Rigidbody>();
            body.useGravity = false;
            for (int k = 0; k < 30; k++)
            {
                var child = new GameObject("Part" + k);
                child.transform.SetParent(parent.transform, true);
                child.transform.position = new Vector3(x + (k % 6) * 0.8f - 2f, 0.5f + (k / 6) * 0.15f, z + ((k / 12) - 1) * 1.2f);
                BoxCollider box = child.AddComponent<BoxCollider>();
                box.size = new Vector3(0.7f, 0.3f, 1f);
            }
            body.linearVelocity = new Vector3(10f, 0f, 0f);
            bodies.Add(body);
        }
        Steps(60);
        Measure("Scene3 5000 static + 50 cars", bodies, true);
        QueryCostsScene3();
    }

    void Measure(string label, List<Rigidbody> bodies, bool keepAwake)
    {
        // Warm direct measurement path too: one extra step per direct action before timing.
        PhysicsRuntime.Step(0.02f);
        PhysicsRuntime.Step(0.02f);
        PhysicsRuntime.Step(0.02f);
        PhysicsRuntime.Step(0.02f);
        PhysicsRuntime.Step(0.02f);
        PoseSync.Pull();
        PoseSync.Push();

        long frameMedianNs = MedianNs(() =>
        {
            FakeEngine.Frame(0.02f);
            if (keepAwake) PushLightly(bodies);
        }, 60);
        long stepMedianNs = MedianNs(() =>
        {
            PhysicsRuntime.Step(0.02f);
            if (keepAwake) PushLightly(bodies);
        }, 60);
        long pullMedianNs = MedianNs(() => PoseSync.Pull(), 60);
        long pushMedianNs = MedianNs(() => PoseSync.Push(), 60);

        // Best of three: a contact buffer that doubles once is growth; a leak shows in every window.
        long threadBytes = long.MaxValue, totalBytes = long.MaxValue;
        for (int window = 0; window < 3; window++)
        {
            long totalBefore = GC.GetTotalAllocatedBytes(true), threadBefore = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 60; i++)
            {
                PhysicsRuntime.Step(0.02f);
                if (keepAwake) PushLightly(bodies);
            }
            threadBytes = Math.Min(threadBytes, GC.GetAllocatedBytesForCurrentThread() - threadBefore);
            totalBytes = Math.Min(totalBytes, GC.GetTotalAllocatedBytes(true) - totalBefore);
        }
        long perStepThread = threadBytes / 60;
        long remTh = threadBytes % 60;
        long perStepTotal = totalBytes / 60;
        long remTot = totalBytes % 60;

        _output.WriteLine(label + ": frameMedianMs=" + (frameMedianNs / 1000000.0) + " stepMedianMs=" + (stepMedianNs / 1000000.0) + " pullMedianMs=" + (pullMedianNs / 1000000.0) + " pushMedianMs=" + (pushMedianNs / 1000000.0));
        _output.WriteLine(label + ": allocThreadPerStep=" + perStepThread + " rem=" + remTh + " allocTotalPerStep=" + perStepTotal + " rem=" + remTot + " thread60=" + threadBytes + " total60=" + totalBytes);
        // Part attribution, same warmed state, before asserting.
        long pullBefore = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 60; i++) PoseSync.Pull();
        long pullBytes = GC.GetAllocatedBytesForCurrentThread() - pullBefore;
        long pushBefore = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 60; i++) PoseSync.Push();
        long pushBytes = GC.GetAllocatedBytesForCurrentThread() - pushBefore;
        long coreBefore = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 60; i++) PhysicsRuntime.World.Step(0.02f);
        long coreBytes = GC.GetAllocatedBytesForCurrentThread() - coreBefore;
        long restBefore = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 60; i++) { PhysicsRuntime.PrepareQuery(); PushLightly(bodies); }
        long restBytes = GC.GetAllocatedBytesForCurrentThread() - restBefore;
        long core2Before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 60; i++) PhysicsRuntime.World.Step(0.02f);
        long core2Bytes = GC.GetAllocatedBytesForCurrentThread() - core2Before;
        long flushBefore = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 60; i++) PhysicsRuntime.World.Forces.Flush();
        long flushBytes = GC.GetAllocatedBytesForCurrentThread() - flushBefore;
        long beginBefore = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 60; i++) PhysicsRuntime.World.Bodies.BeginStep();
        long beginBytes = GC.GetAllocatedBytesForCurrentThread() - beginBefore;
        long holdBefore = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 60; i++) PhysicsRuntime.World.Mass.HoldFrozenAxes();
        long holdBytes = GC.GetAllocatedBytesForCurrentThread() - holdBefore;
        long nativeBefore = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 60; i++) PhysicsRuntime.World.Context.Step(0.02f);
        long nativeBytes = GC.GetAllocatedBytesForCurrentThread() - nativeBefore;
        long readBefore = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 60; i++) PhysicsRuntime.World.Active.Read();
        long readBytes = GC.GetAllocatedBytesForCurrentThread() - readBefore;
        long drainBefore = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 60; i++) { var recs = new List<AxlePhysics.ContactRecord>(); var rems = new List<AxlePhysics.RemovedContact>(); PhysicsRuntime.World.Context.Step(0.02f); }
        long drainDummyBytes = GC.GetAllocatedBytesForCurrentThread() - drainBefore;
        _output.WriteLine(label + ": drainDummy60=" + drainDummyBytes + " (includes native step, list allocation excluded by empty lists on main)" );
        long dispBefore = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 60; i++) MessageDispatcher.Dispatch(PhysicsRuntime.World);
        long dispBytes = GC.GetAllocatedBytesForCurrentThread() - dispBefore;
        long syncBefore = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 60; i++) PhysicsRuntime.SyncTransforms();
        long syncBytes = GC.GetAllocatedBytesForCurrentThread() - syncBefore;
        long moveBefore = GC.GetAllocatedBytesForCurrentThread();
        PushLightly(bodies);
        long moveBytes = GC.GetAllocatedBytesForCurrentThread() - moveBefore;
        _output.WriteLine(label + ": allocDispatch60=" + dispBytes + " allocSyncTransforms60=" + syncBytes + " allocPushOnce=" + moveBytes);
        _output.WriteLine(label + ": allocPull60=" + pullBytes + " allocPush60=" + pushBytes + " allocCore60=" + coreBytes + " coreAgain60=" + core2Bytes + " allocPreparePush60=" + restBytes + " thread60=" + threadBytes);
        _output.WriteLine(label + ": coreParts60 flush=" + flushBytes + " beginStep=" + beginBytes + " holdFrozen=" + holdBytes + " nativeStep=" + nativeBytes + " activeRead=" + readBytes);
        // Residual attribution: thread60 minus fully attributed parts (pull/push/core/dispatch).
        long residual = threadBytes - pullBytes - pushBytes - coreBytes - dispBytes;
        _output.WriteLine(label + ": residual60=" + residual);
        // Source cited from reading: Core/ActivePoses.cs:105 Parallel.ForEach(Partitioner) allocates; Core/ContactRecorder.cs:264-274 Drain+Sort; Core/ContactTracker.cs dictionary/foreach enumerators in resting loops 152/180; Unity/MessageDispatcher.cs:116 new Collision when reuse=false and Collision.Fill Unity/Collision.cs:97.
        Assert.True(perStepThread <= 200, label + ": allocated " + threadBytes + " bytes in 60 steps (" + perStepThread + " rem " + remTh + " per step) on main thread, limit 200 bytes/step");
    }

    static void PushLightly(List<Rigidbody> bodies)
    {
        for (int i = 0; i < bodies.Count; i++)
        {
            Rigidbody body = bodies[i];
            if (body == null) continue;
            body.WakeUp();
            body.AddForce(Vector3.up * 0.01f, ForceMode.VelocityChange);
        }
    }

    void OutputSleeping(List<Rigidbody> bodies, string label)
    {
        int sleeping = 0;
        for (int i = 0; i < bodies.Count; i++) if (bodies[i].IsSleeping()) sleeping++;
        _output.WriteLine(label + ": sleeping=" + sleeping + "/" + bodies.Count);
    }

    static long MedianNs(Action action, int runs)
    {
        var samples = new long[runs];
        for (int i = 0; i < runs; i++)
        {
            Stopwatch sw = Stopwatch.StartNew();
            action();
            sw.Stop();
            samples[i] = sw.ElapsedTicks * 1000000000L / Stopwatch.Frequency;
        }
        Array.Sort(samples);
        return samples[runs / 2];
    }

    void QueryCostsScene3()
    {
        var results = new RaycastHit[16];
        var colliders = new Collider[16];
        Vector3 origin = new Vector3(0f, 5f, 0f);
        Vector3 down = Vector3.down;
        Physics.Raycast(origin, down, out _, 10f);
        Physics.SphereCast(origin, 0.5f, down, out _, 10f);
        Physics.OverlapSphereNonAlloc(origin, 1f, colliders);

        long rayNs = MedianNs(() => Physics.Raycast(origin, down, out _, 10f), 1000);
        long sphereCastNs = MedianNs(() => Physics.SphereCast(origin, 0.5f, down, out _, 10f), 1000);
        long overlapNs = MedianNs(() => Physics.OverlapSphereNonAlloc(origin, 1f, colliders), 1000);
        _output.WriteLine("Scene3 queries: rayMedianNs=" + rayNs + " sphereCastMedianNs=" + sphereCastNs + " overlapSphereNonAllocMedianNs=" + overlapNs);

        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 1000; i++) Physics.Raycast(origin, down, out _, 10f);
        long rayBytes = GC.GetAllocatedBytesForCurrentThread() - before;
        before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 1000; i++) Physics.SphereCast(origin, 0.5f, down, out _, 10f);
        long sphereCastBytes = GC.GetAllocatedBytesForCurrentThread() - before;
        before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 1000; i++) Physics.OverlapSphereNonAlloc(origin, 1f, colliders);
        long overlapBytes = GC.GetAllocatedBytesForCurrentThread() - before;
        _output.WriteLine("Scene3 query alloc 1000: ray=" + rayBytes + " sphereCast=" + sphereCastBytes + " overlapNonAlloc=" + overlapBytes);
        Assert.Equal(0, rayBytes);
        Assert.Equal(0, overlapBytes);
    }
}
