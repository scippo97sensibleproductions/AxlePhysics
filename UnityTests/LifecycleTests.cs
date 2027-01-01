using System;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

/// <summary>Lifecycle facts from Unity's API, checked against our runtime: shutdown/restart, creation and
/// destruction from callbacks, simulation modes, gravity and surface materials.</summary>
public sealed class LifecycleTests : World
{
    sealed class SpawnOnHit : MonoBehaviour
    {
        internal static Rigidbody Spawned;
        internal static int Hits;
        void OnCollisionEnter(Collision c)
        {
            Hits++;
            if (Spawned != null) return;
            Spawned = DynamicBox("Spawned", new Vector3(5, 3, 0));
        }
    }

    sealed class FixedDestroyer : MonoBehaviour
    {
        internal static GameObject Target;
        internal static bool Immediate;
        internal int FixedCount;
        void FixedUpdate()
        {
            FixedCount++;
            if (Target == null) return;
            if (Immediate) Object.DestroyImmediate(Target);
            else Object.Destroy(Target);
            Target = null;
        }
        void OnCollisionEnter(Collision c) => FixedCount += 1000;
    }

    sealed class MessageCounter : MonoBehaviour
    {
        internal int Collisions;
        internal int Triggers;
        void OnCollisionEnter(Collision c) => Collisions++;
        void OnTriggerEnter(Collider c) => Triggers++;
    }

    static PhysicsMaterial Material(float dyn, float stat, float bounce, PhysicsMaterialCombine fComb, PhysicsMaterialCombine bComb)
    {
        var m = ScriptableObject.CreateInstance<PhysicsMaterial>();
        m.dynamicFriction = dyn;
        m.staticFriction = stat;
        m.bounciness = bounce;
        m.frictionCombine = fComb;
        m.bounceCombine = bComb;
        return m;
    }

    [Fact]
    public void ShutdownMidPlayThenStepsWorkAgainWithZeroVelocity()
    {
        Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 2, 0));
        Steps(10);
        Assert.InRange(body.transform.position.y, 1.75f, 1.9f);
        Assert.True(body.linearVelocity.magnitude > 1f);
        Vector3 atShutdown = body.transform.position;
        PhysicsRuntime.Shutdown();
        Near(Vector3.zero, body.linearVelocity, 0.02f);
        Steps(5);
        float firstY = body.transform.position.y;
        Assert.True(firstY < 2f);
        Assert.True(firstY < atShutdown.y);
        Steps(200);
        Near(new Vector3(0, 0.5f, 0), body.transform.position, 0.03f);
        Assert.True(body.linearVelocity.magnitude < 0.5f);
    }

    [Fact]
    public void DisabledDuringShutdownCollidersWorkAfterEnable()
    {
        BoxCollider floor = Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 2, 0));
        BoxCollider boxCol = body.GetComponent<BoxCollider>();
        Steps(3);
        boxCol.enabled = false;
        PhysicsRuntime.Shutdown();
        boxCol.enabled = true;
        Steps(200);
        Near(new Vector3(0, 0.5f, 0), body.transform.position, 0.03f);
    }

    [Fact]
    public void FiveShutdownCycles()
    {
        for (int cycle = 0; cycle < 5; cycle++)
        {
            PhysicsRuntime.Shutdown();
            Floor();
            Rigidbody body = DynamicBox("Box", new Vector3(0, 2, 0));
            Steps(20);
            Assert.True(body.transform.position.y < 2f);
            Assert.True(body.transform.position.y > 0f);
            GameObject.DestroyAll();
            PhysicsRuntime.Shutdown();
            Assert.Equal(0, global::Unity.Collections.NativeMemory.Live);
        }
    }

    [Fact]
    public void InstantiatingFromCollisionCallbackWorks()
    {
        SpawnOnHit.Spawned = null;
        SpawnOnHit.Hits = 0;
        Floor();
        Rigidbody box = DynamicBox("Box", new Vector3(0, 1, 0));
        box.gameObject.AddComponent<SpawnOnHit>();
        Steps(150);
        Assert.True(SpawnOnHit.Hits >= 1);
        Assert.NotNull(SpawnOnHit.Spawned);
        Near(new Vector3(5, 0.5f, 0), SpawnOnHit.Spawned.transform.position, 0.05f);
    }

    [Fact]
    public void DestroyWithDelayDuringFixedUpdateStopsMessages()
    {
        Floor();
        Rigidbody box = DynamicBox("Box", new Vector3(0, 1, 0));
        var counter = box.gameObject.AddComponent<MessageCounter>();
        var destroyer = box.gameObject.AddComponent<FixedDestroyer>();
        FixedDestroyer.Target = box.gameObject;
        FixedDestroyer.Immediate = false;
        Steps(1);
        Assert.True(box.gameObject == null);
        Steps(60);
        Assert.Equal(0, counter.Collisions);
        Assert.True(destroyer.FixedCount < 1000);
    }

    [Fact]
    public void DestroyImmediateDuringFixedUpdateStopsMessages()
    {
        Floor();
        Rigidbody box = DynamicBox("Box", new Vector3(0, 1, 0));
        var counter = box.gameObject.AddComponent<MessageCounter>();
        var destroyer = box.gameObject.AddComponent<FixedDestroyer>();
        FixedDestroyer.Target = box.gameObject;
        FixedDestroyer.Immediate = true;
        Steps(1);
        Assert.True(box.gameObject == null);
        Steps(60);
        Assert.Equal(0, counter.Collisions);
        Assert.True(destroyer.FixedCount < 1000);
    }

    [Fact]
    public void VelocityMassConstraintsAndKinematicSetBeforeFirstStep()
    {
        Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 3, 0));
        body.mass = 5f;
        body.constraints = RigidbodyConstraints.FreezePositionX | RigidbodyConstraints.FreezePositionZ;
        body.linearVelocity = new Vector3(1.5f, 0f, 2f);
        Steps(1);
        Assert.Equal(5f, body.mass, 3);
        Vector3 after1 = body.transform.position;
        Assert.True(MathF.Abs(after1.x) < 0.02f);
        Assert.True(MathF.Abs(after1.z) < 0.02f);
        Steps(100);
        Near(new Vector3(0, 0.5f, 0), body.transform.position, 0.03f);

        Rigidbody kinematic = DynamicBox("Kinematic", new Vector3(5, 3, 0));
        kinematic.isKinematic = true;
        kinematic.linearVelocity = new Vector3(0f, -5f, 0f);
        Steps(10);
        Assert.True(kinematic.isKinematic);
        Near(new Vector3(5, 3, 0), kinematic.transform.position, 0.02f);
    }

    [Fact]
    public void RigidbodyWithoutCollidersThenColliderAddedAfterTenStepsKeepsMassAndCollides()
    {
        Floor();
        var go = new GameObject("Empty");
        go.transform.position = new Vector3(0, 3, 0);
        Rigidbody body = go.AddComponent<Rigidbody>();
        body.mass = 7f;
        Steps(10);
        Assert.True(body.transform.position.y < 3f);
        var col = go.AddComponent<BoxCollider>();
        col.size = Vector3.one;
        Steps(5);
        Assert.Equal(7f, body.mass, 3);
        Steps(200);
        Assert.True(body.transform.position.y < 1.5f, $"body y was {body.transform.position.y} after adding collider, expected it to have fallen to the floor");
        Near(new Vector3(0, 0.5f, 0), body.transform.position, 0.05f);
    }

    [Fact]
    public void ScriptSimulationModeFramesDoNotStepButSimulateDoes()
    {
        try
        {
            Floor();
            Rigidbody body = DynamicBox("Box", new Vector3(0, 3, 0));
            Steps(2);
            float y2 = body.transform.position.y;
            Assert.True(y2 < 3f);
            Physics.simulationMode = SimulationMode.Script;
            Steps(10);
            Assert.Equal(y2, body.transform.position.y, 4);
            Physics.Simulate(0.02f);
            float y3 = body.transform.position.y;
            Assert.True(y3 < y2);
            Physics.Simulate(0.02f);
            Assert.True(body.transform.position.y < y3);
        }
        finally { Physics.simulationMode = SimulationMode.FixedUpdate; }
    }

    [Fact]
    public void UpdateSimulationModeStepsOncePerFrameByDeltaTime()
    {
        try
        {
            Floor();
            Rigidbody body = DynamicBox("Box", new Vector3(0, 3, 0));
            Steps(2);
            Physics.simulationMode = SimulationMode.Update;
            FakeEngine.Frame(0.02f);
            float afterOne = body.transform.position.y;
            Assert.True(afterOne < 3f);
            Assert.True(afterOne > 2f);
            FakeEngine.Frame(0.02f);
            Assert.True(body.transform.position.y < afterOne);
        }
        finally { Physics.simulationMode = SimulationMode.FixedUpdate; }
    }

    [Fact]
    public void GravityChangeActsOnNextStep()
    {
        try
        {
            Physics.gravity = new Vector3(0, -9.81f, 0);
            Floor();
            Rigidbody body = DynamicBox("Box", new Vector3(0, 3, 0));
            Steps(2);
            float yBefore = body.transform.position.y;
            float vyBefore = body.linearVelocity.y;
            float speedBefore = MathF.Abs(vyBefore);
            Physics.gravity = Vector3.zero;
            Steps(5);
            Assert.True(MathF.Abs(MathF.Abs(body.linearVelocity.y) - speedBefore) < 0.05f, $"vy changed from {vyBefore} to {body.linearVelocity.y} with zero gravity, expected speed unchanged");
            Physics.gravity = new Vector3(0, -20f, 0);
            Steps(1);
            Assert.True(body.transform.position.y < yBefore - 0.005f);
            Assert.True(body.linearVelocity.y < vyBefore - 0.1f);
        }
        finally { Physics.gravity = new Vector3(0, -9.81f, 0); }
    }

    [Fact]
    public void InstallTwiceStepsOnceAndUninstallStopsSteps()
    {
        PhysicsLoop.Install();
        PhysicsLoop.Install();
        Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 3, 0));
        Steps(10);
        Assert.Equal(3f - 0.02f * 0.02f * 9.81f * 55f, body.transform.position.y, 3); // ten steps; twenty would be 0.82 m
        PhysicsLoop.Uninstall();
        float frozen = body.transform.position.y;
        Steps(10);
        Assert.Equal(frozen, body.transform.position.y, 4);
        PhysicsLoop.Install();
    }

    [Fact]
    public void BouncyBallWithMaximumBounceCombineReturnsAboveOnePointFive()
    {
        var floorCol = Floor();
        var mat = Material(0.6f, 0.6f, 1f, PhysicsMaterialCombine.Average, PhysicsMaterialCombine.Maximum);
        floorCol.sharedMaterial = mat;
        var ballGo = new GameObject("Ball");
        ballGo.transform.position = new Vector3(0, 2, 0);
        var sphere = ballGo.AddComponent<SphereCollider>();
        sphere.radius = 0.5f;
        sphere.sharedMaterial = Material(0f, 0f, 0f, PhysicsMaterialCombine.Average, PhysicsMaterialCombine.Average);
        Rigidbody body = ballGo.AddComponent<Rigidbody>();
        float maxY = 0f;
        for (int i = 0; i < 80; i++)
        {
            Steps(1);
            if (body.transform.position.y > maxY && i > 20) maxY = body.transform.position.y;
        }
        Assert.True(maxY > 1.5f, $"peak after bounce was {maxY}, expected above 1.5");
    }

    [Fact]
    public void ZeroFrictionWithMinimumSlidesWithoutSlowing()
    {
        var floorCol = Floor();
        floorCol.sharedMaterial = Material(0f, 0f, 0f, PhysicsMaterialCombine.Minimum, PhysicsMaterialCombine.Average);
        Rigidbody box = DynamicBox("Box", new Vector3(0, 0.5f, 0));
        box.GetComponent<BoxCollider>().sharedMaterial = Material(0.6f, 0.6f, 0f, PhysicsMaterialCombine.Minimum, PhysicsMaterialCombine.Average);
        Steps(3);
        box.linearVelocity = new Vector3(5f, 0f, 0f);
        Steps(50);
        float speed = box.linearVelocity.x;
        Assert.True(MathF.Abs(speed - 5f) <= 0.1f, $"speed after 50 steps with zero friction was {speed}, expected within 2% of 5");
    }

    [Fact]
    public void FrictionStopsBoxAtAboutTwoPointOneMetres()
    {
        Floor();
        Rigidbody box = DynamicBox("Box", new Vector3(0, 0.5f, 0));
        Steps(3);
        float startX = box.transform.position.x;
        box.linearVelocity = new Vector3(5f, 0f, 0f);
        float maxX = startX;
        for (int i = 0; i < 80; i++)
        {
            Steps(1);
            if (box.transform.position.x > maxX) maxX = box.transform.position.x;
        }
        float distance = maxX - startX;
        Assert.True(MathF.Abs(distance - 2.125f) <= 0.32f, $"stopping distance was {distance}, expected about 2.1 within 15%");
    }

    [Fact]
    public void ChangingMaterialFrictionWhileSlidingTakesEffect()
    {
        var floorCol = Floor();
        var mat = Material(0f, 0f, 0f, PhysicsMaterialCombine.Minimum, PhysicsMaterialCombine.Average);
        floorCol.sharedMaterial = mat;
        Rigidbody box = DynamicBox("Box", new Vector3(0, 0.5f, 0));
        box.GetComponent<BoxCollider>().sharedMaterial = Material(0.6f, 0.6f, 0f, PhysicsMaterialCombine.Minimum, PhysicsMaterialCombine.Average);
        Steps(3);
        box.linearVelocity = new Vector3(5f, 0f, 0f);
        Steps(10);
        float speedWithZero = box.linearVelocity.x;
        Assert.True(MathF.Abs(speedWithZero - 5f) <= 0.1f, $"speed before change was {speedWithZero}, expected about 5");
        mat.dynamicFriction = 0.6f;
        mat.staticFriction = 0.6f;
        float xAtChange = box.transform.position.x;
        Steps(40);
        float distance = box.transform.position.x - xAtChange;
        Assert.True(distance < 2.8f, $"distance after friction change was {distance}, expected under 2.8 (0.6 friction stops about 2.1 total)");
        Assert.True(box.linearVelocity.x < 1f, $"speed after stop was {box.linearVelocity.x}, expected under 1");
    }

    [Fact]
    public void TwoMaterialsOnTwoCollidersActPerCollider()
    {
        var floorCol = Floor();
        var bouncyMat = Material(0f, 0f, 1f, PhysicsMaterialCombine.Average, PhysicsMaterialCombine.Maximum);
        floorCol.sharedMaterial = bouncyMat;

        var go = new GameObject("Pair");
        go.transform.position = new Vector3(0, 3, 0);
        var left = new GameObject("Left");
        left.transform.SetParent(go.transform);
        left.transform.position = new Vector3(-0.75f, 3, 0);
        BoxCollider leftCol = left.AddComponent<BoxCollider>();
        leftCol.size = Vector3.one * 0.5f;
        leftCol.sharedMaterial = Material(0f, 0f, 0f, PhysicsMaterialCombine.Average, PhysicsMaterialCombine.Average);

        var right = new GameObject("Right");
        right.transform.SetParent(go.transform);
        right.transform.position = new Vector3(0.75f, 3, 0);
        BoxCollider rightCol = right.AddComponent<BoxCollider>();
        rightCol.size = Vector3.one * 0.5f;
        rightCol.sharedMaterial = Material(0f, 0f, 0f, PhysicsMaterialCombine.Average, PhysicsMaterialCombine.Average);

        Rigidbody body = go.AddComponent<Rigidbody>();
        Steps(30);
        Assert.True(body.transform.position.y > 0.8f, $"body y was {body.transform.position.y}, expected still airborne bouncing on right collider");
        Assert.True(body.transform.position.y < 3f);
    }
}
