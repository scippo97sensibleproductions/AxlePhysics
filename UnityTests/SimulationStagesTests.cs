using System;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

public sealed class SimulationStagesTests : World
{
    sealed class Touch : MonoBehaviour
    {
        internal int Enters;
        void OnCollisionEnter(Collision collision) => Enters++;
    }

    sealed class StepsInBreak : MonoBehaviour
    {
        internal Exception Caught;
        void OnJointBreak(float force) { try { Physics.Simulate(0.02f); } catch (Exception e) { Caught = e; } }
    }

    static PhysicsScene Scene => Physics.defaultPhysicsScene;

    static void Scripted(Action body)
    {
        Physics.simulationMode = SimulationMode.Script;
        try { body(); } finally { Physics.simulationMode = SimulationMode.FixedUpdate; }
    }

    [Fact]
    public void RunMovesTheBodyAndPublishMovesItsTransform() => Scripted(() =>
    {
        Rigidbody body = DynamicBox("Box", new Vector3(0, 5, 0));
        body.linearVelocity = new Vector3(1, 0, 0);
        Scene.RunSimulationStages(0f, SimulationStage.PrepareSimulation);
        Scene.RunSimulationStages(0.02f, SimulationStage.RunSimulation);
        Assert.Equal(0f, body.transform.position.x);
        Assert.Equal(0.02f, body.position.x, 3);
        Scene.RunSimulationStages(0f, SimulationStage.PublishSimulationResults);
        Assert.Equal(0.02f, body.transform.position.x, 3);
    });

    [Fact]
    public void MessagesComeWithPublishAndOnlyOnce() => Scripted(() =>
    {
        Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 0.5f, 0));
        Touch touch = body.gameObject.AddComponent<Touch>();
        Scene.RunSimulationStages(0.02f, SimulationStage.PrepareSimulation | SimulationStage.RunSimulation);
        Assert.Equal(0, touch.Enters);
        Scene.RunSimulationStages(0f, SimulationStage.PublishSimulationResults);
        Scene.RunSimulationStages(0f, SimulationStage.PublishSimulationResults);
        Assert.Equal(1, touch.Enters);
    });

    [Fact]
    public void AllStagesEqualSimulate() => Scripted(() =>
    {
        Rigidbody a = DynamicBox("A", new Vector3(0, 5, 0));
        for (int i = 0; i < 10; i++) Scene.RunSimulationStages(0.02f, SimulationStage.All);
        Rigidbody b = DynamicBox("B", new Vector3(5, 5, 0));
        float start = a.position.y;
        for (int i = 0; i < 10; i++) Scene.Simulate(0.02f);
        Assert.Equal(start, b.position.y, 4);
    });

    [Fact]
    public void EmptyOnlyWithoutCollidersAndBodies()
    {
        Assert.True(Scene.IsEmpty());
        var go = new GameObject("Body");
        go.AddComponent<Rigidbody>();
        Assert.False(Scene.IsEmpty());
        UnityEngine.Object.DestroyImmediate(go);
        Assert.True(Scene.IsEmpty());
    }

    [Fact]
    public void OutsideScriptModeItIsAnErrorAndNothingMoves()
    {
        ErrorsExpected = true;
        Rigidbody body = DynamicBox("Box", new Vector3(0, 5, 0));
        Scene.RunSimulationStages(0.02f, SimulationStage.All);
        Assert.Equal(5f, body.position.y);
    }

    [Fact]
    public void SteppingFromOnJointBreakIsRefused()
    {
        Scripted(() =>
        {
            Rigidbody body = DynamicBox("Box", new Vector3(0, 5, 0));
            var script = body.gameObject.AddComponent<StepsInBreak>();
            FixedJoint joint = body.gameObject.AddComponent<FixedJoint>();
            joint.breakForce = 0.5f;
            for (int i = 0; i < 5; i++) Physics.Simulate(0.02f);
            Assert.IsType<InvalidOperationException>(script.Caught);
        });
    }

    [Fact]
    public void MaxDepenetrationVelocitySlowsTheWayOut()
    {
        Floor();
        Rigidbody slow = DynamicBox("Slow", new Vector3(0, 0, 0)), fast = DynamicBox("Fast", new Vector3(5, 0, 0));
        slow.useGravity = fast.useGravity = false;
        slow.maxDepenetrationVelocity = 0.5f;
        Steps(10);
        Assert.InRange(slow.position.y, 0.01f, 0.11f);
        Assert.True(fast.position.y > 0.3f, $"{fast.position.y}");
        slow.gameObject.AddComponent<SphereCollider>(); // the setting outlives a rebuilt body
        float before = slow.position.y;
        Steps(10);
        Assert.InRange(slow.position.y - before, 0.01f, 0.11f);
    }
}
