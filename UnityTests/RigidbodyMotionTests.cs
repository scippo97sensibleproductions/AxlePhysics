using System;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

/// <summary>Motion facts: semi-implicit integration, AddForce modes, teleport versus step reads, MovePosition, kinematic, gravity, constraints, clamps, sleep, off-centre force, mass and inertia.</summary>
public sealed class RigidbodyMotionTests : World
{
    sealed class Recorder : MonoBehaviour
    {
        public Vector3 VelocityAtFixed;
        public Vector3 PositionAtFixed;
        public void FixedUpdate()
        {
            var body = GetComponent<Rigidbody>();
            VelocityAtFixed = body.linearVelocity;
            PositionAtFixed = body.position;
        }
    }

    [Fact]
    public void BallisticFallMatchesSemiImplicitIntegration()
    {
        Rigidbody body = DynamicBox("Ball", new Vector3(0, 20, 0));
        body.linearDamping = 0f;
        Steps(50);
        Assert.Equal(-9.81f, body.linearVelocity.y, 2);
        Assert.Equal(20f - 5.003f, body.transform.position.y, 2);
        Assert.Equal(0f, body.linearVelocity.x, 3);
    }

    [Fact]
    public void DampingScalesVelocityEachStep()
    {
        Rigidbody body = DynamicBox("Damped", new Vector3(0, 20, 0));
        body.linearDamping = 0.5f;
        body.useGravity = false;
        body.linearVelocity = new Vector3(10f, 0f, 0f);
        Steps(10);
        float expected = 10f;
        for (int i = 0; i < 10; i++) expected *= 1f - 0.5f * 0.02f;
        float factor = 10f * 0.99f;
        Assert.Equal(expected, body.linearVelocity.x, 3);
        Assert.True(body.linearVelocity.x < factor);
    }

    [Theory]
    [InlineData(ForceMode.Force, 0.1f)]
    [InlineData(ForceMode.Impulse, 5f)]
    [InlineData(ForceMode.VelocityChange, 10f)]
    [InlineData(ForceMode.Acceleration, 0.2f)]
    public void AddForceModesApplyOnlyDuringTheStep(ForceMode mode, float expectedAfterStep)
    {
        Rigidbody body = DynamicBox("Forced", new Vector3(0, 10, 0));
        body.useGravity = false;
        body.mass = 2f;
        body.linearVelocity = Vector3.zero;
        Steps(1); // let mass apply, settle at rest
        Steps(1);
        body.AddForce(new Vector3(10f, 0f, 0f), mode);
        Assert.Equal(0f, body.linearVelocity.x, 3);
        Steps(1);
        Assert.Equal(expectedAfterStep, body.linearVelocity.x, 2);
        Steps(1);
        Assert.Equal(expectedAfterStep, body.linearVelocity.x, 2);
    }

    [Fact]
    public void LinearVelocityReadsBackAtOnceEvenBeforeAnyStep()
    {
        Rigidbody body = DynamicBox("Set", new Vector3(0, 10, 0));
        body.linearVelocity = new Vector3(3f, -2f, 1f);
        Near(new Vector3(3f, -2f, 1f), body.linearVelocity, 1e-4f);
        var probe = body.gameObject.AddComponent<Recorder>();
        Steps(1);
        Near(new Vector3(3f, -2f, 1f), probe.VelocityAtFixed, 0.01f);
    }

    [Fact]
    public void PositionReadsBackAtOnceButTransformFollowsOnlyAfterTheStep()
    {
        Rigidbody body = DynamicBox("Tele", new Vector3(0, 10, 0));
        body.useGravity = false;
        Steps(1);
        body.position = new Vector3(4f, 12f, 0f);
        Near(new Vector3(4f, 12f, 0f), body.position, 1e-4f);
        Assert.Equal(0f, body.transform.position.x, 3);
        Steps(1);
        Near(new Vector3(4f, 12f, 0f), body.transform.position, 0.01f);
    }

    [Fact]
    public void MovingTransformMovesTheBodyInTheNextStep()
    {
        Rigidbody body = DynamicBox("Drag", new Vector3(0, 10, 0));
        body.useGravity = false;
        body.linearVelocity = Vector3.zero;
        Steps(1);
        body.transform.position = new Vector3(6f, 10f, 0f);
        Steps(5);
        Assert.Equal(6f, body.position.x, 2);
        Assert.Equal(10f, body.position.y, 2);
        Near(new Vector3(6f, 10f, 0f), body.transform.position, 0.02f);
    }

    [Fact]
    public void KinematicMovePositionArrivesExactlyAndCarriesADynamicBox()
    {
        var platformGo = new GameObject("Platform");
        platformGo.transform.position = new Vector3(0f, 0f, 0f);
        var platform = platformGo.AddComponent<BoxCollider>();
        platform.size = new Vector3(3f, 0.2f, 1f);
        var kinematic = platformGo.AddComponent<Rigidbody>();
        kinematic.isKinematic = true;
        Rigidbody box = DynamicBox("Rider", new Vector3(0f, 1.1f, 0f));
        Steps(10); // box comes to rest on the platform
        var probe = kinematic.gameObject.AddComponent<Recorder>();
        kinematic.MovePosition(new Vector3(1f, 0f, 0f));
        Steps(1);
        Near(new Vector3(1f, 0f, 0f), kinematic.transform.position, 0.01f);
        Assert.Equal(50f, kinematic.linearVelocity.x, 1);
        float boxX0 = box.transform.position.x;
        for (int i = 1; i <= 50; i++) { kinematic.MovePosition(new Vector3(1f + 0.02f * i, 0f, 0f)); Steps(1); }
        Assert.True(box.transform.position.x > boxX0 + 0.8f,
            $"box should be carried by friction, moved from {boxX0} to {box.transform.position.x}");
    }

    [Fact]
    public void KinematicMoveRotationReachesTheTargetAfterOneStep()
    {
        var go = new GameObject("Kinematic");
        go.transform.position = new Vector3(0f, 10f, 0f);
        var box = go.AddComponent<BoxCollider>();
        box.size = Vector3.one;
        Rigidbody kinematic = go.AddComponent<Rigidbody>();
        kinematic.isKinematic = true;
        float half = MathF.Sin(0.1f);
        kinematic.MoveRotation(new Quaternion(0f, 0f, half, MathF.Cos(0.1f)));
        Steps(1);
        Assert.Equal(half, kinematic.transform.rotation.z, 2);
        Assert.Equal(MathF.Cos(0.1f), kinematic.transform.rotation.w, 2);
    }

    [Fact]
    public void GoingKinematicStopsTheBodyAndForcesDoNothingUntilDynamicAgain()
    {
        Rigidbody body = DynamicBox("Switch", new Vector3(0f, 20f, 0f));
        body.linearVelocity = new Vector3(2f, 0f, 0f);
        Steps(2);
        body.isKinematic = true;
        Assert.Equal(Vector3.zero, body.linearVelocity);
        Vector3 frozen = body.transform.position;
        body.AddForce(new Vector3(0f, -100f, 0f), ForceMode.VelocityChange);
        body.linearVelocity = new Vector3(5f, 0f, 0f);
        Assert.Equal(Vector3.zero, body.linearVelocity);
        Steps(10);
        Assert.True((body.transform.position - frozen).magnitude < 0.01f,
            $"kinematic body moved to {body.transform.position}");
        body.isKinematic = false;
        Steps(10);
        Assert.True(body.linearVelocity.y < -0.5f, $"expected falling, got {body.linearVelocity.y}");
    }

    [Fact]
    public void TurningGravityBackOnWakesASleepingBody()
    {
        Rigidbody body = DynamicBox("Float", new Vector3(0f, 10f, 0f));
        body.useGravity = false;
        Steps(2);
        body.Sleep();
        Assert.True(body.IsSleeping());
        body.useGravity = true;
        Assert.False(body.IsSleeping());
        Steps(10);
        Assert.True(body.linearVelocity.y < -1f, $"expected falling, got {body.linearVelocity.y}");
    }

    [Fact]
    public void FreezePositionYHoldsTheBodyUp()
    {
        Rigidbody body = DynamicBox("FrozenY", new Vector3(0f, 10f, 0f));
        body.constraints = RigidbodyConstraints.FreezePositionY;
        Steps(50);
        Assert.Equal(10f, body.position.y, 2);
        Assert.Equal(0f, body.linearVelocity.y, 2);
    }

    [Fact]
    public void FreezeRotationIgnoresAnOffCentreForce()
    {
        Rigidbody body = DynamicBox("FrozenRot", new Vector3(0f, 10f, 0f));
        body.useGravity = false;
        Steps(2);
        body.constraints = RigidbodyConstraints.FreezeRotation;
        body.linearVelocity = Vector3.zero;
        Steps(1);
        body.AddForceAtPosition(new Vector3(0f, 0f, 20f), body.position + new Vector3(1f, 0f, 0f), ForceMode.VelocityChange);
        Steps(20);
        Assert.Equal(0f, body.transform.rotation.z, 2);
        Assert.Equal(0f, body.angularVelocity.magnitude, 2);
    }

    [Fact]
    public void MaxAngularVelocityClampsTheSpin()
    {
        Rigidbody body = DynamicBox("Spin", new Vector3(0f, 10f, 0f));
        body.useGravity = false;
        body.maxAngularVelocity = 3f;
        Steps(1);
        body.angularVelocity = new Vector3(0f, 0f, 100f);
        Steps(2);
        Assert.Equal(3f, body.angularVelocity.z, 1);
    }

    [Fact]
    public void MaxLinearVelocityClampsTheFall()
    {
        Rigidbody body = DynamicBox("Clamped", new Vector3(0f, 30f, 0f));
        body.maxLinearVelocity = 4f;
        Steps(50);
        Assert.Equal(-4f, body.linearVelocity.y, 1);
    }

    [Fact]
    public void DetectCollisionsOffFallsThroughTheFloor()
    {
        Floor();
        Rigidbody body = DynamicBox("Ghost", new Vector3(0f, 2f, 0f));
        body.detectCollisions = false;
        Steps(50);
        Assert.True(body.transform.position.y < -0.5f, $"expected below the floor, got {body.transform.position.y}");
    }

    [Fact]
    public void SleepHoldsTheBodyInTheAir()
    {
        Rigidbody body = DynamicBox("Held", new Vector3(0f, 10f, 0f));
        Steps(2);
        Vector3 heldAt = body.transform.position;
        body.Sleep();
        Assert.True(body.IsSleeping());
        Steps(30);
        Assert.True((body.transform.position - heldAt).magnitude < 0.01f,
            $"sleeping body drifted to {body.transform.position}");
        Assert.True(body.IsSleeping());
        body.WakeUp();
        Assert.False(body.IsSleeping());
        Steps(10);
        Assert.True(body.linearVelocity.y < -1f, $"expected falling after WakeUp, got {body.linearVelocity.y}");
    }

    [Fact]
    public void SleepingBodyWakesForAForce()
    {
        Rigidbody body = DynamicBox("HeldForce", new Vector3(0f, 10f, 0f));
        body.useGravity = false;
        Steps(1);
        body.Sleep();
        Assert.True(body.IsSleeping());
        body.AddForce(new Vector3(0f, 5f, 0f), ForceMode.VelocityChange);
        Steps(1);
        Assert.False(body.IsSleeping());
        Assert.Equal(5f, body.linearVelocity.y, 1);
    }

    [Fact]
    public void ABoxAtRestFallsAsleepByItselfWithinThreeSeconds()
    {
        Floor();
        Rigidbody body = DynamicBox("Sleeper", new Vector3(0f, 1f, 0f));
        Steps(150);
        Assert.True(body.IsSleeping(), "resting box did not fall asleep within 3 s");
        Assert.Equal(0.5f, body.transform.position.y, 1);
    }

    [Fact]
    public void OffCentreForceTurnsInTheRightHandDirection()
    {
        Rigidbody body = DynamicBox("Torque", new Vector3(0f, 10f, 0f));
        body.useGravity = false;
        Steps(2);
        body.linearVelocity = Vector3.zero;
        body.angularVelocity = Vector3.zero;
        Steps(1);
        body.AddForceAtPosition(new Vector3(0f, 0f, 20f), body.position + new Vector3(1f, 0f, 0f), ForceMode.VelocityChange);
        Steps(1);
        // cross((1,0,0),(0,0,20)) is (0,-20,0): negative yaw.
        Assert.True(body.angularVelocity.y < -1f, $"expected negative yaw, got {body.angularVelocity.y}");
    }

    [Fact]
    public void MassCenterAndInertiaOfAUnitBox()
    {
        Rigidbody body = DynamicBox("Massy", new Vector3(0f, 10f, 0f));
        body.mass = 6f;
        Steps(1);
        Assert.Equal(6f, body.mass, 3);
        Assert.Equal((1f, 1f, 1f), (body.inertiaTensor.x, body.inertiaTensor.y, body.inertiaTensor.z));
        Near(Vector3.zero, body.centerOfMass, 0.01f);
        body.centerOfMass = new Vector3(0.2f, 0f, 0f);
        Near(new Vector3(0.2f, 0f, 0f), body.centerOfMass, 0.01f);
        body.ResetCenterOfMass();
        Near(Vector3.zero, body.centerOfMass, 0.01f);
    }
}
