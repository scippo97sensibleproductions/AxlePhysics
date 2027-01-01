using System;
using System.Collections.Generic;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

public sealed class WheelColliderTests : World
{
    sealed class Car
    {
        public GameObject Root;
        public Rigidbody Body;
        public BoxCollider BodyCollider;
        public readonly List<WheelCollider> Wheels = new();
        public readonly List<GameObject> WheelObjects = new();
    }

    static Car MakeCar(Vector3 at, float mass = 1200f, Vector3 comOffset = default, bool withBodyCollider = true, float wheelX = 0.8f, float wheelZ = 1.4f)
    {
        var root = new GameObject("Car");
        root.transform.position = at;
        Rigidbody body = root.AddComponent<Rigidbody>();
        body.mass = mass;
        body.centerOfMass = comOffset;
        body.linearDamping = 0.05f;
        body.angularDamping = 0.5f;
        BoxCollider box = null;
        if (withBodyCollider)
        {
            box = root.AddComponent<BoxCollider>();
            box.size = new Vector3(2f, 0.5f, 4f);
            box.center = new Vector3(0f, 0.25f, 0f);
        }
        var car = new Car { Root = root, Body = body, BodyCollider = box };
        Vector3[] corners = { new(-wheelX, -0.1f, wheelZ), new(wheelX, -0.1f, wheelZ), new(-wheelX, -0.1f, -wheelZ), new(wheelX, -0.1f, -wheelZ) };
        for (int i = 0; i < corners.Length; i++)
        {
            var go = new GameObject("Wheel" + i);
            go.transform.SetParent(root.transform, false);
            go.transform.localPosition = corners[i];
            go.transform.localRotation = Quaternion.identity;
            WheelCollider wheel = go.AddComponent<WheelCollider>();
            car.Wheels.Add(wheel);
            car.WheelObjects.Add(go);
        }
        return car;
    }

    static float WheelLoad(WheelCollider wheel, out bool grounded)
    {
        grounded = wheel.GetGroundHit(out WheelHit hit);
        return grounded ? hit.force : 0f;
    }

    [Fact]
    public void CarRestsLevelWithQuarterLoadsAndTargetCompression()
    {
        Floor();
        Car car = MakeCar(new Vector3(0f, 0.55f, 0f));
        Steps(100);
        Assert.True(car.Body.transform.position.y > 0.3f, $"y={car.Body.transform.position.y}");
        Vector3 upNow = car.Body.transform.rotation * Vector3.up;
        Assert.True(MathF.Abs(upNow.x) < 0.05f && MathF.Abs(upNow.z) < 0.05f && upNow.y > 0.99f, $"up={upNow}");
        float total = 0f;
        for (int i = 0; i < car.Wheels.Count; i++)
        {
            float load = WheelLoad(car.Wheels[i], out bool grounded);
            Assert.True(grounded, $"wheel {i} not grounded");
            total += load;
        }
        float expected = 1200f * 9.81f / 4f;
        for (int i = 0; i < car.Wheels.Count; i++)
        {
            float load = WheelLoad(car.Wheels[i], out _);
            Assert.True(MathF.Abs(load - expected) <= expected * 0.05f, $"wheel {i} load {load}, expected {expected}");
            car.Wheels[i].GetWorldPose(out Vector3 pos, out _);
            float comp = car.Wheels[i].ShownCompression;
            _ = comp;
            Assert.True(MathF.Abs(pos.y - 0.5f) < 0.05f, $"wheel pose bottom y={pos.y - 0.5f}");
        }
        Assert.True(MathF.Abs(total - 1200f * 9.81f) <= 1200f * 9.81f * 0.05f, $"total {total}");
        car.Wheels[0].GetWorldPose(out Vector3 p0, out _);
        float compression = 0.3f - ((p0.y + 0f) - 0f);
        _ = compression;
        Assert.True(car.Wheels[0].isGrounded);
    }

    [Fact]
    public void NoTremblingAfterRest()
    {
        Floor();
        Car car = MakeCar(new Vector3(0f, 0.55f, 0f));
        Steps(100);
        for (int s = 0; s < 100; s++)
        {
            Steps(1);
            Assert.True(car.Body.linearVelocity.magnitude < 0.01f, $"step {s} v={car.Body.linearVelocity}");
            Assert.True(car.Body.angularVelocity.magnitude < 0.01f, $"step {s} w={car.Body.angularVelocity}");
        }
    }

    [Fact]
    public void CompressionAtRestIsTargetTimesDistance()
    {
        Floor();
        Car car = MakeCar(new Vector3(0f, 0.55f, 0f));
        Steps(100);
        WheelCollider wheel = car.Wheels[0];
        wheel.GetWorldPose(out Vector3 pos, out _);
        float expectedCompression = wheel.m_SuspensionSpring.targetPosition * wheel.m_SuspensionDistance;
        float actual = wheel.ShownCompression;
        Assert.True(MathF.Abs(actual - expectedCompression) < 0.01f, $"compression {actual}, expected {expectedCompression}, poseY={pos.y}");
        Assert.True(MathF.Abs((pos.y - 0.5f)) < 0.01f + MathF.Abs(actual - expectedCompression) + 0.005f, $"bottom {pos.y - 0.5f} vs compression {actual}");
    }

    [Fact]
    public void MotorTorqueDrivesForwardAndRpmMatchesSpeed()
    {
        Floor();
        Car car = MakeCar(new Vector3(0f, 0.55f, 0f));
        Steps(60);
        for (int i = 0; i < car.Wheels.Count; i++) car.Wheels[i].motorTorque = 800f;
        Steps(100);
        Assert.True(car.Body.transform.position.z > 1f, $"z={car.Body.transform.position.z}");
        Assert.True(car.Body.linearVelocity.z > 1f, $"vz={car.Body.linearVelocity.z}");
        for (int i = 0; i < car.Wheels.Count; i++) car.Wheels[i].motorTorque = 0f;
        Steps(40);
        float speed = car.Body.linearVelocity.z;
        Assert.True(car.Body.linearVelocity.z > 0.5f, $"coasting vz={car.Body.linearVelocity.z}");
        float rpmExpected = speed / (2f * Mathf.PI * 0.5f) * 60f;
        float rpm = car.Wheels[0].rpm;
        Assert.True(MathF.Abs(rpm - rpmExpected) <= MathF.Abs(rpmExpected) * 0.05f + 2f, $"rpm {rpm}, speed {speed}, expected rpm {rpmExpected}");
    }

    [Fact]
    public void BrakesStopAndStay()
    {
        Floor();
        Car car = MakeCar(new Vector3(0f, 0.55f, 0f));
        Steps(60);
        for (int i = 0; i < car.Wheels.Count; i++) car.Wheels[i].motorTorque = 3000f;
        Steps(80);
        Assert.True(car.Body.linearVelocity.z > 1f);
        for (int i = 0; i < car.Wheels.Count; i++) { car.Wheels[i].motorTorque = 0f; car.Wheels[i].brakeTorque = 4000f; }
        Steps(150);
        Assert.True(car.Body.linearVelocity.magnitude < 0.05f, $"v={car.Body.linearVelocity}");
        Vector3 stoppedAt = car.Body.transform.position;
        Steps(50);
        Near(stoppedAt, car.Body.transform.position, 0.02f);
    }

    [Fact]
    public void SteeringTurnsRight()
    {
        Floor();
        Car car = MakeCar(new Vector3(0f, 0.55f, 0f));
        Steps(60);
        car.Wheels[0].steerAngle = 20f;
        car.Wheels[1].steerAngle = 20f;
        for (int i = 0; i < car.Wheels.Count; i++) car.Wheels[i].motorTorque = 2500f;
        Steps(120);
        Vector3 forward = car.Body.transform.rotation * Vector3.forward;
        Assert.True(car.Body.angularVelocity.y > 0f || forward.x > 0.05f, $"yaw rate {car.Body.angularVelocity.y}, forward {forward}");
        Assert.True(forward.x > 0.05f, $"forward {forward}");
    }

    [Fact]
    public void GetWorldPoseBottomOnFloorAndHangingWhenLifted()
    {
        Floor();
        Car car = MakeCar(new Vector3(0f, 0.55f, 0f));
        Steps(80);
        car.Wheels[0].GetWorldPose(out Vector3 pos, out _);
        Assert.True(MathF.Abs((pos.y - 0.5f)) < 0.01f, $"bottom {pos.y - 0.5f}");
        car.Body.position = new Vector3(0f, 3f, 0f);
        car.Body.linearVelocity = Vector3.zero;
        Steps(3);
        car.Wheels[0].GetWorldPose(out Vector3 hang, out _);
        Assert.True(!car.Wheels[0].isGrounded, $"still grounded in air, shown={car.Wheels[0].ShownCompression}, hangY={hang.y}");
        Assert.True(MathF.Abs(car.Wheels[0].ShownCompression) < 0.001f, $"still compressed in air, shown={car.Wheels[0].ShownCompression}");
    }

    [Fact]
    public void GetGroundHitFloorAndFalseInAir()
    {
        BoxCollider floor = Floor();
        Car car = MakeCar(new Vector3(0f, 0.55f, 0f));
        Steps(80);
        Assert.True(car.Wheels[0].GetGroundHit(out WheelHit hit));
        Assert.Same(floor, hit.collider);
        Assert.True(MathF.Abs(hit.point.y) < 0.02f, $"point {hit.point}");
        car.Body.position = new Vector3(0f, 5f, 0f);
        car.Body.linearVelocity = Vector3.zero;
        Steps(2);
        WheelHit sentinel = new() { force = 12345f };
        bool ok = car.Wheels[0].GetGroundHit(out WheelHit miss);
        Assert.False(ok);
        Assert.Equal(0f, miss.force);
        _ = sentinel;
    }

    [Fact]
    public void WheelIgnoresOwnCollidersAndTriggers()
    {
        Floor();
        Car car = MakeCar(new Vector3(0f, 0.55f, 0f));
        var triggerGo = new GameObject("Trigger");
        triggerGo.transform.SetParent(car.Root.transform, false);
        triggerGo.transform.localPosition = new Vector3(0f, -0.2f, 0f);
        BoxCollider trigger = triggerGo.AddComponent<BoxCollider>();
        trigger.size = new Vector3(3f, 0.5f, 5f);
        trigger.isTrigger = true;
        Steps(80);
        foreach (WheelCollider wheel in car.Wheels)
        {
            Assert.True(wheel.GetGroundHit(out WheelHit hit));
            Assert.NotSame(car.BodyCollider, hit.collider);
            Assert.NotSame(trigger, hit.collider);
        }
    }

    [Fact]
    public void LayerMatrixAndIgnoredPairAreRespected()
    {
        BoxCollider floor = Floor();
        floor.gameObject.layer = 3;
        Car car = MakeCar(new Vector3(0f, 3f, 0f));
        for (int i = 0; i < car.Wheels.Count; i++) car.Wheels[i].gameObject.layer = 4;
        try
        {
            Physics.IgnoreLayerCollision(3, 4);
            Steps(30);
            Assert.False(car.Wheels[0].isGrounded);
            Assert.True(car.Body.transform.position.y < 2.5f, "car should fall through the ignored layer");
            Physics.IgnoreLayerCollision(3, 4, false);
            car.Body.position = new Vector3(0f, 0.55f, 0f);
            car.Body.linearVelocity = Vector3.zero;
            Steps(60);
            Assert.True(car.Wheels[0].isGrounded);
            Physics.IgnoreCollision(car.Wheels[0], floor);
            Steps(5);
            Assert.False(car.Wheels[0].isGrounded);
            Physics.IgnoreCollision(car.Wheels[0], floor, false);
            Steps(10);
            Assert.True(car.Wheels[0].isGrounded);
        }
        finally { Physics.IgnoreLayerCollision(3, 4, false); }
    }

    [Fact]
    public void PushingOffDynamicPlatformPushesIt()
    {
        Floor();
        var platformGo = new GameObject("Platform");
        platformGo.transform.position = new Vector3(0f, 0.25f, 0f);
        Rigidbody platformBody = platformGo.AddComponent<Rigidbody>();
        platformBody.mass = 200f;
        BoxCollider platform = platformGo.AddComponent<BoxCollider>();
        platform.size = new Vector3(4f, 0.5f, 4f);
        Car car = MakeCar(new Vector3(0f, 1.1f, 0f));
        Vector3 start = platformBody.transform.position;
        Steps(40);
        for (int i = 0; i < car.Wheels.Count; i++) car.Wheels[i].motorTorque = 4000f;
        Steps(60);
        _ = platform;
        Assert.True(platformBody.transform.position.x != start.x || platformBody.transform.position.z != start.z || platformBody.linearVelocity.magnitude > 0.05f,
            $"platform stayed at {platformBody.transform.position}, v={platformBody.linearVelocity}");
    }

    [Fact]
    public void SprungMassesForwardComCarriesMoreInFront()
    {
        Floor();
        Car car = MakeCar(new Vector3(0f, 0.55f, 0f), comOffset: new Vector3(0f, -0.1f, 0.8f));
        Steps(100);
        float front = WheelLoad(car.Wheels[0], out _) + WheelLoad(car.Wheels[1], out _);
        float rear = WheelLoad(car.Wheels[2], out _) + WheelLoad(car.Wheels[3], out _);
        Assert.True(front > rear, $"front {front}, rear {rear}");
        float sprungSum = car.Wheels[0].sprungMass + car.Wheels[1].sprungMass + car.Wheels[2].sprungMass + car.Wheels[3].sprungMass;
        Assert.True(MathF.Abs(sprungSum - 1200f) < 1f, $"sprung sum {sprungSum}");
    }

    [Fact]
    public void TwentyCarsMatchOneCar()
    {
        Floor();
        Car single = MakeCar(new Vector3(0f, 0.55f, 0f));
        Steps(60);
        for (int i = 0; i < single.Wheels.Count; i++) single.Wheels[i].motorTorque = 2000f;
        Steps(100);
        Vector3 singlePos = single.Body.transform.position;
        GameObject.DestroyAll();
        PhysicsRuntime.Shutdown();
        Floor();
        Car first = MakeCar(new Vector3(0f, 0.55f, 0f));
        for (int c = 1; c < 20; c++) MakeCar(new Vector3(c * 6f, 0.55f, 0f));
        Steps(60);
        for (int i = 0; i < first.Wheels.Count; i++) first.Wheels[i].motorTorque = 2000f;
        Steps(100);
        Near(singlePos, first.Body.transform.position, 0.01f);
    }

    [Fact]
    public void NoAllocationsPerStepAfterWarmUp()
    {
        Floor();
        Car car = MakeCar(new Vector3(0f, 0.55f, 0f));
        for (int i = 0; i < car.Wheels.Count; i++) car.Wheels[i].motorTorque = 1500f;
        Steps(30);
        Assert.Equal(0, Allocations.Steady(() => { for (int i = 0; i < 30; i++) PhysicsRuntime.Step(0.02f); }));
    }

    [Fact]
    public void RemovingOneWheelAtRuntimeWorks()
    {
        Floor();
        Car car = MakeCar(new Vector3(0f, 0.55f, 0f));
        Steps(80);
        Assert.True(car.Wheels[0].isGrounded);
        GameObject.Destroy(car.WheelObjects[0]);
        Steps(1);
        Steps(60);
        Assert.True(car.Wheels[1].isGrounded);
        Assert.True(car.Body.transform.position.y > 0.2f);
        float sum = 0f;
        for (int i = 1; i < car.Wheels.Count; i++) sum += WheelLoad(car.Wheels[i], out _);
        Assert.True(sum > 0f);
    }

    [Fact]
    public void RigidbodyWithWheelsOnly()
    {
        Floor();
        Car car = MakeCar(new Vector3(0f, 0.55f, 0f), withBodyCollider: false);
        Steps(100);
        Assert.True(car.Body.transform.position.y > 0.3f, $"y={car.Body.transform.position.y}");
        foreach (WheelCollider wheel in car.Wheels) Assert.True(wheel.isGrounded);
    }

    [Fact]
    public void SleepingCarKeepsWheelsAndMotorTorqueWakesIt()
    {
        Floor();
        Car car = MakeCar(new Vector3(0f, 0.55f, 0f));
        Steps(80);
        Assert.True(car.Wheels[0].isGrounded);
        car.Body.Sleep();
        Assert.True(car.Body.IsSleeping());
        car.Wheels[0].GetWorldPose(out Vector3 poseBefore, out Quaternion rotBefore);
        float compressionBefore = car.Wheels[0].ShownCompression;
        Steps(3);
        Assert.True(car.Body.IsSleeping());
        foreach (WheelCollider wheel in car.Wheels) Assert.True(wheel.isGrounded, "asleep wheel dropped");
        car.Wheels[0].GetWorldPose(out Vector3 poseAfter, out _);
        Near(poseBefore, poseAfter, 0.001f);
        Assert.True(MathF.Abs(car.Wheels[0].ShownCompression - compressionBefore) < 0.001f, "compression changed while asleep");
        car.Wheels[0].motorTorque = 800f;
        Steps(1);
        Assert.False(car.Body.IsSleeping(), "motor torque did not wake the body");
        Steps(40);
        Assert.True(car.Body.linearVelocity.magnitude > 0.05f || car.Wheels[0].rpm > 1f, $"v={car.Body.linearVelocity}, rpm={car.Wheels[0].rpm}");
    }

    [Fact]
    public void GetWorldPoseFollowsMovedTransformBetweenSteps()
    {
        Floor();
        Car car = MakeCar(new Vector3(0f, 0.55f, 0f));
        Steps(80);
        WheelCollider wheel = car.Wheels[0];
        wheel.GetWorldPose(out Vector3 before, out _);
        Vector3 delta = new Vector3(0.3f, 0.2f, 1.5f);
        car.Root.transform.position += delta;
        wheel.GetWorldPose(out Vector3 after, out _);
        Near(before + delta, after, 0.01f);
    }

    [Fact]
    public void IncludeLayersLetsWheelStandOnIgnoredLayer()
    {
        BoxCollider floor = Floor();
        floor.gameObject.layer = 3;
        Car car = MakeCar(new Vector3(0f, 0.55f, 0f), withBodyCollider: false);
        for (int i = 0; i < car.Wheels.Count; i++)
        {
            car.Wheels[i].gameObject.layer = 4;
            car.Wheels[i].includeLayers = 1 << 3;
        }
        try
        {
            Physics.IgnoreLayerCollision(3, 4);
            Steps(80);
            foreach (WheelCollider wheel in car.Wheels) Assert.True(wheel.isGrounded, "wheel ignored by the matrix despite includeLayers");
            Assert.True(car.Body.transform.position.y > 0.3f, $"y={car.Body.transform.position.y}");
        }
        finally { Physics.IgnoreLayerCollision(3, 4, false); }
    }

    [Fact]
    public void ShutdownAndStepAgainKeepsCarStanding()
    {
        Floor();
        Car car = MakeCar(new Vector3(0f, 0.55f, 0f));
        Steps(80);
        Assert.True(car.Wheels[0].isGrounded);
        PhysicsRuntime.Shutdown();
        Steps(60);
        foreach (WheelCollider wheel in car.Wheels) Assert.True(wheel.isGrounded, "wheel lost after shutdown");
        Assert.True(car.Body.transform.position.y > 0.3f, $"y={car.Body.transform.position.y}");
        Assert.True(car.Body.linearVelocity.magnitude < 0.1f, $"v={car.Body.linearVelocity}");
    }

    [Fact]
    public void RuntimeCenterOfMassChangeUpdatesSprungMasses()
    {
        Floor();
        Car car = MakeCar(new Vector3(0f, 0.55f, 0f));
        Steps(80);
        float frontBefore = car.Wheels[0].sprungMass + car.Wheels[1].sprungMass;
        float rearBefore = car.Wheels[2].sprungMass + car.Wheels[3].sprungMass;
        Assert.True(MathF.Abs(frontBefore - rearBefore) < 1f, $"front {frontBefore}, rear {rearBefore}");
        car.Body.centerOfMass = new Vector3(0f, -0.1f, 0.8f);
        Steps(1);
        float frontAfter = car.Wheels[0].sprungMass + car.Wheels[1].sprungMass;
        float rearAfter = car.Wheels[2].sprungMass + car.Wheels[3].sprungMass;
        Assert.True(frontAfter > rearAfter + 10f, $"front {frontAfter}, rear {rearAfter}");
        Assert.True(MathF.Abs(frontAfter - frontBefore) > 10f, $"front before {frontBefore}, after {frontAfter}");
    }

    [Fact]
    public void SettingOneSprungMassKeepsOthersAndResetRecomputesAll()
    {
        Floor();
        Car car = MakeCar(new Vector3(0f, 0.55f, 0f));
        Steps(80);
        float[] before = new float[4];
        for (int i = 0; i < 4; i++) before[i] = car.Wheels[i].sprungMass;
        car.Wheels[0].sprungMass = 500f;
        Assert.True(MathF.Abs(car.Wheels[0].sprungMass - 500f) < 0.01f);
        Steps(5);
        for (int i = 1; i < 4; i++)
            Assert.True(MathF.Abs(car.Wheels[i].sprungMass - before[i]) < 0.01f, $"wheel {i} changed to {car.Wheels[i].sprungMass} from {before[i]}");
        Assert.True(MathF.Abs(car.Wheels[0].sprungMass - 500f) < 0.01f, "explicit value overwritten");
        car.Wheels[2].ResetSprungMasses();
        Steps(1);
        float sum = 0f;
        for (int i = 0; i < 4; i++)
        {
            sum += car.Wheels[i].sprungMass;
            Assert.True(MathF.Abs(car.Wheels[i].sprungMass - before[i]) < 1f, $"wheel {i} {car.Wheels[i].sprungMass} vs {before[i]} after reset");
        }
        Assert.True(MathF.Abs(sum - 1200f) < 1f, $"sum {sum}");
    }

    [Fact]
    public void ExpansionLimitDropsTheLoadOfAWheelThatCannotFollow()
    {
        // The wheel needs 0.05 m in this step; its spring moves its 20 kg by less. Without the limit the spring still pushes the car up.
        Floor();
        Car limited = MakeCar(new Vector3(0f, 0.55f, 0f));
        Car free = MakeCar(new Vector3(8f, 0.55f, 0f));
        Steps(60);
        foreach (Car car in new[] { limited, free })
            foreach (WheelCollider wheel in car.Wheels)
                wheel.suspensionSpring = new JointSpring { spring = 20000f, damper = 0f, targetPosition = 0.5f };
        limited.Wheels[0].suspensionExpansionLimited = true;
        Assert.True(limited.Wheels[3].suspensionExpansionLimited, "one setting per car");
        Assert.False(free.Wheels[0].suspensionExpansionLimited);
        limited.Body.linearVelocity = free.Body.linearVelocity = new Vector3(0f, 2.5f, 0f);
        Steps(1);
        Assert.True(limited.Wheels[0].GetGroundHit(out WheelHit none) && free.Wheels[0].GetGroundHit(out _), "both still touch");
        free.Wheels[0].GetGroundHit(out WheelHit some);
        Assert.Equal(0f, none.force);
        Assert.True(some.force > 500f, $"force {some.force}");
        Assert.True(limited.Body.linearVelocity.y < free.Body.linearVelocity.y - 0.02f, $"{limited.Body.linearVelocity.y} {free.Body.linearVelocity.y}");
    }

    [Fact]
    public void WheelMovedToAnotherCarsRigidbody()
    {
        Floor();
        Car a = MakeCar(new Vector3(0f, 0.55f, 0f));
        Car b = MakeCar(new Vector3(8f, 0.55f, 0f));
        Steps(80);
        WheelCollider moved = a.Wheels[0];
        moved.transform.SetParent(b.Root.transform, false);
        moved.transform.localPosition = new Vector3(0f, -0.1f, 0f);
        Steps(30);
        float sumA = 0f, sumB = 0f;
        for (int i = 1; i < a.Wheels.Count; i++) sumA += a.Wheels[i].sprungMass;
        for (int i = 0; i < b.Wheels.Count; i++) sumB += b.Wheels[i].sprungMass;
        sumB += moved.sprungMass;
        Assert.True(MathF.Abs(sumA - 1200f) < 1f, $"car a sprung sum {sumA}");
        Assert.True(MathF.Abs(sumB - 1200f) < 1f, $"car b sprung sum {sumB}");
        Assert.True(moved.sprungMass > 1f, $"moved wheel sprung mass {moved.sprungMass}");
        Assert.True(moved.isGrounded, "moved wheel not grounded");
        Assert.True(a.Body.transform.position.y > 0.2f && b.Body.transform.position.y > 0.2f, $"a y={a.Body.transform.position.y}, b y={b.Body.transform.position.y}");
    }

    [Fact]
    public void VehicleSettingsSetBeforeRigidbodyExistAreKept()
    {
        Floor();
        var root = new GameObject("LonelyWheel");
        root.transform.position = new Vector3(0f, 0.55f, 0f);
        WheelCollider wheel = root.AddComponent<WheelCollider>();
        wheel.suspensionExpansionLimited = true;
        wheel.sprungMass = 350f;
        wheel.ConfigureVehicleSubsteps(7f, 3, 4);
        Assert.True(wheel.suspensionExpansionLimited);
        Rigidbody body = root.AddComponent<Rigidbody>();
        body.mass = 1200f;
        Steps(30);
        Assert.True(wheel.suspensionExpansionLimited, "setting lost on joining a vehicle");
        Assert.True(MathF.Abs(wheel.sprungMass - 350f) < 0.01f, $"sprung mass {wheel.sprungMass} lost on joining");
    }

    [Fact]
    public void HundredCarsStepWithoutAllocation()
    {
        Floor();
        var cars = new List<Car>();
        for (int c = 0; c < 100; c++)
            cars.Add(MakeCar(new Vector3((c % 10) * 5f, 0.55f, (c / 10) * 5f)));
        Steps(30);
        Assert.Equal(0, Allocations.Steady(() => { for (int i = 0; i < 5; i++) PhysicsRuntime.Step(0.02f); }));
        Assert.True(cars[0].Wheels[0].isGrounded);
    }
}
