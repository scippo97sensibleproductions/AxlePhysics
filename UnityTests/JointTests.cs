using System;
using System.Linq;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

/// <summary>Unity's joints on JointStore: fixed pairs, limits, drives, breaking and collision filtering.</summary>
public sealed class JointTests : World
{
    sealed class BreakCounter : MonoBehaviour
    {
        internal static int Count;
        internal static float Last;
        internal static void Reset() { Count = 0; Last = 0f; }
        void OnJointBreak(float breakForce) { Count++; Last = breakForce; }
    }

    static Quaternion AxisAngle(float x, float y, float z, float degrees)
    {
        float length = MathF.Sqrt(x * x + y * y + z * z);
        float half = degrees * MathF.PI / 360f;
        float s = MathF.Sin(half) / length;
        return new Quaternion(x * s, y * s, z * s, MathF.Cos(half));
    }

    // Signed angle of q about the unit axis, in degrees. q and -q are the same rotation.
    static float SignedAngle(Quaternion q, Vector3 axis)
    {
        float len = MathF.Sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
        if (len < 1e-9f) return 0f;
        float sign = q.w < 0f ? -1f : 1f;
        float s = sign * (q.x * axis.x + q.y * axis.y + q.z * axis.z) / len;
        float angle = 2f * MathF.Atan2(s, MathF.Abs(q.w) / len) * 180f / MathF.PI;
        return angle;
    }

    static float AngleBetween(Quaternion a, Quaternion b)
    {
        float dot = MathF.Abs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w);
        return 2f * MathF.Acos(MathF.Min(1f, dot)) * 180f / MathF.PI;
    }

    static CapsuleCollider Capsule(string name, Vector3 position, float radius, float height)
    {
        var go = new GameObject(name);
        go.transform.position = position;
        var capsule = go.AddComponent<CapsuleCollider>();
        capsule.radius = radius;
        capsule.height = height;
        return capsule;
    }

    [Fact]
    public void FixedJointKeepsTwoBoxesTogetherWhileFallingAndTurning()
    {
        Rigidbody a = DynamicBox("A", new Vector3(0f, 5f, 0f));
        Rigidbody b = DynamicBox("B", new Vector3(1f, 5f, 0f));
        b.angularVelocity = new Vector3(0.8f, 0.5f, -0.3f);
        Steps(2); // bodies exist before the joint is built
        var joint = a.gameObject.AddComponent<FixedJoint>();
        joint.connectedBody = b;
        joint.anchor = new Vector3(0.5f, 0f, 0f);
        joint.autoConfigureConnectedAnchor = false;
        joint.connectedAnchor = new Vector3(-0.5f, 0f, 0f);
        joint.enableCollision = false;

        Steps(60);
        Assert.True(PhysicsRuntime.World.Joints.Count == 1, $"count {PhysicsRuntime.World.Joints.Count}");
        Vector3 relAt60 = b.transform.position - a.transform.position;
        Steps(60);
        Vector3 rel = b.transform.position - a.transform.position;
        Assert.True((rel - relAt60).magnitude < 0.15f, $"rel moved from {relAt60} to {rel}");
        Assert.True(MathF.Abs(rel.magnitude - 1f) < 0.15f, $"rel {rel}, expected length 1");
        Quaternion relativeRotation = a.transform.rotation.Inverted() * b.transform.rotation;
        float drift = AngleBetween(relativeRotation, Quaternion.identity);
        Assert.True(drift < 2f, $"relative rotation drifted {drift} degrees");
        Assert.True(a.transform.position.y < 4f, $"did not fall, y={a.transform.position.y}");
    }

    [Fact]
    public void FixedToWorldHangsStill()
    {
        Rigidbody body = DynamicBox("Box", new Vector3(2f, 5f, 0f));
        Steps(2);
        var joint = body.gameObject.AddComponent<FixedJoint>();
        joint.anchor = new Vector3(0f, 1f, 0f);
        joint.autoConfigureConnectedAnchor = false;
        joint.connectedAnchor = new Vector3(2f, 6f, 0f);
        joint.enableCollision = false;

        Steps(120);
        Near(new Vector3(2f, 5f, 0f), body.transform.position, 0.002f);
        Assert.True(AngleBetween(body.transform.rotation, Quaternion.identity) < 0.5f, "body rotated while hanging");
    }

    [Fact]
    public void RagdollChainStaysConnected()
    {
        var links = new Rigidbody[5];
        var joints = new ConfigurableJoint[4];
        for (int i = 0; i < 5; i++)
        {
            CapsuleCollider capsule = Capsule("Link" + i, new Vector3(0f, 5f - i * 0.8f, 0f), 0.15f, 0.8f);
            links[i] = capsule.gameObject.AddComponent<Rigidbody>();
        }
        Steps(2);
        for (int i = 0; i < 4; i++)
        {
            var joint = links[i].gameObject.AddComponent<ConfigurableJoint>();
            joint.connectedBody = links[i + 1];
            joint.anchor = new Vector3(0f, -0.4f, 0f);
            joint.autoConfigureConnectedAnchor = false;
            joint.connectedAnchor = new Vector3(0f, 0.4f, 0f);
            joint.xMotion = joint.yMotion = joint.zMotion = ConfigurableJointMotion.Locked;
            joint.angularXMotion = joint.angularYMotion = joint.angularZMotion = ConfigurableJointMotion.Free;
            joint.rotationDriveMode = RotationDriveMode.Slerp;
            joint.slerpDrive = new JointDrive { positionSpring = 20000f, positionDamper = 2000f, maximumForce = 1e6f };
            joint.enableCollision = false;
            joints[i] = joint;
        }

        Steps(150); // 3 s at 0.02
        for (int i = 0; i < 4; i++)
        {
            Vector3 gap = links[i + 1].transform.position - links[i].transform.position;
            float distance = gap.magnitude;
            Assert.True(MathF.Abs(distance - 0.8f) < 0.01f, $"link {i} distance {distance}, expected 0.8 within 1 cm");
        }
    }

    [Fact]
    public void TargetRotationTurnsOwnBodyByInverse()
    {
        Rigidbody connected = DynamicBox("Connected", new Vector3(0f, 5f, 0f));
        connected.isKinematic = true;
        connected.useGravity = false;
        Rigidbody own = DynamicBox("Own", new Vector3(0f, 5f, 0f));
        own.useGravity = false;
        Steps(2);

        var joint = own.gameObject.AddComponent<ConfigurableJoint>();
        joint.connectedBody = connected;
        joint.anchor = Vector3.zero;
        joint.autoConfigureConnectedAnchor = false;
        joint.connectedAnchor = Vector3.zero;
        joint.xMotion = joint.yMotion = joint.zMotion = ConfigurableJointMotion.Locked;
        joint.angularXMotion = joint.angularYMotion = joint.angularZMotion = ConfigurableJointMotion.Free;
        joint.rotationDriveMode = RotationDriveMode.Slerp;
        joint.slerpDrive = new JointDrive { positionSpring = 20000f, positionDamper = 2000f, maximumForce = 1e6f };
        joint.enableCollision = false;
        joint.targetRotation = AxisAngle(1f, 0f, 0f, 30f);

        Steps(240);
        float ownAngle = SignedAngle(own.transform.rotation, Vector3.right);
        Assert.True(MathF.Abs(ownAngle - (-30f)) < 2f, $"own X rotation {ownAngle} degrees, expected -30");
        float connectedAngle = SignedAngle(connected.transform.rotation, Vector3.right);
        Assert.True(MathF.Abs(connectedAngle) < 0.5f, $"connected moved {connectedAngle}");
    }

    [Fact]
    public void TargetIsRelativeToTheJointFrameWhenBothBodiesAreTurned()
    {
        Quaternion turned = AxisAngle(0f, 0f, 1f, 50f);
        Rigidbody connected = DynamicBox("Connected", new Vector3(0f, 5f, 0f));
        connected.transform.rotation = AxisAngle(0f, 1f, 0f, 70f); connected.isKinematic = true;
        Rigidbody own = DynamicBox("Own", new Vector3(0f, 5f, 0f));
        own.transform.rotation = turned; own.useGravity = false;
        var joint = own.gameObject.AddComponent<ConfigurableJoint>();
        joint.connectedBody = connected;
        joint.xMotion = joint.yMotion = joint.zMotion = ConfigurableJointMotion.Locked;
        joint.rotationDriveMode = RotationDriveMode.Slerp;
        joint.slerpDrive = new JointDrive { positionSpring = 20000f, positionDamper = 2000f, maximumForce = 1e6f };
        Steps(120);
        Assert.True(AngleBetween(own.transform.rotation, turned) < 0.5f, "an unchanged target moved the body");
        joint.targetRotation = AxisAngle(1f, 0f, 0f, 30f);
        Steps(240);
        Assert.True(AngleBetween(own.transform.rotation, turned * AxisAngle(1f, 0f, 0f, -30f)) < 2f, $"turned to {own.transform.rotation}");
    }

    [Fact]
    public void JointToTheWorldKeepsATurnedBodyWhereItIs()
    {
        Quaternion turned = AxisAngle(0f, 0f, 1f, 50f);
        Rigidbody body = DynamicBox("Hung", new Vector3(2f, 5f, 1f)); body.transform.rotation = turned;
        var joint = body.gameObject.AddComponent<FixedJoint>(); joint.anchor = new Vector3(0.5f, 0.2f, 0f);
        Steps(120);
        Assert.True((body.transform.position - new Vector3(2f, 5f, 1f)).magnitude < 0.005f, $"at {body.transform.position}");
        Assert.True(AngleBetween(body.transform.rotation, turned) < 0.5f, $"turned to {body.transform.rotation}");
    }

    [Fact]
    public void DriveWithOnlyDampingSlowsButDoesNotHold()
    {
        Rigidbody body = DynamicBox("Damped", new Vector3(0f, 50f, 0f)); body.mass = 1f;
        var joint = body.gameObject.AddComponent<ConfigurableJoint>();
        joint.yDrive = new JointDrive { positionDamper = 2f, maximumForce = float.MaxValue };
        Steps(250);
        // Falls towards m*g/damper = 4.9 m/s.
        Assert.InRange(body.linearVelocity.y, -5.2f, -4.6f);
    }

    [Fact]
    public void LimitAndTargetChangedTogetherBothApply()
    {
        Rigidbody body = DynamicBox("Limited", new Vector3(0f, 5f, 0f));
        var joint = body.gameObject.AddComponent<ConfigurableJoint>();
        joint.xMotion = joint.zMotion = joint.angularXMotion = joint.angularYMotion = joint.angularZMotion = ConfigurableJointMotion.Locked;
        joint.yMotion = ConfigurableJointMotion.Limited; joint.linearLimit = new SoftJointLimit { limit = 3f };
        Steps(2);
        joint.linearLimit = new SoftJointLimit { limit = 0.5f }; joint.targetPosition = new Vector3(0f, 0.1f, 0f);
        Steps(120);
        Assert.InRange(body.transform.position.y, 4.45f, 4.55f);
    }

    [Fact]
    public void AngularXLimitStopsInBothDirections()
    {
        Rigidbody connected = DynamicBox("Connected", new Vector3(2f, 5f, 0f));
        connected.isKinematic = true;
        connected.useGravity = false;
        Rigidbody own = DynamicBox("Own", new Vector3(2f, 5f, 0f));
        own.useGravity = false;
        Steps(2);

        var joint = own.gameObject.AddComponent<ConfigurableJoint>();
        joint.connectedBody = connected;
        joint.anchor = Vector3.zero;
        joint.autoConfigureConnectedAnchor = false;
        joint.connectedAnchor = Vector3.zero;
        joint.xMotion = joint.yMotion = joint.zMotion = ConfigurableJointMotion.Locked;
        joint.angularXMotion = ConfigurableJointMotion.Limited;
        joint.angularYMotion = joint.angularZMotion = ConfigurableJointMotion.Locked;
        joint.lowAngularXLimit = new SoftJointLimit { limit = -10f };
        joint.highAngularXLimit = new SoftJointLimit { limit = 40f };
        joint.enableCollision = false;

        // The brief's sign rule: the own body turns by the inverse of the joint angle.
        // Joint angle limited to low..high = -10..+40, so the own body is limited to -40..+10
        // in world X rotation (connected is the identity rotation here).
        own.angularVelocity = new Vector3(3f, 0f, 0f);
        Steps(90);
        float plusWorld = SignedAngle(own.transform.rotation, Vector3.right);
        Assert.True(MathF.Abs(plusWorld - 10f) < 2.5f, $"own at {plusWorld}, expected about +10 (joint low -10)");

        own.transform.rotation = AxisAngle(1f, 0f, 0f, plusWorld);
        own.angularVelocity = new Vector3(-3f, 0f, 0f);
        Steps(90);
        float minusWorld = SignedAngle(own.transform.rotation, Vector3.right);
        Assert.True(MathF.Abs(minusWorld - (-40f)) < 2.5f, $"own at {minusWorld}, expected about -40 (joint high +40)");
    }

    [Fact]
    public void LinearLimitStopsAtLimit()
    {
        Rigidbody connected = DynamicBox("Connected", new Vector3(0f, 5f, 0f));
        connected.isKinematic = true;
        connected.useGravity = false;
        Rigidbody own = DynamicBox("Own", new Vector3(0f, 5f, 0f));
        own.useGravity = false;
        Steps(2);

        var joint = own.gameObject.AddComponent<ConfigurableJoint>();
        joint.connectedBody = connected;
        joint.anchor = Vector3.zero;
        joint.autoConfigureConnectedAnchor = false;
        joint.connectedAnchor = Vector3.zero;
        joint.xMotion = ConfigurableJointMotion.Limited;
        joint.yMotion = joint.zMotion = ConfigurableJointMotion.Locked;
        joint.angularXMotion = joint.angularYMotion = joint.angularZMotion = ConfigurableJointMotion.Locked;
        joint.linearLimit = new SoftJointLimit { limit = 0.3f };
        joint.enableCollision = false;

        own.linearVelocity = new Vector3(2f, 0f, 0f);
        Steps(90);
        float offset = own.transform.position.x - connected.transform.position.x;
        Assert.True(MathF.Abs(MathF.Abs(offset) - 0.3f) < 0.02f, $"offset {offset}, expected ±0.3");

        own.linearVelocity = new Vector3(-4f, 0f, 0f);
        Steps(90);
        offset = own.transform.position.x - connected.transform.position.x;
        Assert.True(MathF.Abs(offset + 0.3f) < 0.02f || MathF.Abs(offset - 0.3f) < 0.02f, $"offset {offset}, expected ±0.3");
        Assert.True(MathF.Abs(offset) <= 0.32f, $"offset {offset} beyond limit");
    }

    [Fact]
    public void ConnectedAnchorSetByHand()
    {
        Rigidbody a = DynamicBox("A", new Vector3(0f, 5f, 0f));
        Rigidbody b = DynamicBox("B", new Vector3(3f, 5f, 0f));
        Steps(2);
        var joint = a.gameObject.AddComponent<FixedJoint>();
        joint.connectedBody = b;
        joint.anchor = new Vector3(0.5f, 0f, 0f);
        joint.autoConfigureConnectedAnchor = false;
        joint.connectedAnchor = new Vector3(-0.5f, 0f, 0f);
        joint.enableCollision = false;

        Steps(60);
        Assert.True(PhysicsRuntime.World.Joints.Count == 1);
        Vector3 rel = b.transform.position - a.transform.position;
        Assert.True((rel - new Vector3(1f, 0f, 0f)).magnitude < 0.01f, $"rel {rel}, expected (1,0,0) from hand-set anchors");
    }

    [Fact]
    public void ConnectedBodyDestroyedEndsJoint()
    {
        Rigidbody a = DynamicBox("A", new Vector3(0f, 5f, 0f));
        Rigidbody b = DynamicBox("B", new Vector3(1f, 5f, 0f));
        Steps(2);
        var joint = a.gameObject.AddComponent<FixedJoint>();
        joint.connectedBody = b;
        joint.anchor = new Vector3(0.5f, 0f, 0f);
        joint.autoConfigureConnectedAnchor = false;
        joint.connectedAnchor = new Vector3(-0.5f, 0f, 0f);
        joint.enableCollision = false;
        Steps(10);
        Assert.True(joint.connectedBody != null);
        Assert.True(PhysicsRuntime.World.Joints.Count == 1);

        UnityEngine.Object.Destroy(b.gameObject);
        Steps(3);
        Assert.True(joint.connectedBody == null, "connectedBody should be null after destruction");
        Assert.True(PhysicsRuntime.World.Joints.Count == 0, $"count {PhysicsRuntime.World.Joints.Count}");
        Assert.True(joint.Id.IsValid == false, "constraint should be gone");
        Steps(30);
        Assert.True(a.transform.position.y < 5f, "own body should fall freely after the joint ended");
    }

    [Fact]
    public void JointDisabledAndEnabled()
    {
        Rigidbody a = DynamicBox("A", new Vector3(0f, 5f, 0f));
        Rigidbody b = DynamicBox("B", new Vector3(1f, 5f, 0f));
        b.isKinematic = true;
        b.useGravity = false;
        Steps(2);
        var joint = a.gameObject.AddComponent<FixedJoint>();
        joint.connectedBody = b;
        joint.anchor = new Vector3(0.5f, 0f, 0f);
        joint.autoConfigureConnectedAnchor = false;
        joint.connectedAnchor = new Vector3(-0.5f, 0f, 0f);
        joint.enableCollision = false;
        Steps(10);
        Assert.True(PhysicsRuntime.World.Joints.Count == 1);
        Near(new Vector3(1f, 0f, 0f), b.transform.position - a.transform.position, 0.01f);

        a.linearVelocity = new Vector3(3f, 0f, 0f);
        joint.enabled = false;
        Steps(30);
        Assert.True(PhysicsRuntime.World.Joints.Count == 0, $"count {PhysicsRuntime.World.Joints.Count} while disabled");
        float separated = (b.transform.position - a.transform.position).magnitude;
        Assert.True(separated > 1.1f, $"separated only {separated} while disabled");

        joint.enabled = true;
        Steps(60);
        Assert.True(PhysicsRuntime.World.Joints.Count == 1, $"count {PhysicsRuntime.World.Joints.Count} after re-enable");
        Vector3 rel = b.transform.position - a.transform.position;
        Assert.True((rel - new Vector3(1f, 0f, 0f)).magnitude < 0.05f, $"rel {rel} after re-enable");
    }

    [Fact]
    public void GameObjectInactiveRemovesJoint()
    {
        Rigidbody a = DynamicBox("A", new Vector3(0f, 5f, 0f));
        Rigidbody b = DynamicBox("B", new Vector3(1f, 5f, 0f));
        Steps(2);
        var joint = a.gameObject.AddComponent<FixedJoint>();
        joint.connectedBody = b;
        joint.anchor = new Vector3(0.5f, 0f, 0f);
        joint.autoConfigureConnectedAnchor = false;
        joint.connectedAnchor = new Vector3(-0.5f, 0f, 0f);
        joint.enableCollision = false;
        Steps(10);
        Assert.True(PhysicsRuntime.World.Joints.Count == 1);

        a.gameObject.SetActive(false);
        Steps(5);
        Assert.True(PhysicsRuntime.World.Joints.Count == 0, $"count {PhysicsRuntime.World.Joints.Count} while inactive");

        a.gameObject.SetActive(true);
        Steps(10);
        Assert.True(PhysicsRuntime.World.Joints.Count == 1, $"count {PhysicsRuntime.World.Joints.Count} after reactivation");
    }

    [Fact]
    public void BreakForceExceededSendsOnceAndRemovesJoint()
    {
        BreakCounter.Reset();
        Rigidbody a = DynamicBox("A", new Vector3(0f, 5f, 0f));
        a.mass = 10f;
        Rigidbody b = DynamicBox("B", new Vector3(1f, 5f, 0f));
        b.isKinematic = true;
        b.useGravity = false;
        Steps(2);
        var joint = a.gameObject.AddComponent<FixedJoint>();
        var counter = a.gameObject.AddComponent<BreakCounter>();
        joint.connectedBody = b;
        joint.anchor = new Vector3(0.5f, 0f, 0f);
        joint.autoConfigureConnectedAnchor = false;
        joint.connectedAnchor = new Vector3(-0.5f, 0f, 0f);
        joint.enableCollision = false;
        joint.breakForce = 50f; // a 10 kg box hanging needs ~98 N

        // Hang A from B: give A gravity and let it pull away; the kinematic B holds still.
        Steps(120);
        Assert.True(BreakCounter.Count == 1, $"OnJointBreak count {BreakCounter.Count}");
        Assert.True(BreakCounter.Last > 50f, $"break force argument {BreakCounter.Last}");
        Assert.True(PhysicsRuntime.World.Joints.Count == 0, $"count {PhysicsRuntime.World.Joints.Count}");
        Assert.True(joint == null, "Unity removes a broken joint");
        Steps(30);
        Assert.True(BreakCounter.Count == 1, $"OnJointBreak count {BreakCounter.Count} after more steps");
    }

    [Fact]
    public void EnableCollisionControlsJoinedPair()
    {
        foreach (bool collide in new[] { false, true })
        {
            Rigidbody a = DynamicBox("A" + collide, new Vector3(0f, 5f, 0f));
            Rigidbody b = DynamicBox("B" + collide, new Vector3(0.8f, 5f, 0f));
            a.useGravity = false;
            b.useGravity = false;
            Steps(2);
            var joint = a.gameObject.AddComponent<FixedJoint>();
            joint.connectedBody = b;
            joint.anchor = Vector3.zero;
            joint.autoConfigureConnectedAnchor = false;
            joint.connectedAnchor = new Vector3(-0.8f, 0f, 0f);
            joint.enableCollision = collide;
            // Keep the bodies where they are; the joint's anchors already coincide.
            Steps(60);
            float x = b.transform.position.x - a.transform.position.x;
            if (collide)
                Assert.True(x > 0.88f, $"collide={collide}: apart only {x}");
            else
                Assert.True(MathF.Abs(x - 0.8f) < 0.02f, $"collide={collide}: x {x}, expected 0.8");
            UnityEngine.Object.Destroy(a.gameObject);
            UnityEngine.Object.Destroy(b.gameObject);
            Steps(2);
        }
    }

    [Fact]
    public void ChangingTargetRotationEveryStepAllocatesNothing()
    {
        Rigidbody connected = DynamicBox("Connected", new Vector3(0f, 5f, 0f));
        connected.isKinematic = true;
        connected.useGravity = false;
        Rigidbody own = DynamicBox("Own", new Vector3(0f, 5f, 0f));
        own.useGravity = false;
        Steps(2);
        var joint = own.gameObject.AddComponent<ConfigurableJoint>();
        joint.connectedBody = connected;
        joint.anchor = Vector3.zero;
        joint.autoConfigureConnectedAnchor = false;
        joint.connectedAnchor = Vector3.zero;
        joint.xMotion = joint.yMotion = joint.zMotion = ConfigurableJointMotion.Locked;
        joint.angularXMotion = joint.angularYMotion = joint.angularZMotion = ConfigurableJointMotion.Free;
        joint.rotationDriveMode = RotationDriveMode.Slerp;
        joint.slerpDrive = new JointDrive { positionSpring = 20000f, positionDamper = 2000f, maximumForce = 1e6f };
        joint.enableCollision = false;
        Steps(10);
        Assert.True(PhysicsRuntime.World.Joints.Count == 1);

        // Second pass is steady state: no first-touch allocations in the step machinery.
        for (int i = 0; i < 10; i++)
        {
            joint.targetRotation = AxisAngle(0f, 0f, 1f, i * 0.5f);
            Steps(1);
        }
        // Best of three: a contact buffer that doubles once is growth; a leak shows in every window.
        long withTargets = long.MaxValue, withoutTargets = long.MaxValue;
        for (int window = 0; window < 3; window++)
        {
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 50; i++)
            {
                joint.targetRotation = AxisAngle(0f, 0f, 1f, i * 0.5f);
                Steps(1);
            }
            withTargets = Math.Min(withTargets, GC.GetAllocatedBytesForCurrentThread() - before);
            before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 50; i++) Steps(1);
            withoutTargets = Math.Min(withoutTargets, GC.GetAllocatedBytesForCurrentThread() - before);
        }
        GC.KeepAlive(joint);
        Assert.True(withTargets <= withoutTargets + 400, $"changing targets allocated {withTargets} bytes vs {withoutTargets} without over 50 steps");
        Assert.True(PhysicsRuntime.World.Joints.Count == 1, $"count {PhysicsRuntime.World.Joints.Count}");
    }
}
