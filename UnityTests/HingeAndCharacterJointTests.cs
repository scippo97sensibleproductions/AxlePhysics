using System;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

/// <summary>HingeJoint and CharacterJoint on JointStore: axis confinement, limits, motor, spring, sign conventions.</summary>
public sealed class HingeAndCharacterJointTests : World
{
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

    // A door hinged at world x=-0.5, axis up, no gravity: box centre at (0,5,0), anchor half a metre to -X.
    static (Rigidbody Door, HingeJoint Joint) DoorToWorld(string name = "Door")
    {
        Rigidbody door = DynamicBox(name, new Vector3(0f, 5f, 0f));
        door.useGravity = false;
        door.angularDamping = 0f;
        Steps(2);
        var joint = door.gameObject.AddComponent<HingeJoint>();
        joint.axis = Vector3.up;
        joint.anchor = new Vector3(-0.5f, 0f, 0f);
        joint.autoConfigureConnectedAnchor = false;
        joint.connectedAnchor = new Vector3(-0.5f, 5f, 0f);
        joint.enableCollision = false;
        return (door, joint);
    }

    [Fact]
    public void PushedDoorTurnsOnlyAboutAxisAndStaysAtHinge()
    {
        var (door, joint) = DoorToWorld();
        Steps(10);
        Assert.True(MathF.Abs(joint.angle) < 0.1f, $"starts at {joint.angle} degrees");
        Assert.True(MathF.Abs(joint.velocity) < 1f, $"starts at {joint.velocity} deg/s");

        // At +X of the hinge, a push towards -Z turns it by a positive angle about +Y. Gentle, so it stays under half a turn.
        door.AddForce(new Vector3(0f, 0f, -0.5f), ForceMode.Impulse);
        Steps(60);

        Assert.True(door.transform.position.y > 4.99f && door.transform.position.y < 5.01f,
            $"y {door.transform.position.y}");
        Vector3 hingeWorld = new Vector3(-0.5f, 5f, 0f);
        float dist = (door.transform.position + door.transform.rotation * new Vector3(-0.5f, 0f, 0f) - hingeWorld).magnitude;
        Assert.True(dist < 0.015f, $"hinge travelled {dist} m: centre {door.transform.position}, rotation {door.transform.rotation}");
        float tilt = SignedAngle(door.transform.rotation, door.transform.rotation * Vector3.forward);
        Assert.True(MathF.Abs(tilt) < 3f, $"tilted {tilt} degrees off a pure Y rotation");
        float yaw = SignedAngle(door.transform.rotation, Vector3.up);
        Assert.True(yaw > 5f, $"did not turn, yaw {yaw}");
        Assert.True(MathF.Abs(joint.angle - yaw) < 2f, $"angle {joint.angle} vs yaw {yaw}");
        Assert.True(MathF.Abs(joint.velocity) > 5f, $"velocity {joint.velocity} while turning");
        Assert.True(MathF.Sign(joint.velocity) == MathF.Sign(yaw), $"velocity sign vs yaw {yaw}, velocity {joint.velocity}, bodyAngVel {door.angularVelocity}, angle {joint.angle}");
    }

    [Fact]
    public void LimitsStopAtMinAndMaxOnTheRightSide()
    {
        var (door, joint) = DoorToWorld();
        joint.useLimits = true;
        joint.limits = new JointLimits { min = -25f, max = 40f };

        door.AddForce(new Vector3(0f, 0f, -2f), ForceMode.Impulse);
        Steps(15);
        Assert.InRange(joint.angle, 15f, 42f);
        Steps(240);
        float a1 = joint.angle;
        Assert.True(MathF.Abs(a1 - 40f) < 3f, $"angle at max {a1}, expected about +40");
        float world1 = SignedAngle(door.transform.rotation, Vector3.up);
        Assert.True(MathF.Abs(world1 - 40f) < 3f, $"world yaw {world1}, expected +40 (positive angle = +turn about axis)");

        // Reset the pose inside the range, then push the other way.
        door.transform.rotation = AxisAngle(0f, 1f, 0f, 40f);
        door.angularVelocity = Vector3.zero;
        Steps(3);
        door.AddForce(new Vector3(0f, 0f, 2f), ForceMode.Impulse);
        Steps(240);
        float a2 = joint.angle;
        Assert.True(MathF.Abs(a2 - (-25f)) < 3f, $"angle at min {a2}, expected about -25");
        float world2 = SignedAngle(door.transform.rotation, Vector3.up);
        Assert.True(MathF.Abs(world2 - (-25f)) < 3f, $"world yaw {world2}, expected -25");
    }

    [Fact]
    public void MotorTurnsPlusNinetyInOneSecond()
    {
        var (door, joint) = DoorToWorld();
        joint.useLimits = true;
        joint.limits = new JointLimits { min = -170f, max = 170f };
        joint.useMotor = true;
        joint.motor = new JointMotor { targetVelocity = 90f, force = 1e5f };
        joint.useSpring = true;
        joint.spring = new JointSpring { spring = 20000f, damper = 2000f, targetPosition = -60f };

        Steps(50);
        Assert.True(MathF.Abs(joint.angle - 90f) < 3f, $"motor at +90 deg/s for 1 s should reach 90, angle {joint.angle}");
        float world = SignedAngle(door.transform.rotation, Vector3.up);
        Assert.True(MathF.Abs(world - 90f) < 3f, $"world yaw {world}, expected +90");
        Assert.True(MathF.Abs(joint.velocity - 90f) < 3f, $"velocity while motoring {joint.velocity}, bodyAngVel {door.angularVelocity}");

        joint.useMotor = false;
        Steps(150);
        Assert.True(MathF.Abs(joint.angle - (-60f)) < 5f, $"spring back to targetPosition -60, angle {joint.angle}");
    }

    [Fact]
    public void VelocityFollowsTheAxisOfATurnedBody()
    {
        Rigidbody wheel = DynamicBox("Wheel", new Vector3(0f, 5f, 0f));
        wheel.useGravity = false;
        wheel.transform.rotation = AxisAngle(0f, 0f, 1f, 90f); // own X now points along world +Y
        Steps(2);
        var joint = wheel.gameObject.AddComponent<HingeJoint>();
        joint.axis = Vector3.right;
        joint.useMotor = true;
        joint.motor = new JointMotor { targetVelocity = 45f, force = 1e5f };
        Steps(50);
        Assert.InRange(joint.velocity, 44f, 46f);
        Assert.InRange(joint.angle, 42f, 46f);
        Assert.True(wheel.angularVelocity.y > 0.7f, $"turns about world Y: {wheel.angularVelocity}");
    }

    [Fact]
    public void SpringHoldsTargetThirty()
    {
        var (door, joint) = DoorToWorld();
        joint.useSpring = true;
        joint.spring = new JointSpring { spring = 20000f, damper = 2000f, targetPosition = 30f };
        Steps(90);
        float a = joint.angle;
        Assert.True(MathF.Abs(a - 30f) < 3f, $"angle {a}, expected about +30");
        float world = SignedAngle(door.transform.rotation, Vector3.up);
        Assert.True(MathF.Abs(world - 30f) < 3f, $"world yaw {world}, expected +30");
    }

    [Fact]
    public void ConnectedBodyInsteadOfWorld()
    {
        Rigidbody post = DynamicBox("Post", new Vector3(-1f, 5f, 0f));
        post.isKinematic = true;
        post.useGravity = false;
        Rigidbody door = DynamicBox("Door", new Vector3(0f, 5f, 0f));
        door.useGravity = false;
        door.angularDamping = 0f;
        Steps(2);
        var joint = door.gameObject.AddComponent<HingeJoint>();
        joint.connectedBody = post;
        joint.axis = Vector3.up;
        joint.anchor = new Vector3(-0.5f, 0f, 0f);
        joint.autoConfigureConnectedAnchor = false;
        joint.connectedAnchor = new Vector3(0.5f, 0f, 0f);
        joint.enableCollision = false;

        door.AddForce(new Vector3(0f, 0f, -0.5f), ForceMode.Impulse);
        Steps(60);
        float yaw = SignedAngle(door.transform.rotation, Vector3.up);
        Assert.True(yaw > 5f, $"door did not turn about the post, yaw {yaw}");
        Assert.True(MathF.Abs(joint.angle - yaw) < 2f, $"angle {joint.angle} vs yaw {yaw}");
        Vector3 hinge = door.transform.position + door.transform.rotation * new Vector3(-0.5f, 0f, 0f);
        Vector3 postHinge = post.transform.position + post.transform.rotation * new Vector3(0.5f, 0f, 0f);
        Assert.True((hinge - postHinge).magnitude < 0.015f, $"hinge {hinge}, post hinge {postHinge}");
    }

    [Fact]
    public void ChangingLimitsWhileRunning()
    {
        var (door, joint) = DoorToWorld();
        joint.useLimits = true;
        joint.limits = new JointLimits { min = -170f, max = 170f };
        joint.useMotor = true;
        joint.motor = new JointMotor { targetVelocity = 90f, force = 1e5f };
        Steps(50);
        Assert.True(MathF.Abs(joint.angle - 90f) < 3f, $"angle {joint.angle}, expected about 90");

        joint.limits = new JointLimits { min = -170f, max = 10f };
        Steps(120);
        Assert.True(MathF.Abs(joint.angle - 10f) < 3f, $"tightened limit holds at 10, angle {joint.angle}");

        joint.useLimits = false;
        joint.useMotor = false;
        Steps(30);
        joint.limits = new JointLimits { min = 20f, max = 50f };
        joint.useLimits = true;
        Steps(120);
        Assert.True(MathF.Abs(joint.angle - 20f) < 3f, $"widened/run-time limit holds at 20, angle {joint.angle}");
    }

    [Fact]
    public void CharacterJointMatchesEqualConfigurableJoint()
    {
        Rigidbody postC = DynamicBox("PostC", new Vector3(2f, 5f, 0f));
        postC.isKinematic = true;
        postC.useGravity = false;
        Rigidbody limbC = DynamicBox("LimbC", new Vector3(2f, 5f, 0f));
        limbC.useGravity = false;
        limbC.angularDamping = 0f;
        Steps(2);
        var cj = limbC.gameObject.AddComponent<CharacterJoint>();
        cj.connectedBody = postC;
        cj.anchor = Vector3.zero;
        cj.autoConfigureConnectedAnchor = false;
        cj.connectedAnchor = Vector3.zero;
        cj.axis = Vector3.right;
        cj.swingAxis = Vector3.up;
        cj.lowTwistLimit = new SoftJointLimit { limit = -10f };
        cj.highTwistLimit = new SoftJointLimit { limit = 40f };
        cj.swing1Limit = new SoftJointLimit { limit = 60f };
        cj.swing2Limit = new SoftJointLimit { limit = 60f };
        cj.enableCollision = false;

        Rigidbody postK = DynamicBox("PostK", new Vector3(8f, 5f, 0f));
        postK.isKinematic = true;
        postK.useGravity = false;
        Rigidbody limbK = DynamicBox("LimbK", new Vector3(8f, 5f, 0f));
        limbK.useGravity = false;
        limbK.angularDamping = 0f;
        var cfg = limbK.gameObject.AddComponent<ConfigurableJoint>();
        cfg.connectedBody = postK;
        cfg.anchor = Vector3.zero;
        cfg.autoConfigureConnectedAnchor = false;
        cfg.connectedAnchor = Vector3.zero;
        cfg.axis = Vector3.right;
        cfg.secondaryAxis = Vector3.up;
        cfg.xMotion = cfg.yMotion = cfg.zMotion = ConfigurableJointMotion.Locked;
        cfg.angularXMotion = ConfigurableJointMotion.Limited;
        cfg.angularYMotion = ConfigurableJointMotion.Limited;
        cfg.angularZMotion = ConfigurableJointMotion.Limited;
        cfg.lowAngularXLimit = new SoftJointLimit { limit = -10f };
        cfg.highAngularXLimit = new SoftJointLimit { limit = 40f };
        cfg.angularYLimit = new SoftJointLimit { limit = 60f };
        cfg.angularZLimit = new SoftJointLimit { limit = 60f };
        cfg.enableCollision = false;
        Steps(5);

        limbC.angularVelocity = new Vector3(3f, 0f, 0f);
        limbK.angularVelocity = new Vector3(3f, 0f, 0f);
        Steps(90);
        float cPlus = SignedAngle(limbC.transform.rotation, Vector3.right);
        float kPlus = SignedAngle(limbK.transform.rotation, Vector3.right);
        Assert.True(MathF.Abs(cPlus - kPlus) < 2f, $"character {cPlus} vs configurable {kPlus} after +spin, expected the same pose");
        Assert.True(MathF.Abs(cPlus - 10f) < 3f, $"character at {cPlus}, expected about +10 (joint low -10)");

        limbC.transform.rotation = AxisAngle(1f, 0f, 0f, cPlus);
        limbK.transform.rotation = AxisAngle(1f, 0f, 0f, kPlus);
        limbC.angularVelocity = new Vector3(-3f, 0f, 0f);
        limbK.angularVelocity = new Vector3(-3f, 0f, 0f);
        Steps(90);
        float cMinus = SignedAngle(limbC.transform.rotation, Vector3.right);
        float kMinus = SignedAngle(limbK.transform.rotation, Vector3.right);
        Assert.True(MathF.Abs(cMinus - kMinus) < 2f, $"character {cMinus} vs configurable {kMinus} after -spin, expected the same pose");
        Assert.True(MathF.Abs(cMinus - (-40f)) < 3f, $"character at {cMinus}, expected about -40 (joint high +40)");
    }

    [Fact]
    public void CharacterChainHangsWithoutDriftingApart()
    {
        var links = new Rigidbody[6];
        for (int i = 0; i < 6; i++)
        {
            Rigidbody link = DynamicBox("Link" + i, new Vector3(0f, 6f - i * 0.8f, 0f), 0.8f);
            links[i] = link;
        }
        Steps(2);
        // Link 0 hangs from the world; each next link hangs from the previous by a character joint.
        var top = links[0].gameObject.AddComponent<CharacterJoint>();
        top.anchor = new Vector3(0f, 0.4f, 0f);
        top.connectedAnchor = new Vector3(0f, 6.4f, 0f);
        top.autoConfigureConnectedAnchor = false;
        top.axis = Vector3.right;
        top.swingAxis = Vector3.up;
        top.lowTwistLimit = new SoftJointLimit { limit = -180f };
        top.highTwistLimit = new SoftJointLimit { limit = 180f };
        top.swing1Limit = new SoftJointLimit { limit = 40f };
        top.swing2Limit = new SoftJointLimit { limit = 40f };
        top.enableCollision = false;
        for (int i = 0; i < 5; i++)
        {
            var joint = links[i + 1].gameObject.AddComponent<CharacterJoint>();
            joint.connectedBody = links[i];
            joint.anchor = new Vector3(0f, 0.4f, 0f);
            joint.autoConfigureConnectedAnchor = false;
            joint.connectedAnchor = new Vector3(0f, -0.4f, 0f);
            joint.axis = Vector3.right;
            joint.swingAxis = Vector3.up;
            joint.lowTwistLimit = new SoftJointLimit { limit = -20f };
            joint.highTwistLimit = new SoftJointLimit { limit = 70f };
            joint.swing1Limit = new SoftJointLimit { limit = 40f };
            joint.swing2Limit = new SoftJointLimit { limit = 40f };
            joint.enableCollision = false;
        }

        Steps(150); // 3 s at 0.02
        for (int i = 0; i < 5; i++)
        {
            Vector3 anchorA = links[i].transform.position + links[i].transform.rotation * new Vector3(0f, -0.4f, 0f);
            Vector3 anchorB = links[i + 1].transform.position + links[i + 1].transform.rotation * new Vector3(0f, 0.4f, 0f);
            float gap = (anchorB - anchorA).magnitude;
            Assert.True(gap < 0.01f, $"joint {i} anchor gap {gap} m, expected under 1 cm ({links[i].transform.position} -> {links[i + 1].transform.position})");
        }
    }
}
