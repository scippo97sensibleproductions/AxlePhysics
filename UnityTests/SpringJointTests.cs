using System;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

/// <summary>Unity's SpringJoint on the distance store: sag, auto and hand-set anchors, limits, breaking.</summary>
public sealed class SpringJointTests : World
{
    sealed class BreakCounter : MonoBehaviour
    {
        internal static int Count;
        internal static void Reset() { Count = 0; }
        void OnJointBreak(float breakForce) { Count++; }
    }

    [Fact]
    public void DefaultAnchorSpringSagsByWeight()
    {
        Rigidbody body = DynamicBox("Springy", new Vector3(0f, 5f, 0f));
        body.mass = 1f;
        var joint = body.gameObject.AddComponent<SpringJoint>();
        joint.spring = 200f;
        joint.damper = 5f;

        Steps(300);
        Assert.True(PhysicsRuntime.World.Joints.Count == 1, $"count {PhysicsRuntime.World.Joints.Count}");
        float sag = 5f - body.transform.position.y;
        Assert.True(MathF.Abs(sag - 9.81f / 200f) < 0.002f, $"sag {sag} m, expected {9.81f / 200f} m");
    }

    [Fact]
    public void TwoBodiesKeepOffsetAndReturnAfterPush()
    {
        Rigidbody a = DynamicBox("A", new Vector3(0f, 5f, 0f));
        Rigidbody b = DynamicBox("B", new Vector3(3f, 5f, 0f));
        a.useGravity = false;
        b.useGravity = false;
        Steps(2);
        var joint = a.gameObject.AddComponent<SpringJoint>();
        joint.connectedBody = b;
        joint.spring = 200f;
        joint.damper = 5f;
        joint.enableCollision = false;

        Steps(120);
        Vector3 offset = b.transform.position - a.transform.position;
        Assert.True((offset - new Vector3(3f, 0f, 0f)).magnitude < 0.02f, $"offset {offset}, expected (3,0,0)");

        a.linearVelocity = new Vector3(2f, 0f, 0f);
        Steps(120);
        offset = b.transform.position - a.transform.position;
        Assert.True((offset - new Vector3(3f, 0f, 0f)).magnitude < 0.05f, $"offset {offset} after push, expected back to (3,0,0)");
    }

    [Fact]
    public void HandSetConnectedAnchorTwoMetresAboveKeepsTwoMetres()
    {
        Rigidbody body = DynamicBox("Hand", new Vector3(0f, 5f, 0f));
        body.mass = 1f;
        var joint = body.gameObject.AddComponent<SpringJoint>();
        joint.autoConfigureConnectedAnchor = false;
        joint.connectedAnchor = new Vector3(0f, 7f, 0f);
        joint.spring = 200f;
        joint.damper = 5f;

        Steps(300);
        Assert.True(PhysicsRuntime.World.Joints.Count == 1, $"count {PhysicsRuntime.World.Joints.Count}");
        float distance = 7f - body.transform.position.y;
        float expected = 2f + 9.81f / 200f;
        Assert.True(MathF.Abs(distance - expected) < 0.005f, $"distance {distance} m, expected {expected} m");
    }

    [Fact]
    public void MaxDistanceLetsItHangOneMetrePlusSag()
    {
        Rigidbody body = DynamicBox("Maxed", new Vector3(0f, 5f, 0f));
        body.mass = 1f;
        var joint = body.gameObject.AddComponent<SpringJoint>();
        joint.spring = 200f;
        joint.damper = 5f;
        joint.maxDistance = 1f;

        Steps(300);
        float hang = 5f - body.transform.position.y;
        float expected = 1f + 9.81f / 200f;
        Assert.True(MathF.Abs(hang - expected) < 0.01f, $"hang {hang} m, expected {expected} m");
    }

    [Fact]
    public void ChangingSpringWhileStretchedDoesNotMoveRestLength()
    {
        Rigidbody body = DynamicBox("Rest", new Vector3(0f, 5f, 0f));
        body.mass = 1f;
        var joint = body.gameObject.AddComponent<SpringJoint>();
        joint.spring = 200f;
        joint.damper = 5f;

        Steps(300);
        Assert.True(MathF.Abs(5f - body.transform.position.y - 9.81f / 200f) < 0.002f, $"first sag, y={body.transform.position.y}");

        joint.spring = 100f;
        Steps(300);
        Assert.True(MathF.Abs(5f - body.transform.position.y - 9.81f / 100f) < 0.005f, $"second sag, y={body.transform.position.y}");
    }

    [Fact]
    public void ZeroSpringFallsFreely()
    {
        Rigidbody body = DynamicBox("Free", new Vector3(0f, 5f, 0f));
        body.mass = 1f;
        Steps(2);
        var joint = body.gameObject.AddComponent<SpringJoint>();
        joint.spring = 0f;

        Steps(60);
        Assert.True(PhysicsRuntime.World.Joints.Count == 1, $"count {PhysicsRuntime.World.Joints.Count}");
        Assert.True(body.transform.position.y < 4f, $"did not fall freely, y={body.transform.position.y}");
    }

    [Fact]
    public void BreakForceBreaksIt()
    {
        BreakCounter.Reset();
        Rigidbody body = DynamicBox("Breaky", new Vector3(0f, 5f, 0f));
        body.mass = 10f;
        Steps(2);
        var joint = body.gameObject.AddComponent<SpringJoint>();
        body.gameObject.AddComponent<BreakCounter>();
        joint.spring = 200f;
        joint.damper = 5f;
        joint.breakForce = 50f;

        Steps(180);
        Assert.True(BreakCounter.Count == 1, $"OnJointBreak count {BreakCounter.Count}");
        Assert.True(PhysicsRuntime.World.Joints.Count == 0, $"count {PhysicsRuntime.World.Joints.Count}");
        Assert.True(joint == null, "Unity removes a broken joint");
    }

    [Fact]
    public void DisableAndEnableWorks()
    {
        Rigidbody body = DynamicBox("Toggle", new Vector3(0f, 5f, 0f));
        body.mass = 1f;
        var joint = body.gameObject.AddComponent<SpringJoint>();
        joint.spring = 200f;
        joint.damper = 5f;
        Steps(120);
        Assert.True(PhysicsRuntime.World.Joints.Count == 1, $"count {PhysicsRuntime.World.Joints.Count}");

        joint.enabled = false;
        Steps(60);
        Assert.True(PhysicsRuntime.World.Joints.Count == 0, $"count {PhysicsRuntime.World.Joints.Count} while disabled");

        joint.enabled = true;
        Steps(300);
        Assert.True(PhysicsRuntime.World.Joints.Count == 1, $"count {PhysicsRuntime.World.Joints.Count} after re-enable");
        float sag = 5f - body.transform.position.y;
        Assert.True(MathF.Abs(sag - 9.81f / 200f) < 0.01f, $"sag {sag} m after re-enable");
    }

    [Fact]
    public void DestroyingConnectedBodyEndsJoint()
    {
        Rigidbody a = DynamicBox("A", new Vector3(0f, 5f, 0f));
        Rigidbody b = DynamicBox("B", new Vector3(1f, 5f, 0f));
        Steps(2);
        var joint = a.gameObject.AddComponent<SpringJoint>();
        joint.connectedBody = b;
        joint.spring = 200f;
        joint.damper = 5f;
        Steps(10);
        Assert.True(PhysicsRuntime.World.Joints.Count == 1, $"count {PhysicsRuntime.World.Joints.Count}");

        UnityEngine.Object.Destroy(b.gameObject);
        Steps(3);
        Assert.True(joint.connectedBody == null, "connectedBody should be null after destruction");
        Assert.True(PhysicsRuntime.World.Joints.Count == 0, $"count {PhysicsRuntime.World.Joints.Count}");
        Assert.True(joint.Id.IsValid == false, "constraint should be gone");
    }
}
