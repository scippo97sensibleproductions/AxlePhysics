using System;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

/// <summary>ConstantForce pushes a body with a fixed force and torque.</summary>
public sealed class ConstantForceTests : World
{
    static readonly Quaternion Yaw90 = new(0f, MathF.Sqrt(0.5f), 0f, MathF.Sqrt(0.5f));

    static Rigidbody FreeBody(out ConstantForce force)
    {
        var go = new GameObject("Body");
        go.transform.position = new Vector3(0f, 10f, 0f);
        go.AddComponent<BoxCollider>().size = Vector3.one;
        Rigidbody body = go.AddComponent<Rigidbody>();
        body.useGravity = false;
        body.linearDamping = 0f;
        body.angularDamping = 0f;
        force = go.AddComponent<ConstantForce>();
        return body;
    }

    [Fact]
    public void ForceAcceleratesBodyToTwoMetresPerSecondInOneSecond()
    {
        Rigidbody body = FreeBody(out ConstantForce force);
        body.mass = 2f;
        force.force = new Vector3(4f, 0f, 0f);
        Steps(50); // FixedUpdate runs before every step, so mass and force both apply
        Assert.Equal(2f, body.linearVelocity.x, 2);
        Assert.Equal(0f, body.linearVelocity.y, 3);
        Assert.Equal(0f, body.linearVelocity.z, 3);
    }

    [Fact]
    public void RelativeForceFollowsTheBodysRotation()
    {
        Rigidbody body = FreeBody(out ConstantForce force);
        body.mass = 2f;
        force.relativeForce = new Vector3(4f, 0f, 0f);
        body.rotation = Yaw90;
        body.position = new Vector3(0f, 10f, 0f);
        Steps(50);
        Assert.True(body.linearVelocity.z < -1f, $"expected movement along -Z rotated by yaw, got {body.linearVelocity}");
        Assert.Equal(0f, body.linearVelocity.x, 2);
        Assert.Equal(-2f, body.linearVelocity.z, 2);
        Assert.Equal(0f, body.linearVelocity.y, 3);
    }

    [Fact]
    public void TorqueSpinsTheBody()
    {
        Rigidbody body = FreeBody(out ConstantForce force);
        force.torque = new Vector3(0f, 20f, 0f);
        Steps(50);
        Assert.True(body.angularVelocity.y > 1f, $"expected spin about Y, got {body.angularVelocity}");
        Assert.Equal(0f, body.angularVelocity.x, 2);
        Assert.Equal(0f, body.angularVelocity.z, 2);
    }

    [Fact]
    public void RelativeTorqueFollowsTheBodysRotation()
    {
        Rigidbody body = FreeBody(out ConstantForce force);
        force.relativeTorque = new Vector3(0f, 0f, 20f);
        body.rotation = Yaw90;
        body.position = new Vector3(0f, 10f, 0f);
        Steps(50);
        // Local Z rotated by +90 degrees about Y points along world +X.
        Assert.True(body.angularVelocity.x > 1f, $"expected spin about world X, got {body.angularVelocity}");
        Assert.Equal(0f, body.angularVelocity.y, 2);
        Assert.Equal(0f, body.angularVelocity.z, 2);
    }

    [Fact]
    public void DisabledComponentDoesNothing()
    {
        Rigidbody body = FreeBody(out ConstantForce force);
        force.force = new Vector3(4f, 0f, 0f);
        force.torque = new Vector3(0f, 20f, 0f);
        force.enabled = false;
        Steps(50);
        Near(Vector3.zero, body.linearVelocity, 1e-4f);
        Near(Vector3.zero, body.angularVelocity, 1e-4f);
    }
}
