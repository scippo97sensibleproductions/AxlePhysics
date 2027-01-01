using System;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

/// <summary>Joint.connectedOrientation: taken from the bodies by default, kept when the script owns it.</summary>
public sealed class JointOrientationTests : World
{
    static readonly Quaternion Turned = new(0f, 0f, MathF.Sin(MathF.PI / 6f), MathF.Cos(MathF.PI / 6f)); // 60 degrees around Z

    static float Angle(Quaternion a, Quaternion b)
    {
        float dot = MathF.Abs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w);
        return 2f * MathF.Acos(MathF.Min(1f, dot)) * 180f / MathF.PI;
    }

    static Rigidbody Box(string name, Vector3 position, bool kinematic)
    {
        Rigidbody body = DynamicBox(name, position);
        body.useGravity = false;
        body.isKinematic = kinematic;
        return body;
    }

    [Fact]
    public void AutomaticOrientationIsMeasuredAtEveryEnable()
    {
        Rigidbody hub = Box("Hub", new Vector3(0f, 5f, 0f), true);
        Rigidbody own = Box("Own", new Vector3(2f, 5f, 0f), false);
        hub.transform.rotation = Turned;
        Steps(2);
        var joint = own.gameObject.AddComponent<FixedJoint>();
        joint.connectedBody = hub;
        Steps(5);
        Assert.True(joint.autoConfigureConnectedOrientation);
        Assert.True(Angle(Turned.Inverted(), joint.connectedOrientation) < 0.5f, $"{joint.connectedOrientation}");

        Quaternion measured = joint.connectedOrientation;
        joint.connectedOrientation = Quaternion.identity;
        Assert.True(Angle(measured, joint.connectedOrientation) < 0.01f, "assigning took effect");

        joint.enabled = false;
        own.transform.rotation = Turned;
        Steps(5);
        joint.enabled = true;
        Steps(30);
        Assert.True(Angle(Quaternion.identity, joint.connectedOrientation) < 0.5f, $"{joint.connectedOrientation}");
        Assert.True(Angle(Turned, own.transform.rotation) < 1f, "the new pose is the rest pose");
    }

    [Theory, InlineData(true), InlineData(false)]
    public void OwnOrientationPullsTheBodyBack(bool toWorld)
    {
        Rigidbody hub = Box("Hub", new Vector3(0f, 5f, 0f), true);
        Rigidbody own = Box("Own", new Vector3(2f, 5f, 0f), false);
        Steps(2);
        var joint = own.gameObject.AddComponent<FixedJoint>();
        joint.anchor = Vector3.zero;
        if (!toWorld) joint.connectedBody = hub;
        joint.autoConfigureConnectedOrientation = false;
        joint.connectedOrientation = Quaternion.identity;
        Steps(5);
        joint.enabled = false;
        own.transform.rotation = Turned;
        Steps(5);
        Assert.True(Angle(Turned, own.transform.rotation) < 1f);
        joint.enabled = true;
        Steps(120);
        Assert.True(Angle(Quaternion.identity, own.transform.rotation) < 2f, $"{own.transform.rotation}");
        Assert.True(Angle(Quaternion.identity, joint.connectedOrientation) < 0.01f);
    }
}
