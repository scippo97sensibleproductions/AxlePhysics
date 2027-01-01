using System;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>Every axis locked. Its drive target is the frames as created.</summary>
[ExecuteAlways]
public sealed class FixedJoint : Joint
{
    internal override JointDesc BuildDesc(BodyId bodyA, BodyId bodyB)
    {
        var locked = new JointAxisDesc(JointAxisMode.Locked, 0f, 0f, default);
        return new JointDesc
        {
            BodyA = bodyA,
            BodyB = bodyB,
            FrameA = FrameA,
            FrameB = FrameB,
            X = locked,
            Y = locked,
            Z = locked,
            TwistX = locked,
            SwingY = locked,
            SwingZ = locked,
            BodiesCollide = m_EnableCollision,
        };
    }

    internal override (System.Numerics.Vector3 Position, System.Numerics.Quaternion Rotation, System.Numerics.Vector3 Velocity, System.Numerics.Vector3 Angular) DriveTarget()
        => (System.Numerics.Vector3.Zero, System.Numerics.Quaternion.Identity, System.Numerics.Vector3.Zero, System.Numerics.Vector3.Zero);
}
