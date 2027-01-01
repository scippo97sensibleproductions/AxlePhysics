using System;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>
/// Unity's character joint: linear locked, twist limited low..high exactly like ConfigurableJoint's
/// low/highAngularXLimit, swing symmetric about Y and Z. Limit springs and projection are stored only:
/// Jolt's angular limits are hard and always correct drift.
/// </summary>
[ExecuteAlways]
public sealed class CharacterJoint : Joint
{
    [SerializeField] internal Vector3 m_SwingAxis = Vector3.up;
    [SerializeField] internal SoftJointLimit m_LowTwistLimit = new() { limit = -20f };
    [SerializeField] internal SoftJointLimit m_HighTwistLimit = new() { limit = 70f };
    [SerializeField] internal SoftJointLimit m_Swing1Limit = new() { limit = 40f };
    [SerializeField] internal SoftJointLimit m_Swing2Limit = new() { limit = 40f };
    [SerializeField] internal SoftJointLimitSpring m_TwistLimitSpring;
    [SerializeField] internal SoftJointLimitSpring m_SwingLimitSpring;
    [SerializeField] internal bool m_EnableProjection;
    [SerializeField] internal float m_ProjectionDistance = 0.1f, m_ProjectionAngle = 180f;

    internal override Vector3 SecondaryAxis => m_SwingAxis;

    public Vector3 swingAxis
    {
        get => m_SwingAxis;
        set
        {
            if (m_SwingAxis == value) return;
            m_SwingAxis = value;
            Touch(FrameChanged);
        }
    }

    public SoftJointLimit lowTwistLimit
    {
        get => m_LowTwistLimit;
        set
        {
            if (m_LowTwistLimit.limit == value.limit && m_LowTwistLimit.bounciness == value.bounciness && m_LowTwistLimit.contactDistance == value.contactDistance) return;
            m_LowTwistLimit = value;
            Touch(OtherChanged);
        }
    }

    public SoftJointLimit highTwistLimit
    {
        get => m_HighTwistLimit;
        set
        {
            if (m_HighTwistLimit.limit == value.limit && m_HighTwistLimit.bounciness == value.bounciness && m_HighTwistLimit.contactDistance == value.contactDistance) return;
            m_HighTwistLimit = value;
            Touch(OtherChanged);
        }
    }

    public SoftJointLimit swing1Limit
    {
        get => m_Swing1Limit;
        set
        {
            if (m_Swing1Limit.limit == value.limit && m_Swing1Limit.bounciness == value.bounciness && m_Swing1Limit.contactDistance == value.contactDistance) return;
            m_Swing1Limit = value;
            Touch(OtherChanged);
        }
    }

    public SoftJointLimit swing2Limit
    {
        get => m_Swing2Limit;
        set
        {
            if (m_Swing2Limit.limit == value.limit && m_Swing2Limit.bounciness == value.bounciness && m_Swing2Limit.contactDistance == value.contactDistance) return;
            m_Swing2Limit = value;
            Touch(OtherChanged);
        }
    }

    public SoftJointLimitSpring twistLimitSpring
    {
        get => m_TwistLimitSpring;
        set
        {
            if (m_TwistLimitSpring.spring == value.spring && m_TwistLimitSpring.damper == value.damper) return;
            m_TwistLimitSpring = value;
            Touch(OtherChanged);
        }
    }

    public SoftJointLimitSpring swingLimitSpring
    {
        get => m_SwingLimitSpring;
        set
        {
            if (m_SwingLimitSpring.spring == value.spring && m_SwingLimitSpring.damper == value.damper) return;
            m_SwingLimitSpring = value;
            Touch(OtherChanged);
        }
    }

    public bool enableProjection
    {
        get => m_EnableProjection;
        set
        {
            if (m_EnableProjection == value) return;
            m_EnableProjection = value;
            Touch(OtherChanged);
        }
    }

    public float projectionDistance
    {
        get => m_ProjectionDistance;
        set
        {
            if (m_ProjectionDistance == value) return;
            m_ProjectionDistance = value;
            Touch(OtherChanged);
        }
    }

    public float projectionAngle
    {
        get => m_ProjectionAngle;
        set
        {
            if (m_ProjectionAngle == value) return;
            m_ProjectionAngle = value;
            Touch(OtherChanged);
        }
    }

    internal override JointDesc BuildDesc(BodyId bodyA, BodyId bodyB)
    {
        var locked = new JointAxisDesc(JointAxisMode.Locked, 0f, 0f, default);
        float low = m_LowTwistLimit.limit * MathF.PI / 180f;
        float high = m_HighTwistLimit.limit * MathF.PI / 180f;
        float swing1 = m_Swing1Limit.limit * MathF.PI / 180f;
        float swing2 = m_Swing2Limit.limit * MathF.PI / 180f;
        return new JointDesc
        {
            BodyA = bodyA,
            BodyB = bodyB,
            FrameA = FrameA,
            FrameB = FrameB,
            BodiesCollide = m_EnableCollision,
            X = locked,
            Y = locked,
            Z = locked,
            TwistX = new JointAxisDesc(JointAxisMode.Limited, MathF.Min(low, high), MathF.Max(low, high), default),
            SwingY = new JointAxisDesc(JointAxisMode.Limited, -MathF.Abs(swing1), MathF.Abs(swing1), default),
            SwingZ = new JointAxisDesc(JointAxisMode.Limited, -MathF.Abs(swing2), MathF.Abs(swing2), default),
        };
    }

    internal override (System.Numerics.Vector3 Position, System.Numerics.Quaternion Rotation, System.Numerics.Vector3 Velocity, System.Numerics.Vector3 Angular) DriveTarget()
        => (System.Numerics.Vector3.Zero, System.Numerics.Quaternion.Identity, System.Numerics.Vector3.Zero, System.Numerics.Vector3.Zero);
}
