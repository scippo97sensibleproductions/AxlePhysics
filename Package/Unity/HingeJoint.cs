using System;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>
/// Unity's hinge: every axis locked but twist about <see cref="Joint.axis"/>.
/// Twist limits -max..-min (core frames see B from A), motor speed and spring target are negated too,
/// so a positive Unity angle is this body turning by +angle about the axis from the connected body.
/// extendedLimits is stored only; the freeSpin motor also brakes, it never goes to zero force.
/// </summary>
[ExecuteAlways]
public sealed class HingeJoint : Joint
{
    [SerializeField] internal bool m_UseSpring;
    [SerializeField] internal JointSpring m_Spring;
    [SerializeField] internal bool m_UseMotor;
    [SerializeField] internal global::AxlePhysics.Unity.JointMotor m_Motor;
    [SerializeField] internal bool m_UseLimits;
    [SerializeField] internal JointLimits m_Limits;
    [SerializeField] internal bool m_ExtendedLimits;
    [SerializeField] internal bool m_UseAcceleration;

    public bool useSpring
    {
        get => m_UseSpring;
        set { if (m_UseSpring == value) return; m_UseSpring = value; Touch(OtherChanged); }
    }

    public JointSpring spring
    {
        get => m_Spring;
        set
        {
            if (m_Spring.spring == value.spring && m_Spring.damper == value.damper && m_Spring.targetPosition == value.targetPosition) return;
            m_Spring = value;
            Touch(OtherChanged);
        }
    }

    public bool useMotor
    {
        get => m_UseMotor;
        set { if (m_UseMotor == value) return; m_UseMotor = value; Touch(OtherChanged); }
    }

    public global::AxlePhysics.Unity.JointMotor motor
    {
        get => m_Motor;
        set
        {
            if (m_Motor.targetVelocity == value.targetVelocity && m_Motor.force == value.force && m_Motor.freeSpin == value.freeSpin) return;
            m_Motor = value;
            Touch(OtherChanged);
        }
    }

    public bool useLimits
    {
        get => m_UseLimits;
        set { if (m_UseLimits == value) return; m_UseLimits = value; Touch(OtherChanged); }
    }

    public JointLimits limits
    {
        get => m_Limits;
        set
        {
            if (m_Limits.min == value.min && m_Limits.max == value.max && m_Limits.bounciness == value.bounciness &&
                m_Limits.bounceMinVelocity == value.bounceMinVelocity && m_Limits.contactDistance == value.contactDistance) return;
            m_Limits = value;
            Touch(OtherChanged);
        }
    }

    public bool extendedLimits
    {
        get => m_ExtendedLimits;
        set { if (m_ExtendedLimits == value) return; m_ExtendedLimits = value; Touch(OtherChanged); }
    }

    public bool useAcceleration
    {
        get => m_UseAcceleration;
        set { if (m_UseAcceleration == value) return; m_UseAcceleration = value; Touch(OtherChanged); }
    }

    /// <summary>Own body turned about the axis relative to the connected one, degrees.</summary>
    public float angle
    {
        get
        {
            if (!FramesReady) return 0f;
            Rigidbody own = OwnBody;
            if (own == null) return 0f;
            Quaternion rotA = own.transform.rotation;
            Quaternion frameA = FrameA.Rotation.ToUnity();
            Quaternion rotB = m_ConnectedBody != null ? m_ConnectedBody.transform.rotation : Quaternion.identity;
            Quaternion frameB = FrameB.Rotation.ToUnity();
            Quaternion relative = (rotA * frameA).Inverted() * (rotB * frameB);
            float sx = relative.x, sy = relative.y, sz = relative.z, w = relative.w;
            float len = MathF.Sqrt(sx * sx + sy * sy + sz * sz + w * w);
            if (len < 1e-9f) return 0f;
            float sign = w < 0f ? -1f : 1f;
            float sine = sign * sx / len;
            float cosine = MathF.Abs(w) / len;
            float coreTwist = 2f * MathF.Atan2(sine, cosine);
            return -coreTwist * 180f / MathF.PI;
        }
    }

    /// <summary>Own angular velocity minus the connected one's along the world axis, degrees per second.</summary>
    public float velocity
    {
        get
        {
            Rigidbody own = OwnBody;
            if (own == null) return 0f;
            Vector3 worldAxis = own.transform.rotation * NormalizeOr(m_Axis, Vector3.right);
            float result = Vector3.Dot(own.angularVelocity, worldAxis);
            if (m_ConnectedBody != null) result -= Vector3.Dot(m_ConnectedBody.angularVelocity, worldAxis);
            return result * 180f / MathF.PI;
        }
    }

    internal override JointDesc BuildDesc(BodyId bodyA, BodyId bodyB)
    {
        float mass = OwnBody != null ? OwnBody.m_Mass : 1f;
        if (!float.IsFinite(mass) || mass <= 0f) mass = 1f;
        var locked = new JointAxisDesc(JointAxisMode.Locked, 0f, 0f, default);
        JointAxisDesc twist;
        if (m_UseLimits)
        {
            float low = Clamp(m_Limits.min, -177f, 177f), high = Clamp(m_Limits.max, -177f, 177f);
            float coreLow = -high * MathF.PI / 180f, coreHigh = -low * MathF.PI / 180f;
            twist = new JointAxisDesc(JointAxisMode.Limited, MathF.Min(coreLow, coreHigh), MathF.Max(coreLow, coreHigh), TwistDrive(mass));
        }
        else
        {
            twist = new JointAxisDesc(JointAxisMode.Free, 0f, 0f, TwistDrive(mass));
        }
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
            TwistX = twist,
            SwingY = locked,
            SwingZ = locked,
        };
    }

    JointDriveDesc TwistDrive(float mass)
    {
        if (m_UseMotor)
        {
            float factor = m_UseAcceleration ? mass : 1f;
            return new JointDriveDesc(global::AxlePhysics.JointMotor.Velocity, 0f, 0f, m_Motor.force * factor);
        }
        if (m_UseSpring)
        {
            float spring = m_Spring.spring, damper = m_Spring.damper;
            // A pure damper is too weak to notice as a spring (see ConfigurableJoint.DriveOf).
            float effective = MathF.Max(spring, damper * 1e-3f);
            float factor = m_UseAcceleration ? mass : 1f;
            var mode = spring > 0f || damper > 0f ? global::AxlePhysics.JointMotor.Position : global::AxlePhysics.JointMotor.Off;
            return new JointDriveDesc(mode, effective * factor, damper * factor, float.MaxValue);
        }
        return default;
    }

    static float Clamp(float value, float lo, float hi) => float.IsFinite(value) ? MathF.Min(hi, MathF.Max(lo, value)) : lo;

    internal override (System.Numerics.Vector3 Position, System.Numerics.Quaternion Rotation, System.Numerics.Vector3 Velocity, System.Numerics.Vector3 Angular) DriveTarget()
    {
        float targetVelocity = 0f;
        float targetAngle = 0f;
        if (m_UseMotor)
        {
            targetVelocity = -m_Motor.targetVelocity * MathF.PI / 180f;
        }
        else if (m_UseSpring)
        {
            targetAngle = -m_Spring.targetPosition * MathF.PI / 180f;
        }
        float half = targetAngle * 0.5f;
        float s = MathF.Sin(half);
        Quaternion rotation = new(s, 0f, 0f, MathF.Cos(half));
        return (System.Numerics.Vector3.Zero, rotation.ToCore(), System.Numerics.Vector3.Zero,
            new System.Numerics.Vector3(targetVelocity, 0f, 0f));
    }
}
