using System;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>
/// Unity's joint with per-axis motion, limits and drives, on the engine's JointStore.
/// Stored but not solved by the engine: projectionMode, projectionDistance, projectionAngle, swapBodies,
/// massScale, connectedMassScale, enablePreprocessing, bounciness and contactDistance, and the angular
/// limit springs (angularXLimitSpring, angularYZLimitSpring). configuredInWorldSpace is ignored:
/// targets and limits are always read in the connected body's frame seen from this object's frame.
/// </summary>
[ExecuteAlways]
public sealed class ConfigurableJoint : Joint
{
    /// <summary>As Unity starts them: no spring, unlimited force, so setting only a spring works.</summary>
    static JointDrive NoDrive => new() { maximumForce = float.MaxValue };

    [SerializeField] internal Vector3 m_SecondaryAxis = Vector3.up;
    [SerializeField] internal ConfigurableJointMotion m_XMotion = ConfigurableJointMotion.Free, m_YMotion = ConfigurableJointMotion.Free, m_ZMotion = ConfigurableJointMotion.Free;
    [SerializeField] internal ConfigurableJointMotion m_AngularXMotion = ConfigurableJointMotion.Free, m_AngularYMotion = ConfigurableJointMotion.Free, m_AngularZMotion = ConfigurableJointMotion.Free;
    [SerializeField] internal SoftJointLimit m_LinearLimit;
    [SerializeField] internal SoftJointLimit m_LowAngularXLimit, m_HighAngularXLimit;
    [SerializeField] internal SoftJointLimit m_AngularYLimit, m_AngularZLimit;
    [SerializeField] internal SoftJointLimitSpring m_LinearLimitSpring, m_AngularXLimitSpring, m_AngularYZLimitSpring;
    [SerializeField] internal Vector3 m_TargetPosition;
    [SerializeField] internal Vector3 m_TargetVelocity;
    [SerializeField] internal Quaternion m_TargetRotation = Quaternion.identity;
    [SerializeField] internal Vector3 m_TargetAngularVelocity;
    [SerializeField] internal JointDrive m_XDrive = NoDrive, m_YDrive = NoDrive, m_ZDrive = NoDrive, m_AngularXDrive = NoDrive, m_AngularYZDrive = NoDrive, m_SlerpDrive = NoDrive;
    [SerializeField] internal RotationDriveMode m_RotationDriveMode;
    [SerializeField] internal JointProjectionMode m_ProjectionMode;
    [SerializeField] internal float m_ProjectionDistance, m_ProjectionAngle;
    [SerializeField] internal bool m_ConfiguredInWorldSpace, m_SwapBodies;

    internal override Vector3 SecondaryAxis => m_SecondaryAxis;

    public Vector3 secondaryAxis
    {
        get => m_SecondaryAxis;
        set
        {
            if (m_SecondaryAxis == value) return;
            m_SecondaryAxis = value;
            Touch(FrameChanged);
        }
    }

    public ConfigurableJointMotion xMotion { get => m_XMotion; set { if (m_XMotion == value) return; m_XMotion = value; Touch(OtherChanged); } }
    public ConfigurableJointMotion yMotion { get => m_YMotion; set { if (m_YMotion == value) return; m_YMotion = value; Touch(OtherChanged); } }
    public ConfigurableJointMotion zMotion { get => m_ZMotion; set { if (m_ZMotion == value) return; m_ZMotion = value; Touch(OtherChanged); } }
    public ConfigurableJointMotion angularXMotion { get => m_AngularXMotion; set { if (m_AngularXMotion == value) return; m_AngularXMotion = value; Touch(OtherChanged); } }
    public ConfigurableJointMotion angularYMotion { get => m_AngularYMotion; set { if (m_AngularYMotion == value) return; m_AngularYMotion = value; Touch(OtherChanged); } }
    public ConfigurableJointMotion angularZMotion { get => m_AngularZMotion; set { if (m_AngularZMotion == value) return; m_AngularZMotion = value; Touch(OtherChanged); } }

    public SoftJointLimit linearLimit { get => m_LinearLimit; set { if (m_LinearLimit.limit == value.limit && m_LinearLimit.bounciness == value.bounciness && m_LinearLimit.contactDistance == value.contactDistance) return; m_LinearLimit = value; Touch(OtherChanged); } }
    public SoftJointLimit lowAngularXLimit { get => m_LowAngularXLimit; set { if (m_LowAngularXLimit.limit == value.limit && m_LowAngularXLimit.bounciness == value.bounciness && m_LowAngularXLimit.contactDistance == value.contactDistance) return; m_LowAngularXLimit = value; Touch(OtherChanged); } }
    public SoftJointLimit highAngularXLimit { get => m_HighAngularXLimit; set { if (m_HighAngularXLimit.limit == value.limit && m_HighAngularXLimit.bounciness == value.bounciness && m_HighAngularXLimit.contactDistance == value.contactDistance) return; m_HighAngularXLimit = value; Touch(OtherChanged); } }
    public SoftJointLimit angularYLimit { get => m_AngularYLimit; set { if (m_AngularYLimit.limit == value.limit && m_AngularYLimit.bounciness == value.bounciness && m_AngularYLimit.contactDistance == value.contactDistance) return; m_AngularYLimit = value; Touch(OtherChanged); } }
    public SoftJointLimit angularZLimit { get => m_AngularZLimit; set { if (m_AngularZLimit.limit == value.limit && m_AngularZLimit.bounciness == value.bounciness && m_AngularZLimit.contactDistance == value.contactDistance) return; m_AngularZLimit = value; Touch(OtherChanged); } }

    public SoftJointLimitSpring linearLimitSpring { get => m_LinearLimitSpring; set { if (m_LinearLimitSpring.spring == value.spring && m_LinearLimitSpring.damper == value.damper) return; m_LinearLimitSpring = value; Touch(OtherChanged); } }
    public SoftJointLimitSpring angularXLimitSpring { get => m_AngularXLimitSpring; set { if (m_AngularXLimitSpring.spring == value.spring && m_AngularXLimitSpring.damper == value.damper) return; m_AngularXLimitSpring = value; } }
    public SoftJointLimitSpring angularYZLimitSpring { get => m_AngularYZLimitSpring; set { if (m_AngularYZLimitSpring.spring == value.spring && m_AngularYZLimitSpring.damper == value.damper) return; m_AngularYZLimitSpring = value; } }

    public Vector3 targetPosition { get => m_TargetPosition; set { if (m_TargetPosition == value) return; m_TargetPosition = value; MarkTarget(); } }
    public Vector3 targetVelocity { get => m_TargetVelocity; set { if (m_TargetVelocity == value) return; m_TargetVelocity = value; MarkTarget(); } }
    public Quaternion targetRotation { get => m_TargetRotation; set { if (m_TargetRotation.Equals(value)) return; m_TargetRotation = value; MarkTarget(); } }
    public Vector3 targetAngularVelocity { get => m_TargetAngularVelocity; set { if (m_TargetAngularVelocity == value) return; m_TargetAngularVelocity = value; MarkTarget(); } }

    public JointDrive xDrive { get => m_XDrive; set { if (SameDrive(m_XDrive, value)) return; m_XDrive = value; Touch(OtherChanged); } }
    public JointDrive yDrive { get => m_YDrive; set { if (SameDrive(m_YDrive, value)) return; m_YDrive = value; Touch(OtherChanged); } }
    public JointDrive zDrive { get => m_ZDrive; set { if (SameDrive(m_ZDrive, value)) return; m_ZDrive = value; Touch(OtherChanged); } }
    public JointDrive angularXDrive { get => m_AngularXDrive; set { if (SameDrive(m_AngularXDrive, value)) return; m_AngularXDrive = value; Touch(OtherChanged); } }
    public JointDrive angularYZDrive { get => m_AngularYZDrive; set { if (SameDrive(m_AngularYZDrive, value)) return; m_AngularYZDrive = value; Touch(OtherChanged); } }
    public JointDrive slerpDrive { get => m_SlerpDrive; set { if (SameDrive(m_SlerpDrive, value)) return; m_SlerpDrive = value; Touch(OtherChanged); } }

    public RotationDriveMode rotationDriveMode { get => m_RotationDriveMode; set { if (m_RotationDriveMode == value) return; m_RotationDriveMode = value; Touch(OtherChanged); } }
    public JointProjectionMode projectionMode { get => m_ProjectionMode; set => m_ProjectionMode = value; }
    public float projectionDistance { get => m_ProjectionDistance; set => m_ProjectionDistance = value; }
    public float projectionAngle { get => m_ProjectionAngle; set => m_ProjectionAngle = value; }
    public bool configuredInWorldSpace { get => m_ConfiguredInWorldSpace; set => m_ConfiguredInWorldSpace = value; }
    public bool swapBodies { get => m_SwapBodies; set => m_SwapBodies = value; }

    static bool SameDrive(JointDrive a, JointDrive b) =>
        a.positionSpring == b.positionSpring && a.positionDamper == b.positionDamper &&
        a.maximumForce == b.maximumForce && a.useAcceleration == b.useAcceleration;

    internal override JointDesc BuildDesc(BodyId bodyA, BodyId bodyB)
    {
        float mass = OwnBody != null ? OwnBody.m_Mass : 1f;
        if (!float.IsFinite(mass) || mass <= 0f) mass = 1f;
        var desc = new JointDesc
        {
            BodyA = bodyA,
            BodyB = bodyB,
            FrameA = FrameA,
            FrameB = FrameB,
            BodiesCollide = m_EnableCollision,
            LinearLimitSpring = new AxlePhysics.JointSpring(m_LinearLimitSpring.spring, m_LinearLimitSpring.damper),
        };
        float limit = m_LinearLimit.limit;
        desc.X = LinearAxis(m_XMotion, limit, m_XDrive, mass);
        desc.Y = LinearAxis(m_YMotion, limit, m_YDrive, mass);
        desc.Z = LinearAxis(m_ZMotion, limit, m_ZDrive, mass);
        float low = m_LowAngularXLimit.limit * MathF.PI / 180f;
        float high = m_HighAngularXLimit.limit * MathF.PI / 180f;
        desc.TwistX = AngularXAxis(MathF.Min(low, high), MathF.Max(low, high), mass);
        desc.SwingY = AngularYZAxis(m_AngularYMotion, m_AngularYLimit.limit, mass);
        desc.SwingZ = AngularYZAxis(m_AngularZMotion, m_AngularZLimit.limit, mass);
        return desc;
    }

    JointAxisDesc LinearAxis(ConfigurableJointMotion motion, float limit, JointDrive drive, float mass) => motion switch
    {
        ConfigurableJointMotion.Free => new JointAxisDesc(JointAxisMode.Free, 0f, 0f, DriveOf(drive, mass)),
        ConfigurableJointMotion.Limited => new JointAxisDesc(JointAxisMode.Limited, -limit, limit, DriveOf(drive, mass)),
        _ => new JointAxisDesc(JointAxisMode.Locked, 0f, 0f, DriveOf(drive, mass)),
    };

    JointAxisDesc AngularXAxis(float low, float high, float mass)
    {
        JointDrive drive = m_RotationDriveMode == RotationDriveMode.Slerp ? m_SlerpDrive : m_AngularXDrive;
        return m_AngularXMotion switch
        {
            ConfigurableJointMotion.Free => new JointAxisDesc(JointAxisMode.Free, 0f, 0f, DriveOf(drive, mass)),
            ConfigurableJointMotion.Limited => new JointAxisDesc(JointAxisMode.Limited, low, high, DriveOf(drive, mass)),
            _ => new JointAxisDesc(JointAxisMode.Locked, 0f, 0f, DriveOf(drive, mass)),
        };
    }

    JointAxisDesc AngularYZAxis(ConfigurableJointMotion motion, float limitDegrees, float mass)
    {
        JointDrive drive = m_RotationDriveMode == RotationDriveMode.Slerp ? m_SlerpDrive : m_AngularYZDrive;
        float radians = limitDegrees * MathF.PI / 180f;
        return motion switch
        {
            ConfigurableJointMotion.Free => new JointAxisDesc(JointAxisMode.Free, 0f, 0f, DriveOf(drive, mass)),
            ConfigurableJointMotion.Limited => new JointAxisDesc(JointAxisMode.Limited, -radians, radians, DriveOf(drive, mass)),
            _ => new JointAxisDesc(JointAxisMode.Locked, 0f, 0f, DriveOf(drive, mass)),
        };
    }

    static JointDriveDesc DriveOf(JointDrive drive, float mass)
    {
        // Jolt's velocity motor ignores the damping and would hold the axis with full force, and a spring without stiffness counts as rigid.
        // So a pure damper is a spring too weak to notice.
        AxlePhysics.JointMotor mode = drive.positionSpring > 0f || drive.positionDamper > 0f ? AxlePhysics.JointMotor.Position : AxlePhysics.JointMotor.Off;
        float spring = MathF.Max(drive.positionSpring, drive.positionDamper * 1e-3f);
        float factor = drive.useAcceleration ? mass : 1f;
        return new JointDriveDesc(mode, spring * factor, drive.positionDamper * factor, drive.maximumForce);
    }

    internal override (System.Numerics.Vector3 Position, System.Numerics.Quaternion Rotation, System.Numerics.Vector3 Velocity, System.Numerics.Vector3 Angular) DriveTarget()
    {
        Quaternion targetRotation = m_TargetRotation == default ? Quaternion.identity : m_TargetRotation;
        // Both speak of the connected frame seen from the own frame.
        return (m_TargetPosition.ToCore(), targetRotation.ToCore(), m_TargetVelocity.ToCore(), m_TargetAngularVelocity.ToCore());
    }
}
