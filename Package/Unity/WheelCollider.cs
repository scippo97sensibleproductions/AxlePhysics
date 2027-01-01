using System;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>Unity's WheelCollider on the core wheel model: a suspension ray, a tyre and a spin. It has no solid shape.</summary>
[ExecuteAlways]
public sealed class WheelCollider : Collider
{
    [SerializeField] internal Vector3 m_Center;
    [SerializeField] internal float m_Radius = 0.5f;
    [SerializeField] internal float m_Mass = 20f;
    [SerializeField] internal float m_WheelDampingRate = 0.25f;
    [SerializeField] internal float m_SuspensionDistance = 0.3f;
    [SerializeField] internal float m_ForceAppPointDistance;
    [SerializeField] internal JointSpring m_SuspensionSpring = new() { spring = 35000f, damper = 4500f, targetPosition = 0.5f };
    [SerializeField] internal WheelFrictionCurve m_ForwardFriction = new() { extremumSlip = 0.4f, extremumValue = 1f, asymptoteSlip = 0.8f, asymptoteValue = 0.5f, stiffness = 1f };
    [SerializeField] internal WheelFrictionCurve m_SidewaysFriction = new() { extremumSlip = 0.2f, extremumValue = 1f, asymptoteSlip = 0.5f, asymptoteValue = 0.75f, stiffness = 1f };

    [NonSerialized] internal float m_MotorTorque, m_BrakeTorque, m_SteerAngle;
    [NonSerialized] internal bool m_SuspensionExpansionLimited;
    [NonSerialized] internal float m_SubstepThreshold = 5f;
    [NonSerialized] internal int m_BelowSubsteps = 5, m_AboveSubsteps = 5;
    [NonSerialized] internal bool ExpansionPending, SubstepsPending;

    // Step state, written by WheelSimulation.
    [NonSerialized] internal float Spin;
    [NonSerialized] internal float RolledAngle;
    [NonSerialized] internal float Compression;
    [NonSerialized] internal float ShownCompression;
    [NonSerialized] internal bool Grounded;
    [NonSerialized] internal WheelHit Hit;
    [NonSerialized] internal float SprungMassValue;
    [NonSerialized] internal bool ExplicitMassPending;
    [NonSerialized] internal WheelVehicle Vehicle;

    public Vector3 center { get => m_Center; set => m_Center = value; }
    public float radius { get => m_Radius; set => m_Radius = value; }
    public float mass { get => m_Mass; set => m_Mass = value; }
    public float wheelDampingRate { get => m_WheelDampingRate; set => m_WheelDampingRate = value; }
    public float suspensionDistance { get => m_SuspensionDistance; set => m_SuspensionDistance = value; }
    public float forceAppPointDistance { get => m_ForceAppPointDistance; set => m_ForceAppPointDistance = value; }
    public JointSpring suspensionSpring { get => m_SuspensionSpring; set => m_SuspensionSpring = value; }
    public WheelFrictionCurve forwardFriction { get => m_ForwardFriction; set => m_ForwardFriction = value; }
    public WheelFrictionCurve sidewaysFriction { get => m_SidewaysFriction; set => m_SidewaysFriction = value; }

    public float motorTorque { get => m_MotorTorque; set => m_MotorTorque = value; }
    public float brakeTorque { get => m_BrakeTorque; set => m_BrakeTorque = value < 0f ? 0f : value; }
    public float steerAngle { get => m_SteerAngle; set => m_SteerAngle = value; }
    public bool suspensionExpansionLimited
    {
        get => Vehicle != null ? Vehicle.ExpansionLimited : m_SuspensionExpansionLimited;
        set
        {
            m_SuspensionExpansionLimited = value;
            if (Vehicle != null) Vehicle.ExpansionLimited = value;
            else ExpansionPending = true;
        }
    }
    public bool isGrounded => Grounded;
    public float rpm => Spin * 9.5492966f;
    public float rotationSpeed
    {
        get => Spin * 57.29578f;
        set => Spin = value * 0.017453292f;
    }
    public float sprungMass
    {
        get => SprungMassValue;
        set
        {
            SprungMassValue = value;
            if (Vehicle != null) Vehicle.ExplicitMasses = true;
            else ExplicitMassPending = true;
        }
    }

    public void ResetSprungMasses()
    {
        ExplicitMassPending = false;
        Vehicle?.ResetSprungMasses();
    }

    public void ConfigureVehicleSubsteps(float speedThreshold, int belowThresholdStepCount, int aboveThresholdStepCount)
    {
        m_SubstepThreshold = speedThreshold;
        m_BelowSubsteps = belowThresholdStepCount;
        m_AboveSubsteps = aboveThresholdStepCount;
        if (Vehicle != null)
        {
            Vehicle.SubstepThreshold = speedThreshold;
            Vehicle.BelowSubsteps = belowThresholdStepCount;
            Vehicle.AboveSubsteps = aboveThresholdStepCount;
        }
        else SubstepsPending = true;
    }

    public bool GetGroundHit(out WheelHit hit)
    {
        hit = default;
        if (!Grounded) return false;
        hit = Hit;
        return true;
    }

    public void GetWorldPose(out Vector3 position, out Quaternion rotation)
    {
        Quaternion bodyRotation = transform.rotation;
        Vector3 up = bodyRotation * Vector3.up;
        Vector3 start = transform.TransformPoint(m_Center);
        float distance = m_SuspensionDistance * MathF.Abs(transform.lossyScale.y);
        position = start - up * (distance - ShownCompression);
        rotation = bodyRotation * AxisAngle(Vector3.up, m_SteerAngle) * AxisAngle(Vector3.right, RolledAngle);
    }

    static Quaternion AxisAngle(Vector3 axis, float degrees)
    {
        float len = MathF.Sqrt(axis.x * axis.x + axis.y * axis.y + axis.z * axis.z);
        if (len < 1e-9f || !float.IsFinite(len)) return Quaternion.identity;
        float half = degrees * 0.0087266463f;
        float s = MathF.Sin(half) / len;
        return new Quaternion(axis.x * s, axis.y * s, axis.z * s, MathF.Cos(half));
    }

    internal override bool TryBuildShape(Vector3 scale, out IntPtr shape, out Vector3 offset, out Quaternion rotation)
    {
        shape = IntPtr.Zero;
        offset = Vector3.zero;
        rotation = Quaternion.identity;
        return false;
    }

    protected override void OnEnable()
    {
        base.OnEnable();
        if (PreviewScenes.Contains(gameObject)) return;
        PhysicsRuntime.AssignId(this);
        ApplyLayerOverride();
        WheelSimulation.Register(this);
    }

    protected override void OnDisable()
    {
        WheelSimulation.Unregister(this);
        base.OnDisable();
    }

    protected override void OnValidate()
    {
        base.OnValidate();
        if (m_BrakeTorque < 0f) m_BrakeTorque = 0f;
    }
}
