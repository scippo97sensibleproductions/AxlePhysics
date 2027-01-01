using System;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>
/// A constraint between this object's Rigidbody and <see cref="connectedBody"/> (or the world when that is null).
/// Targets and limits describe the connected body's frame seen from this object's frame.
/// <see cref="currentForce"/> and <see cref="currentTorque"/> give the magnitude along the joint's own
/// frame axes (X = axis, Y, Z in frame order); the engine reports only the magnitude, so signs are lost.
/// </summary>
[ExecuteAlways]
public abstract class Joint : MonoBehaviour
{
    [SerializeField] internal Rigidbody m_ConnectedBody;
    [SerializeField] internal Vector3 m_Anchor;
    [SerializeField] internal Vector3 m_Axis = Vector3.right;
    [SerializeField] internal bool m_AutoConfigureConnectedAnchor = true;
    [SerializeField] internal Vector3 m_ConnectedAnchor;
    [SerializeField] internal bool m_AutoConfigureConnectedOrientation = true;
    [SerializeField] internal Quaternion m_ConnectedOrientation = Quaternion.identity;
    [SerializeField] internal float m_BreakForce = float.PositiveInfinity, m_BreakTorque = float.PositiveInfinity;
    [SerializeField] internal bool m_EnableCollision, m_EnablePreprocessing = true;
    [SerializeField] internal float m_MassScale = 1f, m_ConnectedMassScale = 1f;

    [NonSerialized] internal JointId Id = JointId.None;
    [NonSerialized] internal bool Registered;
    [NonSerialized] internal bool InDirtyList;
    [NonSerialized] internal bool FrameDirty = true;
    [NonSerialized] internal bool TargetDirty;
    [NonSerialized] internal bool SettingsDirty;
    /// <summary>The constraint led to a connected body. When that is destroyed the joint ends; it does not grab the world instead.</summary>
    [NonSerialized] internal bool HadConnectedBody;
    [NonSerialized] internal bool FramesReady;
    [NonSerialized] internal bool KeepAnchor;
    [NonSerialized] internal Pose FrameA, FrameB;
    [NonSerialized] internal Rigidbody _body;

    /// <summary>The Rigidbody this joint belongs to; added on enable when missing, as Unity does.</summary>
    internal Rigidbody OwnBody
    {
        get
        {
            if (_body == null) _body = GetComponent<Rigidbody>();
            return _body;
        }
    }

    /// <summary>This joint's own Rigidbody without adding one (used when the body is being destroyed).</summary>
    internal Rigidbody PeekOwnBody => _body != null ? _body : GetComponent<Rigidbody>();

    public Rigidbody connectedBody
    {
        get => m_ConnectedBody;
        set
        {
            if (m_ConnectedBody == value) return;
            m_ConnectedBody = value;
            HadConnectedBody = false;
            Touch(FrameChanged);
        }
    }

    public Vector3 anchor
    {
        get => m_Anchor;
        set
        {
            if (m_Anchor == value) return;
            m_Anchor = value;
            Touch(FrameChanged);
        }
    }

    public Vector3 axis
    {
        get => m_Axis;
        set
        {
            if (m_Axis == value) return;
            m_Axis = value;
            Touch(FrameChanged);
        }
    }

    public bool autoConfigureConnectedAnchor
    {
        get => m_AutoConfigureConnectedAnchor;
        set
        {
            if (m_AutoConfigureConnectedAnchor == value) return;
            m_AutoConfigureConnectedAnchor = value;
            Touch(FrameChanged);
        }
    }

    public Vector3 connectedAnchor
    {
        get => m_ConnectedAnchor;
        set
        {
            if (m_ConnectedAnchor == value) return;
            m_ConnectedAnchor = value;
            Touch(FrameChanged);
        }
    }

    /// <summary>Takes <see cref="connectedOrientation"/> from the bodies' relative rotation whenever the joint is made or enabled.</summary>
    public bool autoConfigureConnectedOrientation
    {
        get => m_AutoConfigureConnectedOrientation;
        set
        {
            if (m_AutoConfigureConnectedOrientation == value) return;
            m_AutoConfigureConnectedOrientation = value;
            Touch(FrameChanged);
        }
    }

    /// <summary>The joint frame's rotation in the connected body's space, or in the world without one.</summary>
    public Quaternion connectedOrientation
    {
        get => m_ConnectedOrientation;
        set
        {
            // While it is configured automatically, assigning has no effect.
            if (m_AutoConfigureConnectedOrientation || m_ConnectedOrientation == value) return;
            m_ConnectedOrientation = value;
            Touch(FrameChanged);
        }
    }

    public float breakForce
    {
        get => m_BreakForce;
        set
        {
            if (m_BreakForce == value) return;
            m_BreakForce = value;
            Touch(OtherChanged);
        }
    }

    public float breakTorque
    {
        get => m_BreakTorque;
        set
        {
            if (m_BreakTorque == value) return;
            m_BreakTorque = value;
            Touch(OtherChanged);
        }
    }

    public bool enableCollision
    {
        get => m_EnableCollision;
        set
        {
            if (m_EnableCollision == value) return;
            m_EnableCollision = value;
            Touch(OtherChanged);
        }
    }

    public bool enablePreprocessing
    {
        get => m_EnablePreprocessing;
        set => m_EnablePreprocessing = value;
    }

    public float massScale
    {
        get => m_MassScale;
        set => m_MassScale = value;
    }

    public float connectedMassScale
    {
        get => m_ConnectedMassScale;
        set => m_ConnectedMassScale = value;
    }

    /// <summary>Magnitude of the constraint force along the frame axes; see the class summary.</summary>
    public Vector3 currentForce
    {
        get
        {
            if (!Id.IsValid || !PhysicsRuntime.Exists) return Vector3.zero;
            var (force, _) = PhysicsRuntime.World.Joints.LoadOf(Id, PhysicsRuntime.StepSeconds);
            return FrameForce(force);
        }
    }

    /// <summary>Magnitude of the constraint torque along the frame axes; see the class summary.</summary>
    public Vector3 currentTorque
    {
        get
        {
            if (!Id.IsValid || !PhysicsRuntime.Exists) return Vector3.zero;
            var (_, torque) = PhysicsRuntime.World.Joints.LoadOf(Id, PhysicsRuntime.StepSeconds);
            return FrameTorque(torque);
        }
    }

    internal Vector3 FrameForce(float magnitude) => new(magnitude, 0f, 0f);
    internal Vector3 FrameTorque(float magnitude) => new(magnitude, 0f, 0f);

    internal const int OtherChanged = 0;
    internal const int FrameChanged = 1;
    internal const int TargetChanged = 2;

    internal void Touch(int what)
    {
        if (what == FrameChanged)
        {
            FrameDirty = true;
            KeepAnchor = false;
            TargetDirty = false;
        }
        else if (what == TargetChanged)
        {
            TargetDirty = true;
        }
        else SettingsDirty = true;
        if (EnabledNow) PhysicsRuntime.MarkJointDirty(this);
    }

    /// <summary>True while this component is enabled on an active object.</summary>
    internal bool EnabledNow => isActiveAndEnabled && this != null;

    protected virtual void OnEnable()
    {
        if (PreviewScenes.Contains(gameObject)) return;
        if (OwnBody == null)
        {
            var added = gameObject.AddComponent<Rigidbody>();
            _body = added;
        }
        _body = OwnBody;
        // The orientation is measured anew on every enable; an anchor once found stays.
        KeepAnchor = FramesReady && !FrameDirty;
        FrameDirty = true;
        if (_body != null) PhysicsRuntime.MarkJoint(this);
        PhysicsRuntime.MarkJointDirty(this);
    }

    protected virtual void OnDisable()
    {
        PhysicsRuntime.DestroyJointNow(this);
    }

    protected virtual void OnDestroy()
    {
        PhysicsRuntime.UnmarkJoint(this);
        PhysicsRuntime.DestroyJointNow(this);
    }

    /// <summary>Asks the runtime to rebuild frames and the constraint when an endpoint body changed.</summary>
    internal void BodyRebuilt()
    {
        if (!EnabledNow) return;
        FrameDirty = true;
        KeepAnchor = false;
        TargetDirty = false;
        PhysicsRuntime.MarkJointDirty(this);
    }

    /// <summary>A target-only change: no recreation, no allocation.</summary>
    internal void MarkTarget()
    {
        TargetDirty = true;
        if (EnabledNow) PhysicsRuntime.MarkJointDirty(this);
    }

    /// <summary>Builds the engine description from the serialized values and the (possibly cached) frames.</summary>
    internal abstract JointDesc BuildDesc(BodyId bodyA, BodyId bodyB);
    /// <summary>Current drive target in constraint space (B relative to A).</summary>
    internal abstract (System.Numerics.Vector3 Position, System.Numerics.Quaternion Rotation, System.Numerics.Vector3 Velocity, System.Numerics.Vector3 Angular) DriveTarget();

    /// <summary>The connected body's frame for the given own frame and poses. Position is connectedAnchor in the
    /// connected body's space, or the world anchor converted (and written back) when auto-configuring; rotation is
    /// the own frame's world rotation at creation converted into the connected body's space.</summary>
    internal Pose ComputeFrameB(Pose frameA, Pose poseA, Pose? poseB)
    {
        bool findAnchor = m_AutoConfigureConnectedAnchor && !KeepAnchor;
        KeepAnchor = false;
        if (poseB == null)
        {
            if (findAnchor) m_ConnectedAnchor = AnchorWorld(poseA.Position.ToUnity(), poseA.Rotation.ToUnity());
            return new Pose(m_ConnectedAnchor.ToCore(), ConnectedRotation(poseA.Rotation.ToUnity() * frameA.Rotation.ToUnity()));
        }
        Pose connectedPose = poseB.Value;
        Quaternion connectedRotation = connectedPose.Rotation.ToUnity();
        Quaternion inverseConnected = connectedRotation.Inverted();
        System.Numerics.Vector3 localPosition;
        if (findAnchor)
        {
            Vector3 worldAnchor = AnchorWorld(poseA.Position.ToUnity(), poseA.Rotation.ToUnity());
            Vector3 local = inverseConnected * (worldAnchor - connectedPose.Position.ToUnity());
            Vector3 scale = m_ConnectedBody.transform.lossyScale;
            local = new Vector3(local.x / (scale.x == 0f ? 1f : scale.x), local.y / (scale.y == 0f ? 1f : scale.y), local.z / (scale.z == 0f ? 1f : scale.z));
            m_ConnectedAnchor = local;
            localPosition = local.ToCore();
        }
        else
        {
            Vector3 scale = m_ConnectedBody.transform.lossyScale;
            localPosition = new Vector3(m_ConnectedAnchor.x * scale.x, m_ConnectedAnchor.y * scale.y, m_ConnectedAnchor.z * scale.z).ToCore();
        }
        Quaternion worldFrameRotation = poseA.Rotation.ToUnity() * frameA.Rotation.ToUnity();
        return new Pose(localPosition, ConnectedRotation(inverseConnected * worldFrameRotation));
    }

    System.Numerics.Quaternion ConnectedRotation(Quaternion measured)
    {
        if (m_AutoConfigureConnectedOrientation) m_ConnectedOrientation = measured;
        return m_ConnectedOrientation.normalized.ToCore();
    }

    /// <summary>The secondary axis in the joint's own space; FixedJoint answers Y.</summary>
    internal virtual Vector3 SecondaryAxis => Vector3.up;

    /// <summary>Frame rotation from axis and secondary axis, in the joint's own space.</summary>
    internal Quaternion OwnFrameRotation()
    {
        Vector3 xAxis = NormalizeOr(m_Axis, Vector3.right);
        Vector3 secondary = SecondaryAxis;
        Vector3 zAxis = Vector3.Cross(xAxis, secondary);
        if (zAxis.sqrMagnitude < 1e-10f || !float.IsFinite(zAxis.x + zAxis.y + zAxis.z))
        {
            zAxis = Perpendicular(xAxis);
        }
        else
        {
            zAxis.Normalize();
        }
        Vector3 yAxis = Vector3.Cross(zAxis, xAxis);
        yAxis.Normalize();
        Vector3 z2 = Vector3.Cross(xAxis, yAxis);
        return RotationFromAxes(xAxis, yAxis, z2);
    }

    internal static Vector3 NormalizeOr(Vector3 value, Vector3 fallback)
    {
        float lenSq = value.sqrMagnitude;
        if (lenSq < 1e-12f || !float.IsFinite(lenSq)) return fallback;
        float inv = 1f / MathF.Sqrt(lenSq);
        return new Vector3(value.x * inv, value.y * inv, value.z * inv);
    }

    static Vector3 Perpendicular(Vector3 xAxis)
    {
        Vector3 candidate = MathF.Abs(xAxis.x) < 0.9f ? Vector3.right : Vector3.up;
        Vector3 z = Vector3.Cross(xAxis, candidate);
        return z.normalized;
    }

    static Quaternion RotationFromAxes(Vector3 xAxis, Vector3 yAxis, Vector3 zAxis)
    {
        float m00 = xAxis.x, m10 = xAxis.y, m20 = xAxis.z;
        float m01 = yAxis.x, m11 = yAxis.y, m21 = yAxis.z;
        float m02 = zAxis.x, m12 = zAxis.y, m22 = zAxis.z;
        float trace = m00 + m11 + m22;
        if (trace > 0f)
        {
            float s = MathF.Sqrt(trace + 1f) * 2f;
            return new Quaternion((m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25f * s);
        }
        if (m00 > m11 && m00 > m22)
        {
            float s = MathF.Sqrt(1f + m00 - m11 - m22) * 2f;
            return new Quaternion(0.25f * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s);
        }
        if (m11 > m22)
        {
            float s = MathF.Sqrt(1f + m11 - m00 - m22) * 2f;
            return new Quaternion((m01 + m10) / s, 0.25f * s, (m12 + m21) / s, (m02 - m20) / s);
        }
        float sz = MathF.Sqrt(1f + m22 - m00 - m11) * 2f;
        return new Quaternion((m02 + m20) / sz, (m12 + m21) / sz, 0.25f * sz, (m10 - m01) / sz);
    }

    /// <summary>World point of the anchor: this object's position plus its rotation times anchor scaled by lossy scale.</summary>
    internal Vector3 AnchorWorld(Vector3 worldPosition, Quaternion worldRotation)
    {
        Vector3 scale = transform.lossyScale;
        Vector3 scaled = new(m_Anchor.x * scale.x, m_Anchor.y * scale.y, m_Anchor.z * scale.z);
        return worldPosition + worldRotation * scaled;
    }

    /// <summary>Anchor in body-local space: the anchor scaled by lossy scale (the frame is relative to the body origin).</summary>
    internal System.Numerics.Vector3 AnchorLocal() => new Vector3(m_Anchor.x * transform.lossyScale.x, m_Anchor.y * transform.lossyScale.y, m_Anchor.z * transform.lossyScale.z).ToCore();
}
