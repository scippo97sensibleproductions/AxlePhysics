using System;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>Unity's Rigidbody on Jolt. Setup and state here, forces and queries in Rigidbody.Forces.cs.</summary>
[ExecuteAlways, DisallowMultipleComponent]
public sealed partial class Rigidbody : MonoBehaviour
{
    [SerializeField] internal float m_Mass = 1f, m_LinearDamping, m_AngularDamping = 0.05f;
    [SerializeField] internal Vector3 m_CenterOfMass, m_InertiaTensor = Vector3.one;
    [SerializeField] internal Quaternion m_InertiaRotation = Quaternion.identity;
    [SerializeField] internal bool m_ImplicitCom = true, m_ImplicitTensor = true, m_UseGravity = true, m_IsKinematic;
    [SerializeField] internal RigidbodyInterpolation m_Interpolate;
    [SerializeField] internal RigidbodyConstraints m_Constraints;
    [SerializeField] internal CollisionDetectionMode m_CollisionDetection;
    [SerializeField] internal float m_MaxAngularVelocity = 50f, m_MaxLinearVelocity = float.PositiveInfinity;
    [SerializeField] internal float m_MaxDepenetrationVelocity = 10f, m_SleepThreshold = 0.005f;
    [SerializeField] internal int m_SolverIterations = 6, m_SolverVelocityIterations = 1;
    [SerializeField] internal LayerMask m_IncludeLayers, m_ExcludeLayers;

    // Not serialized; BodyHost.Flush reads it to decide whether the body gets colliders at all.
    [NonSerialized] internal bool m_DetectCollisions = true;

    [NonSerialized] BodyHost _host;
    [NonSerialized] Vector3 m_KeptLinearVelocity, m_KeptAngularVelocity;
    [NonSerialized] bool m_HasKeptLinearVelocity, m_HasKeptAngularVelocity;
    [NonSerialized] bool _hasMovePosition, _hasMoveRotation;
    [NonSerialized] Vector3 _movePosition;
    [NonSerialized] Quaternion _moveRotation;

    /// <summary>Created on first use, because a child collider can be enabled before its Rigidbody.</summary>
    internal BodyHost Host => _host ??= new BodyHost(this, transform);
    /// <summary>The Jolt body, after applying queued changes. Not valid while the object is inactive.</summary>
    internal BodyId Body { get { PhysicsRuntime.PrepareQuery(); return Host.Body; } }

    // Unity's constraint bits and Jolt's frozen axes carry the same axes, Jolt's shifted down by one bit.
    FrozenAxes EffectiveFrozen => (FrozenAxes)((int)m_Constraints >> 1);
    bool Interpolating => m_Interpolate != RigidbodyInterpolation.None;

    public Vector3 linearVelocity
    {
        get
        {
            PhysicsRuntime.PrepareQuery();
            BodyId body = Host.Body;
            if (body.IsValid && PhysicsRuntime.Exists)
                return PhysicsRuntime.World.Bodies.GetVelocity(body).ToUnity();
            return m_HasKeptLinearVelocity ? m_KeptLinearVelocity : Vector3.zero;
        }
        set
        {
            if (m_IsKinematic || Rejected(value.sqrMagnitude, "linearVelocity")) return;
            PhysicsRuntime.PrepareQuery();
            BodyId body = Host.Body;
            if (body.IsValid && PhysicsRuntime.Exists)
            {
                if (PhysicsRuntime.World.Bodies.GetVelocity(body).ToUnity() == value) return;
                PhysicsRuntime.World.Bodies.SetVelocity(body, value.ToCore());
            }
            else
            {
                if (m_HasKeptLinearVelocity && m_KeptLinearVelocity == value) return;
                m_KeptLinearVelocity = value;
                m_HasKeptLinearVelocity = true;
            }
        }
    }

    public Vector3 angularVelocity
    {
        get
        {
            PhysicsRuntime.PrepareQuery();
            BodyId body = Host.Body;
            if (body.IsValid && PhysicsRuntime.Exists)
                return PhysicsRuntime.World.Bodies.GetAngularVelocity(body).ToUnity();
            return m_HasKeptAngularVelocity ? m_KeptAngularVelocity : Vector3.zero;
        }
        set
        {
            if (m_IsKinematic || Rejected(value.sqrMagnitude, "angularVelocity")) return;
            PhysicsRuntime.PrepareQuery();
            BodyId body = Host.Body;
            if (body.IsValid && PhysicsRuntime.Exists)
            {
                if (PhysicsRuntime.World.Bodies.GetAngularVelocity(body).ToUnity() == value) return;
                PhysicsRuntime.World.Bodies.SetAngularVelocity(body, value.ToCore());
            }
            else
            {
                if (m_HasKeptAngularVelocity && m_KeptAngularVelocity == value) return;
                m_KeptAngularVelocity = value;
                m_HasKeptAngularVelocity = true;
            }
        }
    }

    public float linearDamping
    {
        get => m_LinearDamping;
        set
        {
            if (m_LinearDamping == value) return;
            m_LinearDamping = value;
            ApplyDamping();
        }
    }

    public float angularDamping
    {
        get => m_AngularDamping;
        set
        {
            if (m_AngularDamping == value) return;
            m_AngularDamping = value;
            ApplyDamping();
        }
    }

    public float mass
    {
        get => m_Mass;
        set
        {
            if (m_Mass == value) return;
            m_Mass = value;
            PhysicsRuntime.MarkDirty(Host);
        }
    }

    public bool useGravity
    {
        get => m_UseGravity;
        set
        {
            if (m_UseGravity == value) return;
            m_UseGravity = value;
            BodyId body = Body;
            if (body.IsValid && PhysicsRuntime.Exists)
            {
                PhysicsRuntime.World.Mass.SetGravityFactor(body, value ? 1f : 0f);
                if (value) PhysicsRuntime.World.Bodies.Wake(body); // a body asleep in mid-air must fall
            }
        }
    }

    public bool isKinematic
    {
        get => m_IsKinematic;
        set
        {
            if (m_IsKinematic == value) return;
            m_IsKinematic = value;
            if (!value && Host is { InertiaStale: true }) PhysicsRuntime.MarkDirty(Host);
            BodyId body = Body;
            if (body.IsValid && PhysicsRuntime.Exists)
            {
                var bodies = PhysicsRuntime.World.Bodies;
                bodies.SetKind(body, value ? BodyKind.Kinematic : BodyKind.Dynamic);
                if (value)
                {
                    bodies.SetVelocity(body, System.Numerics.Vector3.Zero);
                    bodies.SetAngularVelocity(body, System.Numerics.Vector3.Zero);
                }
                else
                {
                    bodies.Wake(body);
                }
            }
            if (value) ClearKeptVelocities();
            PhysicsRuntime.MarkDirty(Host);
        }
    }

    public bool freezeRotation
    {
        get => (m_Constraints & RigidbodyConstraints.FreezeRotation) == RigidbodyConstraints.FreezeRotation;
        set
        {
            RigidbodyConstraints updated = value
                ? m_Constraints | RigidbodyConstraints.FreezeRotation
                : m_Constraints & ~RigidbodyConstraints.FreezeRotation;
            if (updated == m_Constraints) return;
            m_Constraints = updated;
            ApplyFrozenToBody();
        }
    }

    public RigidbodyConstraints constraints
    {
        get => m_Constraints;
        set
        {
            if (m_Constraints == value) return;
            m_Constraints = value;
            ApplyFrozenToBody();
        }
    }

    public CollisionDetectionMode collisionDetectionMode
    {
        get => m_CollisionDetection;
        set
        {
            if (m_CollisionDetection == value) return;
            m_CollisionDetection = value;
            BodyId body = Body;
            if (body.IsValid && PhysicsRuntime.Exists)
                PhysicsRuntime.World.Bodies.SetFastMoving(body, value != CollisionDetectionMode.Discrete);
        }
    }

    public RigidbodyInterpolation interpolation
    {
        get => m_Interpolate;
        set
        {
            if (m_Interpolate == value) return;
            m_Interpolate = value;
            BodyId body = Body;
            if (!body.IsValid || !PhysicsRuntime.Exists) return;
            var world = PhysicsRuntime.World;
            if (Interpolating)
                world.Interpolation.Track(body, world.Bodies.GetPose(body), m_Interpolate == RigidbodyInterpolation.Extrapolate);
            else
                world.Interpolation.Untrack(body);
        }
    }

    public bool automaticCenterOfMass
    {
        get => m_ImplicitCom;
        set
        {
            if (m_ImplicitCom == value) return;
            m_ImplicitCom = value;
            PhysicsRuntime.MarkDirty(Host);
        }
    }

    public Vector3 centerOfMass
    {
        get
        {
            PhysicsRuntime.PrepareQuery();
            return m_ImplicitCom ? Host.Inertia.CenterOfMass.ToUnity() : m_CenterOfMass;
        }
        set
        {
            if (m_CenterOfMass == value && !m_ImplicitCom) return;
            m_CenterOfMass = value;
            m_ImplicitCom = false;
            PhysicsRuntime.MarkDirty(Host);
        }
    }

    public bool automaticInertiaTensor
    {
        get => m_ImplicitTensor;
        set
        {
            if (m_ImplicitTensor == value) return;
            m_ImplicitTensor = value;
            PhysicsRuntime.MarkDirty(Host);
        }
    }

    public Vector3 inertiaTensor
    {
        get
        {
            PhysicsRuntime.PrepareQuery();
            return m_ImplicitTensor ? Host.Inertia.Diagonal.ToUnity() : m_InertiaTensor;
        }
        set
        {
            if (m_InertiaTensor == value && !m_ImplicitTensor) return;
            m_InertiaTensor = value;
            m_ImplicitTensor = false;
            ApplyInertiaToBody();
        }
    }

    public Quaternion inertiaTensorRotation
    {
        get
        {
            PhysicsRuntime.PrepareQuery();
            return m_ImplicitTensor ? Host.Inertia.Rotation.ToUnity() : m_InertiaRotation;
        }
        set
        {
            if (m_InertiaRotation == value && !m_ImplicitTensor) return;
            m_InertiaRotation = value;
            m_ImplicitTensor = false;
            ApplyInertiaToBody();
        }
    }

    public bool detectCollisions
    {
        get => m_DetectCollisions;
        set
        {
            if (m_DetectCollisions == value) return;
            m_DetectCollisions = value;
            PhysicsRuntime.MarkDirty(Host);
        }
    }

    public LayerMask includeLayers { get => m_IncludeLayers; set { m_IncludeLayers = value; ApplyLayerOverrides(); } }
    public LayerMask excludeLayers { get => m_ExcludeLayers; set { m_ExcludeLayers = value; ApplyLayerOverrides(); } }

    void ApplyLayerOverrides()
    {
        if (_host == null) return;
        foreach (Collider collider in _host.Colliders) collider.ApplyLayerOverride();
    }

    public Vector3 position
    {
        get
        {
            PhysicsRuntime.PrepareQuery();
            BodyId body = Host.Body;
            if (body.IsValid && PhysicsRuntime.Exists)
                return PhysicsRuntime.World.Bodies.GetPose(body).Position.ToUnity();
            return transform.position;
        }
        set
        {
            if (Rejected(value.sqrMagnitude, "position")) return;
            PhysicsRuntime.PrepareQuery();
            BodyId body = Host.Body;
            if (body.IsValid && PhysicsRuntime.Exists)
            {
                Pose current = PhysicsRuntime.World.Bodies.GetPose(body);
                var pose = new Pose(value.ToCore(), current.Rotation);
                PhysicsRuntime.World.Bodies.SetPose(body, pose);
                PoseSync.Teleported(Host, pose);
            }
            else
            {
                transform.position = value;
            }
        }
    }

    public Quaternion rotation
    {
        get
        {
            PhysicsRuntime.PrepareQuery();
            BodyId body = Host.Body;
            if (body.IsValid && PhysicsRuntime.Exists)
                return PhysicsRuntime.World.Bodies.GetPose(body).Rotation.ToUnity();
            return transform.rotation;
        }
        set
        {
            if (Rejected(Quaternion.Dot(value, value), "rotation")) return;
            PhysicsRuntime.PrepareQuery();
            BodyId body = Host.Body;
            if (body.IsValid && PhysicsRuntime.Exists)
            {
                Pose current = PhysicsRuntime.World.Bodies.GetPose(body);
                var pose = new Pose(current.Position, value.ToCore());
                PhysicsRuntime.World.Bodies.SetPose(body, pose);
                PoseSync.Teleported(Host, pose);
            }
            else
            {
                transform.rotation = value;
            }
        }
    }

    /// <summary>NaN or infinity in one body spreads to everything it touches, so it never reaches Jolt.</summary>
    bool Rejected(float sum, string property)
    {
        if (float.IsFinite(sum)) return false;
        Debug.LogError($"Rigidbody.{property}: the value is not finite and was ignored.", this);
        return true;
    }

    public Vector3 worldCenterOfMass => position + rotation * centerOfMass;

    public float maxAngularVelocity
    {
        get => m_MaxAngularVelocity;
        set
        {
            if (m_MaxAngularVelocity == value) return;
            m_MaxAngularVelocity = value;
            BodyId body = Body;
            if (body.IsValid && PhysicsRuntime.Exists)
                PhysicsRuntime.World.Mass.SetMaxAngularVelocity(body, EffectiveMaxAngularVelocity(value));
        }
    }

    public float maxLinearVelocity
    {
        get => m_MaxLinearVelocity;
        set
        {
            if (m_MaxLinearVelocity == value) return;
            m_MaxLinearVelocity = value;
            BodyId body = Body;
            if (body.IsValid && PhysicsRuntime.Exists)
                PhysicsRuntime.World.Bodies.SetMaxLinearVelocity(body, EffectiveMaxLinearVelocity(value));
        }
    }

    public float maxDepenetrationVelocity
    {
        get => m_MaxDepenetrationVelocity;
        set
        {
            if (m_MaxDepenetrationVelocity == value) return;
            m_MaxDepenetrationVelocity = value;
            BodyId body = Body;
            if (body.IsValid && PhysicsRuntime.Exists) PhysicsRuntime.World.Depenetration.Set(body, value);
        }
    }

    // Jolt defaults to 10 velocity steps, already above Unity's 6, so 6 or fewer maps to Jolt's default.
    public int solverIterations
    {
        get => m_SolverIterations;
        set
        {
            int clamped = Math.Max(1, value);
            if (m_SolverIterations == clamped) return;
            m_SolverIterations = clamped;
            ApplySolverSettings();
        }
    }

    // Position steps grow from Jolt's default of 2; capped so extreme counts stop helping.
    public int solverVelocityIterations
    {
        get => m_SolverVelocityIterations;
        set
        {
            int clamped = Math.Max(1, value);
            if (m_SolverVelocityIterations == clamped) return;
            m_SolverVelocityIterations = clamped;
            ApplySolverSettings();
        }
    }

    // Only 0 (never sleep) is honored: any positive value keeps Jolt's single world-wide threshold.
    public float sleepThreshold
    {
        get => m_SleepThreshold;
        set
        {
            if (m_SleepThreshold == value) return;
            m_SleepThreshold = value;
            ApplySleepThreshold();
        }
    }

    public void ResetCenterOfMass()
    {
        if (m_ImplicitCom) return;
        m_ImplicitCom = true;
        PhysicsRuntime.MarkDirty(Host);
    }

    public void ResetInertiaTensor()
    {
        if (m_ImplicitTensor) return;
        m_ImplicitTensor = true;
        PhysicsRuntime.MarkDirty(Host);
    }

    public void MovePosition(Vector3 position)
    {
        _movePosition = position;
        _hasMovePosition = true;
        PhysicsRuntime.QueueMove(this);
    }

    public void MoveRotation(Quaternion rot)
    {
        _moveRotation = rot;
        _hasMoveRotation = true;
        PhysicsRuntime.QueueMove(this);
    }

    public void Move(Vector3 position, Quaternion rotation)
    {
        _movePosition = position;
        _hasMovePosition = true;
        _moveRotation = rotation;
        _hasMoveRotation = true;
        PhysicsRuntime.QueueMove(this);
    }

    public void Sleep()
    {
        BodyId body = Body;
        if (body.IsValid && PhysicsRuntime.Exists)
            PhysicsRuntime.World.Bodies.Sleep(body);
    }

    public bool IsSleeping()
    {
        BodyId body = Body;
        return body.IsValid && PhysicsRuntime.Exists && !PhysicsRuntime.World.Bodies.IsAwake(body);
    }

    public void WakeUp()
    {
        BodyId body = Body;
        if (body.IsValid && PhysicsRuntime.Exists)
            PhysicsRuntime.World.Bodies.Wake(body);
    }

    public void PublishTransform()
    {
        PhysicsRuntime.PrepareQuery();
        BodyId body = Host.Body;
        if (!body.IsValid || !PhysicsRuntime.Exists) return;
        Pose pose = PhysicsRuntime.World.Bodies.GetPose(body);
        transform.SetPositionAndRotation(pose.Position.ToUnity(), pose.Rotation.ToUnity());
    }

    /// <summary>Called by BodyHost right after it created or reshaped the Jolt body: applies mass, damping, constraints and kept velocities.</summary>
    internal void ApplyTo(BodyId body, bool created)
    {
        if (!body.IsValid || !PhysicsRuntime.Exists) return;
        var world = PhysicsRuntime.World;
        System.Numerics.Vector3 diagonal;
        System.Numerics.Quaternion inertiaRotation;
        if (m_ImplicitTensor)
        {
            diagonal = Host.Inertia.Diagonal;
            inertiaRotation = Host.Inertia.Rotation;
        }
        else
        {
            diagonal = m_InertiaTensor.ToCore();
            inertiaRotation = m_InertiaRotation.ToCore();
        }
        world.Mass.Apply(body, new BodySettings
        {
            Mass = m_Mass >= 1e-7f && float.IsFinite(m_Mass) ? m_Mass : 1e-7f,
            InertiaDiagonal = SanitizeInertia(diagonal),
            InertiaRotation = SanitizeRotation(inertiaRotation),
            LinearDamping = NonNegativeFinite(m_LinearDamping),
            AngularDamping = NonNegativeFinite(m_AngularDamping),
            GravityFactor = m_UseGravity ? 1f : 0f,
            MaxLinearVelocity = EffectiveMaxLinearVelocity(m_MaxLinearVelocity),
            MaxAngularVelocity = EffectiveMaxAngularVelocity(m_MaxAngularVelocity),
            Frozen = EffectiveFrozen,
            AllowSleep = m_SleepThreshold > 0f,
            VelocitySteps = VelocityStepsFor(m_SolverIterations),
            PositionSteps = PositionStepsFor(m_SolverVelocityIterations),
        });
        world.Depenetration.Set(body, m_MaxDepenetrationVelocity);
        world.Bodies.SetFastMoving(body, m_CollisionDetection != CollisionDetectionMode.Discrete);
        if (!created) return;
        if (!m_IsKinematic && m_HasKeptLinearVelocity)
            world.Bodies.SetVelocity(body, m_KeptLinearVelocity.ToCore());
        if (!m_IsKinematic && m_HasKeptAngularVelocity)
            world.Bodies.SetAngularVelocity(body, m_KeptAngularVelocity.ToCore());
        ClearKeptVelocities();
        if (Interpolating)
            world.Interpolation.Track(body, world.Bodies.GetPose(body), m_Interpolate == RigidbodyInterpolation.Extrapolate);
    }

    /// <summary>Called by PhysicsRuntime right before a step, for bodies that queued a MovePosition or MoveRotation.</summary>
    internal void ApplyMove(float seconds)
    {
        if (!_hasMovePosition && !_hasMoveRotation) return;
        bool hasPosition = _hasMovePosition;
        bool hasRotation = _hasMoveRotation;
        Vector3 targetPosition = _movePosition;
        Quaternion targetRotation = _moveRotation;
        _hasMovePosition = false;
        _hasMoveRotation = false;

        BodyId body = Host.Body;
        if (!body.IsValid || !PhysicsRuntime.Exists) return;
        var world = PhysicsRuntime.World;
        Pose current = world.Bodies.GetPose(body);
        var target = new Pose(
            hasPosition ? targetPosition.ToCore() : current.Position,
            hasRotation ? targetRotation.ToCore() : current.Rotation);
        if (m_IsKinematic)
            world.Bodies.MoveKinematic(body, target, seconds);
        else
            world.Bodies.SetPose(body, target);
    }

    /// <summary>Called by BodyHost right before it destroys the Jolt body.</summary>
    internal void Detached(BodyId body)
    {
        if (body.IsValid && PhysicsRuntime.Exists)
            PhysicsRuntime.World.Interpolation.Untrack(body);
        ClearKeptVelocities();
        _hasMovePosition = false;
        _hasMoveRotation = false;
    }

    void OnEnable()
    {
        if (PreviewScenes.Contains(gameObject)) return;
        PhysicsRuntime.Register(this);
    }

    void OnDisable() => PhysicsRuntime.Unregister(this);

    void OnTransformParentChanged() => PoseSync.ParentChanged(Host);

    void OnValidate()
    {
        if (_host == null) return;
        PhysicsRuntime.MarkDirty(Host);
    }

    void ApplyDamping()
    {
        BodyId body = Body;
        if (body.IsValid && PhysicsRuntime.Exists)
            PhysicsRuntime.World.Mass.SetDamping(body, NonNegativeFinite(m_LinearDamping), NonNegativeFinite(m_AngularDamping));
    }

    void ApplyFrozenToBody()
    {
        BodyId body = Body;
        if (body.IsValid && PhysicsRuntime.Exists)
            PhysicsRuntime.World.Mass.SetFrozenAxes(body, EffectiveFrozen);
    }

    static int VelocityStepsFor(int iterations) => iterations <= 6 ? 0 : (int)Math.Round(10.0 * iterations / 6.0);

    static int PositionStepsFor(int velocityIterations) => velocityIterations <= 1 ? 0 : Math.Min(2 + velocityIterations, 20);

    void ApplySolverSettings()
    {
        BodyId body = Body;
        if (body.IsValid && PhysicsRuntime.Exists) ApplySolverSettings(body);
    }

    void ApplySolverSettings(BodyId body)
    {
        if (!PhysicsRuntime.Exists) return;
        PhysicsRuntime.World.Mass.SetSolverSteps(body, VelocityStepsFor(m_SolverIterations), PositionStepsFor(m_SolverVelocityIterations));
    }

    void ApplySleepThreshold()
    {
        BodyId body = Body;
        if (body.IsValid && PhysicsRuntime.Exists) ApplySleepThreshold(body);
    }

    void ApplySleepThreshold(BodyId body)
    {
        if (!PhysicsRuntime.Exists) return;
        PhysicsRuntime.World.Mass.SetAllowSleep(body, m_SleepThreshold > 0f);
    }

    void ApplyInertiaToBody()
    {
        BodyId body = Body;
        if (body.IsValid && PhysicsRuntime.Exists)
            PhysicsRuntime.World.Mass.SetInertia(body, SanitizeInertia(m_InertiaTensor.ToCore()), SanitizeRotation(m_InertiaRotation.ToCore()));
    }

    void ClearKeptVelocities()
    {
        m_HasKeptLinearVelocity = false;
        m_HasKeptAngularVelocity = false;
        m_KeptLinearVelocity = Vector3.zero;
        m_KeptAngularVelocity = Vector3.zero;
    }

    static float NonNegativeFinite(float value) => float.IsFinite(value) && value > 0f ? value : 0f;

    static float EffectiveMaxAngularVelocity(float value) => float.IsFinite(value) && value >= 0f ? value : 50f;

    static float EffectiveMaxLinearVelocity(float value) => float.IsFinite(value) ? value : 500f;

    // A zero component is valid here: it means infinite resistance to turning about that axis.
    static System.Numerics.Vector3 SanitizeInertia(System.Numerics.Vector3 diagonal) => new(
        NonNegativeFinite(diagonal.X), NonNegativeFinite(diagonal.Y), NonNegativeFinite(diagonal.Z));

    static System.Numerics.Quaternion SanitizeRotation(System.Numerics.Quaternion rotation)
    {
        float lengthSq = rotation.X * rotation.X + rotation.Y * rotation.Y + rotation.Z * rotation.Z + rotation.W * rotation.W;
        return float.IsFinite(lengthSq) && lengthSq > 0f ? rotation : System.Numerics.Quaternion.Identity;
    }
}
