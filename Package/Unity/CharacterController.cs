using System;
using System.Collections.Generic;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>Unity's CharacterController on our CharacterMover. Moves the Transform directly, sliding along contacts.</summary>
[ExecuteAlways]
public sealed class CharacterController : Collider, ICharacterFilter
{
    [SerializeField] internal float m_Height = 2f;
    [SerializeField] internal float m_Radius = 0.5f;
    [SerializeField] internal float m_SlopeLimit = 45f;
    [SerializeField] internal float m_StepOffset = 0.3f;
    [SerializeField] internal float m_SkinWidth = 0.08f;
    [SerializeField] internal float m_MinMoveDistance = 0.001f;
    [SerializeField] internal Vector3 m_Center;

    [NonSerialized] internal bool m_DetectCollisions = true;
    [NonSerialized] internal bool m_EnableOverlapRecovery = true;

    [NonSerialized] CharacterMover _mover;
    [NonSerialized] readonly CharacterHit[] _hitBuffer = new CharacterHit[32];
    /// <summary>Its own, because a handler may move another controller that sends messages too.</summary>
    [NonSerialized] readonly List<MonoBehaviour> _receivers = new();
    [NonSerialized] bool _sending;
    [NonSerialized] bool _isGrounded;
    [NonSerialized] CollisionFlags _collisionFlags;
    [NonSerialized] Vector3 _velocity;
    [NonSerialized] float _fallSpeed;

    static readonly List<CharacterController> s_controllers = new();

    public float height
    {
        get => m_Height;
        set { if (m_Height == value) return; m_Height = value; ShapeChanged(); }
    }

    public float radius
    {
        get => m_Radius;
        set { if (m_Radius == value) return; m_Radius = value; ShapeChanged(); }
    }

    public Vector3 center
    {
        get => m_Center;
        set { if (m_Center == value) return; m_Center = value; ShapeChanged(); }
    }

    public float slopeLimit { get => m_SlopeLimit; set => m_SlopeLimit = value; }
    public float stepOffset { get => m_StepOffset; set => m_StepOffset = value; }
    public float skinWidth { get => m_SkinWidth; set => m_SkinWidth = value; }
    public float minMoveDistance { get => m_MinMoveDistance; set => m_MinMoveDistance = value; }

    public bool detectCollisions
    {
        get => m_DetectCollisions;
        set
        {
            if (m_DetectCollisions == value) return;
            m_DetectCollisions = value;
            ShapeChanged();
        }
    }

    public bool enableOverlapRecovery
    {
        get => m_EnableOverlapRecovery;
        set => m_EnableOverlapRecovery = value;
    }

    public bool isGrounded => _isGrounded;
    public CollisionFlags collisionFlags => _collisionFlags;
    public Vector3 velocity => _velocity;

    internal override bool TryBuildShape(Vector3 scale, out IntPtr shape, out Vector3 offset, out Quaternion rotation)
    {
        shape = IntPtr.Zero;
        offset = Vector3.zero;
        rotation = Quaternion.identity;
        if (!m_DetectCollisions) return false;
        if (!IsFinite(scale.x) || !IsFinite(scale.y) || !IsFinite(scale.z) ||
            !IsFinite(m_Center.x) || !IsFinite(m_Center.y) || !IsFinite(m_Center.z) ||
            !IsFinite(m_Radius) || !IsFinite(m_Height))
            return false;
        float radius = m_Radius * Math.Max(Math.Abs(scale.x), Math.Abs(scale.z));
        float height = m_Height * Math.Abs(scale.y);
        if (!IsFinite(radius) || !IsFinite(height)) return false;
        offset = new Vector3(m_Center.x * scale.x, m_Center.y * scale.y, m_Center.z * scale.z);
        shape = PrimitiveShapes.Capsule(height, radius, 1);
        return true;
    }

    static bool IsFinite(float value) => float.IsFinite(value);

    /// <summary>Disposes every mover; called when the physics world shuts down.</summary>
    internal static void ReleaseMovers()
    {
        for (int i = 0; i < s_controllers.Count; i++)
        {
            CharacterController controller = s_controllers[i];
            if (controller == null) continue;
            controller._mover?.Dispose();
            controller._mover = null;
        }
        s_controllers.Clear();
    }

    void ReleaseMover()
    {
        s_controllers.Remove(this);
        _mover?.Dispose();
        _mover = null;
    }

    protected override void OnDestroy()
    {
        ReleaseMover();
        base.OnDestroy();
    }

    CharacterMover Mover
    {
        get
        {
            if (_mover == null)
            {
                _mover = new CharacterMover(PhysicsRuntime.World.Context);
                s_controllers.Add(this);
            }
            return _mover;
        }
    }

    bool ICharacterFilter.Hits(ColliderId other)
    {
        if (other.Value == Id.Value) return false;
        if (Id.Value == 0) return false;
        PhysicsWorld world = PhysicsRuntime.World;
        Collider otherCollider = PhysicsRuntime.Find(other);
        if (otherCollider == null) return false;
        int ownLayer = gameObject.layer;
        int otherLayer = world.Colliders.LayerOf(other);
        if (!world.Ignored.Overrides.Collides(world.Context.Layers, Id, ownLayer, other, otherLayer))
            return false;
        if (world.Ignored.IsIgnored(Id, other)) return false;
        return true;
    }

    /// <summary>Moves the controller by <paramref name="motion"/> in world space, sliding along contacts.</summary>
    public CollisionFlags Move(Vector3 motion)
    {
        if (!enabled || !gameObject.activeInHierarchy)
        {
            _collisionFlags = CollisionFlags.None;
            _velocity = Vector3.zero;
            return _collisionFlags;
        }

        PhysicsRuntime.PrepareQuery();
        PhysicsRuntime.AssignId(this);

        CharacterMover mover = Mover;

        Vector3 scale = transform.lossyScale;
        float scaledRadius = m_Radius * Math.Max(Math.Abs(scale.x), Math.Abs(scale.z));
        float scaledHeight = m_Height * Math.Abs(scale.y);
        Vector3 scaledCenter = new Vector3(m_Center.x * scale.x, m_Center.y * scale.y, m_Center.z * scale.z);

        var shape = new CharacterShape
        {
            Radius = scaledRadius,
            Height = scaledHeight,
            Skin = m_SkinWidth,
            StepOffset = m_StepOffset,
            SlopeLimitDegrees = m_SlopeLimit,
            MinMoveDistance = m_MinMoveDistance,
            RecoverOverlap = m_EnableOverlapRecovery,
        };

        Vector3 before = transform.position;
        Vector3 start = before + transform.rotation * scaledCenter;

        System.Numerics.Vector3 center = start.ToCore();
        System.Numerics.Vector3 numericsMotion = motion.ToCore();
        CharacterSides sides = mover.Move(ref center, numericsMotion, in shape, this);

        Vector3 newStart = center.ToUnity();
        transform.position += newStart - start;

        float dt = Time.deltaTime;
        Vector3 velocity = dt > 0f ? (transform.position - before) / dt : Vector3.zero;
        CollisionFlags flags = (CollisionFlags)(int)(CharacterSideFlags)sides;
        bool grounded = (sides & CharacterSides.Below) != 0;

        _velocity = velocity;
        _collisionFlags = flags;
        _isGrounded = grounded;

        bool sendMessages = !_sending;
        if (sendMessages && mover.Hits.Length > 0)
        {
            int count = Math.Min(mover.Hits.Length, _hitBuffer.Length);
            for (int i = 0; i < count; i++)
                _hitBuffer[i] = mover.Hits[i];

            bool anyListener = ControllerHitHandlers.AnyListener(gameObject, _receivers);
            if (anyListener)
            {
                _sending = true;
                try
                {
                    for (int i = 0; i < count; i++)
                    {
                        CharacterHit hit = _hitBuffer[i];
                        Collider other = PhysicsRuntime.Find(hit.Collider);
                        if (other == null) continue;
                        var messageHit = new ControllerColliderHit
                        {
                            controller = this,
                            collider = other,
                            rigidbody = other.attachedRigidbody,
                            gameObject = other.gameObject,
                            transform = other.transform,
                            point = hit.Point.ToUnity(),
                            normal = hit.Normal.ToUnity(),
                            moveDirection = hit.MoveDirection.ToUnity(),
                            moveLength = hit.MoveLength,
                        };
                        ControllerHitHandlers.Send(gameObject, messageHit, _receivers);
                    }
                }
                finally { _sending = false; }
            }
            // A handler may have called Move again; this call still reports its own result.
            _velocity = velocity;
            _collisionFlags = flags;
            _isGrounded = grounded;
        }

        return flags;
    }

    /// <summary>Moves the controller with the given speed (Y ignored) plus gravity.</summary>
    public bool SimpleMove(Vector3 speed)
    {
        if (!enabled || !gameObject.activeInHierarchy) return _isGrounded;

        float dt = Time.deltaTime;
        _fallSpeed += Physics.gravity.y * dt;
        Vector3 motion = new Vector3(speed.x, _fallSpeed, speed.z) * dt;
        Move(motion);
        if (_isGrounded) _fallSpeed = 0f;
        return _isGrounded;
    }
}
