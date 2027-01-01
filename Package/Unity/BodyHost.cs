using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>One Jolt body and the colliders in it: a Rigidbody's, or a single collider without one (then the body is static).</summary>
internal sealed class BodyHost
{
    public BodyHost(Rigidbody rigidbody, Transform transform) { Rigidbody = rigidbody; Transform = transform; Active = rigidbody is null; }
    /// <summary>Null for a static collider.</summary>
    public readonly Rigidbody Rigidbody;
    public readonly Transform Transform;
    public readonly List<Collider> Colliders = new();
    public BodyId Body = BodyId.None;
    /// <summary>False while the Rigidbody is inactive; then the host has no Jolt body.</summary>
    public bool Active;
    /// <summary>Centre of mass and inertia for the Rigidbody's mass, from its solid colliders. Set by Flush for bodies with a Rigidbody.</summary>
    public BodyInertia Inertia;
    /// <summary>Set by PhysicsRuntime while the host waits in the flush queue.</summary>
    public bool Queued;
    /// <summary>Queued only because child colliders moved: masses, materials and settings are unchanged.</summary>
    public bool OnlyMoved;
    /// <summary>Colliders moved since Inertia was computed; a full flush is due before the body turns dynamic.</summary>
    public bool InertiaStale;
    /// <summary>Slot in PoseSync; -1 while not tracked.</summary>
    public int PoseSlot = -1;

    /// <summary>Number of Rigidbodies above this one in the hierarchy, set by PoseSync. Parents are written before children.</summary>
    public int Depth;

    readonly List<CompoundPart> _parts = new();
    readonly List<CompoundPart> _solidParts = new();
    readonly List<ColliderId> _countedIds = new();
    ColliderId[] _ids;
    EntityId _bodyEntity;
    bool _bodyEntityReady;
    bool _hasColliders;
    BodyKind _bodyKind;
    static IntPtr s_placeholder;

    public void Add(Collider collider)
    {
        collider.IndexInHost = Colliders.Count;
        collider.Host = this;
        Colliders.Add(collider);
        PhysicsRuntime.MarkDirty(this);
    }

    public void Remove(Collider collider)
    {
        int index = collider.IndexInHost;
        int lastIndex = Colliders.Count - 1;
        if (index < 0 || index > lastIndex || Colliders[index] != collider)
        {
            index = Colliders.IndexOf(collider);
            if (index < 0) return;
            lastIndex = Colliders.Count - 1;
        }
        if (index != lastIndex)
        {
            Collider moved = Colliders[lastIndex];
            Colliders[index] = moved;
            moved.IndexInHost = index;
        }
        Colliders.RemoveAt(lastIndex);
        PoseSync.Untrack(collider);
        collider.Host = null;
        collider.IndexInHost = -1;
        PhysicsRuntime.MarkDirty(this);
    }

    /// <summary>Creates, reshapes or destroys the Jolt body so it matches the components. Main thread, between steps.</summary>
    public void Flush()
    {
        bool onlyMoved = OnlyMoved; OnlyMoved = false;
        if (Transform == null) { ReleaseBody(); return; }
        var world = PhysicsRuntime.World;
        Vector3 rootPosition = Transform.position;
        Quaternion rootRotation = Transform.rotation;
        // Root colliders take offset/shapeRotation verbatim; others go through inverse(root rotation).
        Quaternion inverseRoot = rootRotation.Inverted();

        _parts.Clear();
        _solidParts.Clear();
        _countedIds.Clear();
        bool anyTrigger = false;
        bool detect = Rigidbody == null || Rigidbody.m_DetectCollisions;
        if (detect)
        {
            foreach (Collider collider in Colliders)
            {
                if (!collider.enabled || !collider.TryGetShape(out IntPtr shape, out Vector3 offset, out Quaternion shapeRotation))
                    continue;
                if (collider.IsConcave
                    && Rigidbody != null && !Rigidbody.m_IsKinematic)
                {
                    Debug.LogError($"{collider.GetType().Name} '{collider.name}' is concave and sits on a dynamic Rigidbody; ignoring it.", collider);
                    continue;
                }
                PhysicsRuntime.AssignId(collider);
                collider.ApplyLayerOverride();
                Vector3 partPosition;
                Quaternion partRotation;
                Pose localPose;
                if (collider.transform == Transform)
                {
                    partPosition = offset;
                    partRotation = shapeRotation;
                    localPose = new Pose(default, new System.Numerics.Quaternion(0, 0, 0, 1));
                }
                else
                {
                    Quaternion relativeRotation = inverseRoot * collider.transform.rotation;
                    partPosition = inverseRoot * (collider.transform.position - rootPosition) + relativeRotation * offset;
                    partRotation = relativeRotation * shapeRotation;
                    System.Numerics.Vector3 relPos = (inverseRoot * (collider.transform.position - rootPosition)).ToCore();
                    localPose = new Pose(relPos, relativeRotation.ToCore());
                }
                if (!_bodyEntityReady)
                {
                    _bodyEntity = Rigidbody != null ? Rigidbody.GetEntityId() : default;
                    _bodyEntityReady = true;
                }
                ContactModification.Place(collider.Id, collider.Entity, _bodyEntity, localPose);
                var part = new CompoundPart
                {
                    Shape = shape,
                    Position = partPosition.ToCore(),
                    Rotation = partRotation.ToCore(),
                };
                _parts.Add(part);
                _countedIds.Add(collider.Id);
                if (!collider.m_IsTrigger)
                    _solidParts.Add(part);
                else
                    anyTrigger = true;
            }
        }

        bool shouldExist = Rigidbody != null ? Active : _parts.Count > 0;
        if (!shouldExist)
        {
            ReleaseBody();
            return;
        }

        bool hasColliders = _parts.Count > 0;
        bool isKinematic = Rigidbody != null && Rigidbody.m_IsKinematic;
        // A CharacterController without a Rigidbody is kinematic, so it meets static triggers and wakes sleeping bodies.
        bool hasCharacter = false;
        if (Rigidbody == null)
        {
            foreach (Collider collider in Colliders)
                if (collider is CharacterController) { hasCharacter = true; break; }
        }
        BodyKind kind = Rigidbody == null ? (hasCharacter ? BodyKind.Kinematic : BodyKind.Static)
            : isKinematic ? BodyKind.Kinematic : BodyKind.Dynamic;

        IntPtr rootShape;
        IntPtr compound;
        ColliderId[] ids;
        if (hasColliders)
        {
            // Nothing pushes a kinematic body, so animated hulls need no new inertia until it turns dynamic.
            InertiaStale = onlyMoved && isKinematic && Body.IsValid;
            if (Rigidbody != null && !InertiaStale)
            {
                System.Numerics.Vector3? requested = Rigidbody.m_ImplicitCom
                    ? (System.Numerics.Vector3?)null
                    : Rigidbody.m_CenterOfMass.ToCore();
                if (_solidParts.Count > 0)
                {
                    Inertia = BodyInertia.Compute(CollectionsMarshal.AsSpan(_solidParts), Rigidbody.m_Mass, requested);
                }
                else
                {
                    System.Numerics.Vector3 centre = requested ?? default;
                    Inertia = new BodyInertia(centre, System.Numerics.Vector3.One, System.Numerics.Quaternion.Identity);
                }
            }
            BodyShape built = CompoundBuilder.Build(
                CollectionsMarshal.AsSpan(_parts),
                Rigidbody != null ? Inertia.CenterOfMass : (System.Numerics.Vector3?)null);
            rootShape = built.Root;
            compound = built.Compound;
            ids = BuildIds();
        }
        else
        {
            // Rigidbody without colliders still moves and falls: sensor placeholder, empty id array.
            if (s_placeholder == IntPtr.Zero)
                s_placeholder = PrimitiveShapes.Sphere(0.01f);
            ShapeTools.AddRef(s_placeholder);
            rootShape = s_placeholder;
            compound = IntPtr.Zero;
            ids = Array.Empty<ColliderId>();
            _ids = ids;
            if (Rigidbody != null)
                Inertia = new BodyInertia(Rigidbody.m_ImplicitCom ? default : Rigidbody.m_CenterOfMass.ToCore(), System.Numerics.Vector3.One, System.Numerics.Quaternion.Identity);
        }

        BodyId old = Body;
        bool created = false;
        bool reshaped = false;
        if (!old.IsValid)
        {
            BodyDesc desc = BodyDesc.Default;
            desc.Shape = rootShape;
            desc.Kind = kind;
            desc.Pose = new Pose(rootPosition.ToCore(), rootRotation.ToCore());
            desc.Layer = LayerMatrix.PerCollider;
            desc.Sensor = !hasColliders;
            desc.GravityFactor = Rigidbody != null && Rigidbody.m_UseGravity ? 1f : 0f;
            desc.FastMoving = Rigidbody != null && Rigidbody.m_CollisionDetection != CollisionDetectionMode.Discrete;
            Body = world.Bodies.Create(desc, compound, ids);
            _bodyKind = kind;
            created = true;
        }
        else
        {
            if (kind != _bodyKind) world.Bodies.SetKind(Body, kind);
            _bodyKind = kind;
            world.Bodies.SetShape(Body, rootShape, compound, ids);
            // The body stays, and with it its joints, velocity and queued moves.
            if (hasColliders != _hasColliders) world.Bodies.SetSensor(Body, !hasColliders);
            reshaped = true;
        }
        _hasColliders = hasColliders;

        world.Bodies.SetMeetsNonDynamic(Body, anyTrigger);
        ShapeTools.Release(rootShape);

        if (created)
        {
            PhysicsRuntime.BodyChanged(this, old);
            if (!onlyMoved) world.UpdateLayer(Body);
            if (Rigidbody != null) Rigidbody.ApplyTo(Body, true);
            PoseSync.Track(this);
        }
        else if (reshaped)
        {
            if (!onlyMoved) world.UpdateLayer(Body);
            if (Rigidbody != null) Rigidbody.ApplyTo(Body, false);
            PoseSync.Track(this);
        }
    }

    /// <summary>Part of the shutdown: the shared placeholder shape must not outlive the world.</summary>
    public static void ReleasePlaceholder()
    {
        if (s_placeholder != IntPtr.Zero) ShapeTools.Release(s_placeholder);
        s_placeholder = IntPtr.Zero;
    }

    ColliderId[] BuildIds()
    {
        int count = _countedIds.Count;
        if (_ids != null && _ids.Length == count)
        {
            bool same = true;
            for (int i = 0; i < count; i++)
            {
                if (_ids[i] != _countedIds[i]) { same = false; break; }
            }
            if (same) return _ids;
        }
        var ids = new ColliderId[count];
        for (int i = 0; i < count; i++)
            ids[i] = _countedIds[i];
        _ids = ids;
        return ids;
    }

    /// <summary>Destroys the Jolt body, if any. The collider list stays.</summary>
    public void ReleaseBody()
    {
        if (!Body.IsValid || !PhysicsRuntime.Exists)
        {
            _hasColliders = false;
            return;
        }
        BodyId old = Body;
        if (Rigidbody != null) Rigidbody.Detached(old);
        PoseSync.Untrack(this);
        PhysicsRuntime.World.DestroyBody(old);
        Body = BodyId.None;
        _hasColliders = false;
        PhysicsRuntime.BodyChanged(this, old);
    }
}
