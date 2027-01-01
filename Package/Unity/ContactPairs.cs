using System;
using Unity.Collections;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>One contact point of a <see cref="ContactPair"/>. Normal points from the other collider to this pair's first collider.</summary>
public readonly struct ContactPairPoint
{
    readonly Vector3 _position;
    readonly float _separation;
    readonly Vector3 _normal;
    readonly Vector3 _impulse;

    public Vector3 position => _position;
    public float separation => _separation;
    public Vector3 normal => _normal;
    public Vector3 impulse => _impulse;

    internal ContactPairPoint(Vector3 position, float separation, Vector3 normal, Vector3 impulse)
    {
        _position = position;
        _separation = separation;
        _normal = normal;
        _impulse = impulse;
    }
}

/// <summary>One collider pair's contacts for a step. Valid until the next step; collider lookups are main thread only.</summary>
public readonly unsafe struct ContactPair
{
    readonly EntityId _colliderEntityId, _otherColliderEntityId;
    readonly ColliderId _colliderId, _otherColliderId;
    readonly int _contactCount;
    readonly Vector3 _impulseSum;
    readonly bool _isCollisionEnter, _isCollisionStay, _isCollisionExit;
    readonly uint _faceIndex;
    readonly ContactPairPoint* _points;

    internal ContactPair(
        EntityId colliderEntityId, EntityId otherColliderEntityId,
        ColliderId colliderId, ColliderId otherColliderId,
        int contactCount, Vector3 impulseSum,
        bool isCollisionEnter, bool isCollisionStay, bool isCollisionExit,
        uint faceIndex, ContactPairPoint* points)
    {
        _colliderEntityId = colliderEntityId;
        _otherColliderEntityId = otherColliderEntityId;
        _colliderId = colliderId;
        _otherColliderId = otherColliderId;
        _contactCount = contactCount;
        _impulseSum = impulseSum;
        _isCollisionEnter = isCollisionEnter;
        _isCollisionStay = isCollisionStay;
        _isCollisionExit = isCollisionExit;
        _faceIndex = faceIndex;
        _points = points;
    }

    public EntityId colliderEntityId => _colliderEntityId;
    public EntityId otherColliderEntityId => _otherColliderEntityId;
    /// <summary>The first collider, or null when it no longer exists. Main thread only.</summary>
    public Collider collider => _colliderId.Value != 0 ? PhysicsRuntime.Find(_colliderId) : null;
    /// <summary>The second collider, or null when it no longer exists. Main thread only.</summary>
    public Collider otherCollider => _otherColliderId.Value != 0 ? PhysicsRuntime.Find(_otherColliderId) : null;
    public int contactCount => _contactCount;
    public Vector3 impulseSum => _impulseSum;
    public bool isCollisionEnter => _isCollisionEnter;
    public bool isCollisionStay => _isCollisionStay;
    public bool isCollisionExit => _isCollisionExit;

    /// <summary>Returns contact <paramref name="index"/>.</summary>
    /// <exception cref="ArgumentOutOfRangeException">index is outside [0, contactCount).</exception>
    public ref readonly ContactPairPoint GetContactPoint(int index)
    {
        if ((uint)index >= (uint)_contactCount)
            throw new ArgumentOutOfRangeException(nameof(index), index, "Contact index is out of range.");
        return ref _points[index];
    }

    /// <summary>The triangle index for the pair's mesh contact, or 0xFFFFFFFF when unknown.</summary>
    public uint GetContactPointFaceIndex(int index)
    {
        if ((uint)index >= (uint)_contactCount) return 0xFFFFFFFFu;
        return _faceIndex;
    }

    /// <summary>Copies the contact points into <paramref name="buffer"/>.</summary>
    public void CopyToNativeArray(NativeArray<ContactPairPoint> buffer)
    {
        for (int i = 0; i < _contactCount; i++) buffer[i] = _points[i];
    }
}

/// <summary>All contact pairs between two bodies for a step. Valid until the next step; body lookups are main thread only.</summary>
public readonly unsafe struct ContactPairHeader
{
    readonly EntityId _bodyEntityId, _otherBodyEntityId;
    readonly ColliderId _bodyColliderId, _otherBodyColliderId;
    readonly Vector3 _bodyLinearVelocity, _bodyAngularVelocity;
    readonly Vector3 _otherBodyLinearVelocity, _otherBodyAngularVelocity;
    readonly int _pairCount;
    readonly ContactPair* _pairs;

    internal ContactPairHeader(
        EntityId bodyEntityId, EntityId otherBodyEntityId,
        ColliderId bodyColliderId, ColliderId otherBodyColliderId,
        Vector3 bodyLinearVelocity, Vector3 bodyAngularVelocity,
        Vector3 otherBodyLinearVelocity, Vector3 otherBodyAngularVelocity,
        int pairCount, ContactPair* pairs)
    {
        _bodyEntityId = bodyEntityId;
        _otherBodyEntityId = otherBodyEntityId;
        _bodyColliderId = bodyColliderId;
        _otherBodyColliderId = otherBodyColliderId;
        _bodyLinearVelocity = bodyLinearVelocity;
        _bodyAngularVelocity = bodyAngularVelocity;
        _otherBodyLinearVelocity = otherBodyLinearVelocity;
        _otherBodyAngularVelocity = otherBodyAngularVelocity;
        _pairCount = pairCount;
        _pairs = pairs;
    }

    public EntityId bodyEntityId => _bodyEntityId;
    public EntityId otherBodyEntityId => _otherBodyEntityId;
    /// <summary>The first body's Rigidbody, or null without one. Main thread only.</summary>
    public Component body => BodyOf(_bodyColliderId);
    /// <summary>The second body's Rigidbody, or null without one. Main thread only.</summary>
    public Component otherBody => BodyOf(_otherBodyColliderId);
    public Vector3 bodyLinearVelocity => _bodyLinearVelocity;
    public Vector3 bodyAngularVelocity => _bodyAngularVelocity;
    public Vector3 otherBodyLinearVelocity => _otherBodyLinearVelocity;
    public Vector3 otherBodyAngularVelocity => _otherBodyAngularVelocity;
    public int pairCount => _pairCount;

    /// <summary>Returns pair <paramref name="index"/>.</summary>
    /// <exception cref="ArgumentOutOfRangeException">index is outside [0, pairCount).</exception>
    public ref readonly ContactPair GetContactPair(int index)
    {
        if ((uint)index >= (uint)_pairCount)
            throw new ArgumentOutOfRangeException(nameof(index), index, "Pair index is out of range.");
        return ref _pairs[index];
    }

    static Component BodyOf(ColliderId id)
    {
        Collider collider = id.Value != 0 ? PhysicsRuntime.Find(id) : null;
        return collider != null ? collider.attachedRigidbody : null;
    }
}
