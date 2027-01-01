using System;
using UnityEngine;
using N = System.Numerics;
namespace AxlePhysics.Unity;

/// <summary>Scales of the two bodies' inverse masses and inertias for one contact pair.</summary>
public struct ModifiableMassProperties
{
    public float inverseMassScale, inverseInertiaScale, otherInverseMassScale, otherInverseInertiaScale;
}

/// <summary>
/// One contact pair during <see cref="Physics.ContactModifyEvent"/>. Valid only during that call.
/// Normal, friction, bounciness, target velocity and masses are shared by the whole pair.
/// </summary>
public unsafe struct ModifiableContactPair
{
    readonly EditableContact* _contact;

    internal ModifiableContactPair(EditableContact* contact) => _contact = contact;

    ref EditableContact C => ref *_contact;

    // World pose of a collider transform: the body pose with the collider's local pose applied.
    internal static Pose RelativeBodyPose(in Pose body, in Pose local)
    {
        N.Quaternion rotation = body.Rotation * local.Rotation;
        N.Vector3 position = body.Position + N.Vector3.Transform(local.Position, body.Rotation);
        return new Pose(position, rotation);
    }

    EntityId ColliderEntity(ColliderId id)
    {
        if (id.Value == 0) return default;
        int slot = (int)(id.Value & 0xFFFFF);
        ContactModification.Entry entry = ContactModification.Find(id);
        // Generation is checked in Find; the slot check keeps a stale entry from answering for another collider.
        return entry.Id == id.Value ? entry.Collider : default;
    }

    Pose ColliderPose(ColliderId id, in Pose bodyPose)
    {
        if (id.Value == 0) return bodyPose;
        ContactModification.Entry entry = ContactModification.Find(id);
        return entry.Id == id.Value ? RelativeBodyPose(bodyPose, entry.Local) : bodyPose;
    }

    public EntityId colliderEntityId => ColliderEntity(C.ColliderA);
    public EntityId otherColliderEntityId => ColliderEntity(C.ColliderB);
    public EntityId bodyEntityId { get { ContactModification.Entry e = ContactModification.Find(C.ColliderA); return e.Id == C.ColliderA.Value ? e.Body : default; } }
    public EntityId otherBodyEntityId { get { ContactModification.Entry e = ContactModification.Find(C.ColliderB); return e.Id == C.ColliderB.Value ? e.Body : default; } }

    public Vector3 position => ColliderPose(C.ColliderA, C.PoseA).Position.ToUnity();
    public Quaternion rotation => ColliderPose(C.ColliderA, C.PoseA).Rotation.ToUnity();
    public Vector3 otherPosition => ColliderPose(C.ColliderB, C.PoseB).Position.ToUnity();
    public Quaternion otherRotation => ColliderPose(C.ColliderB, C.PoseB).Rotation.ToUnity();

    public Vector3 bodyVelocity => C.VelocityA.ToUnity();
    public Vector3 otherBodyVelocity => C.VelocityB.ToUnity();
    public Vector3 bodyAngularVelocity => C.AngularVelocityA.ToUnity();
    public Vector3 otherBodyAngularVelocity => C.AngularVelocityB.ToUnity();

    public int contactCount => C.PointCount;

    public ModifiableMassProperties massProperties
    {
        get => new()
        {
            inverseMassScale = C.InverseMassScaleA,
            inverseInertiaScale = C.InverseInertiaScaleA,
            otherInverseMassScale = C.InverseMassScaleB,
            otherInverseInertiaScale = C.InverseInertiaScaleB,
        };
        set
        {
            C.InverseMassScaleA = value.inverseMassScale;
            C.InverseInertiaScaleA = value.inverseInertiaScale;
            C.InverseMassScaleB = value.otherInverseMassScale;
            C.InverseInertiaScaleB = value.otherInverseInertiaScale;
        }
    }

    public Vector3 GetPoint(int i) => C.GetPoint(i).ToUnity();
    public void SetPoint(int i, Vector3 point) => C.SetPoint(i, point.ToCore());
    public Vector3 GetNormal(int i) { C.GetSeparation(i); return C.Normal.ToUnity(); }
    public void SetNormal(int i, Vector3 normal) => C.Normal = normal.ToCore();
    public float GetSeparation(int i) => C.GetSeparation(i);
    public void SetSeparation(int i, float separation) => C.SetSeparation(i, separation);
    public Vector3 GetTargetVelocity(int i) => C.TargetVelocity.ToUnity();
    public void SetTargetVelocity(int i, Vector3 targetVelocity) => C.TargetVelocity = targetVelocity.ToCore();
    public float GetBounciness(int i) => C.Bounce;
    public void SetBounciness(int i, float bounciness) => C.Bounce = bounciness;
    public float GetStaticFriction(int i) => C.Friction;
    public void SetStaticFriction(int i, float friction) => C.Friction = friction;
    public float GetDynamicFriction(int i) => C.Friction;
    public void SetDynamicFriction(int i, float friction) => C.Friction = friction;
    public float GetMaxImpulse(int i) => C.IsIgnored(i) ? 0f : float.MaxValue;
    public void SetMaxImpulse(int i, float impulse) { if (impulse <= 0f) IgnoreContact(i); }
    public uint GetFaceIndex(int i) { C.GetSeparation(i); return 0xFFFFFFFFu; }
    public void IgnoreContact(int i) => C.Ignore(i);
}
