using System;
using System.Collections.Generic;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>Describes a collision to the script that receives it. Reused between callbacks.</summary>
public class Collision
{
    ContactPoint[] _contacts = Array.Empty<ContactPoint>();
    int _count;
    Vector3 _impulse;
    Vector3 _relativeVelocity;
    Vector3 _thisLinearVelocity;
    Vector3 _linearVelocity;
    Vector3 _thisAngularVelocity;
    Vector3 _angularVelocity;

    /// <summary>Push on this side along the normal, summed over the contacts. An estimate from approach speed and masses: Jolt does not report it.</summary>
    public Vector3 impulse => _impulse;
    /// <summary>velocity of the other body minus velocity of this body, at the moment of collision.</summary>
    public Vector3 relativeVelocity => _relativeVelocity;
    /// <summary>Velocity of thisRigidbody at the moment of collision; zero without a Rigidbody.</summary>
    public Vector3 thisLinearVelocity => thisRigidbody != null ? _thisLinearVelocity : Vector3.zero;
    /// <summary>Velocity of the other Rigidbody at the moment of collision; zero without one.</summary>
    public Vector3 linearVelocity => rigidbody != null ? _linearVelocity : Vector3.zero;
    /// <summary>Angular velocity of thisRigidbody at the moment of collision; zero without a Rigidbody.</summary>
    public Vector3 thisAngularVelocity => thisRigidbody != null ? _thisAngularVelocity : Vector3.zero;
    /// <summary>Angular velocity of the other Rigidbody at the moment of collision; zero without one.</summary>
    public Vector3 angularVelocity => rigidbody != null ? _angularVelocity : Vector3.zero;

    /// <summary>The Rigidbody of the receiving side, or null without one.</summary>
    public Rigidbody thisRigidbody { get; private set; }
    /// <summary>The Rigidbody of the other side, or null without one.</summary>
    public Rigidbody rigidbody { get; private set; }
    /// <summary>thisRigidbody as a Component; null without a Rigidbody.</summary>
    public Component thisBody => thisRigidbody != null ? thisRigidbody : null;
    /// <summary>The other side's Rigidbody as a Component; null without one.</summary>
    public Component body => rigidbody != null ? rigidbody : null;
    /// <summary>The collider receiving the message.</summary>
    public Collider thisCollider { get; private set; }
    /// <summary>The collider that was hit.</summary>
    public Collider collider { get; private set; }
    /// <summary>The receiving side's Rigidbody transform if it has one, else its collider's transform.</summary>
    public Transform thisTransform => thisRigidbody != null ? thisRigidbody.transform : (thisCollider != null ? thisCollider.transform : null);
    /// <summary>The other side's Rigidbody transform if it has one, else its collider's transform.</summary>
    public Transform transform => rigidbody != null ? rigidbody.transform : (collider != null ? collider.transform : null);
    /// <summary>thisTransform's GameObject.</summary>
    public GameObject thisGameObject => thisTransform != null ? thisTransform.gameObject : null;
    /// <summary>transform's GameObject.</summary>
    public GameObject gameObject => transform != null ? transform.gameObject : null;

    /// <summary>Number of contact points. Zero on exit.</summary>
    public int contactCount => _count;
    /// <summary>A copy of the contact points. Allocates; prefer <see cref="GetContact"/> or <see cref="GetContacts(ContactPoint[])"/>.</summary>
    public ContactPoint[] contacts => _contacts.AsSpan(0, _count).ToArray();

    /// <summary>Returns contact <paramref name="index"/>.</summary>
    /// <exception cref="ArgumentOutOfRangeException">index is outside [0, contactCount).</exception>
    public ContactPoint GetContact(int index)
    {
        if ((uint)index >= (uint)_count) throw new ArgumentOutOfRangeException(nameof(index), index, "Contact index is out of range.");
        return _contacts[index];
    }

    /// <summary>Copies contacts into <paramref name="contacts"/> and returns how many were copied.</summary>
    public int GetContacts(ContactPoint[] contacts)
    {
        if (contacts == null) throw new ArgumentNullException(nameof(contacts));
        int n = Math.Min(_count, contacts.Length);
        Array.Copy(_contacts, contacts, n);
        return n;
    }

    /// <summary>Copies contacts into <paramref name="contacts"/> and returns how many were copied.</summary>
    public int GetContacts(List<ContactPoint> contacts)
    {
        if (contacts == null) throw new ArgumentNullException(nameof(contacts));
        contacts.Clear();
        for (int i = 0; i < _count; i++) contacts.Add(_contacts[i]);
        return _count;
    }

    /// <summary>Fills this object for one receiver. flipped: the receiver is on side B of the record.</summary>
    internal void Fill(in ContactRecord record, bool hasRecord, Collider self, Collider other, bool flipped)
    {
        thisCollider = self;
        collider = other;
        thisRigidbody = self != null ? self.Host?.Rigidbody : null;
        rigidbody = other != null ? other.Host?.Rigidbody : null;

        float sign = flipped ? -1f : 1f;
        if (hasRecord)
        {
            int n = record.PointCount;
            if (n < 0) n = 0;
            if (n > 4) n = 4;
            if (_contacts.Length < n) _contacts = new ContactPoint[n];
            for (int i = 0; i < n; i++)
            {
                AxlePhysics.ContactPoint src = i switch { 0 => record.P0, 1 => record.P1, 2 => record.P2, _ => record.P3 };
                UnityEngine.Vector3 normal = src.Normal.ToUnity() * sign;
                _contacts[i] = new ContactPoint();
                _contacts[i].m_Point = src.Point.ToUnity();
                _contacts[i].m_Normal = normal;
                _contacts[i].m_Separation = src.Separation;
                _contacts[i].m_This = self;
                _contacts[i].m_Other = other;
            }
            _count = n;

            _thisLinearVelocity = thisRigidbody != null ? (flipped ? record.VelocityB : record.VelocityA).ToUnity() : Vector3.zero;
            _linearVelocity = rigidbody != null ? (flipped ? record.VelocityA : record.VelocityB).ToUnity() : Vector3.zero;
            _thisAngularVelocity = thisRigidbody != null ? (flipped ? record.AngularVelocityB : record.AngularVelocityA).ToUnity() : Vector3.zero;
            _angularVelocity = rigidbody != null ? (flipped ? record.AngularVelocityA : record.AngularVelocityB).ToUnity() : Vector3.zero;
            _relativeVelocity = _linearVelocity - _thisLinearVelocity;

            // Estimate only: Jolt does not report the solver impulse.
            // total = approach speed along the normal / (inverse-mass sum), split equally over the contacts.
            Vector3 nrm = n > 0 ? _contacts[0].m_Normal : Vector3.zero;
            float invThis = InverseMass(self, thisRigidbody);
            float invOther = InverseMass(other, rigidbody);
            float invSum = invThis + invOther;
            float approach = Vector3.Dot(_relativeVelocity, nrm); // the normal points to this side, relativeVelocity is other minus this
            float total = approach > 0f && invSum > 0f ? approach / invSum : 0f;
            _impulse = nrm * total;
            for (int i = 0; i < n; i++) _contacts[i].m_Impulse = _impulse / n;
        }
        else
        {
            _count = 0;
            PhysicsWorld world = PhysicsRuntime.Exists ? PhysicsRuntime.World : null;
            BodyId thisBodyId = self != null && self.Host != null ? self.Host.Body : BodyId.None;
            BodyId otherBodyId = other != null && other.Host != null ? other.Host.Body : BodyId.None;
            if (thisRigidbody != null && world != null && thisBodyId.IsValid)
            {
                _thisLinearVelocity = world.Bodies.GetVelocity(thisBodyId).ToUnity();
                _thisAngularVelocity = world.Bodies.GetAngularVelocity(thisBodyId).ToUnity();
            }
            else { _thisLinearVelocity = Vector3.zero; _thisAngularVelocity = Vector3.zero; }
            if (rigidbody != null && world != null && otherBodyId.IsValid)
            {
                _linearVelocity = world.Bodies.GetVelocity(otherBodyId).ToUnity();
                _angularVelocity = world.Bodies.GetAngularVelocity(otherBodyId).ToUnity();
            }
            else { _linearVelocity = Vector3.zero; _angularVelocity = Vector3.zero; }
            _relativeVelocity = _linearVelocity - _thisLinearVelocity;
            _impulse = Vector3.zero;
        }
    }

    internal static float InverseMass(Collider c, Rigidbody rb)
    {
        if (rb == null || c == null) return 0f;
        try
        {
            if (rb.m_IsKinematic) return 0f;
            PhysicsWorld world = PhysicsRuntime.Exists ? PhysicsRuntime.World : null;
            if (world == null) return 0f;
            BodyId id = c.Host != null ? c.Host.Body : BodyId.None;
            if (!id.IsValid) return 0f;
            float m = world.Mass.GetMass(id);
            return m > 0f ? 1f / m : 0f;
        }
        catch { return 0f; }
    }
}
