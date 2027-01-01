using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>One point where two colliders touch. The normal points from the other collider to this one.</summary>
public struct ContactPoint
{
    internal Vector3 m_Point, m_Normal, m_Impulse; internal float m_Separation; internal Collider m_This, m_Other;
    public Vector3 point => m_Point;
    public Vector3 normal => m_Normal;
    public Vector3 impulse => m_Impulse;
    public float separation => m_Separation;
    public Collider thisCollider => m_This;
    public Collider otherCollider => m_Other;
}
