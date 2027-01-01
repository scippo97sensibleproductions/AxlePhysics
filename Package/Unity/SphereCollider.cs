using System;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>A sphere collider with a radius.</summary>
public sealed class SphereCollider : Collider
{
    [SerializeField] internal float m_Radius = 0.5f; [SerializeField] internal Vector3 m_Center;

    public float radius
    {
        get => m_Radius;
        set
        {
            if (m_Radius == value) return;
            m_Radius = value;
            ShapeChanged();
        }
    }

    public Vector3 center
    {
        get => m_Center;
        set
        {
            if (m_Center == value) return;
            m_Center = value;
            ShapeChanged();
        }
    }

    internal override bool TryBuildShape(Vector3 scale, out IntPtr shape, out Vector3 offset, out Quaternion rotation)
    {
        shape = IntPtr.Zero;
        offset = Vector3.zero;
        rotation = Quaternion.identity;
        if (!IsFinite(scale.x) || !IsFinite(scale.y) || !IsFinite(scale.z) ||
            !IsFinite(m_Center.x) || !IsFinite(m_Center.y) || !IsFinite(m_Center.z) ||
            !IsFinite(m_Radius))
            return false;
        float maxScale = Math.Max(Math.Abs(scale.x), Math.Max(Math.Abs(scale.y), Math.Abs(scale.z)));
        float radius = m_Radius * maxScale;
        if (!IsFinite(radius)) return false;
        offset = new Vector3(m_Center.x * scale.x, m_Center.y * scale.y, m_Center.z * scale.z);
        shape = PrimitiveShapes.Sphere(radius);
        return true;
    }

    static bool IsFinite(float value) => float.IsFinite(value);
}
