using System;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>A capsule collider; height includes both end caps.</summary>
public sealed class CapsuleCollider : Collider
{
    [SerializeField] internal float m_Radius = 0.5f, m_Height = 1f; [SerializeField] internal int m_Direction = 1; [SerializeField] internal Vector3 m_Center;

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

    public float height
    {
        get => m_Height;
        set
        {
            if (m_Height == value) return;
            m_Height = value;
            ShapeChanged();
        }
    }

    public int direction
    {
        get => m_Direction;
        set
        {
            if (m_Direction == value) return;
            m_Direction = value;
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
            !IsFinite(m_Radius) || !IsFinite(m_Height) ||
            m_Direction < 0 || m_Direction > 2)
            return false;
        float axisScale = Math.Abs(m_Direction == 0 ? scale.x : m_Direction == 1 ? scale.y : scale.z);
        float firstOther = Math.Abs(m_Direction == 0 ? scale.y : scale.x);
        float secondOther = Math.Abs(m_Direction == 2 ? scale.y : scale.z);
        float radius = m_Radius * Math.Max(firstOther, secondOther);
        float height = m_Height * axisScale;
        if (!IsFinite(radius) || !IsFinite(height)) return false;
        offset = new Vector3(m_Center.x * scale.x, m_Center.y * scale.y, m_Center.z * scale.z);
        shape = PrimitiveShapes.Capsule(height, radius, m_Direction);
        return true;
    }

    static bool IsFinite(float value) => float.IsFinite(value);
}
