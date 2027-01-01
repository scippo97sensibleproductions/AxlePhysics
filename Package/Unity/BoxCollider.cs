using System;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>A box collider with a full size.</summary>
public sealed class BoxCollider : Collider
{
    [SerializeField] internal Vector3 m_Size = Vector3.one, m_Center;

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

    public Vector3 size
    {
        get => m_Size;
        set
        {
            if (m_Size == value) return;
            m_Size = value;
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
            !IsFinite(m_Size.x) || !IsFinite(m_Size.y) || !IsFinite(m_Size.z))
            return false;
        Vector3 scaledSize = new Vector3(m_Size.x * Math.Abs(scale.x), m_Size.y * Math.Abs(scale.y), m_Size.z * Math.Abs(scale.z));
        if (!IsFinite(scaledSize.x) || !IsFinite(scaledSize.y) || !IsFinite(scaledSize.z))
            return false;
        offset = new Vector3(m_Center.x * scale.x, m_Center.y * scale.y, m_Center.z * scale.z);
        shape = PrimitiveShapes.Box(scaledSize.ToCore());
        return true;
    }

    static bool IsFinite(float value) => float.IsFinite(value);
}
