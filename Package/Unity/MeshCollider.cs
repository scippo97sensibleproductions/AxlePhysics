using System;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>A mesh collider, convex or concave, with cooking on background threads.</summary>
public sealed class MeshCollider : Collider
{
    [SerializeField] internal bool m_Convex;
    [SerializeField] internal MeshColliderCookingOptions m_CookingOptions = (MeshColliderCookingOptions)30;
    [SerializeField] internal Mesh m_Mesh;

    public Mesh sharedMesh
    {
        get => m_Mesh;
        set
        {
            bool same = m_Mesh == value;
            m_Mesh = value;
            if (same) { MeshCooking.Invalidate(m_Mesh); MeshReadCache.Forget(m_Mesh); }
            ShapeChanged();
        }
    }

    public bool convex
    {
        get => m_Convex;
        set
        {
            if (m_Convex == value) return;
            m_Convex = value;
            ShapeChanged();
        }
    }

    public MeshColliderCookingOptions cookingOptions
    {
        get => m_CookingOptions;
        set => m_CookingOptions = value;
    }

    internal override bool TryBuildShape(Vector3 scale, out IntPtr shape, out Vector3 offset, out Quaternion rotation)
    {
        shape = MeshCooking.Get(m_Mesh, scale, m_Convex);
        offset = Vector3.zero;
        rotation = Quaternion.identity;
        return shape != IntPtr.Zero;
    }

    internal override bool IsConcave => !m_Convex;

    internal override void Prewarm() => MeshCooking.Prewarm(m_Mesh, transform.lossyScale, m_Convex);
}
