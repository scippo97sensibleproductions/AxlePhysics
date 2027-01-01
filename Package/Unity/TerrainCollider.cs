using System;
using System.Collections.Generic;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>A terrain collider: heights and holes from Unity's TerrainData through <see cref="TerrainShapes"/>.</summary>
public sealed class TerrainCollider : Collider
{
    static readonly List<TerrainCollider> s_enabled = new();
    static bool s_subscribed;

    [SerializeField] internal TerrainData m_TerrainData;
    // Kept so scenes and prefabs that set it keep it; tree colliders are not built.
    [SerializeField] internal bool m_EnableTreeColliders = true;

    public TerrainData terrainData
    {
        get => m_TerrainData;
        set
        {
            m_TerrainData = value;
            ShapeChanged();
        }
    }

    internal override bool IsConcave => true;

    internal override void Prewarm() => TerrainCooking.Prewarm(m_TerrainData);

    internal override bool TryBuildShape(Vector3 scale, out IntPtr shape, out Vector3 offset, out Quaternion rotation)
    {
        // A terrain ignores its Transform's scale.
        shape = TerrainCooking.Get(m_TerrainData);
        offset = Vector3.zero;
        rotation = Quaternion.identity;
        return shape != IntPtr.Zero;
    }

    protected override void OnEnable()
    {
        if (PreviewScenes.Contains(gameObject)) return;
        if (!s_enabled.Contains(this)) s_enabled.Add(this);
        EnsureSubscribed();
        base.OnEnable();
    }

    protected override void OnDisable()
    {
        base.OnDisable();
        s_enabled.Remove(this);
        if (s_enabled.Count == 0) Unsubscribe();
    }

    static void EnsureSubscribed()
    {
        if (s_subscribed) return;
        s_subscribed = true;
        TerrainCallbacks.heightmapChanged += OnHeightmapChanged;
        TerrainCallbacks.textureChanged += OnTextureChanged;
    }

    static void Unsubscribe()
    {
        if (!s_subscribed) return;
        s_subscribed = false;
        TerrainCallbacks.heightmapChanged -= OnHeightmapChanged;
        TerrainCallbacks.textureChanged -= OnTextureChanged;
    }

    static void OnHeightmapChanged(Terrain terrain, RectInt heightRegion, bool synched)
    {
        if (synched) GroundChanged(terrain);
    }

    static void OnTextureChanged(Terrain terrain, string textureName, RectInt texelRegion, bool synched)
    {
        if (synched && textureName == TerrainData.HolesTextureName) GroundChanged(terrain);
    }

    static void GroundChanged(Terrain terrain)
    {
        TerrainData data = terrain != null ? terrain.terrainData : null;
        if (data == null) return;
        TerrainCooking.Invalidate(data);
        for (int i = 0; i < s_enabled.Count; i++)
        {
            TerrainCollider collider = s_enabled[i];
            if (collider == null || collider.m_TerrainData != data) continue;
            if (Application.isPlaying) TerrainCooking.Prewarm(data);
            collider.ShapeChanged();
        }
    }
}
