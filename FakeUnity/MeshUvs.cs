using System;

namespace UnityEngine;

/// <summary>UV channels of a mesh. Vector2 and Vector4 come from UnityEngine's modules; only the mesh arrays are added here.</summary>
public sealed partial class Mesh
{
    Vector2[] _uv = Array.Empty<Vector2>();
    Vector2[] _uv2 = Array.Empty<Vector2>();

    public Vector2[] uv
    {
        get => _uv;
        set => _uv = value ?? Array.Empty<Vector2>();
    }
    public Vector2[] uv2
    {
        get => _uv2;
        set => _uv2 = value ?? Array.Empty<Vector2>();
    }
}
