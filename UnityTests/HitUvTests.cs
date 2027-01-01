using System;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

/// <summary>Texture coordinates interpolated at a ray hit, plus the lightmap mapping.</summary>
public sealed class HitUvTests : World
{
    // Quad in XZ at height 0, front up (see MeshColliderTests.FlatQuad). UVs run 0..1 across it.
    static Mesh QuadMesh(Vector2[] uv = null, Vector2[] uv2 = null)
    {
        Vector2[] first = uv ?? new[]
        {
            new Vector2(0f, 0f), new Vector2(1f, 0f), new Vector2(1f, 1f), new Vector2(0f, 1f),
        };
        return new Mesh
        {
            vertices = new[]
            {
                new Vector3(-1f, 0f, -1f), new Vector3(1f, 0f, -1f),
                new Vector3(1f, 0f, 1f), new Vector3(-1f, 0f, 1f),
            },
            triangles = new[] { 0, 2, 1, 0, 3, 2 },
            uv = first,
            uv2 = uv2 ?? Array.Empty<Vector2>(),
        };
    }

    static MeshCollider MeshOn(Mesh mesh) => MeshOn(mesh, Vector3.zero);

    static MeshCollider MeshOn(Mesh mesh, Vector3 position)
    {
        var go = new GameObject("Mesh");
        go.transform.position = position;
        var mc = go.AddComponent<MeshCollider>();
        mc.sharedMesh = mesh;
        return mc;
    }

    static void Near(Vector2 expected, Vector2 actual, float tolerance) =>
        Assert.True(Math.Abs(expected.x - actual.x) <= tolerance && Math.Abs(expected.y - actual.y) <= tolerance,
            $"expected ({expected.x}, {expected.y}), got ({actual.x}, {actual.y})");

    static RaycastHit HitAt(Vector3 point)
    {
        Assert.True(Physics.Raycast(point + Vector3.up * 5f, Vector3.down, out RaycastHit hit, 10f), $"no hit at {point}");
        return hit;
    }

    [Fact]
    public void TextureCoordInterpolatesAcrossTheQuad()
    {
        MeshOn(QuadMesh());
        // Triangle 0 corners are (-1,-1),(1,1),(1,-1) with uvs (0,0),(1,1),(1,0);
        // triangle 1 corners are (-1,-1),(-1,1),(1,1) with uvs (0,0),(0,1),(1,1).
        Near(new Vector2(0.75f, 0.25f), HitAt(new Vector3(0.5f, 0f, -0.5f)).textureCoord, 1e-3f);
        Near(new Vector2(0.25f, 0.75f), HitAt(new Vector3(-0.5f, 0f, 0.5f)).textureCoord, 1e-3f);
        Near(new Vector2(0.9f, 0.2f), HitAt(new Vector3(0.8f, 0f, -0.6f)).textureCoord, 1e-3f);
    }

    [Fact]
    public void TextureCoord2FallsBackToUvWhenU2EmptyAndReadsU2Otherwise()
    {
        MeshOn(QuadMesh(), Vector3.zero);
        RaycastHit fallback = HitAt(new Vector3(0.5f, 0f, -0.5f));
        Near(new Vector2(0.75f, 0.25f), fallback.textureCoord2, 1e-3f);
        Near(fallback.textureCoord, fallback.textureCoord2, 1e-6f);

        var uv2 = new[] { new Vector2(0f, 0f), new Vector2(2f, 0f), new Vector2(2f, 2f), new Vector2(0f, 2f) };
        MeshOn(QuadMesh(uv2: uv2), new Vector3(10f, 0f, 0f));
        RaycastHit hit = HitAt(new Vector3(10.5f, 0f, -0.5f));
        Near(new Vector2(1.5f, 0.5f), hit.textureCoord2, 1e-3f);
        Near(new Vector2(0.75f, 0.25f), hit.textureCoord, 1e-3f);
    }

    [Fact]
    public void ConvexMeshAndBoxCollidersGiveZeroUvs()
    {
        var convex = MeshOn(QuadMesh(), new Vector3(-10f, 0f, 0f));
        convex.convex = true;
        Steps(2); // register the collider so the raycast can report it (see MeshColliderTests)
        RaycastHit convexHit = HitAt(new Vector3(-10f, 0f, 0f));
        Assert.Same(convex, convexHit.collider);
        Assert.Equal(-1, convexHit.triangleIndex);
        Near(Vector2.zero, convexHit.textureCoord, 0f);
        Near(Vector2.zero, convexHit.textureCoord2, 0f);
        Near(Vector2.zero, convexHit.lightmapCoord, 0f);

        Floor();
        RaycastHit boxHit = HitAt(new Vector3(0f, 0f, 0f));
        Assert.Equal(-1, boxHit.triangleIndex);
        Near(Vector2.zero, boxHit.textureCoord, 0f);
        Near(Vector2.zero, boxHit.textureCoord2, 0f);
        Near(Vector2.zero, boxHit.lightmapCoord, 0f);
    }

    [Fact]
    public void LightmapCoordAppliesScaleAndOffsetAndFallsBackWithoutRenderer()
    {
        MeshCollider plain = MeshOn(QuadMesh(), Vector3.zero);
        RaycastHit noRenderer = HitAt(new Vector3(0.5f, 0f, -0.5f));
        Assert.Same(plain, noRenderer.collider);
        Near(new Vector2(0.75f, 0.25f), noRenderer.lightmapCoord, 1e-3f);
        Near(noRenderer.textureCoord2, noRenderer.lightmapCoord, 1e-6f);

        var uv2 = new[] { new Vector2(0f, 0f), new Vector2(2f, 0f), new Vector2(2f, 2f), new Vector2(0f, 2f) };
        MeshCollider lit = MeshOn(QuadMesh(uv2: uv2), new Vector3(10f, 0f, 0f));
        var renderer = lit.gameObject.AddComponent<Renderer>();
        renderer.lightmapScaleOffset = new Vector4(0.5f, 2f, 0.25f, -1f);
        RaycastHit hit = HitAt(new Vector3(10.5f, 0f, -0.5f));
        Assert.Same(lit, hit.collider);
        Near(new Vector2(1.5f, 0.5f), hit.textureCoord2, 1e-3f);
        // (1.5, 0.5) * (0.5, 2) + (0.25, -1) = (1, 0).
        Near(new Vector2(1f, 0f), hit.lightmapCoord, 1e-3f);
    }

    [Fact]
    public void ShortOrUnreadableChannelsGiveZero()
    {
        MeshOn(QuadMesh(uv: new[] { new Vector2(1f, 1f) }), Vector3.zero);
        RaycastHit hit = HitAt(new Vector3(0.5f, 0f, -0.5f));
        Near(Vector2.zero, hit.textureCoord, 0f);
        Near(Vector2.zero, hit.textureCoord2, 0f);
        Near(Vector2.zero, hit.lightmapCoord, 0f);

        // An unreadable mesh cannot be cooked, so it cannot be hit at all; the zero case is covered
        // by the empty and short channels above and below.
        MeshCollider unreadable = MeshOn(QuadMesh(), new Vector3(10f, 0f, 0f));
        unreadable.sharedMesh.isReadable = false;
        Steps(3);
        Assert.False(Physics.Raycast(new Vector3(10.5f, 5f, -0.5f), Vector3.down, out _, 10f));
        Assert.Equal(4, unreadable.sharedMesh.uv.Length);
        Assert.Equal(0, unreadable.sharedMesh.uv2.Length);
        ErrorsExpected = true; // one logged error for the unreadable mesh, like MeshColliderTests.UnreadableMeshLogsOneErrorForManyColliders

        MeshCollider noUv = MeshOn(QuadMesh(uv: Array.Empty<Vector2>()), new Vector3(20f, 0f, 0f));
        RaycastHit emptyHit = HitAt(new Vector3(20.5f, 0f, -0.5f));
        Assert.Same(noUv, emptyHit.collider);
        Near(Vector2.zero, emptyHit.textureCoord, 0f);
        Near(Vector2.zero, emptyHit.textureCoord2, 0f);
        Near(Vector2.zero, emptyHit.lightmapCoord, 0f);
    }
}
