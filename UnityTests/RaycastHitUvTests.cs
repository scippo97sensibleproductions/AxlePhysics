using System;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

/// <summary>Mesh arrays read once per cache entry for hit UVs; the fake returns its stored arrays, so references stand in for reads.</summary>
public sealed class RaycastHitUvTests : World
{
    static Mesh QuadMesh(Vector2[] uv = null, Vector2[] uv2 = null, params Vector3[] vertices)
    {
        Vector2[] first = uv ?? new[]
        {
            new Vector2(0f, 0f), new Vector2(1f, 0f), new Vector2(1f, 1f), new Vector2(0f, 1f),
        };
        return new Mesh
        {
            vertices = vertices.Length > 0 ? vertices : new[]
            {
                new Vector3(-1f, 0f, -1f), new Vector3(1f, 0f, -1f),
                new Vector3(1f, 0f, 1f), new Vector3(-1f, 0f, 1f),
            },
            triangles = new[] { 0, 2, 1, 0, 3, 2 },
            uv = first,
            uv2 = uv2 ?? Array.Empty<Vector2>(),
        };
    }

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

    static Mesh[] FiveMeshes(out RaycastHit[] hits)
    {
        var meshes = new Mesh[5];
        hits = new RaycastHit[5];
        for (int i = 0; i < 5; i++)
        {
            meshes[i] = QuadMesh();
            MeshOn(meshes[i], new Vector3(i * 10f, 0f, 0f));
            hits[i] = HitAt(new Vector3(i * 10f + 0.5f, 0f, -0.5f));
            Near(new Vector2(0.75f, 0.25f), hits[i].textureCoord, 1e-3f);
        }
        return meshes;
    }

    [Fact]
    public void SameHitTwiceReadsEachArrayOnce()
    {
        MeshReadCache.Clear();
        Mesh mesh = QuadMesh();
        MeshOn(mesh, Vector3.zero);
        RaycastHit hit = HitAt(new Vector3(0.5f, 0f, -0.5f));

        Near(new Vector2(0.75f, 0.25f), hit.textureCoord, 1e-3f);
        int[] triangles = MeshReadCache.Triangles(mesh);
        Vector3[] vertices = MeshReadCache.Vertices(mesh);
        Vector2[] uv = MeshReadCache.Uv(mesh);
        Assert.Same(mesh.triangles, triangles);
        Assert.Same(mesh.vertices, vertices);
        Assert.Same(mesh.uv, uv);

        _ = hit.textureCoord2; _ = hit.barycentricCoordinate; // first calls
        Vector2 again = default, again2 = default;
        Vector3 weights = default;
        long allocated = Allocations.Steady(() =>
        {
            again = hit.textureCoord;
            again2 = hit.textureCoord2;
            weights = hit.barycentricCoordinate;
        });
        Near(new Vector2(0.75f, 0.25f), again, 1e-3f);
        Near(again, again2, 1e-6f);
        Assert.True(Math.Abs(weights.x + weights.y + weights.z - 1f) <= 1e-3f, $"weights {weights}");
        Assert.Equal(0, allocated);
        Assert.Same(triangles, MeshReadCache.Triangles(mesh));
        Assert.Same(vertices, MeshReadCache.Vertices(mesh));
        Assert.Same(uv, MeshReadCache.Uv(mesh));
    }

    [Fact]
    public void FifthMeshEvictsLeastRecentlyUsed()
    {
        MeshReadCache.Clear();
        Mesh[] meshes = FiveMeshes(out RaycastHit[] hits);
        for (int i = 0; i < 5; i++) MeshReadCache.Triangles(meshes[i]);
        // New arrays of the same size: a mesh still in the cache goes on giving the old one.
        foreach (int i in new[] { 0, 4 }) meshes[i].triangles = (int[])meshes[i].triangles.Clone();
        Assert.Same(meshes[0].triangles, MeshReadCache.Triangles(meshes[0]));
        Assert.NotSame(meshes[4].triangles, MeshReadCache.Triangles(meshes[4]));
        Near(new Vector2(0.75f, 0.25f), hits[0].textureCoord, 1e-3f);
    }

    [Fact]
    public void ChangedVertexCountIsReadAgain()
    {
        MeshReadCache.Clear();
        Mesh mesh = QuadMesh();
        MeshOn(mesh, Vector3.zero);
        RaycastHit hit = HitAt(new Vector3(0.5f, 0f, -0.5f));
        Near(new Vector2(0.75f, 0.25f), hit.textureCoord, 1e-3f);
        var oldVertices = MeshReadCache.Vertices(mesh);
        var oldUv = MeshReadCache.Uv(mesh);
        Assert.Same(mesh.vertices, oldVertices);
        Assert.Same(mesh.uv, oldUv);

        mesh.uv = (Vector2[])oldUv.Clone();
        mesh.vertices = new[]
        {
            new Vector3(-1f, 0f, -1f), new Vector3(1f, 0f, -1f),
            new Vector3(1f, 0f, 1f), new Vector3(-1f, 0f, 1f),
            new Vector3(0f, 0f, 0f),
        };
        Assert.NotSame(oldVertices, MeshReadCache.Vertices(mesh));
        Assert.Same(mesh.vertices, MeshReadCache.Vertices(mesh));
        Assert.Same(mesh.uv, MeshReadCache.Uv(mesh));
    }

    [Fact]
    public void NoUvGivesZeroAndUv2FallsBackToUvThroughCache()
    {
        MeshReadCache.Clear();
        Mesh noUv = QuadMesh(uv: Array.Empty<Vector2>());
        MeshOn(noUv, new Vector3(10f, 0f, 0f));
        RaycastHit hit = HitAt(new Vector3(10.5f, 0f, -0.5f));
        Near(Vector2.zero, hit.textureCoord, 0f);
        Near(Vector2.zero, hit.textureCoord2, 0f);
        Assert.Same(noUv.uv, MeshReadCache.Uv(noUv));
        Assert.Same(noUv.uv2, MeshReadCache.Uv2(noUv));

        var uv2 = new[] { new Vector2(0f, 0f), new Vector2(2f, 0f), new Vector2(2f, 2f), new Vector2(0f, 2f) };
        Mesh withUv2 = QuadMesh(uv2: uv2);
        MeshOn(withUv2, new Vector3(20f, 0f, 0f));
        RaycastHit hit2 = HitAt(new Vector3(20.5f, 0f, -0.5f));
        Near(new Vector2(1.5f, 0.5f), hit2.textureCoord2, 1e-3f);
        Assert.Same(withUv2.uv2, MeshReadCache.Uv2(withUv2));

        Mesh fallback = QuadMesh();
        MeshOn(fallback, new Vector3(30f, 0f, 0f));
        RaycastHit hit3 = HitAt(new Vector3(30.5f, 0f, -0.5f));
        Near(hit3.textureCoord, hit3.textureCoord2, 1e-6f);
        Assert.Same(fallback.uv, MeshReadCache.Uv(fallback));
        Assert.Same(fallback.uv2, MeshReadCache.Uv2(fallback));
    }

    [Fact]
    public void ForgetAndClearDropEntries()
    {
        MeshReadCache.Clear();
        Mesh mesh = QuadMesh();
        MeshOn(mesh, Vector3.zero);
        RaycastHit hit = HitAt(new Vector3(0.5f, 0f, -0.5f));
        Near(new Vector2(0.75f, 0.25f), hit.textureCoord, 1e-3f);
        int[] before = MeshReadCache.Triangles(mesh);
        Assert.Same(mesh.triangles, before);

        mesh.triangles = new[] { 0, 2, 1, 0, 3, 2 };
        Assert.Same(before, MeshReadCache.Triangles(mesh));
        MeshReadCache.Forget(mesh);
        Assert.NotSame(before, MeshReadCache.Triangles(mesh));
        Assert.Same(mesh.triangles, MeshReadCache.Triangles(mesh));

        int[] afterForget = MeshReadCache.Triangles(mesh);
        mesh.triangles = new[] { 0, 2, 1, 0, 3, 2 };
        Assert.Same(afterForget, MeshReadCache.Triangles(mesh));
        MeshReadCache.Clear();
        Assert.NotSame(afterForget, MeshReadCache.Triangles(mesh));
        Assert.Same(mesh.triangles, MeshReadCache.Triangles(mesh));
    }
}
