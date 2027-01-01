using System;
using System.Linq;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

/// <summary>MeshCollider facts stated in the brief, one short test each.</summary>
public sealed class MeshColliderTests : World
{
    // ---------------------------------------------------------------- helpers

    /// <summary>Flat quad in XZ at height 0, half-size <paramref name="half"/>, front face up.
    /// Winding (0,2,1),(0,3,2) is clockwise seen from above, so the front normal is +Y.</summary>
    static Mesh FlatQuad(float half)
    {
        return new Mesh
        {
            vertices = new[]
            {
                new Vector3(-half, 0f, -half), new Vector3(half, 0f, -half),
                new Vector3(half, 0f, half), new Vector3(-half, 0f, half),
            },
            triangles = new[] { 0, 2, 1, 0, 3, 2 },
        };
    }

    /// <summary>Unit cube centred at the origin (vertices 0..7), outward-wound faces (clockwise from outside).</summary>
    static Mesh CubeMesh()
    {
        var v = new[]
        {
            new Vector3(-0.5f, -0.5f, -0.5f), new Vector3(0.5f, -0.5f, -0.5f),
            new Vector3(0.5f, 0.5f, -0.5f), new Vector3(-0.5f, 0.5f, -0.5f),
            new Vector3(-0.5f, -0.5f, 0.5f), new Vector3(0.5f, -0.5f, 0.5f),
            new Vector3(0.5f, 0.5f, 0.5f), new Vector3(-0.5f, 0.5f, 0.5f),
        };
        // -Z, +Z, -X, +X, -Y, +Y faces (each clockwise seen from outside).
        return new Mesh
        {
            vertices = v,
            triangles = new[]
            {
                0, 2, 1, 0, 3, 2,
                4, 5, 6, 4, 6, 7,
                0, 4, 7, 0, 7, 3,
                1, 2, 6, 1, 6, 5,
                0, 1, 5, 0, 5, 4,
                3, 7, 6, 3, 6, 2,
            },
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

    /// <summary>hit.triangleIndex per the Unity contract: index in mesh.triangles, -1 for non-mesh colliders.</summary>
    static int TriangleIndexOf(RaycastHit hit) =>
        hit.GetType().GetProperty("triangleIndex") is { } property
            ? (int)property.GetValue(hit)
            : throw new InvalidOperationException("RaycastHit has no triangleIndex member (Unity contract: -1 when there is none).");

    // ---------------------------------------------------------------- facts

    [Fact]
    public void FlatNonConvexQuadHoldsFallingBoxAndBackFaceMisses()
    {
        // 10 m quad (half 5) at height 0, front up.
        MeshCollider floor = MeshOn(FlatQuad(5f), Vector3.zero);
        Rigidbody box = DynamicBox("Box", new Vector3(0f, 2f, 0f));
        Steps(250);
        // 1 m box rests with its centre half a metre above the quad.
        Near(new Vector3(0f, 0.5f, 0f), box.transform.position, 0.05f);

        // The box rests on the mesh and would occlude this ray; move it away first.
        box.transform.position = new Vector3(20f, 2f, 0f);
        Steps(2);
        Assert.True(Physics.Raycast(new Vector3(0f, 5f, 0f), Vector3.down, out RaycastHit hit, 10f));
        Assert.Same(floor, hit.collider);
        Assert.Equal(5f, hit.distance, 3);
        Near(Vector3.up, hit.normal, 0.001f);

        // queriesHitBackfaces is off by default: a ray from below misses the back face.
        Assert.False(Physics.queriesHitBackfaces);
        Assert.False(Physics.Raycast(new Vector3(0f, -5f, 0f), Vector3.up, out _, 10f));
    }

    [Fact]
    public void ConvexCubeMeshOnDynamicBodyRestsAtRightHeight()
    {
        Floor();
        var go = new GameObject("Cube");
        go.transform.position = new Vector3(0f, 2f, 0f);
        var mc = go.AddComponent<MeshCollider>();
        mc.convex = true;
        mc.sharedMesh = CubeMesh();
        go.AddComponent<Rigidbody>();
        Steps(250);
        // Unit cube: bottom face at 0, centre at 0.5.
        Near(new Vector3(0f, 0.5f, 0f), go.transform.position, 0.05f);
    }

    [Fact]
    public void TriangleIndexOnGridOfEightTriangles()
    {
        // 5x2 grid of points (x = -2..2, z = -1..1), two quads side by side,
        // four triangles per quad, all front-up. Expected indexes computed by hand below.
        var vertices = new[]
        {
            new Vector3(-2f, 0f, -1f), new Vector3(-1f, 0f, -1f), new Vector3(0f, 0f, -1f),
            new Vector3(1f, 0f, -1f), new Vector3(2f, 0f, -1f),
            new Vector3(-2f, 0f, 0f), new Vector3(-1f, 0f, 0f), new Vector3(0f, 0f, 0f),
            new Vector3(1f, 0f, 0f), new Vector3(2f, 0f, 0f),
            new Vector3(-2f, 0f, 1f), new Vector3(-1f, 0f, 1f), new Vector3(0f, 0f, 1f),
            new Vector3(1f, 0f, 1f), new Vector3(2f, 0f, 1f),
        };
        // Per quad (a,b top-left/top-right, c,d bottom-left/bottom-right):
        // (a,c,b), (b,c,d), (c,e,d), (d,e,f) -- clockwise from above, front up.
        var triangles = new[]
        {
            0, 5, 1, 1, 5, 6, 5, 10, 6, 6, 10, 11, // left quad: 0,1 and 2,3
            2, 7, 3, 3, 7, 8, 7, 12, 8, 8, 12, 13, // right quad: 4,5 and 6,7
        };
        var mesh = new Mesh { vertices = vertices, triangles = triangles };
        MeshCollider mc = MeshOn(mesh, Vector3.zero);

        // Ray targets strictly inside one triangle each (diagonals run from (x0,zBack) to (x1,zFront)).
        (Vector3 Point, int Expected)[] cases =
        {
            (new Vector3(-1.75f, 0f, -0.75f), 0), // left quad, back-left triangle
            (new Vector3(-1.25f, 0f, -0.25f), 1), // left quad, back-right triangle
            (new Vector3(-1.75f, 0f, 0.25f), 2),  // left quad, front-left triangle
            (new Vector3(-1.25f, 0f, 0.75f), 3),  // left quad, front-right triangle
            (new Vector3(0.25f, 0f, -0.75f), 4),  // right quad, back-left triangle
            (new Vector3(0.75f, 0f, -0.25f), 5),  // right quad, back-right triangle
            (new Vector3(0.25f, 0f, 0.25f), 6),   // right quad, front-left triangle
            (new Vector3(0.75f, 0f, 0.75f), 7),   // right quad, front-right triangle
        };
        foreach (var (point, expected) in cases)
        {
            Assert.True(Physics.Raycast(point + Vector3.up * 5f, Vector3.down, out RaycastHit hit, 10f),
                $"no hit at {point}");
            Assert.Same(mc, hit.collider);
            Assert.Equal(expected, TriangleIndexOf(hit));
        }
    }

    [Fact]
    public void TriangleIndexIsMinusOneOnBoxCollider()
    {
        Floor();
        Assert.True(Physics.Raycast(new Vector3(0f, 5f, 0f), Vector3.down, out RaycastHit hit, 10f));
        Assert.Equal(-1, TriangleIndexOf(hit));
    }

    [Fact]
    public void ScaleTwoOneThreeRayHitsWhereMeshIs()
    {
        MeshCollider mc = MeshOn(FlatQuad(1f), Vector3.zero);
        mc.transform.localScale = new Vector3(2f, 1f, 3f);
        // Quad spans x in [-2,2], z in [-3,3].
        Assert.True(Physics.Raycast(new Vector3(1.9f, 5f, 2.9f), Vector3.down, out RaycastHit hit, 10f));
        Assert.Same(mc, hit.collider);
        Assert.Equal(5f, hit.distance, 3);
        Near(Vector3.up, hit.normal, 0.001f);
        Assert.True(Physics.Raycast(new Vector3(-1.9f, 5f, -2.9f), Vector3.down, out RaycastHit hit2, 10f));
        Assert.Same(mc, hit2.collider);
        // Outside the scaled extent there is nothing to hit.
        Assert.False(Physics.Raycast(new Vector3(2.1f, 5f, 0f), Vector3.down, out _, 20f));
        Assert.False(Physics.Raycast(new Vector3(0f, 5f, 3.1f), Vector3.down, out _, 20f));
    }

    [Fact]
    public void NegativeScaleRayHitsWithNormalStillUp()
    {
        MeshCollider mc = MeshOn(FlatQuad(1f), Vector3.zero);
        mc.transform.localScale = new Vector3(-1f, 1f, 1f);
        Assert.True(Physics.Raycast(new Vector3(0f, 5f, 0f), Vector3.down, out RaycastHit hit, 10f));
        Assert.Same(mc, hit.collider);
        Assert.Equal(5f, hit.distance, 3);
        Near(Vector3.up, hit.normal, 0.001f);
        // Negative X flips winding: the back-face rule must follow the flipped front.
        Assert.False(Physics.Raycast(new Vector3(0f, -5f, 0f), Vector3.up, out _, 10f));
    }

    [Fact]
    public void FiftyCollidersOneMeshAndScaleReadMeshOnce()
    {
        Mesh mesh = FlatQuad(1f);
        Mesh.ResetCount();
        for (int i = 0; i < 50; i++)
        {
            var go = new GameObject($"Mesh{i}");
            go.transform.position = new Vector3(i * 4, 0f, 0f);
            var mc = go.AddComponent<MeshCollider>();
            mc.sharedMesh = mesh;
        }
        Steps(3); // let everything register and cook
        Assert.Equal(1, Mesh.AcquireCount);

        // A ray still hits the first collider.
        Assert.True(Physics.Raycast(new Vector3(0f, 5f, 0f), Vector3.down, out RaycastHit hit, 10f));
        Assert.Equal(5f, hit.distance, 3);
    }

    [Fact]
    public void DifferentScalesOneAfterAnotherReadMeshOnce()
    {
        Mesh mesh = FlatQuad(1f);
        Mesh.ResetCount();
        var go = new GameObject("Scaled");
        var mc = go.AddComponent<MeshCollider>();
        mc.sharedMesh = mesh;
        Steps(2);
        mc.transform.localScale = new Vector3(2f, 1f, 1f);
        Steps(2);
        mc.transform.localScale = new Vector3(1f, 1f, 3f);
        Steps(2);
        // Same mesh data, different cooked scales: the copy is taken once.
        Assert.Equal(1, Mesh.AcquireCount);
    }

    [Fact]
    public void ChangingSharedMeshChangesShape()
    {
        MeshCollider mc = MeshOn(FlatQuad(1f), Vector3.zero);
        Assert.True(Physics.Raycast(new Vector3(1.5f, 5f, 0f), Vector3.down, out _, 20f) == false);
        mc.sharedMesh = FlatQuad(5f);
        Assert.True(Physics.Raycast(new Vector3(1.5f, 5f, 0f), Vector3.down, out RaycastHit hit, 20f));
        Assert.Same(mc, hit.collider);
        Assert.Equal(5f, hit.distance, 3);
    }

    [Fact]
    public void SameMeshAgainAfterVertexChangeRebuildsAndSecondMeshGetsOwnShape()
    {
        Mesh meshA = FlatQuad(1f);
        MeshCollider a = MeshOn(meshA, Vector3.zero);
        Assert.True(Physics.Raycast(new Vector3(0.5f, 5f, 0f), Vector3.down, out _, 10f));

        // Change the vertices of mesh A in place, then re-assign the SAME mesh.
        meshA.vertices = FlatQuad(5f).vertices;
        a.sharedMesh = meshA;
        Assert.True(Physics.Raycast(new Vector3(4.5f, 5f, 0f), Vector3.down, out RaycastHit hitA, 10f));
        Assert.Same(a, hitA.collider);

        // A collider created afterwards with a different mesh gets its own (small) shape.
        MeshCollider b = MeshOn(FlatQuad(1f), new Vector3(20f, 0f, 0f));
        Assert.True(Physics.Raycast(new Vector3(20.5f, 5f, 0f), Vector3.down, out RaycastHit hitB, 10f));
        Assert.Same(b, hitB.collider);
        Assert.False(Physics.Raycast(new Vector3(24.5f, 5f, 0f), Vector3.down, out _, 10f));
    }

    [Fact]
    public void NullSharedMeshHasNoColliderAndNoError()
    {
        var go = new GameObject("Empty");
        var mc = go.AddComponent<MeshCollider>();
        mc.sharedMesh = null;
        Steps(3);
        Assert.False(Physics.Raycast(new Vector3(0f, 5f, 0f), Vector3.down, out _, 20f));
    }

    [Fact]
    public void UnreadableMeshLogsOneErrorForManyColliders()
    {
        ErrorsExpected = true;
        Mesh mesh = FlatQuad(1f);
        mesh.isReadable = false;
        for (int i = 0; i < 3; i++)
        {
            var go = new GameObject($"Unreadable{i}");
            go.transform.position = new Vector3(i * 4, 0f, 0f);
            var mc = go.AddComponent<MeshCollider>();
            mc.sharedMesh = mesh;
        }
        Steps(3);
        string[] errors = Debug.Entries.Where(e => e.Kind != "Log").Select(e => e.Text).ToArray();
        // One error for the mesh, however many colliders use it.
        Assert.Single(errors);
        Assert.Contains("not readable", errors[0]);
    }

    [Fact]
    public void FlatQuadAsConvexWorksAsThinPlate()
    {
        MeshCollider mc = MeshOn(FlatQuad(5f), Vector3.zero);
        mc.convex = true;
        Steps(2); // register the collider so the raycast can report it (see SmokeTests)
        Rigidbody box = DynamicBox("Box", new Vector3(0f, 2f, 0f));
        Steps(250);
        Near(new Vector3(0f, 0.5f, 0f), box.transform.position, 0.05f);
        // The box rests on the plate and would occlude this ray; move it away first.
        box.transform.position = new Vector3(20f, 2f, 0f);
        Steps(2);
        Assert.True(Physics.Raycast(new Vector3(0f, 5f, 0f), Vector3.down, out RaycastHit hit, 10f));
        Assert.Same(mc, hit.collider);
    }

    [Fact]
    public void MeshWithFewerThanFourVerticesAsConvexLogsOneError()
    {
        ErrorsExpected = true;
        var mesh = new Mesh
        {
            vertices = new[]
            {
                new Vector3(-1f, 0f, -1f), new Vector3(1f, 0f, -1f), new Vector3(0f, 0f, 2f),
            },
            triangles = new[] { 0, 2, 1 },
        };
        MeshOn(mesh, Vector3.zero).convex = true;
        Steps(3);
        string[] errors = Debug.Entries.Where(e => e.Kind != "Log").Select(e => e.Text).ToArray();
        Assert.Single(errors);
        Assert.Contains("fewer than 4", errors[0]);
    }

    [Fact]
    public void SubmeshesAllCount()
    {
        // Two disjoint quads, one in each submesh.
        var mesh = new Mesh
        {
            vertices = new[]
            {
                new Vector3(-1f, 0f, -1f), new Vector3(1f, 0f, -1f),
                new Vector3(1f, 0f, 1f), new Vector3(-1f, 0f, 1f),
                new Vector3(19f, 0f, -1f), new Vector3(21f, 0f, -1f),
                new Vector3(21f, 0f, 1f), new Vector3(19f, 0f, 1f),
            },
        };
        mesh.AddSubMesh(new[] { 0, 2, 1, 0, 3, 2 });
        mesh.AddSubMesh(new[] { 4, 6, 5, 4, 7, 6 });
        MeshCollider mc = MeshOn(mesh, Vector3.zero);
        Steps(2); // register before the raycast (see SmokeTests)
        Assert.True(Physics.Raycast(new Vector3(0f, 5f, 0f), Vector3.down, out RaycastHit hit1, 10f));
        Assert.Same(mc, hit1.collider);
        Assert.True(Physics.Raycast(new Vector3(20f, 5f, 0f), Vector3.down, out RaycastHit hit2, 10f));
        Assert.Same(mc, hit2.collider);
        Assert.Equal(5f, hit2.distance, 3);
    }

    [Fact]
    public void ChangingConvexAtRunTimeRebuilds()
    {
        MeshCollider mc = MeshOn(FlatQuad(1f), Vector3.zero);
        // Non-convex at first.
        Assert.True(Physics.Raycast(new Vector3(0f, 5f, 0f), Vector3.down, out _, 10f));
        mc.convex = true;
        Rigidbody box = DynamicBox("Box", new Vector3(0f, 2f, 0f));
        Steps(250);
        Near(new Vector3(0f, 0.5f, 0f), box.transform.position, 0.05f);
        // And back to non-convex: still holds.
        mc.convex = false;
        Steps(5);
        // The box is resting on the mesh now; drop it slightly so the ray from above
        // meets the mesh before the box (otherwise the box occludes this ray).
        box.transform.position = new Vector3(10f, 2f, 0f);
        Steps(2);
        Assert.True(Physics.Raycast(new Vector3(0f, 5f, 0f), Vector3.down, out RaycastHit hit, 10f));
        Assert.Same(mc, hit.collider);
    }

    [Fact]
    public void MeshesKeepWorkingAfterShutdownAndFurtherSteps()
    {
        MeshCollider mc = MeshOn(FlatQuad(5f), Vector3.zero);
        Rigidbody box = DynamicBox("Box", new Vector3(0f, 2f, 0f));
        Steps(250);
        Near(new Vector3(0f, 0.5f, 0f), box.transform.position, 0.05f);

        PhysicsRuntime.Shutdown();
        Steps(50);

        // The box is resting on the mesh and would occlude this ray; move it away
        // (and off the small quad) first, then check the mesh itself still hits.
        box.transform.position = new Vector3(20f, 2f, 0f);
        Steps(2);
        // After shutdown the raycast still hits where the mesh is.
        Assert.True(Physics.Raycast(new Vector3(0f, 5f, 0f), Vector3.down, out RaycastHit hit, 10f));
        Assert.Same(mc, hit.collider);
        Assert.Equal(5f, hit.distance, 3);
    }
}
