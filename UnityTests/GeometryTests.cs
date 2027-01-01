using System;
using AxlePhysics.Unity.LowLevelPhysics;
using Unity.Collections;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

/// <summary>Geometry structs, Collider.GetGeometry and ImmediatePhysics.GenerateContacts.</summary>
public sealed class GeometryTests : World
{
    static NativeArray<GeometryHolder> Holders(params GeometryHolder[] values) => new(values, Allocator.Temp);
    static NativeArray<ImmediateTransform> Xforms(params ImmediateTransform[] values) => new(values, Allocator.Temp);

    static GeometryHolder BoxHolder(float hx, float hy, float hz) => GeometryHolder.Create(new BoxGeometry(new Vector3(hx, hy, hz)));
    static GeometryHolder SphereHolder(float radius) => GeometryHolder.Create(new SphereGeometry(radius));
    static GeometryHolder CapsuleHolder(float radius, float halfLength) => GeometryHolder.Create(new CapsuleGeometry(radius, halfLength));
    static ImmediateTransform At(float x, float y, float z, Quaternion? rotation = null) => new(new Vector3(x, y, z), rotation ?? Quaternion.identity);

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

    [Fact]
    public void GetGeometryOfEveryColliderTypeUsesWorldScale()
    {
        var boxGo = new GameObject("Box");
        boxGo.transform.localScale = new Vector3(2f, 1f, 0.5f);
        var box = boxGo.AddComponent<BoxCollider>();
        box.size = new Vector3(2f, 4f, 6f);
        BoxGeometry boxGeometry = box.GetGeometry<BoxGeometry>();
        Near(new Vector3(2f, 2f, 1.5f), boxGeometry.HalfExtents, 1e-5f);
        Assert.Equal(GeometryType.Box, box.GeometryHolder.Type);

        var sphereGo = new GameObject("Sphere");
        sphereGo.transform.localScale = new Vector3(1f, 3f, 2f);
        var sphere = sphereGo.AddComponent<SphereCollider>();
        sphere.radius = 0.25f;
        SphereGeometry sphereGeometry = sphere.GetGeometry<SphereGeometry>();
        Assert.Equal(0.75f, sphereGeometry.Radius, 4);
        Assert.Equal(GeometryType.Sphere, sphere.GeometryHolder.Type);

        var capsuleGo = new GameObject("Capsule");
        capsuleGo.transform.localScale = new Vector3(2f, 3f, 4f);
        var capsule = capsuleGo.AddComponent<CapsuleCollider>();
        capsule.radius = 0.2f;
        capsule.height = 2f;
        capsule.direction = 1;
        CapsuleGeometry capsuleGeometry = capsule.GetGeometry<CapsuleGeometry>();
        Assert.Equal(0.8f, capsuleGeometry.Radius, 4);
        Assert.Equal(2.2f, capsuleGeometry.HalfLength, 4);
        Assert.Equal(GeometryType.Capsule, capsule.GeometryHolder.Type);

        var meshGo = new GameObject("Mesh");
        meshGo.transform.localScale = new Vector3(2f, 1f, 3f);
        var mesh = meshGo.AddComponent<MeshCollider>();
        mesh.sharedMesh = FlatQuad(1f);
        TriangleMeshGeometry triangleGeometry = mesh.GetGeometry<TriangleMeshGeometry>();
        Near(new Vector3(2f, 1f, 3f), triangleGeometry.Scale, 1e-5f);
        Assert.Equal(Quaternion.identity, triangleGeometry.ScaleAxisRotation);
        Assert.Equal(mesh.GetEntityId(), triangleGeometry.Entity);
        Assert.Equal(GeometryType.TriangleMesh, mesh.GeometryHolder.Type);
        mesh.convex = true;
        ConvexMeshGeometry convexGeometry = mesh.GetGeometry<ConvexMeshGeometry>();
        Near(new Vector3(2f, 1f, 3f), convexGeometry.Scale, 1e-5f);
        Assert.Equal(Quaternion.identity, convexGeometry.ScaleAxisRotation);
        Assert.Equal(mesh.GetEntityId(), convexGeometry.Entity);
        Assert.Equal(GeometryType.ConvexMesh, mesh.GeometryHolder.Type);

        var terrainGo = new GameObject("Terrain");
        var terrain = terrainGo.AddComponent<TerrainCollider>();
        TerrainGeometry terrainGeometry = terrain.GetGeometry<TerrainGeometry>();
        Assert.Equal(GeometryType.Terrain, terrainGeometry.GeometryType);
        Assert.Equal(terrain.GetEntityId(), terrainGeometry.Entity);
        Assert.Equal(GeometryType.Terrain, terrain.GeometryHolder.Type);
    }

    [Fact]
    public void WrongTypeThrows()
    {
        var go = new GameObject("Box");
        var box = go.AddComponent<BoxCollider>();
        Assert.Throws<InvalidOperationException>(() => box.GetGeometry<SphereGeometry>());
        Assert.Throws<InvalidOperationException>(() => box.GetGeometry<CapsuleGeometry>());
        Assert.Throws<InvalidOperationException>(() => GeometryHolder.Create(new BoxGeometry(Vector3.one)).As<SphereGeometry>());
    }

    [Fact]
    public void WheelColliderHasInvalidGeometry()
    {
        var go = new GameObject("Wheel");
        var wheel = go.AddComponent<WheelCollider>();
        Assert.Equal(GeometryType.Invalid, wheel.GeometryHolder.Type);
        Assert.Throws<InvalidOperationException>(() => wheel.GetGeometry<BoxGeometry>());
    }

    [Fact]
    public void GeometryHolderRoundTripsEveryGeometry()
    {
        var box = new BoxGeometry(new Vector3(1f, 2f, 3f));
        GeometryHolder boxHolder = GeometryHolder.Create(box);
        Assert.Equal(GeometryType.Box, boxHolder.Type);
        Assert.Equal(box.HalfExtents, boxHolder.As<BoxGeometry>().HalfExtents);

        var sphere = new SphereGeometry(0.75f);
        GeometryHolder sphereHolder = GeometryHolder.Create(sphere);
        Assert.Equal(GeometryType.Sphere, sphereHolder.Type);
        Assert.Equal(sphere.Radius, sphereHolder.As<SphereGeometry>().Radius);

        var capsule = new CapsuleGeometry(0.25f, 1.5f);
        GeometryHolder capsuleHolder = GeometryHolder.Create(capsule);
        Assert.Equal(GeometryType.Capsule, capsuleHolder.Type);
        CapsuleGeometry capsuleBack = capsuleHolder.As<CapsuleGeometry>();
        Assert.Equal(capsule.Radius, capsuleBack.Radius);
        Assert.Equal(capsule.HalfLength, capsuleBack.HalfLength);

        Quaternion rotation = new Quaternion(0f, 0f, 0.3826834f, 0.9238795f);
        var convex = new ConvexMeshGeometry(new Vector3(2f, 3f, 4f), rotation);
        GeometryHolder convexHolder = GeometryHolder.Create(convex);
        Assert.Equal(GeometryType.ConvexMesh, convexHolder.Type);
        ConvexMeshGeometry convexBack = convexHolder.As<ConvexMeshGeometry>();
        Assert.Equal(convex.Scale, convexBack.Scale);
        Assert.Equal(convex.ScaleAxisRotation, convexBack.ScaleAxisRotation);

        var triangle = new TriangleMeshGeometry(new Vector3(4f, 5f, 6f), rotation);
        GeometryHolder triangleHolder = GeometryHolder.Create(triangle);
        Assert.Equal(GeometryType.TriangleMesh, triangleHolder.Type);
        TriangleMeshGeometry triangleBack = triangleHolder.As<TriangleMeshGeometry>();
        Assert.Equal(triangle.Scale, triangleBack.Scale);
        Assert.Equal(triangle.ScaleAxisRotation, triangleBack.ScaleAxisRotation);

        var terrainGo = new GameObject("Terrain");
        var terrainCollider = terrainGo.AddComponent<TerrainCollider>();
        GeometryHolder terrainHolder = terrainCollider.GeometryHolder;
        Assert.Equal(GeometryType.Terrain, terrainHolder.Type);
        Assert.Equal(terrainCollider.GetEntityId(), terrainHolder.As<TerrainGeometry>().Entity);

        Assert.Throws<InvalidOperationException>(() => GeometryHolder.Create(new BoxGeometry(Vector3.one)).As<TriangleMeshGeometry>());
    }

    [Fact]
    public void BoxOnBoxFaceToFaceGivesFourPoints()
    {
        using var g1 = Holders(BoxHolder(0.5f, 0.5f, 0.5f));
        using var g2 = Holders(BoxHolder(0.5f, 0.5f, 0.5f));
        using var x1 = Xforms(At(0f, 0.99f, 0f)); // upper box overlaps the lower one by 1 cm
        using var x2 = Xforms(At(0f, 0f, 0f));
        using var contacts = new NativeArray<ImmediateContact>(8, Allocator.Temp);
        using var counts = new NativeArray<int>(1, Allocator.Temp);
        int total = ImmediatePhysics.GenerateContacts(g1.AsReadOnly(), g2.AsReadOnly(), x1.AsReadOnly(), x2.AsReadOnly(), 1, contacts, counts);
        Assert.Equal(4, total);
        Assert.Equal(4, counts[0]);
        for (int i = 0; i < total; i++)
        {
            Near(Vector3.up, contacts[i].Normal, 1e-3f);
            Assert.InRange(contacts[i].Separation, -0.011f, -0.009f);
        }
    }

    [Fact]
    public void SphereOnBoxGivesOnePoint()
    {
        using var g1 = Holders(SphereHolder(0.5f));
        using var g2 = Holders(BoxHolder(0.5f, 0.5f, 0.5f));
        using var x1 = Xforms(At(0f, 0.99f, 0f)); // sphere bottom at 0.49, 1 cm inside the box
        using var x2 = Xforms(At(0f, 0f, 0f));
        using var contacts = new NativeArray<ImmediateContact>(4, Allocator.Temp);
        using var counts = new NativeArray<int>(1, Allocator.Temp);
        int total = ImmediatePhysics.GenerateContacts(g1.AsReadOnly(), g2.AsReadOnly(), x1.AsReadOnly(), x2.AsReadOnly(), 1, contacts, counts);
        Assert.Equal(1, total);
        Assert.Equal(1, counts[0]);
        Near(Vector3.up, contacts[0].Normal, 1e-3f);
        Assert.InRange(contacts[0].Separation, -0.011f, -0.009f);
    }

    [Fact]
    public void SphereFiveMillimetresAboveBoxRespectsContactDistance()
    {
        using var g1 = Holders(SphereHolder(0.5f));
        using var g2 = Holders(BoxHolder(0.5f, 0.5f, 0.5f));
        using var x1 = Xforms(At(0f, 1.005f, 0f)); // gap of 5 mm
        using var x2 = Xforms(At(0f, 0f, 0f));
        using var contacts = new NativeArray<ImmediateContact>(4, Allocator.Temp);
        using var counts = new NativeArray<int>(1, Allocator.Temp);

        int total = ImmediatePhysics.GenerateContacts(g1.AsReadOnly(), g2.AsReadOnly(), x1.AsReadOnly(), x2.AsReadOnly(), 1, contacts, counts, 0.01f);
        Assert.Equal(1, total);
        Assert.Equal(1, counts[0]);
        Assert.Equal(0.005f, contacts[0].Separation, 3);
        Near(Vector3.up, contacts[0].Normal, 1e-3f);

        total = ImmediatePhysics.GenerateContacts(g1.AsReadOnly(), g2.AsReadOnly(), x1.AsReadOnly(), x2.AsReadOnly(), 1, contacts, counts, 0.001f);
        Assert.Equal(0, total);
        Assert.Equal(0, counts[0]);
    }

    [Fact]
    public void CapsuleLyingOnBoxGivesAtLeastTwoPoints()
    {
        using var g1 = Holders(CapsuleHolder(0.25f, 0.75f));
        using var g2 = Holders(BoxHolder(1f, 0.5f, 1f));
        using var x1 = Xforms(At(0f, 0.74f, 0f)); // capsule along X, overlapping the box top by 1 cm
        using var x2 = Xforms(At(0f, 0f, 0f));
        using var contacts = new NativeArray<ImmediateContact>(8, Allocator.Temp);
        using var counts = new NativeArray<int>(1, Allocator.Temp);
        int total = ImmediatePhysics.GenerateContacts(g1.AsReadOnly(), g2.AsReadOnly(), x1.AsReadOnly(), x2.AsReadOnly(), 1, contacts, counts);
        Assert.True(total >= 2, $"expected at least 2 contacts, got {total}");
        Assert.Equal(total, counts[0]);
        for (int i = 0; i < total; i++)
        {
            Assert.InRange(contacts[i].Separation, -0.011f, -0.009f);
            // On the capsule's own line, not at the corners of the box.
            Assert.InRange(contacts[i].Point.z, -0.001f, 0.001f);
            Assert.InRange(MathF.Abs(contacts[i].Point.x), 0.7f, 0.76f);
            Assert.InRange(contacts[i].Point.y, 0.49f, 0.5f);
            Assert.True(contacts[i].Normal.y > 0.99f);
        }
    }

    [Fact]
    public void BoxOnMeshColliderFloor()
    {
        var floorGo = new GameObject("MeshFloor");
        var mesh = floorGo.AddComponent<MeshCollider>();
        mesh.sharedMesh = FlatQuad(2f);
        Steps(2);
        var boxGo = new GameObject("Box");
        var box = boxGo.AddComponent<BoxCollider>();
        GeometryHolder floorGeometry = mesh.GeometryHolder;
        GeometryHolder boxGeometry = box.GeometryHolder;
        Assert.Equal(GeometryType.TriangleMesh, floorGeometry.Type);
        Assert.Equal(GeometryType.Box, boxGeometry.Type);

        using var g1 = Holders(boxGeometry);
        using var g2 = Holders(floorGeometry);
        using var x1 = Xforms(At(0f, 0.49f, 0f)); // 1 cm into the floor
        using var x2 = Xforms(At(0f, 0f, 0f));
        using var contacts = new NativeArray<ImmediateContact>(8, Allocator.Temp);
        using var counts = new NativeArray<int>(1, Allocator.Temp);
        int total = ImmediatePhysics.GenerateContacts(g1.AsReadOnly(), g2.AsReadOnly(), x1.AsReadOnly(), x2.AsReadOnly(), 1, contacts, counts);
        Assert.True(total >= 1, "expected contacts on the mesh floor");
        Assert.Equal(total, counts[0]);
        for (int i = 0; i < total; i++)
        {
            Near(Vector3.up, contacts[i].Normal, 1e-3f);
            Assert.InRange(contacts[i].Separation, -0.012f, -0.008f);
        }
    }

    [Fact]
    public void MeshGeometryHasNoContactsWhenColliderIsGone()
    {
        var floorGo = new GameObject("MeshFloor");
        var mesh = floorGo.AddComponent<MeshCollider>();
        mesh.sharedMesh = FlatQuad(2f);
        GeometryHolder floorGeometry = mesh.GeometryHolder;
        Steps(1);
        GameObject.DestroyImmediate(floorGo);
        Steps(1);
        Assert.Equal(GeometryType.TriangleMesh, floorGeometry.Type);

        using var g1 = Holders(BoxHolder(0.5f, 0.5f, 0.5f));
        using var g2 = Holders(floorGeometry);
        using var x1 = Xforms(At(0f, 0.49f, 0f));
        using var x2 = Xforms(At(0f, 0f, 0f));
        using var contacts = new NativeArray<ImmediateContact>(8, Allocator.Temp);
        using var counts = new NativeArray<int>(1, Allocator.Temp);
        int total = ImmediatePhysics.GenerateContacts(g1.AsReadOnly(), g2.AsReadOnly(), x1.AsReadOnly(), x2.AsReadOnly(), 1, contacts, counts);
        Assert.Equal(0, total);
        Assert.Equal(0, counts[0]);
    }

    [Fact]
    public void ThreePairsInOneCallGivePerPairCounts()
    {
        GeometryHolder box = BoxHolder(0.5f, 0.5f, 0.5f);
        GeometryHolder sphere = SphereHolder(0.5f);
        GeometryHolder far = BoxHolder(0.5f, 0.5f, 0.5f);
        using var g1 = Holders(box, sphere, far);
        using var g2 = Holders(box, box, box);
        using var x1 = Xforms(At(0f, 0.99f, 0f), At(0f, 1.005f, 0f), At(10f, 0f, 0f));
        using var x2 = Xforms(At(0f, 0f, 0f), At(0f, 0f, 0f), At(0f, 0f, 0f));
        using var contacts = new NativeArray<ImmediateContact>(8, Allocator.Temp);
        using var counts = new NativeArray<int>(3, Allocator.Temp);
        int total = ImmediatePhysics.GenerateContacts(g1.AsReadOnly(), g2.AsReadOnly(), x1.AsReadOnly(), x2.AsReadOnly(), 3, contacts, counts, 0.01f);
        Assert.Equal(4, counts[0]);
        Assert.Equal(1, counts[1]);
        Assert.Equal(0, counts[2]);
        Assert.Equal(5, total);
    }

    [Fact]
    public void TooSmallOutContactsDropsTheRestAndCountsWhatWasWritten()
    {
        GeometryHolder box = BoxHolder(0.5f, 0.5f, 0.5f);
        GeometryHolder sphere = SphereHolder(0.5f);
        using var g1 = Holders(box, sphere, box);
        using var g2 = Holders(box, box, box);
        using var x1 = Xforms(At(0f, 0.99f, 0f), At(0f, 1.005f, 0f), At(10f, 0f, 0f));
        using var x2 = Xforms(At(0f, 0f, 0f), At(0f, 0f, 0f), At(0f, 0f, 0f));
        using var contacts = new NativeArray<ImmediateContact>(2, Allocator.Temp);
        using var counts = new NativeArray<int>(3, Allocator.Temp);
        int total = ImmediatePhysics.GenerateContacts(g1.AsReadOnly(), g2.AsReadOnly(), x1.AsReadOnly(), x2.AsReadOnly(), 3, contacts, counts, 0.01f);
        Assert.Equal(2, total);
        Assert.Equal(2, counts[0]);
        Assert.Equal(0, counts[1]);
        Assert.Equal(0, counts[2]);
        Assert.Equal(total, counts[0] + counts[1] + counts[2]);
    }

    [Fact]
    public void RotatedBoxStandingOnItsEdgeGivesOneOrTwoPoints()
    {
        // 45 degrees about Z: a corner points straight down.
        float half = MathF.PI * 0.125f;
        var rotation = new Quaternion(0f, 0f, MathF.Sin(half), MathF.Cos(half));
        float edgeDrop = 0.5f * MathF.Sqrt(2f); // centre to the lowest corner
        using var g1 = Holders(BoxHolder(0.5f, 0.5f, 0.5f));
        using var g2 = Holders(BoxHolder(2f, 0.5f, 2f));
        using var x1 = Xforms(At(0f, 0.5f + edgeDrop - 0.01f, 0f, rotation));
        using var x2 = Xforms(At(0f, 0f, 0f));
        using var contacts = new NativeArray<ImmediateContact>(8, Allocator.Temp);
        using var counts = new NativeArray<int>(1, Allocator.Temp);
        int total = ImmediatePhysics.GenerateContacts(g1.AsReadOnly(), g2.AsReadOnly(), x1.AsReadOnly(), x2.AsReadOnly(), 1, contacts, counts);
        Assert.InRange(total, 1, 2);
        Assert.Equal(total, counts[0]);
        for (int i = 0; i < total; i++)
        {
            Near(Vector3.up, contacts[i].Normal, 0.05f);
            Assert.InRange(contacts[i].Separation, -0.012f, -0.008f);
        }
    }

    [Fact]
    public void ArgumentExceptionWhenAnArrayIsShorterThanPairCount()
    {
        using var g1 = Holders(BoxHolder(0.5f, 0.5f, 0.5f));
        using var g2 = Holders(BoxHolder(0.5f, 0.5f, 0.5f));
        using var x1 = Xforms(At(0f, 0.99f, 0f));
        using var x2 = Xforms(At(0f, 0f, 0f));
        using var contacts = new NativeArray<ImmediateContact>(4, Allocator.Temp);
        using var counts = new NativeArray<int>(2, Allocator.Temp);
        using var emptyCounts = new NativeArray<int>(0, Allocator.Temp);
        Assert.Throws<ArgumentException>(() => ImmediatePhysics.GenerateContacts(g1.AsReadOnly(), g2.AsReadOnly(), x1.AsReadOnly(), x2.AsReadOnly(), 2, contacts, counts));
        Assert.Throws<ArgumentException>(() => ImmediatePhysics.GenerateContacts(g1.AsReadOnly(), g2.AsReadOnly(), x1.AsReadOnly(), x2.AsReadOnly(), 1, contacts, emptyCounts));
    }

    [Fact]
    public void RepeatedCallsLeakNothing()
    {
        using var g1 = Holders(BoxHolder(0.5f, 0.5f, 0.5f), SphereHolder(0.5f));
        using var g2 = Holders(BoxHolder(0.5f, 0.5f, 0.5f), BoxHolder(0.5f, 0.5f, 0.5f));
        using var x1 = Xforms(At(0f, 0.99f, 0f), At(0f, 1.005f, 0f));
        using var x2 = Xforms(At(0f, 0f, 0f), At(0f, 0f, 0f));
        using var contacts = new NativeArray<ImmediateContact>(8, Allocator.Temp);
        using var counts = new NativeArray<int>(2, Allocator.Temp);
        for (int i = 0; i < 100; i++)
            Assert.Equal(5, ImmediatePhysics.GenerateContacts(g1.AsReadOnly(), g2.AsReadOnly(), x1.AsReadOnly(), x2.AsReadOnly(), 2, contacts, counts, 0.01f));
        // World.Dispose checks that no native memory is left over.
    }
}
