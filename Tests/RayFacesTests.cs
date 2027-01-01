using System;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>RaycastFaces: every crossed face is its own hit, nearest first; RaycastAll still merges per collider.</summary>
public sealed unsafe class RayFacesTests : IDisposable
{
    readonly TestWorld _world = new();

    public void Dispose() => _world.Dispose();

    static QueryFilter Filter(uint layers = 0xFFFFFFFF, bool sensors = true, bool backFaces = false) =>
        new() { Layers = layers, HitSensors = sensors, HitBackFaces = backFaces };

    BodyId StackedQuads()
    {
        // Three horizontal quads at y = 3, 2, 1 in one mesh; front faces point up.
        Span<Vec3> verts = stackalloc Vec3[12];
        for (int q = 0; q < 3; q++)
        {
            float y = 3f - q;
            int b = q * 4;
            verts[b + 0] = new Vector3(-2, y, -2).ToVec3();
            verts[b + 1] = new Vector3(2, y, -2).ToVec3();
            verts[b + 2] = new Vector3(2, y, 2).ToVec3();
            verts[b + 3] = new Vector3(-2, y, 2).ToVec3();
        }
        Span<IndexedTriangle> tris = stackalloc IndexedTriangle[]
        {
            new() { I1 = 0, I2 = 2, I3 = 1 },
            new() { I1 = 0, I2 = 3, I3 = 2 },
            new() { I1 = 4, I2 = 6, I3 = 5 },
            new() { I1 = 4, I2 = 7, I3 = 6 },
            new() { I1 = 8, I2 = 10, I3 = 9 },
            new() { I1 = 8, I2 = 11, I3 = 10 },
        };
        IntPtr shape;
        fixed (Vec3* v = verts)
        fixed (IndexedTriangle* t = tris)
            shape = JoltPhysics.MeshShape_Create(v, 12, t, 6);
        return _world.Add(new ColliderId(1), shape, Vector3.Zero, BodyKind.Static);
    }

    [Fact]
    public void ThreeStackedQuadsGiveThreeHitsInOrder()
    {
        StackedQuads();
        Span<RayHit> buf = new RayHit[6];
        int n = RayQueries.RaycastFaces(_world.Context, new Vector3(0, 5, 0), -Vector3.UnitY, 20f, Filter(backFaces: true), buf);
        Assert.Equal(3, n);
        Assert.Equal(2f, buf[0].Distance, 3);
        Assert.Equal(3f, buf[1].Distance, 3);
        Assert.Equal(4f, buf[2].Distance, 3);
        for (int i = 0; i < n; i++)
        {
            Assert.Equal(1u, buf[i].Collider.Value);
            Assert.Equal(new Vector3(0, 5f - buf[i].Distance, 0), buf[i].Point);
        }
    }

    [Fact]
    public void WithRoomForTwoTheNearestTwoAreKept()
    {
        StackedQuads();
        Span<RayHit> buf = new RayHit[2];
        int n = RayQueries.RaycastFaces(_world.Context, new Vector3(0, 5, 0), -Vector3.UnitY, 20f, Filter(backFaces: true), buf);
        Assert.Equal(2, n);
        Assert.Equal(2f, buf[0].Distance, 3);
        Assert.Equal(3f, buf[1].Distance, 3);
    }

    [Fact]
    public void RaycastAllStillMergesTheSameMeshToOneHit()
    {
        StackedQuads();
        Span<RayHit> buf = new RayHit[6];
        int n = RayQueries.RaycastAll(_world.Context, new Vector3(0, 5, 0), -Vector3.UnitY, 20f, Filter(backFaces: true), buf);
        Assert.Equal(1, n);
        Assert.Equal(2f, buf[0].Distance, 3);
    }

    [Fact]
    public void ClosedMeshBoxGivesOneHitWithoutBackFacesAndTwoWithThem()
    {
        // Unit cube centred at the origin, outward-wound faces (clockwise from outside).
        Span<Vec3> verts = stackalloc Vec3[8];
        verts[0] = new Vector3(-1, -1, -1).ToVec3();
        verts[1] = new Vector3(1, -1, -1).ToVec3();
        verts[2] = new Vector3(1, 1, -1).ToVec3();
        verts[3] = new Vector3(-1, 1, -1).ToVec3();
        verts[4] = new Vector3(-1, -1, 1).ToVec3();
        verts[5] = new Vector3(1, -1, 1).ToVec3();
        verts[6] = new Vector3(1, 1, 1).ToVec3();
        verts[7] = new Vector3(-1, 1, 1).ToVec3();
        Span<IndexedTriangle> tris = stackalloc IndexedTriangle[]
        {
            new() { I1 = 0, I2 = 2, I3 = 1 }, new() { I1 = 0, I2 = 3, I3 = 2 },
            new() { I1 = 4, I2 = 5, I3 = 6 }, new() { I1 = 4, I2 = 6, I3 = 7 },
            new() { I1 = 0, I2 = 4, I3 = 7 }, new() { I1 = 0, I2 = 7, I3 = 3 },
            new() { I1 = 1, I2 = 2, I3 = 6 }, new() { I1 = 1, I2 = 6, I3 = 5 },
            new() { I1 = 0, I2 = 1, I3 = 5 }, new() { I1 = 0, I2 = 5, I3 = 4 },
            new() { I1 = 3, I2 = 7, I3 = 6 }, new() { I1 = 3, I2 = 6, I3 = 2 },
        };
        IntPtr shape;
        fixed (Vec3* v = verts)
        fixed (IndexedTriangle* t = tris)
            shape = JoltPhysics.MeshShape_Create(v, 8, t, 12);
        _world.Add(new ColliderId(1), shape, Vector3.Zero, BodyKind.Static);

        Span<RayHit> front = new RayHit[4];
        int nf = RayQueries.RaycastFaces(_world.Context, new Vector3(-5, 0, 0), Vector3.UnitX, 20f, Filter(), front);
        Assert.Equal(1, nf);
        Assert.Equal(4f, front[0].Distance, 3);

        Span<RayHit> both = new RayHit[4];
        int nb = RayQueries.RaycastFaces(_world.Context, new Vector3(-5, 0, 0), Vector3.UnitX, 20f, Filter(backFaces: true), both);
        Assert.Equal(2, nb);
        Assert.Equal(4f, both[0].Distance, 3);
        Assert.Equal(6f, both[1].Distance, 3);
        Assert.True(both[0].Distance < both[1].Distance);
    }

    [Fact]
    public void FacesRespectLayerMaskAndMaxDistance()
    {
        StackedQuads();
        Span<RayHit> buf = new RayHit[6];
        Assert.Equal(0, RayQueries.RaycastFaces(_world.Context, new Vector3(0, 5, 0), -Vector3.UnitY, 20f, Filter(layers: 0, backFaces: true), buf));
        Assert.Equal(1, RayQueries.RaycastFaces(_world.Context, new Vector3(0, 5, 0), -Vector3.UnitY, 2.5f, Filter(backFaces: true), buf));
        Assert.Equal(2f, buf[0].Distance, 3);
    }

    [Fact]
    public void ZeroDirectionAndZeroMaxDistanceGiveNoHits()
    {
        StackedQuads();
        Span<RayHit> buf = new RayHit[4];
        Assert.Equal(0, RayQueries.RaycastFaces(_world.Context, new Vector3(0, 5, 0), Vector3.Zero, 20f, Filter(backFaces: true), buf));
        Assert.Equal(0, RayQueries.RaycastFaces(_world.Context, new Vector3(0, 5, 0), -Vector3.UnitY, 0f, Filter(backFaces: true), buf));
    }

    [Fact]
    public void FacesMatchRaycastAllNearestPerCollider()
    {
        _world.Box(new ColliderId(1), new Vector3(0.5f), new Vector3(0, 0, 2));
        _world.Box(new ColliderId(2), new Vector3(0.5f), new Vector3(0, 0, 5));

        Span<RayHit> faces = new RayHit[8];
        int nf = RayQueries.RaycastFaces(_world.Context, Vector3.Zero, Vector3.UnitZ, 20f, Filter(), faces);
        Assert.Equal(2, nf);
        Assert.Equal(1u, faces[0].Collider.Value);
        Assert.Equal(1.5f, faces[0].Distance, 3);
        Assert.Equal(2u, faces[1].Collider.Value);
        Assert.Equal(4.5f, faces[1].Distance, 3);

        Span<RayHit> all = new RayHit[8];
        int na = RayQueries.RaycastAll(_world.Context, Vector3.Zero, Vector3.UnitZ, 20f, Filter(), all);
        Assert.Equal(nf, na);
        for (int i = 0; i < na; i++)
        {
            bool found = false;
            for (int j = 0; j < nf; j++)
                if (faces[j].Collider == all[i].Collider) found = true;
            Assert.True(found);
        }
    }
}
